#include <omo/loop.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

namespace omo::rt {
namespace {

using Duration = TimePoint::duration;

struct SystemClock final : Clock {
    TimePoint now() const noexcept override { return std::chrono::steady_clock::now(); }
    void sleep_until(TimePoint deadline) override { std::this_thread::sleep_until(deadline); }
};

Duration period(double hz) {
    if (!std::isfinite(hz) || hz <= 0) throw std::invalid_argument("invalid loop rate");
    const auto ticks = static_cast<long double>(Duration::period::den) / Duration::period::num / hz;
    if (ticks < 1 || ticks >= static_cast<long double>(Duration::max().count())) {
        throw std::invalid_argument("loop rate outside clock resolution");
    }
    return Duration(static_cast<Duration::rep>(ticks + .5L));
}

TimePoint deadline(TimePoint start, Duration interval) {
    if (start > TimePoint::max() - interval) throw std::overflow_error("loop clock overflow");
    return start + interval;
}

// Keep the nominal phase for small jitter. Rebase after a whole missed slot
// instead of delivering a burst of old commands or policy requests.
TimePoint next_slot(TimePoint due, TimePoint now, Duration interval) {
    const auto next = deadline(due, interval);
    return now < next ? next : deadline(now, interval);
}

}  // namespace

Clock& steady_clock() noexcept {
    static SystemClock clock;
    return clock;
}

const char* to_string(StopReason reason) noexcept {
    switch (reason) {
    case StopReason::running: return "running";
    case StopReason::requested: return "requested";
    case StopReason::completed: return "completed";
    case StopReason::unauthorized: return "unauthorized";
    case StopReason::read_failed: return "read_failed";
    case StopReason::invalid_feedback: return "invalid_feedback";
    case StopReason::stale_feedback: return "stale_feedback";
    case StopReason::invalid_command: return "invalid_command";
    case StopReason::command_expired: return "command_expired";
    case StopReason::target_expired: return "target_expired";
    case StopReason::publish_failed: return "publish_failed";
    case StopReason::error: return "error";
    }
    return "unknown";
}

ControlLoop::ControlLoop(Controller& controller, Device& device, LoopOptions options, Clock& clock)
    : controller_(controller), device_(device), clock_(clock), joints_(controller.joints()),
      control_period_(period(controller.control_hz())), command_period_(period(options.command_hz)),
      max_age_(std::chrono::duration_cast<Duration>(options.max_sample_age)),
      ttl_(std::chrono::duration_cast<Duration>(options.command_ttl)),
      timeout_(std::chrono::duration_cast<Duration>(options.target_timeout)),
      feedback_(joints_), command_(joints_), target_deadline_(TimePoint::max()) {
    if (!joints_ || options.command_hz < controller.control_hz() || max_age_ <= Duration::zero()
        || ttl_ <= Duration::zero() || timeout_ <= Duration::zero()) {
        throw std::invalid_argument("invalid device loop configuration");
    }
}

ControlLoop::~ControlLoop() { stop(); }

bool ControlLoop::finish(StopReason reason) noexcept {
    if (result_.reason == StopReason::running) {
        result_.reason = reason;
        if (started_) {
            result_.stop_requested = true;
            result_.stop_confirmed = device_.stop_and_confirm();
        }
    }
    return false;
}

LoopResult ControlLoop::stop() noexcept {
    finish(StopReason::requested);
    return result_;
}

bool ControlLoop::ready() {
    if (!device_.authorized()) return finish(StopReason::unauthorized);
    if (!started_) {
        started_ = true;
        controller_.reset();
    }
    if (device_.stop_requested()) return finish(StopReason::requested);
    if (clock_.now() >= target_deadline_) return finish(StopReason::target_expired);
    return true;
}

bool ControlLoop::tick() {
    if (!ready()) return false;
    while (result_.commands && clock_.now() < next_command_) {
        clock_.sleep_until(std::min(next_command_, target_deadline_));
        if (!ready()) return false;
    }

    const auto slot = clock_.now();
    TimePoint measured = TimePoint::min();
    // Never reuse missing fields from a previous read, or silently substitute
    // the default identity quaternion for a required IMU measurement.
    constexpr float missing = std::numeric_limits<float>::quiet_NaN();
    std::fill(feedback_.position.begin(), feedback_.position.end(), missing);
    std::fill(feedback_.velocity.begin(), feedback_.velocity.end(), missing);
    if (controller_.needs_orientation()) feedback_.orientation.fill(missing);
    if (controller_.needs_angular_velocity()) feedback_.angular_velocity.fill(missing);
    if (!device_.read(feedback_, measured)) return finish(StopReason::read_failed);
    if (!ready()) return false;
    const auto sampled = clock_.now();
    if (measured == TimePoint::min() || measured > sampled || (result_.commands && measured < last_sample_)
        || !valid_feedback(feedback_, joints_)) return finish(StopReason::invalid_feedback);
    last_sample_ = measured;
    const auto fresh_until = deadline(measured, max_age_);
    if (sampled >= fresh_until) return finish(StopReason::stale_feedback);

    // Both rates share a slot origin. A slower first read must not push the
    // next policy request past the corresponding command slot.
    const bool update = control_period_ == command_period_ || !result_.updates || slot >= next_control_;
    if (update) {
        next_control_ = next_slot(result_.updates ? next_control_ : slot, slot, control_period_);
        controller_.step(feedback_, command_);
        ++result_.updates;
    }
    // Delivery TTL begins when a target is ready. A new sensor packet never
    // renews the held target's lifetime, even if its PD effort changes.
    const auto expires = deadline(clock_.now(), ttl_);
    if (!ready()) return false;
    try {
        update_effort(feedback_, command_);
    } catch (const std::invalid_argument&) {
        return finish(StopReason::invalid_command);
    }

    // The old target must remain valid until replacement succeeds, but the
    // replacement packet carries its own deadline (especially at equal rates).
    const auto target_until = update ? deadline(clock_.now(), timeout_) : target_deadline_;
    const auto valid_until = std::min({fresh_until, expires, target_until});
    if (!ready()) return false;
    const auto before = clock_.now();
    if (before >= std::min(target_deadline_, target_until)) return finish(StopReason::target_expired);
    if (before >= fresh_until) return finish(StopReason::stale_feedback);
    if (before >= expires) return finish(StopReason::command_expired);
    if (!device_.publish(command_, valid_until)) return finish(StopReason::publish_failed);
    const auto sent = clock_.now();
    ++result_.commands;
    if (!ready()) return false;
    if (sent >= fresh_until) return finish(StopReason::stale_feedback);
    if (sent >= expires) return finish(StopReason::command_expired);
    if (sent >= target_until) return finish(StopReason::target_expired);
    target_deadline_ = target_until;
    next_command_ = next_slot(result_.commands == 1 ? slot : next_command_, sent, command_period_);
    return true;
}

bool ControlLoop::step() {
    if (result_.reason != StopReason::running) return false;
    try {
        return tick();
    } catch (...) {
        finish(StopReason::error);
        throw;
    }
}

LoopResult ControlLoop::run(std::size_t max_commands) {
    while (step()) {
        if (max_commands && --max_commands == 0) {
            finish(StopReason::completed);
            break;
        }
    }
    return result_;
}

}  // namespace omo::rt
