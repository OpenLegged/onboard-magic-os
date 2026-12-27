#pragma once

#include <omo/runtime.hpp>

#include <chrono>
#include <cstddef>

namespace omo::rt {

using TimePoint = std::chrono::steady_clock::time_point;

struct Clock {
    virtual ~Clock() = default;
    virtual TimePoint now() const noexcept = 0;
    virtual void sleep_until(TimePoint deadline) = 0;
};

Clock& steady_clock() noexcept;

// The adapter owns one externally authorized session. It must enforce device
// limits, exclusive ownership and a watchdog independent of this calling thread.
struct Device {
    virtual ~Device() = default;
    virtual bool authorized() const noexcept = 0;
    virtual bool stop_requested() const noexcept = 0;

    // Supply a complete, aligned joint/IMU snapshot. Use the oldest input's
    // original monotonic timestamp, even when returning a cached sample.
    virtual bool read(Feedback& sample, TimePoint& measured_at) = 0;

    // Consume synchronously. Recheck authorization and the exclusive deadline
    // at the actual write. The loop reuses both buffers after each tick.
    virtual bool publish(const Command& command, TimePoint valid_until) = 0;

    // Use this session's approved stop path only. Never issue an unauthorized
    // write. Return true only for a confirmed physical stop.
    virtual bool stop_and_confirm() noexcept = 0;
};

struct LoopOptions {
    double command_hz{};
    std::chrono::nanoseconds max_sample_age{};
    std::chrono::nanoseconds command_ttl{};
    std::chrono::nanoseconds target_timeout{};
};

enum class StopReason {
    running, requested, completed, unauthorized, read_failed, invalid_feedback,
    stale_feedback, invalid_command, command_expired, target_expired, publish_failed, error
};

const char* to_string(StopReason reason) noexcept;

struct LoopResult {
    // Why the loop ended and whether the stop was confirmed are independent.
    StopReason reason = StopReason::running;
    bool stop_requested = false;
    bool stop_confirmed = false;
    std::size_t commands = 0;
    std::size_t updates = 0;
};

// Single caller, single session. All callbacks must have bounded execution
// time. An exception stops the session before propagating to the caller.
class ControlLoop {
public:
    ControlLoop(Controller&, Device&, LoopOptions, Clock& = steady_clock());
    ~ControlLoop();
    ControlLoop(const ControlLoop&) = delete;
    ControlLoop& operator=(const ControlLoop&) = delete;

    bool step();  // Wait for one command slot. False means the session ended.
    LoopResult run(std::size_t max_commands = 0);  // Zero means no count limit.
    LoopResult stop() noexcept;
    LoopResult result() const noexcept { return result_; }

private:
    using Duration = TimePoint::duration;
    bool tick();
    bool ready();
    bool finish(StopReason) noexcept;

    Controller& controller_;
    Device& device_;
    Clock& clock_;
    const std::size_t joints_;
    const Duration control_period_, command_period_, max_age_, ttl_, timeout_;
    Feedback feedback_;
    Command command_;
    TimePoint next_control_{}, next_command_{}, last_sample_{}, target_deadline_{};
    bool started_ = false;
    LoopResult result_;
};

}  // namespace omo::rt
