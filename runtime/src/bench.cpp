#include "bench.hpp"

#include <omo/loop.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace omo::rt {
namespace {

// The sequence depends only on the sample index. The clock and the controller
// run in real time, but no output is sent to hardware.
class MemoryDevice final : public Device {
public:
    MemoryDevice(std::size_t joints, double hz) : effort(joints), hz_(hz) {}

    bool authorized() const noexcept override { return active_; }
    bool stop_requested() const noexcept override { return false; }
    bool stop_and_confirm() noexcept override {
        active_ = false;
        return true;
    }

    bool read(Feedback& f, TimePoint& measured_at) override {
        started_ = measured_at = std::chrono::steady_clock::now();
        const double time = static_cast<double>(sample_++) / hz_;
        for (std::size_t i = 0; i < f.position.size(); ++i) {
            const double phase = 2.0 * time + .25 * static_cast<double>(i);
            f.position[i] = static_cast<float>(.01 * std::sin(phase));
            f.velocity[i] = static_cast<float>(.02 * std::cos(phase));
        }
        f.orientation = {1, 0, 0, 0};
        f.angular_velocity = {};
        return true;
    }

    bool publish(const Command& command, TimePoint valid_until) override {
        if (!active_ || std::chrono::steady_clock::now() >= valid_until) return false;
        std::copy(command.effort.begin(), command.effort.end(), effort.begin());
        // Measure read through publish, excluding sleep between command slots.
        const auto elapsed = std::chrono::steady_clock::now() - started_;
        max_tick_us = std::max(max_tick_us, std::chrono::duration<double, std::micro>(elapsed).count());
        return true;
    }

    Vector effort;
    double max_tick_us = 0;

private:
    const double hz_;
    bool active_ = true;
    std::size_t sample_ = 0;
    TimePoint started_{};
};

}  // namespace

int bench(Plan& plan, std::size_t commands, double command_hz) {
    if (commands == 0) throw std::invalid_argument("bench requires a positive command count");
    // Use the normal two-policy-period timing budget for the demonstration.
    const double ns = 2e9 / plan.control_hz();
    using Nanos = std::chrono::nanoseconds;
    if (!std::isfinite(ns) || ns < 1 || ns >= static_cast<double>(Nanos::max().count())) {
        throw std::invalid_argument("invalid bench control period");
    }
    const auto budget = Nanos(static_cast<Nanos::rep>(ns));
    MemoryDevice device(plan.joints(), command_hz);
    ControlLoop loop(plan, device, {command_hz, budget, budget, budget});
    const auto result = loop.run(commands);

    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<float>::max_digits10)
        << R"({"hardware":false,"commands":)" << result.commands
        << R"(,"updates":)" << result.updates
        << R"(,"reason":")" << to_string(result.reason)
        << R"(","stop_confirmed":)" << std::boolalpha << result.stop_confirmed
        << R"(,"max_tick_us":)" << device.max_tick_us
        << R"(,"effort":[)";
    for (std::size_t i = 0; result.commands && i < device.effort.size(); ++i) {
        if (i) out << ',';
        out << device.effort[i];
    }
    std::cout << out.str() << "]}\n";
    return result.reason == StopReason::completed && result.stop_confirmed ? 0 : 1;
}

}  // namespace omo::rt
