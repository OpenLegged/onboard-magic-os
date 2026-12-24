#pragma once

#include <omo/runtime.hpp>

#include "json.hpp"

namespace omo::rt {

struct Range {
    double low, high;
    void check(double value, const std::string& joint, const char* field) const;
    double position_target(double value, const std::string& joint) const;
};

// Empty vectors mean that the preset did not declare that limit. Nonempty
// vectors always cover every joint, in native feedback order.
struct PresetLimits {
    std::vector<std::string> names;
    std::vector<Range> position, velocity, effort, kp, kd;
    std::vector<double> slew;
    std::shared_ptr<const std::vector<TorqueSpeed>> torque_speed;

    PresetLimits() = default;
    PresetLimits(json::Value config, std::size_t joints);
    std::vector<double> symmetric_effort() const;
    void check_pd(const std::vector<double>& kps, const std::vector<double>& kds,
                  const std::vector<double>& budgets) const;
};

}  // namespace omo::rt
