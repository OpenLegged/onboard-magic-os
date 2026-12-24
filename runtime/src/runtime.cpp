#include <omo/runtime.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace omo::rt {
namespace {
template<class T>
bool finite(const T& values) noexcept {
    return std::all_of(values.begin(), values.end(), [](auto x) { return std::isfinite(x); });
}

double speed_limit(const TorqueSpeed& curve, double velocity, double effort) {
    if (!(std::isfinite(curve.max_effort) && curve.max_effort > 0 &&
          std::isfinite(curve.no_load_speed) && curve.rated_speed > 0 &&
          curve.rated_speed < curve.no_load_speed))
        throw std::invalid_argument("invalid torqueSpeed curve");
    // Motoring torque falls linearly above rated speed. Braking remains
    // available up to max_effort even beyond the no-load speed.
    double speed = std::abs(velocity);
    if (speed <= curve.rated_speed || std::signbit(velocity) != std::signbit(effort))
        return curve.max_effort;
    double remaining = std::max(0.0, curve.no_load_speed - speed);
    return curve.max_effort * (remaining / (curve.no_load_speed - curve.rated_speed));
}
}  // namespace

bool valid_feedback(const Feedback& f, std::size_t joints) noexcept {
    if (!joints || f.position.size() != joints || f.velocity.size() != joints ||
        !finite(f.position) || !finite(f.velocity) || !finite(f.angular_velocity)) return false;
    double norm = 0;
    for (double x : f.orientation) norm += x * x;
    return std::abs(std::sqrt(norm) - 1.0) <= 1e-4;
}

void update_effort(const Feedback& f, Command& c) {
    const auto n = f.position.size();
    if (!n || f.velocity.size() != n || c.effort.size() != n)
        throw std::invalid_argument("invalid joint count");
    auto valid = [n](const auto& v) { return v.size() == n && finite(v); };
    if (!valid(c.position) || !valid(c.velocity) || !valid(c.kp) || !valid(c.kd) ||
        !valid(c.feedforward) || !valid(c.effort_limit) || (c.torque_speed && c.torque_speed->size() != n))
        throw std::invalid_argument("invalid PD command");
    for (std::size_t i = 0; i < n; ++i) {
        double limit = c.effort_limit[i];
        if (c.kp[i] < 0 || c.kd[i] < 0 || limit < 0)
            throw std::invalid_argument("negative PD gain or effort limit");
        double effort = c.kp[i] * (c.position[i] - f.position[i])
                      + c.kd[i] * (double(c.velocity[i]) - f.velocity[i]) + c.feedforward[i];
        if (!std::isfinite(effort)) throw std::invalid_argument("non-finite PD effort");
        if (c.torque_speed)
            limit = std::min(limit, speed_limit((*c.torque_speed)[i], f.velocity[i], effort));
        if (limit > std::numeric_limits<float>::max()) throw std::invalid_argument("invalid effort limit");
        float applied = static_cast<float>(std::clamp(effort, -limit, limit));
        // A rounded float must never exceed a double-precision motor limit.
        c.effort[i] = std::abs(applied) > limit ? std::nextafter(applied, 0.0f) : applied;
    }
}

}  // namespace omo::rt
