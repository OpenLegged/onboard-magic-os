#include "limits.hpp"

#include <cctype>
#include <map>
#include <sstream>

namespace omo::rt {
using namespace json;

namespace {
double finite_number(Value raw) {
    double x;
    require(!raw.get_double().get(x) && std::isfinite(x), "expected a finite number");
    return x;
}

double positive(Value raw) {
    double x = finite_number(raw);
    require(x > 0, "expected a positive number");
    return x;
}

double positive_field(Value object, Key key) {
    try {
        return positive(field(object, key));
    } catch (const std::exception& e) {
        throw std::invalid_argument(std::string(key) + ": " + e.what());
    }
}

Range range(Value raw) {
    require(raw.is_array() && raw.get_array().value().size() == 2, "expected [min, max]");
    Range result{finite_number(raw.at(0).value()), finite_number(raw.at(1).value())};
    require(result.low <= result.high, "min exceeds max");
    return result;
}

Range position_range(Value raw) {
    if (raw.is_null()) return {std::numeric_limits<double>::lowest(), std::numeric_limits<double>::max()};
    return range(raw);
}

Range gain_range(Value raw) {
    auto result = range(raw);
    require(result.low >= 0, "gain range must be nonnegative");
    return result;
}

TorqueSpeed curve(Value raw) {
    only(raw, {"max_effort", "rated_speed", "no_load_speed"});
    TorqueSpeed result{positive_field(raw, "max_effort"), positive_field(raw, "rated_speed"),
                       positive_field(raw, "no_load_speed")};
    require(result.rated_speed < result.no_load_speed, "rated_speed must be below no_load_speed");
    return result;
}

template<class T>
std::vector<T> expand(Value object, Key key, const std::vector<std::string>& names,
                      T (*parse)(Value)) {
    if (!has(object, key)) return {};
    auto raw = field(object, key);
    const std::string* joint = nullptr;
    try {
        if (!raw.is_object()) {
            require(key != "torqueSpeed", "expected one curve per joint");
            return std::vector<T>(names.size(), parse(raw));
        }
        std::map<Key, Value> by_name;
        auto fields = raw.get_object().value();
        require(fields.size() == names.size(), "must cover exactly jointNames");
        for (auto item : fields) by_name.emplace(item.key, item.value);
        std::vector<T> result;
        result.reserve(names.size());
        for (const auto& name : names) {
            joint = &name;
            auto item = by_name.find(name);
            require(item != by_name.end(), "must cover exactly jointNames");
            result.push_back(parse(item->second));
        }
        return result;
    } catch (const std::exception& e) {
        throw std::invalid_argument(std::string(key) + (joint ? "." + *joint : "") + ": " + e.what());
    }
}

void working_gain(Value config, const char* key, const std::vector<std::string>& names,
                  const std::vector<Range>& ranges) {
    if (!has(config, key)) return;
    auto raw = field(config, key);
    auto check = [&](std::size_t i, Value value) {
        double gain = finite_number(value);
        auto allowed = ranges.empty() ? Range{0, std::numeric_limits<double>::max()} : ranges[i];
        allowed.check(gain, names[i], key);
    };
    if (raw.is_array()) {
        auto values = raw.get_array().value();
        require(values.size() == names.size(), "wrong working gain dimension");
        std::size_t i = 0;
        for (auto item : values) check(i++, item);
    } else {
        for (std::size_t i = 0; i < names.size(); ++i) check(i, raw);
    }
}
}  // namespace

void Range::check(double value, const std::string& joint, const char* key) const {
    if (value >= low && value <= high) return;
    std::ostringstream message;
    message.precision(std::numeric_limits<double>::max_digits10);
    message << "joint " << joint << ": " << key << " " << value
            << " outside [" << low << ", " << high << "]";
    throw std::invalid_argument(message.str());
}

double Range::position_target(double value, const std::string& joint) const {
    // The signal is float32. Recover a decimal endpoint that rounded outwards
    // on that wire, without accepting even one more ULP.
    if (value < low && value == static_cast<float>(low)) return low;
    if (value > high && value == static_cast<float>(high)) return high;
    check(value, joint, "q_des");
    return value;
}

PresetLimits::PresetLimits(Value config, std::size_t joints) try {
    const bool nested = has(config, "limits");
    const bool legacy = !has(config, "presetVersion") || field(config, "presetVersion").get_uint64().value() == 1;
    if (!legacy) require(field(config, "presetVersion").get_uint64().value() == 2, "invalid presetVersion");
    if (!nested && !has(config, "torqueSpeed")) return;
    auto raw = nested ? field(config, "limits") : config;
    if (nested) {
        only(raw, {"position", "velocity", "effort", "gains", "slew", "torqueSpeed"});
        require(raw.get_object().value().size() > 0, "expected a non-empty mapping");
    }

    auto order = field(config, "jointNames").get_array().value();
    require(order.size() == joints, "jointNames must match actionDimension");
    std::set<std::string> seen;
    for (auto item : order) {
        auto name = string(item);
        require(!std::isspace(static_cast<unsigned char>(name.front())) &&
                !std::isspace(static_cast<unsigned char>(name.back())) && seen.insert(name).second,
                "jointNames must contain unique native joint names without surrounding whitespace");
        names.push_back(std::move(name));
    }
    if (has(config, "torqueSpeed") && (!nested || !has(raw, "torqueSpeed"))) {
        auto curves = expand(config, "torqueSpeed", names, curve);
        if (legacy) torque_speed = std::make_shared<const std::vector<TorqueSpeed>>(std::move(curves));
    }
    if (!nested) return;
    if (has(raw, "position")) require(!field(raw, "position").is_null(), "set unbounded joints individually");
    position = expand(raw, "position", names, position_range);
    velocity = expand(raw, "velocity", names, range);
    effort = expand(raw, "effort", names, range);
    slew = expand(raw, "slew", names, positive);
    if (has(raw, "torqueSpeed"))
        torque_speed = std::make_shared<const std::vector<TorqueSpeed>>(expand(raw, "torqueSpeed", names, curve));
    if (has(raw, "gains")) {
        auto gains = field(raw, "gains");
        only(gains, {"kp", "kd", "safe_damping"});
        require(gains.get_object().value().size() > 0, "gains must be a non-empty mapping");
        kp = expand(gains, "kp", names, gain_range);
        kd = expand(gains, "kd", names, gain_range);
        // Only the device's stop path may select this gain.
        if (has(gains, "safe_damping")) {
            require(legacy, "configure damping in lifecycle.on_stop");
            positive_field(gains, "safe_damping");
        }
    }
    working_gain(config, "kp", names, kp);
    working_gain(config, "kd", names, kd);
} catch (const std::exception& e) {
    throw std::invalid_argument(std::string("limits: ") + e.what());
}

std::vector<double> PresetLimits::symmetric_effort() const {
    std::vector<double> result;
    result.reserve(effort.size());
    for (std::size_t i = 0; i < effort.size(); ++i) {
        auto span = effort[i];
        if (span.low >= 0 || span.high <= 0)
            throw std::invalid_argument("limits.effort." + names[i] + ": PD requires min < 0 < max");
        result.push_back(std::min(-span.low, span.high));
    }
    return result;
}

void PresetLimits::check_pd(const std::vector<double>& kps, const std::vector<double>& kds,
                            const std::vector<double>& budgets) const {
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (!velocity.empty()) velocity[i].check(0, names[i], "dq_des");
        if (!kp.empty()) kp[i].check(kps[i], names[i], "kp");
        if (!kd.empty()) kd[i].check(kds[i], names[i], "kd");
        if (!effort.empty()) {
            effort[i].check(-budgets[i], names[i], "tau_min");
            effort[i].check(budgets[i], names[i], "tau_max");
        }
    }
}
}  // namespace omo::rt
