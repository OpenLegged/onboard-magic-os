#include "driver.hpp"
#include <hightorque_five_param/JointCommand.h>
#include <algorithm>
#include <bitset>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace ht {
namespace {
using Message = hightorque_five_param::JointCommand;

ros::WallDuration timeout(const ros::NodeHandle& nh, const char* name) {
    const int ms = nh.param(name, 100);
    if (ms < 10 || ms > 1000) throw std::invalid_argument(name);
    return ros::WallDuration(ms * 0.001);
}

// Rejection bounds for incoming numbers, not joint travel or output torque limits.
// Values are in motor coordinates. The SDK performs its own scaling/quantization.
bool valid(const Message& m, size_t i) {
    return std::abs(m.position[i]) <= 6.284 && std::abs(m.velocity[i]) <= 50.0 &&
           std::abs(m.effort[i]) <= 20.0 && m.kp[i] >= 0 && m.kp[i] <= 100.0 &&
           m.kd[i] >= 0 && m.kd[i] <= 10.0;
}

// Single ROS callback queue owns all SDK sends, polling, and state changes.
class Driver {
    ros::NodeHandle nh_;
    Bus& bus_;
    const ros::WallDuration commands_, feedback_;
    std::unordered_map<std::string, size_t> index_;
    Time deadline_{};  // Zero until the first write, and again after a stop.
    ros::Time last_stamp_{ros::Time::now()};
    ros::Subscriber input_;
    ros::SteadyTimer watchdog_;

    void stop(const char* reason) {
        // Do not let an in-flight packet from before the stop restart the bus.
        last_stamp_ = std::max(last_stamp_, ros::Time::now());
        if (deadline_.isZero()) return;
        deadline_ = Time{};
        bus_.stop();
        ROS_WARN("Five-parameter stream stopped: %s", reason);
    }

    bool healthy(Time now) {
        if (!deadline_.isZero() && now >= deadline_) {
            stop("command timeout");
            return false;
        }
        if (!bus_.healthy(now - feedback_)) {
            stop("motor feedback stale or fault");
            return false;
        }
        return true;
    }

    void receive(const Message::ConstPtr& msg) {
        const auto now = Time::now();
        if (!healthy(now)) return;
        const auto& m = *msg;
        const auto stamp = m.header.stamp;
        const auto clock = ros::Time::now();
        if (stamp <= last_stamp_ || stamp > clock || stamp.nsec >= 1000000000u)
            return stop("invalid, repeated or future stamp");
        const ros::WallDuration age((clock - stamp).toSec());
        if (age >= commands_) return stop("stale command");
        const auto n = index_.size();
        if (m.name.size() != n || m.position.size() != n || m.velocity.size() != n ||
            m.effort.size() != n || m.kp.size() != n || m.kd.size() != n) {
            return stop("incomplete frame");
        }
        Frame frame{};  // In 20-axis mode the two head entries remain entirely zero.
        std::bitset<axes.size()> seen;
        for (size_t i = 0; i < n; ++i) {
            const auto it = index_.find(m.name[i]);
            if (it == index_.end() || seen.test(it->second) || !valid(m, i)) {
                return stop("unknown, duplicate or invalid motor target");
            }
            seen.set(it->second);
            frame[it->second] = {float(m.position[i]), float(m.velocity[i]),
                                 float(m.effort[i]), float(m.kp[i]), float(m.kd[i])};
        }
        // Transport delay consumes the same budget as silence after arrival.
        const auto expires = now + (commands_ - age);
        if (Time::now() >= expires) return stop("expired during validation");
        deadline_ = expires;
        bus_.write(frame);
        last_stamp_ = stamp;
    }

    void tick(const ros::SteadyTimerEvent&) {
        if (deadline_.isZero() || !healthy(Time::now())) bus_.poll();
    }

public:
    Driver(Bus& bus, const Config& config)
        : bus_(bus), commands_(config.commands), feedback_(config.feedback) {
        const auto count = config.include_head ? axes.size() : 20u;
        for (size_t i = 0; i < count; ++i) index_.emplace(axes[i].name, i);
        input_ = nh_.subscribe("/hightorque/five_param/command", 1, &Driver::receive,
                               this, ros::TransportHints().tcpNoDelay());
        watchdog_ = nh_.createSteadyTimer(ros::WallDuration(0.005), &Driver::tick, this);
        ROS_INFO("Polling feedback, waiting for a fresh command for %zu motors", count);
    }

    void spin() {
        try {
            ros::spin();
        } catch (...) {
            stop("exception");
            throw;
        }
        stop("shutdown");
    }
};
}  // namespace

Config read_config() {
    ros::NodeHandle priv("~");
    return {timeout(priv, "command_timeout_ms"), timeout(priv, "feedback_timeout_ms"),
            priv.param("include_head", false)};
}

void run(Bus& bus, const Config& config) { Driver(bus, config).spin(); }
}  // namespace ht
