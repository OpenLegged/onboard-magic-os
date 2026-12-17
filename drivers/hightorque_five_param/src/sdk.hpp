#pragma once

#include "driver.hpp"
#include <livelybot_serial/hardware/motor.h>
#include <algorithm>
#include <stdexcept>

namespace ht {
using Motors = std::array<motor*, axes.size()>;

inline void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

// The SDK reads relative "robot/..." keys. Check the layout before its robot
// constructor opens serial ports or sets any CAN parameters.
inline void check_layout(const ros::NodeHandle& nh) {
    const std::string board = "robot/CANboard/No_1_CANboard/";
    require(nh.param<std::string>("robot/robot_name", "") == "pi plus" &&
            nh.param<std::string>("robot/Serial_Type", "") == "/dev/ttyACM" &&
            nh.param("robot/control_type", -1) == 12 &&
            nh.param("robot/Seial_baudrate", 0) == 4000000 &&
            nh.param("robot/CANboard_num", 0) == 1 &&
            nh.param(board + "CANport_num", 0) == 5, "expected Pi Plus 22-axis SDK configuration");
    for (const auto& a : axes) {
        const auto port = board + "CANport/CANport_" + std::to_string(a.port) + "/";
        if (a.id == 1) {
            const auto count = std::count_if(axes.begin(), axes.end(),
                                            [&](Axis b) { return b.port == a.port; });
            require(nh.param(port + "serial_id", -1) == a.port &&
                    nh.param(port + "motor_num", -1) == count, "unexpected CAN layout: " + port);
        }
        const auto key = port + "motor/motor" + std::to_string(a.id) + "/";
        const auto type = nh.param<std::string>(key + "type", "");
        require(nh.param<std::string>(key + "name", "") == a.name &&
                nh.param(key + "id", 0) == a.id && motor_type2.count(type) &&
                motor_tqe_adj.count(motor_type2.at(type)), "invalid motor: " + key);
    }
}

inline Motors bind_motors(const std::vector<motor*>& motors) {
    Motors result{};
    require(motors.size() == axes.size(), "expected 22 SDK motors");
    for (auto* m : motors) {
        require(m != nullptr, "null motor");
        const auto name = m->get_motor_name();
        auto a = std::find_if(axes.begin(), axes.end(), [&](Axis v) { return v.name == name; });
        require(a != axes.end() && !result[a - axes.begin()] &&
                m->get_motor_belong_canboard() == 1 &&
                m->get_motor_belong_canport() == a->port && m->get_motor_id() == a->id,
                "SDK motor address mismatch: " + name);
        result[a - axes.begin()] = m;
    }
    return result;
}

inline void stage(const Motors& motors, const Frame& frame) {
    for (size_t i = 0; i < motors.size(); ++i) {
        const auto& t = frame[i];
        motors[i]->pos_vel_tqe_kp_kd2(t.q, t.dq, t.tau, t.kp, t.kd);
    }
}
}  // namespace ht
