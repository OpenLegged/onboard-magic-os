#pragma once

#include <array>
#include <cstddef>
#include <ros/ros.h>

namespace ht {

// Pi Plus layout by CAN port and motor ID. Motor "num" is not unique.
struct Axis { const char* name; int port, id; };
inline constexpr std::array<Axis, 22> axes{{
    {"L_low_foot", 1, 1}, {"L_up_foot", 1, 2}, {"L_calf", 1, 3},
    {"L_hip_pitch", 1, 4}, {"L_hip_roll", 1, 5}, {"L_hip_yaw", 1, 6},
    {"R_low_foot", 2, 1}, {"R_up_foot", 2, 2}, {"R_calf", 2, 3},
    {"R_hip_pitch", 2, 4}, {"R_hip_roll", 2, 5}, {"R_hip_yaw", 2, 6},
    {"L_shoulder", 3, 1}, {"L_arm_1", 3, 2}, {"L_arm_2", 3, 3}, {"L_wrist", 3, 4},
    {"R_shoulder", 4, 1}, {"R_arm_1", 4, 2}, {"R_arm_2", 4, 3}, {"R_wrist", 4, 4},
    {"Head_Yaw", 5, 1}, {"Head_Pitch", 5, 2}
}};

struct Target { float q, dq, tau, kp, kd; };
using Frame = std::array<Target, axes.size()>;
using Time = ros::SteadyTime;

struct Bus {
    virtual void poll() = 0;
    virtual bool healthy(Time cutoff) = 0;
    virtual void write(const Frame& frame) = 0;
    virtual void stop() = 0;
    virtual ~Bus() = default;
};

struct Config {
    ros::WallDuration commands, feedback;
    bool include_head;
};
Config read_config();
void run(Bus& bus, const Config& config);
}  // namespace ht
