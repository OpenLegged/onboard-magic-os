// Real SDK motor objects with in-memory CAN buffers. No robot or serial object.
#include "sdk.hpp"
#include "feedback.hpp"
#include <memory>
#include <gtest/gtest.h>

using namespace ht;

void probe(ros::NodeHandle& nh) {
    check_layout(nh);
    ROS_INFO("Board parameters verified");
    std::array<cdc_tr_message_s, 5> buffers{};
    std::vector<std::unique_ptr<motor>> owned;
    std::vector<motor*> reversed;
    Frame frame{};
    for (size_t i = 0; i < axes.size(); ++i) {
        const auto& a = axes[i];
        const int count = std::count_if(axes.begin(), axes.end(),
                                        [&](Axis b) { return b.port == a.port; });
        owned.emplace_back(std::make_unique<motor>(a.id, a.port, 1, &buffers[a.port - 1], count));
        reversed.insert(reversed.begin(), owned.back().get());
        const float x = 0.1f * (i + 1);
        frame[i] = {x, -2*x, 3*x, 10+x, 0.5f+x};
    }
    auto motors = bind_motors(reversed);
    ROS_INFO("22 SDK motor addresses verified");
    stage(motors, frame);
    for (size_t i = 0; i < axes.size(); ++i) {
        const auto& a = axes[i];
        const auto& b = buffers[a.port - 1];
        const auto& wire = b.data.pos_val_tqe_rpd[a.id - 1];
        const auto& v = frame[i];
        const auto k = motor_tqe_adj.at(motors[i]->get_motor_enum_type());
        require(b.head.s.cmd == MODE_POS_VEL_TQE_KP_KD2 &&
                std::abs(wire.pos - v.q / my_2pi * 10000) <= 1.01 &&
                std::abs(wire.val - v.dq / my_2pi * 4000) <= 1.01 &&
                std::abs(wire.tqe - v.tau / (k * 0.01f)) <= 1.01 &&
                std::abs(wire.rkp - v.kp / k * 10 * my_2pi) <= 1.01 &&
                std::abs(wire.rkd - v.kd / k * 10 * my_2pi) <= 1.01,
                std::string("unexpected SDK frame at ") + a.name);
    }
    ROS_INFO("22 five-parameter buffers verified");
    Feedback feedback(nh);
    const auto start = Time::now();
    do {
        for (auto* m : motors) m->fresh_data(0, 0, 10, 20, 30);
        ros::WallDuration(0.01).sleep();
        ros::spinOnce();
    } while (!feedback.fresh(start) && (Time::now() - start).toSec() < 1.0);
    require(feedback.fresh(start), "expected all 22 SDK feedback callbacks");
    ros::WallDuration(0.01).sleep();
    const auto after = Time::now();
    for (size_t i = 1; i < motors.size(); ++i) motors[i]->fresh_data(0, 0, 20, 30, 40);
    ros::spinOnce();
    require(!feedback.fresh(after), "missing motor state went undetected");
}

TEST(HighTorque, EncodeAndReceive) {
    ros::NodeHandle nh;
    probe(nh);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    // Keep SDK's absolute feedback topics away from real consumers even
    // when this test binary is inadvertently run on a shared master.
    ros::M_string remaps;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto split = arg.find(":=");
        if (split != std::string::npos) remaps[arg.substr(0, split)] = arg.substr(split + 2);
    }
    for (const auto& a : axes) {
        const std::string name = a.name;
        remaps["/livelybot_real_real/" + name + "_controller/state"] = "sdk_probe/" + name;
    }
    ros::init(remaps, "sdk_probe");
    return RUN_ALL_TESTS();
}
