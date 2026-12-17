#include "driver.hpp"
#include <hightorque_five_param/JointCommand.h>
#include <std_msgs/Bool.h>
#include <std_msgs/UInt32.h>

namespace {
using Message = hightorque_five_param::JointCommand;
class Mock final : public ht::Bus {
    ros::NodeHandle nh_{"~"};
    ros::Publisher applied_ = nh_.advertise<Message>("applied", 10);
    ros::Publisher stops_ = nh_.advertise<std_msgs::UInt32>("stops", 10, true);
    ros::Subscriber feedback_ = nh_.subscribe("feedback", 1, &Mock::feedback, this);
    std_msgs::UInt32 stop_count_;
    bool connected_ = true;
    bool streaming_ = false;
    // Before the first command, only a poll can elicit feedback.
    ros::SteadyTimer timer_ = nh_.createSteadyTimer(ros::WallDuration(0.01),
        [this](const ros::SteadyTimerEvent&) { if (streaming_) poll(); });
    ht::Time last_ = ht::Time::now();

    void feedback(const std_msgs::Bool::ConstPtr& msg) {
        connected_ = msg->data;
    }

    void poll() override { if (connected_) last_ = ht::Time::now(); }
    bool healthy(ht::Time cutoff) override { return last_ >= cutoff; }
    void stop() override {
        streaming_ = false;
        ++stop_count_.data;
        stops_.publish(stop_count_);
    }
    void write(const ht::Frame& frame) override {
        Message out;
        out.header.stamp = ros::Time::now();
        for (size_t i = 0; i < frame.size(); ++i) {
            const auto& t = frame[i];
            out.name.emplace_back(ht::axes[i].name);
            out.position.push_back(t.q);
            out.velocity.push_back(t.dq);
            out.effort.push_back(t.tau);
            out.kp.push_back(t.kp);
            out.kd.push_back(t.kd);
        }
        streaming_ = true;
        applied_.publish(out);
        poll();
    }

public:
    Mock() { stops_.publish(stop_count_); }
};
}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "mock_driver");
    Mock bus;
    ht::run(bus, ht::read_config());
}
