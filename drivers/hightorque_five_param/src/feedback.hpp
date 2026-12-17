#pragma once

#include "driver.hpp"
#include <livelybot_serial/MotorState.h>
#include <algorithm>
#include <cmath>

namespace ht {
// SDK receiver threads publish MotorState. Track actual arrivals from this node
// instead of reading the SDK's mutable feedback structs from a second thread.
class Feedback {
    using State = livelybot_serial::MotorState;
    using Event = ros::MessageEvent<State const>;
    std::array<ros::Subscriber, axes.size()> subscriptions_;
    std::array<Time, axes.size()> received_{};

public:
    explicit Feedback(ros::NodeHandle& nh) {
        for (size_t i = 0; i < axes.size(); ++i) {
            const auto topic = std::string("/livelybot_real_real/") + axes[i].name + "_controller/state";
            boost::function<void(const Event&)> callback = [this, i](const Event& event) {
                if (event.getPublisherName() != ros::this_node::getName()) return;
                auto m = event.getMessage();
                const auto age = (ros::Time::now() - event.getReceiptTime()).toSec();
                received_[i] = std::isfinite(m->pos) && std::isfinite(m->vel) &&
                               std::isfinite(m->tau) && age >= 0 && age < 1.0
                    ? Time::now() - ros::WallDuration(age) : Time{};
            };
            subscriptions_[i] = nh.subscribe<const Event&>(topic, 1, callback);
        }
    }

    bool fresh(Time cutoff) const {
        return std::all_of(received_.begin(), received_.end(),
                           [cutoff](Time t) { return t >= cutoff; });
    }
};
}  // namespace ht
