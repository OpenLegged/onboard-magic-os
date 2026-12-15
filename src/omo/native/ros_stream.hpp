#pragma once

// Included inside ros.cpp. The GIL protects Python handles and endpoint
// lifetimes. The periodic thread never inspects Python state or calls Python.
struct Peer {
    rcl_node_t* node;
    std::string topic, expected, type;
    bool publishers;
    std::array<uint8_t, RMW_GID_STORAGE_SIZE> id{};

    void verify(bool bind = false) {
        auto allocator = rcl_get_default_allocator();
        auto info = rcl_get_zero_initialized_topic_endpoint_info_array();
        auto query = publishers ? rcl_get_publishers_info_by_topic : rcl_get_subscriptions_info_by_topic;
        check(query(node, &allocator, topic.c_str(), false, &info));
        // The configured receiver must still be present. Other subscribers
        // (e.g. a recorder) do not compete for publication authority.
        size_t matches = 0;
        bool ok = !publishers || info.size == 1;
        for (size_t i = 0; ok && i < info.size; ++i) {
            const auto& p = info.info_array[i];
            std::string ns(p.node_namespace);
            if (ns == "/") ns.clear();
            if (ns + "/" + p.node_name != expected) continue;
            ++matches;
            if (bind) std::copy_n(p.endpoint_gid, id.size(), id.begin());
            ok = p.topic_type == type && std::equal(id.begin(), id.end(), p.endpoint_gid);
        }
        finish(rcl_topic_endpoint_info_array_fini(&info, &allocator));
        if (!ok || matches != 1)
            throw std::runtime_error("ROS endpoint changed or no longer exclusive: " + topic);
    }
};

struct StreamPort {
    Writer& writer;
    RosFeedback feedback;
    std::vector<Peer> peers;
    std::atomic<bool> disconnected{false};

    StreamPort(Node& n, Writer& w, PyObject* config) : writer(w), feedback(n, config) {
        using ros_live::text;
        auto* io = ros_live::get(config, "io");
        auto add = [&](const char* key, bool command, bool self) {
            auto* ep = ros_live::get(io, key);
            auto topic = text(ros_live::get(ep, "topic"));
            std::string name = self ? rcl_node_get_fully_qualified_name(&n.node)
                                    : text(ros_live::get(ep, "node"));
            peers.push_back({&n.node, topic, name, text(ros_live::get(ep, "type")), !command || self});
            peers.back().verify(true);
        };
        add("joint_state", false, false);
        if (ros_live::get(config, "imu_index") != Py_None) add("imu", false, false);
        add("joint_command", true, true);
        add("joint_command", true, false);
    }

    RosFeedback& connected() {
        if (disconnected.load()) throw std::runtime_error("ROS endpoint lost or changed");
        return feedback;
    }
    void verify() { for (auto& peer : peers) peer.verify(); }
    int64_t measurement() { return connected().check().measured; }
};
