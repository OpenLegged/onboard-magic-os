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
    ros_live::StreamWriters writers;
    RosFeedback feedback;
    std::vector<Peer> peers;
    std::atomic<bool> disconnected{false};

    StreamPort(Node& n, Writer& w, PyObject* config) : writers(w), feedback(n, config) {
        using ros_live::get;
        using ros_live::text;
        auto* io = get(config, "io");
        auto add = [&](PyObject* ep, bool command, bool self) {
            auto topic = text(get(ep, "topic"));
            std::string name = self ? rcl_node_get_fully_qualified_name(&n.node)
                                    : text(get(ep, "node"));
            peers.push_back({&n.node, topic, name, text(get(ep, "type")), !command || self});
            peers.back().verify(true);
        };
        if (auto* sources = get(config, "sources", true)) {
            ros_live::bind_endpoints(sources, [&](size_t i, PyObject* ep) {
                const char* topic = rcl_subscription_get_topic_name(&n.readers.at(i)->sub);
                if (!topic || text(get(ep, "topic")) != topic)
                    throw std::runtime_error("mismatched ROS input topic");
                add(ep, false, false);
            });
        } else add(get(io, "joint_state"), false, false);
        if (get(config, "imu_index") != Py_None) add(get(io, "imu"), false, false);
        auto output = [&](Writer& writer, PyObject* ep) {
            const char* topic = rcl_publisher_get_topic_name(&writer.pub);
            if (!topic || text(get(ep, "topic")) != topic)
                throw std::runtime_error("mismatched ROS command topic");
            add(ep, true, true);
            add(ep, true, false);
        };
        if (auto* entries = get(config, "writers", true)) writers.bind(n, entries, output);
        else output(w, get(io, "joint_command"));
    }

    RosFeedback& connected() {
        if (disconnected.load()) throw std::runtime_error("ROS endpoint lost or changed");
        return feedback;
    }
    void verify() { for (auto& peer : peers) peer.verify(); }
    int64_t measurement() { return connected().check().measured; }
    template<class Check>
    void check_packet(bool first, Check& check) {
        if (first) return;
        connected().check();
        check();
    }
};
