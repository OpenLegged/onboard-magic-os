#pragma once

// Included inside ros.cpp. The GIL protects Python handles and endpoint
// lifetimes. The periodic thread never inspects Python state or calls Python.
struct Peer {
    rcl_node_t* node;
    std::string topic, expected, type;
    bool publishers;
    EndpointGid id{};
    bool pinned = false;
    rmw_qos_reliability_policy_t reliability = RMW_QOS_POLICY_RELIABILITY_UNKNOWN;
    rmw_qos_durability_policy_t durability = RMW_QOS_POLICY_DURABILITY_UNKNOWN;

    void verify(bool bind = false) {
        auto allocator = rcl_get_default_allocator();
        auto info = rcl_get_zero_initialized_topic_endpoint_info_array();
        auto query = publishers ? rcl_get_publishers_info_by_topic : rcl_get_subscriptions_info_by_topic;
        check(query(node, &allocator, topic.c_str(), false, &info));
        // Named nodes can coexist with recorders. Pinned DDS endpoints
        // require exactly one peer even on the receiving side.
        size_t matches = 0;
        bool ok = (!publishers && !pinned) || info.size == 1;
        for (size_t i = 0; ok && i < info.size; ++i) {
            const auto& p = info.info_array[i];
            if (pinned) {
                const std::string bare = "_CREATED_BY_BARE_DDS_APP_";
                ++matches;
                ok = bare == p.node_name && bare == p.node_namespace && type == p.topic_type
                    && std::equal(id.begin(), id.end(), p.endpoint_gid)
                    && p.qos_profile.reliability == reliability && p.qos_profile.durability == durability;
                continue;
            }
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
    RosFeedback& feedback;
    std::vector<Peer> peers;

    StreamPort(Node& n, Writer& w, PyObject* config, RosFeedback& inputs) : writers(w), feedback(inputs) {
        using ros_live::get;
        using ros_live::text;
        auto* io = get(config, "io");
        auto add = [&](PyObject* ep, bool command, bool self) {
            auto topic = text(get(ep, "topic"));
            auto* binding = !self && get(ep, "source", true)
                ? get(get(config, "dds_peers"), topic.c_str()) : nullptr;
            std::string name = self ? rcl_node_get_fully_qualified_name(&n.node)
                                    : binding ? "" : text(get(ep, "node"));
            peers.push_back({&n.node, topic, name, text(get(ep, "type")), !command || self});
            auto& peer = peers.back();
            if (binding) {
                peer.pinned = true;
                peer.id = parse_gid(text(get(binding, "gid")));
                auto reliability = text(get(binding, "reliability"));
                auto durability = text(get(binding, "durability"));
                if (reliability == "reliable") peer.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
                else if (reliability == "best_effort") peer.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
                else throw std::runtime_error("invalid DDS reliability");
                if (durability == "volatile") peer.durability = RMW_QOS_POLICY_DURABILITY_VOLATILE;
                else if (durability == "transient_local") peer.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
                else throw std::runtime_error("invalid DDS durability");
            }
            peer.verify(true);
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
        if (feedback.disconnected.load()) throw std::runtime_error("ROS endpoint lost or changed");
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
