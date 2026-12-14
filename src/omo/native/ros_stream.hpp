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
        bool ok = info.size == 1;
        if (ok) {
            const auto& p = info.info_array[0];
            if (bind) {
                std::string ns(p.node_namespace);
                if (ns == "/") ns.clear();
                ok = ns + "/" + p.node_name == expected && p.topic_type == type;
                std::copy_n(p.endpoint_gid, id.size(), id.begin());
            } else {
                ok = std::equal(id.begin(), id.end(), p.endpoint_gid);
            }
        }
        finish(rcl_topic_endpoint_info_array_fini(&info, &allocator));
        if (!ok) throw std::runtime_error("ROS endpoint changed or no longer exclusive: " + topic);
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

    int64_t measurement() {
        if (disconnected.load()) throw std::runtime_error("ROS endpoint lost or changed");
        return feedback.check();
    }
};

struct CachedTarget {
    StreamPort& port;
    Message image;
    RosCommandHeader header;

    CachedTarget(StreamPort& p, PyObject* fields)
        : port(p), image(std::move(p.writer.message)), header(image, fields) {}

    void prepare(uint64_t sequence) const {
        const auto measured = port.measurement();
        const auto now = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
        header.update(sequence, now, measured);
    }
    void publish() const { check(rcl_publish(&port.writer.pub, image.data, nullptr)); }
};

struct RosStream {
    // Destruction in reverse order: the worker joins before the port dies.
    StreamPort port;
    omo::Periodic<CachedTarget> loop;
    std::mutex receiving;
    std::atomic<bool> closing{false};
    bool submitting = false;
    const bool background;
    RosStream(Node& n, Writer& w, PyObject* config, double hz, double timeout, double lease)
        : port(n, w, config), loop(hz, timeout, lease),
          background(ros_live::get(config, "background_receive", true) == Py_True) {}
};

// Validate a new input on receipt. Only rediscover endpoints on graph events.
// The writer sees a compact state and never traverses the ROS graph.
bool stream_event(RosStream& stream, Reader* reader) {
    try {
        if (reader) return stream.port.feedback.observe(*reader);
        for (auto& peer : stream.port.peers) peer.verify();
        return true;
    } catch (...) {
        stream.port.disconnected.store(true);
        throw;
    }
}

struct UnlockPython {
    PyThreadState* state = PyEval_SaveThread();
    ~UnlockPython() { PyEval_RestoreThread(state); }
};

PyObject* stream_start(PyObject* args) {
    PyObject *obj, *config;
    Py_ssize_t index;
    double hz, timeout, lease;
    if (!PyArg_ParseTuple(args, "OnOddd", &obj, &index, &config, &hz, &timeout, &lease)) return nullptr;
    auto& n = get(obj);
    if (n.stream) throw std::runtime_error("periodic writer already active");
    auto& writer = n.writer(index);
    writer.ready = false;
    n.stream = std::make_shared<RosStream>(n, writer, config, hz, timeout, lease);
    Py_RETURN_NONE;
}

PyObject* stream_heartbeat(PyObject* args) {
    PyObject* obj;
    double lease;
    if (!PyArg_ParseTuple(args, "Od", &obj, &lease)) return nullptr;
    auto stream = get(obj).stream;
    if (!stream || stream->closing) throw std::runtime_error("no live periodic writer");
    stream->loop.heartbeat(lease);
    Py_RETURN_NONE;
}

PyObject* stream_submit(PyObject* args) {
    PyObject *obj, *fields;
    unsigned long long token;
    Py_ssize_t index;
    double expiry;
    if (!PyArg_ParseTuple(args, "OnKOd", &obj, &index, &token, &fields, &expiry)) return nullptr;
    auto& n = get(obj);
    auto stream = n.stream;
    auto& w = n.writer(index);
    if (!stream || stream->closing || stream->submitting || &stream->port.writer != &w ||
        !w.ready || w.generation != token)
        throw std::runtime_error("stale or mismatched periodic command");
    w.ready = false;
    auto target = std::make_unique<CachedTarget>(stream->port, fields);
    stream->submitting = true;
    omo::FirstWrite ack{};
    try {
        UnlockPython release;
        ack = stream->loop.submit(std::move(target), expiry);
    } catch (...) {
        stream->submitting = false;
        throw;
    }
    stream->submitting = false;
    return Py_BuildValue("(Kdddd)", static_cast<unsigned long long>(ack.previous.last),
                         ack.previous.longest, ack.previous.gap, ack.before, ack.after);
}

PyObject* stream_stop(PyObject* args) {
    PyObject* obj;
    if (!PyArg_ParseTuple(args, "O", &obj)) return nullptr;
    auto& n = get(obj);
    auto stream = n.stream;
    if (!stream || stream->closing) throw std::runtime_error("no live periodic writer");
    stream->closing = true;
    omo::Writes summary;
    {
        UnlockPython release;
        summary = stream->loop.stop();
        std::lock_guard<std::mutex> join_receiver(stream->receiving);
    }
    n.stream.reset();
    std::string error;
    try { stream->loop.check_error(); }
    catch (const std::exception& e) { error = e.what(); }
    return Py_BuildValue("(KddOs)", static_cast<unsigned long long>(summary.last), summary.longest,
                         summary.gap, stream->loop.attempted_write() ? Py_True : Py_False, error.c_str());
}
