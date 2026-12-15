#pragma once

// The same stream lifecycle, feedback handoff and target ownership for both backends.
struct CachedTarget {
    StreamPort& port;
    Message image;
    RosCommandHeader header;

    CachedTarget(StreamPort& p, PyObject* fields)
        : port(p), image(std::move(p.writer.message)), header(image, fields) {}

    void prepare(uint64_t sequence) const {
        const auto measured = port.measurement();
        const auto now = ros_clock_ns();
        header.update(sequence, now, measured);
    }
    void publish() const { port.writer.publish(image); }
};

struct RosStream {
    // Destruction in reverse order: the worker joins before the port dies.
    StreamPort port;
    omo::Periodic<CachedTarget> loop;
    std::mutex receiving;
    std::atomic<bool> closing{false};
    const bool background;
    RosStream(Node& n, Writer& w, PyObject* config, double hz, double timeout, double lease)
        : port(n, w, config), loop(hz, timeout, lease),
          background(ros_live::get(config, "background_receive", true) == Py_True) {}
};

// Validate a new input on receipt. Only rediscover endpoints on graph events.
// The writer sees a compact state and never traverses the ROS graph.
bool stream_event(RosStream& stream, ReaderBuffer* reader) {
    try {
        if (reader) return stream.port.feedback.observe(*reader);
        stream.port.verify();
        return true;
    } catch (...) {
        stream.port.disconnected.store(true);
        throw;
    }
}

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
    if (!stream || stream->closing || &stream->port.writer != &w ||
        !w.ready || w.generation != token)
        throw std::runtime_error("stale or mismatched periodic command");
    w.ready = false;
    auto target = std::make_unique<CachedTarget>(stream->port, fields);
    stream->loop.offer(std::move(target), expiry);
    Py_RETURN_NONE;
}

PyObject* write_summary(const omo::Writes& w) {
    return Py_BuildValue("(Kddddd)", static_cast<unsigned long long>(w.last), w.longest, w.gap,
                         w.late, w.prepare, w.publish);
}

PyObject* first_write(const std::optional<omo::FirstWrite>& ack) {
    if (!ack) Py_RETURN_NONE;
    return Py_BuildValue("(Ndd)", write_summary(ack->previous), ack->before, ack->after);
}

PyObject* stream_ack(PyObject* args) {
    PyObject* obj;
    int wait;
    if (!PyArg_ParseTuple(args, "Op", &obj, &wait)) return nullptr;
    auto stream = get(obj).stream;
    if (!stream || stream->closing) throw std::runtime_error("no live periodic writer");
    if (!wait) return first_write(stream->loop.take());
    std::optional<omo::FirstWrite> ack;
    {
        UnlockPython release;
        ack = stream->loop.take(true);
    }
    return first_write(ack);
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
    // A conversion failure at handoff must not hide a completed first write.
    PyObject* feedback = nullptr;
    try { feedback = stream->port.feedback.sample(true); }
    catch (...) {}
    if (!feedback) {
        PyErr_Clear();
        feedback = Py_NewRef(Py_None);
    }
    return Py_BuildValue("(NOsNN)", write_summary(summary),
                         stream->loop.attempted_write() ? Py_True : Py_False, error.c_str(),
                         first_write(stream->loop.take()), feedback);
}

PyObject* poll(PyObject* args) {
    PyObject* obj;
    long long timeout;
    if (!PyArg_ParseTuple(args, "OL", &obj, &timeout)) return nullptr;
    auto& n = get(obj);
    if (n.polling) throw std::runtime_error("concurrent ROS spins");
    struct Polling {
        Node& node;
        ~Polling() { node.polling = false; }
    } polling{n};
    n.polling = true;
    auto stream = n.stream;
    if (stream && stream->background && !stream->closing && timeout > 0) {
        // Reuse the port's receiver thread. Do not return to Python on every
        // sensor packet. Only latest() builds a Python snapshot, on demand.
        const auto end = steady_clock::now() + nanoseconds(timeout);
        {
            UnlockPython release;
            std::lock_guard<std::mutex> lock(stream->receiving);
            try {
                while (!stream->closing && steady_clock::now() < end) {
                    if (n.wait_ready(std::min(timeout, 2000000LL), true))
                        n.take_ready(stream.get(), true, true);
                }
            } catch (...) {
                stream->port.disconnected.store(true);
                throw;
            }
        }
        Py_RETURN_NONE;
    }
    // A stream can start or stop while the transport waits. Dispatch to
    // the current buffer owner, using graph events only for the same stream.
    bool ready;
    {
        UnlockPython release;
        ready = n.wait_ready(timeout, bool(stream));
    }
    if (!ready) Py_RETURN_NONE;
    auto active = n.stream;
    try {
        const auto i = n.take_ready(active.get(), stream && stream == active, false);
        if (i == n.readers.size()) Py_RETURN_NONE;
        return PyLong_FromSize_t(i);
    } catch (...) {
        if (active) active->port.disconnected = true;
        throw;
    }
}

PyObject* latest(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    return get(obj).readers.at(index)->latest();
}

template<bool sample>
PyObject* stream_feedback(PyObject* args) {
    PyObject* obj;
    if (!PyArg_ParseTuple(args, "O", &obj)) return nullptr;
    auto& stream = get(obj).stream;
    if (!stream || stream->closing) throw std::runtime_error("no live periodic writer");
    auto& feedback = stream->port.connected();
    if constexpr (sample) return feedback.sample();
    return PyFloat_FromDouble(feedback.check().joint.received);
}

// The capsule argument pins the node. Protect the buffer during conversion
// (which may re-enter Python) and blocking publication without the GIL.
struct WriterBusy {
    Writer& writer;
    explicit WriterBusy(Writer& w) : writer(w) { writer.publishing = true; }
    ~WriterBusy() { writer.publishing = false; }
};

PyObject* publish(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    unsigned long long token;
    if (!PyArg_ParseTuple(args, "OnK", &obj, &index, &token)) return nullptr;
    auto& n = get(obj);
    if (n.stream) throw std::runtime_error("periodic writer owns this publisher");
    auto& w = n.writer(index);
    if (!w.ready || w.generation != token) throw std::runtime_error("stale prepared ROS message");
    w.ready = false;
    WriterBusy busy(w);
    {
        UnlockPython release;
        w.publish(w.message);
    }
    Py_RETURN_NONE;
}

// Encode before the sender checks the final command and measurement deadlines.
// A token can be published once and only while it is the latest prepared write.
PyObject* prepare(PyObject* args) {
    PyObject *obj, *values, *joints = nullptr;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "OnO|O", &obj, &index, &values, &joints)) return nullptr;
    auto& w = get(obj).writer(index);
    w.ready = false;
    w.message.reset();
    WriterBusy busy(w);
    if (!omo_ros::populate(w.message.fields, w.message.data, values, joints)) {
        if (PyErr_Occurred()) return nullptr;
        Py_RETURN_NOTIMPLEMENTED;
    }
    w.message.seal();
    w.ready = true;
    return PyLong_FromUnsignedLongLong(++w.generation);
}

PyObject* remove_writer(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    auto& n = get(obj);
    if (n.stream) throw std::runtime_error("stop periodic publishing before removing a writer");
    n.writer(index).close();
    n.writers[index].reset();
    Py_RETURN_TRUE;
}
