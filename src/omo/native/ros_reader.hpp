#pragma once

// Shared receive buffer. Each transport takes into staging under the mutex,
// then commits the data with its original local and ROS receipt timestamps.
struct RosStream;
struct ReaderBuffer;
bool stream_event(RosStream&, ReaderBuffer*);

struct ReaderBuffer {
    std::mutex mutex;
    MessageType type_name;
    Message message;
    std::optional<Message> staging;
    uint64_t sequence = 0, snapshot_sequence = 0;
    double received = 0;
    int64_t stamp = 0;
    PyObject* snapshot = nullptr;

    explicit ReaderBuffer(MessageType type) : type_name(std::move(type)), message(type_name) {}
    ~ReaderBuffer() { Py_XDECREF(snapshot); }

    bool accept(RosStream* stream, double arrival, int64_t wall) {
        if (staging) std::swap(staging->data, message.data);
        const double old_rx = std::exchange(received, arrival);
        const auto old_wall = std::exchange(stamp, wall);
        ++sequence;
        if (stream && !stream_event(*stream, this) && staging) {
            std::swap(staging->data, message.data);
            received = old_rx;
            stamp = old_wall;
            --sequence;
            return false;
        }
        return true;
    }
    // Convert only samples actually consumed. Reusing a sample never renews its age.
    PyObject* latest() {
        std::lock_guard<std::mutex> lock(mutex);
        if (!sequence) Py_RETURN_NONE;
        return entry(message.data, received, stamp, sequence);
    }
    // Caller holds the reader mutex. A paired read can select the previous
    // accepted message while a newer one is waiting for its counterpart.
    PyObject* entry(const void* data, double rx, int64_t wall, uint64_t seq) {
        if (snapshot_sequence != seq) Py_CLEAR(snapshot);
        if (!snapshot) {
            PyObject* values = omo_ros::read_fields(message.fields, data);
            if (!values) return nullptr;
            snapshot = Py_BuildValue("(dLNK)", rx, static_cast<long long>(wall),
                                     values, static_cast<unsigned long long>(seq));
            if (!snapshot) return nullptr;
            snapshot_sequence = seq;
        }
        return Py_NewRef(snapshot);
    }
};
