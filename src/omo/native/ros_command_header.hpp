#pragma once

// Bind paths once while the GIL is held. Both backends validate all header
// fields before touching the sender's private, already prepared target.
class RosCommandHeader {
    struct Time {
        HeaderInteger sec, nanosec;
        static constexpr int64_t billion = 1000000000;

        void resolve(Message& msg, const std::string& path) {
            sec.resolve(msg, path + ".sec");
            nanosec.resolve(msg, path + ".nanosec");
        }
        void check(int64_t ns) const {
            if (!sec.bound()) return;
            if (ns < 0 || ns / billion > std::numeric_limits<int32_t>::max() ||
                static_cast<uint64_t>(ns / billion) > sec.maximum ||
                static_cast<uint64_t>(ns % billion) > nanosec.maximum)
                throw std::runtime_error("ROS command timestamp out of range");
        }
        void write(int64_t ns) const {
            if (!sec.bound()) return;
            sec.write(ns / billion);
            nanosec.write(ns % billion);
        }
    };

    HeaderInteger sequence_;
    Time stamp_, measured_;

public:
    struct Paths {
        std::string sequence, stamp, measured;
        explicit Paths(PyObject* fields) {
            if (auto* key = ros_live::get(fields, "sequence", true)) sequence = ros_live::text(key);
            if (auto* key = ros_live::get(fields, "stamp", true)) stamp = ros_live::text(key);
            if (auto* key = ros_live::get(fields, "meas_stamp", true)) measured = ros_live::text(key);
        }
    };

    RosCommandHeader(Message& message, const Paths& paths) {
        if (!paths.sequence.empty()) sequence_.resolve(message, paths.sequence);
        if (!paths.stamp.empty()) stamp_.resolve(message, paths.stamp);
        if (!paths.measured.empty()) measured_.resolve(message, paths.measured);
    }

    void update(uint64_t sequence, int64_t now_ns, int64_t measured_ns) const {
        // Match commands._header. A zero measurement time is preserved.
        if (sequence_.bound() && (sequence > std::numeric_limits<uint32_t>::max() ||
                              sequence > sequence_.maximum))
            throw std::runtime_error("ROS command sequence out of range");
        stamp_.check(now_ns);
        measured_.check(measured_ns);
        if (sequence_.bound()) sequence_.write(sequence);
        stamp_.write(now_ns);
        measured_.write(measured_ns);
    }
};

namespace ros_live {
// Endpoint lists are resolved under the GIL. Nothing retained by the stream
// may point into the Python configuration, including paths used at submission.
template<class Bind>
void bind_endpoints(PyObject* entries, Bind bind) {
    if (!(PyList_Check(entries) || PyTuple_Check(entries)) || !PySequence_Fast_GET_SIZE(entries))
        throw std::runtime_error("expected a nonempty ROS endpoint list");
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(entries); ++i) {
        auto* entry = PySequence_Fast_GET_ITEM(entries, i);
        if (!PyTuple_Check(entry) || PyTuple_GET_SIZE(entry) != 2 ||
            !PyLong_CheckExact(PyTuple_GET_ITEM(entry, 0)))
            throw std::runtime_error("expected a ROS endpoint index and mapping");
        const size_t index = PyLong_AsSize_t(PyTuple_GET_ITEM(entry, 0));
        if (PyErr_Occurred()) throw std::runtime_error("invalid ROS endpoint index");
        bind(index, PyTuple_GET_ITEM(entry, 1));
    }
}

struct StreamWriters {
    struct Output {
        Writer& writer;
        RosCommandHeader::Paths paths;
    };
    Writer& first;
    std::vector<Output> mapped;

    explicit StreamWriters(Writer& first) : first(first) {}

    template<class Verify>
    void bind(Node& node, PyObject* entries, Verify verify) {
        bind_endpoints(entries, [&](size_t index, PyObject* spec) {
            auto& writer = node.writer(index);
            if ((mapped.empty() && &first != &writer) ||
                std::any_of(mapped.begin(), mapped.end(), [&](auto& p) { return &p.writer == &writer; }))
                throw std::runtime_error("duplicate or mismatched periodic writer");
            verify(writer, spec);
            mapped.push_back({writer, RosCommandHeader::Paths(get(spec, "fields"))});
        });
        for (auto& output : mapped) output.writer.ready = false;
    }
};
} // namespace ros_live
