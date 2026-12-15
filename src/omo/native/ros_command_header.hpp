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
    RosCommandHeader(Message& message, PyObject* fields) {
        if (auto* key = ros_live::get(fields, "sequence", true))
            sequence_.resolve(message, ros_live::text(key));
        if (auto* key = ros_live::get(fields, "stamp", true))
            stamp_.resolve(message, ros_live::text(key));
        if (auto* key = ros_live::get(fields, "meas_stamp", true))
            measured_.resolve(message, ros_live::text(key));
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
