#pragma once

// Included after Node and ros_command_header.hpp. Resolve the YAML layout once
// under the GIL. Only generated ROS fields and C++ values survive construction.
namespace ros_feedback {
using ros_live::get;
using ros_live::text;

inline void require(bool ok, const char* problem) {
    if (!ok) throw std::runtime_error(problem);
}

inline double seconds(PyObject* config, const char* key) {
    auto* value = get(config, key);
    require(PyFloat_CheckExact(value) || PyLong_CheckExact(value), "invalid feedback time limit");
    const double result = PyFloat_AsDouble(value);
    require(std::isfinite(result) && result >= 0., "invalid feedback time limit");
    return result;
}

inline ReaderBuffer& input(Node& node, PyObject* index) {
    require(PyLong_CheckExact(index), "invalid feedback reader");
    const size_t i = PyLong_AsSize_t(index);
    require(i < node.readers.size() && node.readers[i], "invalid feedback reader");
    return *node.readers[i];
}

struct Stamp {
    Value source;
    std::optional<Value> sec, ns;

    Stamp(const Members& layout, const std::string& path) : source(layout, path) {
        if (source.compound()) {
            const auto& clock = source.nested();
            sec.emplace(clock, "sec");
            ns.emplace(clock, "nanosec");
            require(sec->integer() && ns->integer(), "expected integer ROS time fields");
        }
    }
    int64_t read(const void* msg) const {
        if (!sec) {
            double s = source.number(msg);
            require(s >= 0 && s < 2147483648., "invalid ROS timestamp");
            return std::llround(s * 1e9);
        }
        auto* clock = source.at(msg);
        const auto s = sec->number(clock), n = ns->number(clock);
        require(s >= 0 && s < 2147483648. && n >= 0 && n < 1000000000, "invalid ROS timestamp");
        return static_cast<int64_t>(s) * 1000000000 + static_cast<int64_t>(n);
    }
};

// A device publication stamp establishes progress, not local receipt time.
struct Timing {
    double received = 0;
    int64_t stamp = 0, wall = 0;
    uint64_t sequence = 0;

    double coordinate(bool receipt) const { return receipt ? received : stamp * 1e-9; }

    void check(bool receipt, double now, int64_t wall_ns, double max_age) const {
        require(received > 0 && received <= now, "missing or future ROS feedback");
        if (max_age > 0 && now - received > max_age)
            throw std::runtime_error("stale input at receiver");
        if (receipt) return;
        require(stamp <= wall_ns, "future ROS feedback");
        if (max_age > 0 && (wall_ns - stamp) * 1e-9 > max_age)
            throw std::runtime_error("stale ROS measurement");
    }
};

// After the initial snapshot only the single receiving thread touches this state.
struct Stream {
    ReaderBuffer& reader;
    Stamp source;
    uint64_t sequence = 0;
    int64_t last = 0;
    std::optional<Message> held;

    Stream(ReaderBuffer& reader, PyObject* fields, bool receipt)
        : reader(reader), source(reader.message.fields,
            text(get(fields, receipt && get(fields, "publish_stamp", true) ? "publish_stamp" : "stamp"))) {}

    void prepare(bool receipt, bool paired) {
        if ((receipt || paired) && !reader.staging) reader.staging.emplace(reader.type_name);
        if (paired) held.emplace(reader.type_name);
    }
    // One-time handoff. A receive can race the gap between inspection
    // and stream_start. Restore the inspected generation on a duplicate,
    // or retain it as the last aligned pair while the other input catches up.
    Timing seed(PyObject* entry, bool receipt) {
        double rx;
        long long wall;
        unsigned long long seq;
        PyObject* values;
        require(PyArg_ParseTuple(entry, "dLOK", &rx, &wall, &values, &seq), "invalid inspection sample");
        const auto current = source.read(reader.message.data);
        if (seq == reader.sequence) return {rx, current, wall, seq};
        auto& previous = held ? *held : *reader.staging;
        require(omo_ros::write_fields(previous.fields, previous.data, values), "cannot restore inspection");
        const auto stamp = source.read(previous.data);
        require(current >= stamp, "out-of-order sensor stamp");
        if (receipt && stamp == current) {
            std::swap(previous.data, reader.message.data);
            reader.received = rx;
            reader.stamp = wall;
            Py_CLEAR(reader.snapshot);
            seq = reader.sequence;
        }
        return {rx, stamp, wall, seq};
    }
    bool advance(bool receipt) {
        require(reader.sequence && reader.received > 0 &&
                reader.received <= omo::monotonic(),
                "missing or future ROS feedback");
        if (reader.sequence == sequence) return false;
        const auto stamp = source.read(reader.message.data);
        require(reader.sequence > sequence && stamp > 0 && stamp >= last,
                "unset or out-of-order sensor stamp");
        if (receipt && stamp == last) return false;
        sequence = reader.sequence;
        require(stamp > last, "repeated sensor stamp");
        require(receipt || stamp <= reader.stamp, "future ROS feedback");
        last = stamp;
        return true;
    }
    Timing timing() const { return {reader.received, last, reader.stamp, sequence}; }
    void preserve(const Timing& accepted, uint64_t previous) {
        // On the first unpaired arrival, save the outgoing buffer by swap.
        // Subsequent unpaired arrivals just replace each other.
        if (accepted.sequence && previous == accepted.sequence)
            std::swap(held->data, reader.staging->data);
    }
    PyObject* entry(const Timing& accepted) const {
        const auto* data = accepted.sequence == sequence ? reader.message.data : held->data;
        return reader.entry(data, accepted.received, accepted.wall, accepted.sequence);
    }
};

struct Joints : Stream {
    std::vector<std::string> order;
    std::optional<Value> items, ok, manual, frame;
    std::optional<Stamp> measurement;
    std::string frame_id;
    std::vector<Value> columns;

    Joints(ReaderBuffer& reader, PyObject* fields, PyObject* command, PyObject* config, bool receipt)
        : Stream(reader, fields, receipt) {
        auto* names = get(config, "order");
        require(PyTuple_CheckExact(names) || PyList_CheckExact(names), "expected ordered joint names");
        for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(names); ++i)
            order.push_back(text(PySequence_Fast_GET_ITEM(names, i)));
        require(!order.empty(), "empty feedback joint order");
        const auto& layout = reader.message.fields;
        if (auto* path = get(fields, "items", true)) items.emplace(layout, text(path), true);
        const auto& row = items ? items->nested() : layout;
        for (const auto* key : {"name", "position", "velocity", "effort"})
            columns.emplace_back(row, text(get(fields, key)), !items);
        if (auto* path = get(fields, "device_ok", true)) ok.emplace(layout, text(path));
        if (auto* path = get(fields, "manual_takeover", true)) manual.emplace(layout, text(path));
        if (auto* path = get(command, "meas_stamp", true)) {
            auto* src = get(fields, "meas_stamp", true);
            measurement.emplace(layout, text(src ? src : path));
        }
        if (auto* path = get(command, "frame_id", true)) {
            auto* src = get(fields, "frame_id", true);
            frame.emplace(layout, text(src ? src : path));
            Py_ssize_t length;
            const auto* value = PyUnicode_AsUTF8AndSize(get(config, "frame_id"), &length);
            require(value, "invalid feedback frame_id");
            frame_id.assign(value, static_cast<size_t>(length));
        }
    }
    void status() const {
        auto* msg = reader.message.data;
        require(!ok || ok->flag(msg), "device unavailable");
        require(!manual || !manual->flag(msg), "manual takeover");
    }
    int64_t check() const {
        auto* msg = reader.message.data;
        require(!frame || frame->string(msg) == frame_id, "feedback frame_id changed");
        if (items) require(items->count(msg) == order.size(), "feedback joint count changed");
        else for (const auto& col : columns)
            require(col.count(msg) == order.size(), "feedback joint column size changed");
        for (size_t i = 0; i < order.size(); ++i) {
            const void* row = items ? items->at(msg, i) : msg;
            require(columns[0].string(row, i) == order[i], "feedback joint order changed");
            for (size_t k = 1; k < columns.size(); ++k) columns[k].number(row, i);
        }
        return measurement ? measurement->read(msg) : last;
    }
};

struct Vector {
    std::vector<Value> components;
    std::optional<Value> covariance;
    size_t length;

    Vector(const Members& layout, PyObject* fields, const char* name, size_t n) : length(n) {
        const auto path = text(get(fields, name));
        if (is_array(layout, path)) {
            components.emplace_back(layout, path, true);
        } else {
            for (size_t i = 0; i < n; ++i) components.emplace_back(layout, path + "." + "xyzw"[i]);
        }
        const auto cov = std::string(name) + "_covariance";
        if (has_field(layout, cov)) covariance.emplace(layout, cov, true);
    }
    void check(const void* msg) const {
        if (covariance && covariance->count(msg))
            require(covariance->number(msg) != -1, "unavailable IMU input");
        const bool array = components.size() == 1;
        if (array) require(components[0].count(msg) == length, "invalid IMU vector length");
        double squared = 0.;
        for (size_t i = 0; i < length; ++i) {
            const double value = array ? components[0].number(msg, i) : components[i].number(msg);
            if (length == 4) squared += value * value;
        }
        if (length == 4) require(std::abs(std::sqrt(squared) - 1.) <= .001, "invalid IMU quaternion");
    }
};

struct Imu : Stream {
    Vector orientation, gyro, accel;
    Imu(ReaderBuffer& reader, PyObject* fields, bool receipt)
        : Stream(reader, fields, receipt), orientation(reader.message.fields, fields, "orientation", 4),
          gyro(reader.message.fields, fields, "angular_velocity", 3),
          accel(reader.message.fields, fields, "linear_acceleration", 3) {}
    void check(const void* msg) const {
        orientation.check(msg);
        gyro.check(msg);
        accel.check(msg);
    }
    void check() const { check(reader.message.data); }
};
}  // namespace ros_feedback

#include "ros_mapped_feedback.hpp"

class RosFeedback {
    bool receipt;
    double age, skew, health;
    std::optional<ros_feedback::Joints> single;
    std::unique_ptr<ros_feedback::MappedInputs> mapped;
    std::optional<ros_feedback::Imu> imu;
    struct Snapshot {
        ros_feedback::Timing joint, inertial;
        int64_t measured = 0, newest = 0;
        std::exception_ptr fault;
    } latest, pending;
    std::mutex mutex;

    RosFeedback(Node& node, PyObject* config, PyObject* io)
        : receipt(ros_live::get(io, "clocks") == Py_None),
          age(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_age_s")),
          skew(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_skew_s")),
          health(ros_feedback::seconds(config, "health_s")) {
        ros_feedback::require(health > 0, "invalid sender health limit");
        auto* index = ros_live::get(config, "imu_index");
        if (index != Py_None) {
            auto& reader = ros_feedback::input(node, index);
            imu.emplace(reader, ros_live::get(ros_live::get(io, "imu"), "fields"), receipt);
            imu->prepare(receipt, true);
        }
        auto* command = ros_live::get(ros_live::get(io, "joint_command"), "fields");
        auto* inspection = ros_live::get(config, "inspection", true);
        if (auto* sources = ros_live::get(config, "sources", true)) {
            mapped = std::make_unique<ros_feedback::MappedInputs>(
                node, sources, config, command, imu ? &*imu : nullptr, receipt);
            if (inspection) {
                for (auto& source : mapped->sources)
                    source.seed(ros_live::get(inspection, source.role.c_str()), receipt);
                if (imu) {
                    // A duplicate may be restored by seed(). Validate both
                    // generations, including an intervening invalid packet.
                    if (receipt) imu->check();
                    const auto seed = imu->seed(ros_live::get(inspection, "imu"), receipt);
                    ros_feedback::require(seed.sequence && seed.sequence <= imu->reader.sequence &&
                                          seed.stamp > 0 && (receipt || seed.stamp <= seed.wall),
                                          "invalid inspection IMU stamp");
                    imu->check(seed.sequence == imu->reader.sequence ? imu->reader.message.data : imu->held->data);
                    imu->last = seed.stamp;
                    imu->sequence = seed.sequence;
                    pending.inertial = seed;
                }
                align();
            }
            for (auto& source : mapped->sources) source.start(receipt);
            if (imu && imu->reader.sequence && imu->advance(receipt)) {
                imu->check();
                pending.inertial = imu->timing();
            }
            align();
            return;
        }
        auto& joints = single.emplace(ros_feedback::input(node, ros_live::get(config, "joint_index")),
                                      ros_live::get(ros_live::get(io, "joint_state"), "fields"),
                                      command, config, receipt);
        ros_feedback::require(!imu || &imu->reader != &joints.reader, "duplicate feedback reader");
        joints.prepare(receipt, imu.has_value());
        if (inspection && (receipt || imu)) {
            joints.status();
            latest.joint = joints.seed(ros_live::get(inspection, "joint_state"), receipt);
            if (imu) latest.inertial = imu->seed(ros_live::get(inspection, "imu"), receipt);
            const auto* data = !imu || latest.joint.sequence == joints.reader.sequence
                ? joints.reader.message.data : joints.held->data;
            latest.measured = joints.measurement ? joints.measurement->read(data) : latest.joint.stamp;
        }
        if (joints.reader.sequence) observe(joints.reader);
        if (imu && imu->reader.sequence) observe(imu->reader);
    }

    bool align() {
        if (!mapped->align(receipt, skew, imu ? &pending.inertial : nullptr,
                           pending.joint, pending.measured)) return false;
        pending.newest = mapped->latest_stamp;
        std::lock_guard<std::mutex> lock(mutex);
        if (!latest.fault) latest = pending;
        return true;
    }

    bool observe_mapped(ReaderBuffer& reader) {
        if (imu && &reader == &imu->reader) {
            const auto previous = pending.inertial.sequence;
            imu->check();
            if (!imu->advance(receipt)) return false;
            pending.inertial = imu->timing();
            if (!align()) imu->preserve(latest.inertial, previous);
            return true;
        }
        for (auto& source : mapped->sources) {
            if (&reader != &source.reader) continue;
            if (!source.observe(receipt)) return false;
            align();
            break;
        }
        return true;
    }

    PyObject* pair(PyObject* joint, const ros_feedback::Timing& accepted) {
        if (!joint) return nullptr;
        auto* inertial = accepted.sequence ? imu->entry(accepted) : Py_NewRef(Py_None);
        if (!inertial) {
            Py_DECREF(joint);
            return nullptr;
        }
        return Py_BuildValue("(NN)", joint, inertial);
    }

public:
    RosFeedback(Node& node, PyObject* config)
        : RosFeedback(node, config, ros_live::get(config, "io")) {}

    // Called immediately after a successful take. Resolve and validate values
    // outside the cache lock. A duplicate publication must not renew age.
    bool observe(ReaderBuffer& reader) noexcept {
        try {
            if (mapped) return observe_mapped(reader);
            auto& joints = *single;
            const bool joint = &reader == &joints.reader;
            const auto previous = joint ? pending.joint.sequence : pending.inertial.sequence;
            if (joint) {
                joints.status();
                if (!joints.advance(receipt)) return false;
                pending.measured = joints.check();
                pending.joint = joints.timing();
            } else if (imu && &reader == &imu->reader) {
                if (!imu->advance(receipt)) return false;
                imu->check();
                pending.inertial = imu->timing();
            } else return true;

            // Preserve a single coherent pair, including its original age.
            // No queue, waiting for a second topic or renewal on skew.
            if (imu && (!pending.joint.sequence || !pending.inertial.sequence ||
                    std::abs(pending.joint.coordinate(receipt) - pending.inertial.coordinate(receipt)) > skew)) {
                if (joint) joints.preserve(latest.joint, previous);
                else imu->preserve(latest.inertial, previous);
                return true;
            }
            std::lock_guard<std::mutex> lock(mutex);
            if (!latest.fault) latest = pending;
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            if (!latest.fault) latest.fault = std::current_exception();
        }
        return true;
    }

    Snapshot check() {
        Snapshot current;
        {
            std::lock_guard<std::mutex> lock(mutex);
            current = latest;
        }
        if (current.fault) std::rethrow_exception(current.fault);
        const auto now = omo::monotonic();
        const auto wall_ns = receipt ? 0 : ros_clock_ns();
        ros_feedback::require(current.joint.sequence, "missing aligned ROS feedback or sensor skew");
        ros_feedback::require(current.newest <= wall_ns, "future ROS feedback");
        current.joint.check(receipt, now, wall_ns, age);
        const double elapsed = now - current.joint.received;
        if (elapsed >= health) {
            throw std::runtime_error("sender health stale (last aligned feedback " +
                std::to_string(elapsed * 1000) + " ms ago, limit " + std::to_string(health * 1000) + " ms)");
        }
        if (imu) current.inertial.check(receipt, now, wall_ns, age);
        return current;
    }

    PyObject* sample(bool handoff = false) {
        // Only an observation request needs Python messages. The periodic
        // writer and status reads never wait for these conversions.
        if (mapped) {
            std::vector<std::unique_lock<std::mutex>> locks;
            locks.reserve(mapped->sources.size() + bool(imu));
            for (auto& source : mapped->sources) locks.emplace_back(source.reader.mutex);
            if (imu) locks.emplace_back(imu->reader.mutex);
            if (handoff) {
                if (latest.fault) Py_RETURN_NONE;
                return mapped->handoff(imu ? &*imu : nullptr);
            }
            const auto current = check();
            return pair(mapped->entry(current.joint, receipt, current.measured), current.inertial);
        }
        auto& joints = *single;
        std::lock_guard<std::mutex> joint_lock(joints.reader.mutex);
        std::unique_lock<std::mutex> imu_lock;
        if (imu) imu_lock = std::unique_lock<std::mutex>(imu->reader.mutex);
        // After joining, hand the individual receipt-clock generations to
        // the stop path. A joint-only damper need not wait for the IMU.
        if (handoff && (!receipt || latest.fault || !pending.joint.sequence)) Py_RETURN_NONE;
        const auto current = handoff ? pending : check();
        return pair(joints.entry(current.joint), current.inertial);
    }
};
