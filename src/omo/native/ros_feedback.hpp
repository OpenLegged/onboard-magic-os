#pragma once

// Included after Node and ros_command_header.hpp. Resolve the YAML layout once
// under the GIL. Only generated ROS fields and C++ values survive construction.
namespace ros_feedback {
using ros_live::get;
using ros_live::text;

inline void require(bool ok, const char* problem) {
    if (!ok) throw std::runtime_error(problem);
}

inline double seconds(PyObject* config, const char* key, std::optional<double> fallback = {}) {
    auto* value = fallback && config == Py_None ? nullptr : get(config, key, fallback.has_value());
    if (fallback && (!value || value == Py_None)) return *fallback;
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
};

inline std::string topic_name(PyObject* spec, const std::string& role) {
    auto* value = spec && spec != Py_None ? get(spec, "topic", true) : nullptr;
    return value ? text(value) : role;
}

// Each subscription renews its own deadline. Pass the next timer to expire
// to the writer during the receiver's existing scan. Measurement age is a
// separate constraint and can refer to a different physical source.
struct InputTimes {
    double received = 0, next_expiry = std::numeric_limits<double>::infinity();
    int64_t stamp = 0;
    const std::string *timer = nullptr, *receiver = nullptr, *sensor = nullptr;

    void include(const std::string& topic, const Timing& time, double expiry) {
        if (expiry < next_expiry) {
            timer = &topic;
            next_expiry = expiry;
        }
        if (!receiver || time.received < received) {
            receiver = &topic;
            received = time.received;
        }
        if (!sensor || time.stamp < stamp) {
            sensor = &topic;
            stamp = time.stamp;
        }
    }

    [[noreturn]] static void stale(const char* reason, const std::string& topic,
                                   double elapsed, double limit) {
        throw std::runtime_error(std::string(reason) + " on " + topic +
            " (elapsed " + std::to_string(elapsed * 1000) + " ms, limit " +
            std::to_string(limit * 1000) + " ms, overdue " +
            std::to_string((elapsed - limit) * 1000) + " ms)");
    }

    void check(double now, int64_t wall, bool receipt, double age, double health,
               bool aligned = false) const {
        require(receiver && received > 0 && received <= now, "missing or future ROS feedback");
        if (health > 0 && now >= next_expiry && (age == 0 || health <= age))
            stale("sender health stale", *timer, now - next_expiry + health, health);
        const double elapsed = now - received;
        if (age > 0 && elapsed > age)
            stale(aligned ? "stale aligned ROS feedback" : "stale input at receiver",
                  *receiver, elapsed, age);
        if (receipt) return;
        require(stamp <= wall, "future ROS feedback");
        const double measured_age = (wall - stamp) * 1e-9;
        if (age > 0 && measured_age > age)
            stale(aligned ? "stale aligned ROS measurement" : "stale ROS measurement",
                  *sensor, measured_age, age);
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
    const bool monitoring, receipt;
    const std::string joint_topic, imu_topic;
    double age, skew, health;
    std::optional<ros_feedback::Joints> single;
    std::unique_ptr<ros_feedback::MappedInputs> mapped;
    std::optional<ros_feedback::Imu> imu;
    // A monitor has no inspected joint order or required IMU. Preserve the
    // original messages for read() to reorder and diagnose independently.
    ReaderBuffer *raw_joint = nullptr, *raw_imu = nullptr;
    struct Snapshot {
        ros_feedback::Timing joint, inertial;
        ros_feedback::InputTimes live, aligned;
        int64_t measured = 0, newest = 0;
        std::exception_ptr fault;
    } latest, pending;
    std::mutex mutex;

    RosFeedback(Node& node, PyObject* config, PyObject* io, bool monitor)
        : monitoring(monitor), receipt(ros_live::get(io, "clocks") == Py_None),
          joint_topic(ros_feedback::topic_name(ros_live::get(io, "joint_state", true), "joint_state")),
          imu_topic(ros_feedback::topic_name(ros_live::get(io, "imu", true), "imu")),
          age(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_age_s",
                                    monitor ? std::optional<double>(0.) : std::nullopt)),
          skew(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_skew_s",
                                     monitor ? std::optional<double>(INFINITY) : std::nullopt)),
          health(monitor ? 0. : ros_feedback::seconds(config, "health_s")) {
        ros_feedback::require(monitor || health > 0, "invalid sender health limit");
        auto* index = ros_live::get(config, "imu_index");
        if (index != Py_None) {
            auto& reader = ros_feedback::input(node, index);
            if (monitor) raw_imu = &reader;
            else {
                imu.emplace(reader, ros_live::get(ros_live::get(io, "imu"), "fields"), receipt);
                imu->prepare(receipt, true);
            }
        }
        auto* command = monitor ? nullptr : ros_live::get(ros_live::get(io, "joint_command"), "fields");
        auto* inspection = monitor ? nullptr : ros_live::get(config, "inspection", true);
        if (auto* sources = ros_live::get(config, "sources", true)) {
            mapped = std::make_unique<ros_feedback::MappedInputs>(
                node, sources, config, command, imu ? &imu->reader : raw_imu, receipt, health);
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
        auto& reader = ros_feedback::input(node, ros_live::get(config, "joint_index"));
        if (monitor) {
            ros_feedback::require(raw_imu != &reader, "duplicate feedback reader");
            raw_joint = &reader;
            if (reader.sequence) observe(reader);
            return;
        }
        auto& joints = single.emplace(reader,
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
            latest.aligned.include(joint_topic, latest.joint, latest.joint.received + health);
            if (imu) latest.aligned.include(imu_topic, latest.inertial, latest.inertial.received + health);
            latest.live = latest.aligned;
        }
        if (joints.reader.sequence) observe(joints.reader);
        if (imu && imu->reader.sequence) observe(imu->reader);
    }

    // Always publish the independent input times, even if skew prevents
    // replacing the coherent observation. Never renew its original age.
    void commit(bool aligned, ros_feedback::InputTimes inputs = {}) {
        if (!mapped) inputs.include(joint_topic, pending.joint, pending.joint.received + health);
        if (imu) inputs.include(imu_topic, pending.inertial, pending.inertial.received + health);
        std::lock_guard<std::mutex> lock(mutex);
        if (latest.fault) return;
        if (aligned) {
            latest = pending;
            latest.aligned = inputs;
        }
        latest.live = inputs;
    }

    bool align() {
        ros_feedback::InputTimes inputs;
        const bool aligned = mapped->align(receipt, skew, imu ? &pending.inertial : nullptr,
                                           pending.joint, pending.measured, inputs);
        if (!receipt) pending.newest = mapped->latest_stamp;
        commit(aligned, inputs);
        return aligned;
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
        auto* inertial = raw_imu ? raw_imu->latest()
                       : accepted.sequence ? imu->entry(accepted) : Py_NewRef(Py_None);
        if (!inertial) {
            Py_DECREF(joint);
            return nullptr;
        }
        return Py_BuildValue("(NN)", joint, inertial);
    }

public:
    std::atomic<bool> disconnected{false};

    RosFeedback(Node& node, PyObject* config, bool monitor)
        : RosFeedback(node, config, ros_live::get(config, "io"), monitor) {}

    bool ready() {
        std::lock_guard<std::mutex> lock(mutex);
        return latest.joint.sequence || latest.fault;
    }

    // Called immediately after a successful take. Resolve and validate values
    // outside the cache lock. A duplicate publication must not renew age.
    bool observe(ReaderBuffer& reader) noexcept {
        try {
            if (&reader == raw_imu) return true;
            if (mapped) return observe_mapped(reader);
            if (raw_joint) {
                if (&reader == raw_joint) {
                    pending.joint = {reader.received, 0, reader.stamp, reader.sequence};
                    commit(true);
                }
                return true;
            }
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
                commit(false);
                return true;
            }
            commit(true);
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
        ros_feedback::require(receipt || (current.newest <= wall_ns && current.joint.stamp <= wall_ns &&
                              current.inertial.stamp <= wall_ns), "future ROS feedback");
        current.live.check(now, wall_ns, receipt || raw_joint, age, health);
        // With measurement expiry disabled, a sender may accept historical
        // ROS timestamps but must still bound how long it holds an old pair.
        current.aligned.check(now, wall_ns, receipt || raw_joint || age == 0,
                              age > 0 ? age : health, 0., true);
        return current;
    }

    PyObject* sample(bool handoff = false) {
        // Only an observation request needs Python messages. The periodic
        // writer and status reads never wait for these conversions.
        if (monitoring && !ready()) Py_RETURN_NONE;
        if (raw_joint) {
            std::lock_guard<std::mutex> lock(raw_joint->mutex);
            const auto current = check().joint;
            return pair(raw_joint->entry(raw_joint->message.data, current.received,
                                         current.wall, current.sequence), {});
        }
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
