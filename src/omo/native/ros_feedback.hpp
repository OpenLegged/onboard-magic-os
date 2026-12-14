#pragma once

// Included after Node and ros_command_header.hpp. Resolve the YAML layout once
// under the GIL. Only generated ROS fields and C++ values survive construction.
namespace ros_feedback {
using namespace rosidl_typesupport_introspection_cpp;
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

inline Reader& input(Node& node, PyObject* index) {
    require(PyLong_CheckExact(index), "invalid feedback reader");
    const size_t i = PyLong_AsSize_t(index);
    require(i < node.readers.size() && node.readers[i], "invalid feedback reader");
    return *node.readers[i];
}

// A resolved scalar or a generated sequence. Sequence element addresses are
// deliberately never cached across rcl_take(), which may reallocate storage.
struct Value : ros_live::Path {
    Value(const Members& layout, const std::string& name, bool array = false)
        : Path(layout, name) {
        require(field->is_array_ == array, "feedback field shape differs from YAML");
        if (array) require(field->size_function && field->get_const_function,
                           "missing ROS feedback sequence accessor");
    }
    const void* base(const void* msg) const {
        return static_cast<const unsigned char*>(msg) + offset;
    }
    size_t count(const void* msg) const { return field->size_function(base(msg)); }
    const void* at(const void* msg, size_t i = 0) const {
        if (!field->is_array_) return base(msg);
        const auto* result = field->get_const_function(base(msg), i);
        require(result, "missing ROS feedback sequence element");
        return result;
    }
    const std::string& string(const void* msg, size_t i = 0) const {
        require(field->type_id_ == ROS_TYPE_STRING, "expected string feedback");
        return *static_cast<const std::string*>(at(msg, i));
    }
    bool flag(const void* msg) const {
        require(field->type_id_ == ROS_TYPE_BOOLEAN, "expected boolean hardware status");
        return *static_cast<const bool*>(base(msg));
    }
    double number(const void* msg, size_t i = 0) const {
        using omo_ros::field_detail::as;
        const void* p = at(msg, i);
        double value;
        switch (field->type_id_) {
            case ROS_TYPE_FLOAT: value = as<float>(p); break;
            case ROS_TYPE_DOUBLE: value = as<double>(p); break;
            case ROS_TYPE_LONG_DOUBLE: value = static_cast<double>(as<long double>(p)); break;
            case ROS_TYPE_INT8: return as<int8_t>(p);
            case ROS_TYPE_INT16: return as<int16_t>(p);
            case ROS_TYPE_INT32: return as<int32_t>(p);
            case ROS_TYPE_INT64: return static_cast<double>(as<int64_t>(p));
            case ROS_TYPE_UINT8: return as<uint8_t>(p);
            case ROS_TYPE_UINT16: return as<uint16_t>(p);
            case ROS_TYPE_UINT32: return as<uint32_t>(p);
            case ROS_TYPE_UINT64: return static_cast<double>(as<uint64_t>(p));
            default: throw std::runtime_error("expected numeric ROS feedback");
        }
        require(std::isfinite(value), "non-finite ROS feedback");
        return value;
    }
};

struct Stamp {
    Value source;
    std::optional<Value> sec, ns;

    static bool integer(const Value& field) {
        switch (field.field->type_id_) {
            case ROS_TYPE_INT8: case ROS_TYPE_INT16: case ROS_TYPE_INT32: case ROS_TYPE_INT64:
            case ROS_TYPE_UINT8: case ROS_TYPE_UINT16: case ROS_TYPE_UINT32: case ROS_TYPE_UINT64:
                return true;
            default: return false;
        }
    }
    Stamp(const Members& layout, const std::string& path) : source(layout, path) {
        if (source.field->type_id_ == ROS_TYPE_MESSAGE) {
            const auto& clock = ros_live::nested(*source.field);
            sec.emplace(clock, "sec");
            ns.emplace(clock, "nanosec");
            require(integer(*sec) && integer(*ns), "expected integer ROS time fields");
        }
    }
    int64_t read(const void* msg) const {
        if (!sec) {
            double s = source.number(msg);
            require(s >= 0 && s < 2147483648., "invalid ROS timestamp");
            return std::llround(s * 1e9);
        }
        auto* clock = source.base(msg);
        const auto s = sec->number(clock), n = ns->number(clock);
        require(s >= 0 && s < 2147483648. && n >= 0 && n < 1000000000, "invalid ROS timestamp");
        return static_cast<int64_t>(s) * 1000000000 + static_cast<int64_t>(n);
    }
};

// These two timestamps are the only per-input data the periodic writer needs.
// A device publication stamp establishes progress, not local receipt time.
struct Timing {
    double received = 0;
    int64_t stamp = 0;

    double time(bool receipt, double now, int64_t wall_ns, double max_age) const {
        require(received > 0 && received <= now, "missing or future ROS feedback");
        if (max_age > 0 && now - received > max_age)
            throw std::runtime_error("stale input at receiver");
        if (receipt) return received;
        require(stamp <= wall_ns, "future ROS feedback");
        if (max_age > 0 && (wall_ns - stamp) * 1e-9 > max_age)
            throw std::runtime_error("stale ROS measurement");
        return stamp * 1e-9;
    }
};

// After the initial snapshot only the single receiving thread touches this state.
struct Stream {
    Reader& reader;
    Stamp source;
    uint64_t sequence = 0;
    int64_t last = 0;

    Stream(Reader& reader, PyObject* fields, bool receipt)
        : reader(reader), source(reader.message.fields,
            text(get(fields, receipt && get(fields, "publish_stamp", true) ? "publish_stamp" : "stamp"))) {}

    bool advance(bool receipt, bool allow_repeat) {
        require(reader.sequence && reader.received > 0 &&
                reader.received <= duration<double>(steady_clock::now().time_since_epoch()).count(),
                "missing or future ROS feedback");
        if (reader.sequence == sequence) return false;
        const auto stamp = source.read(reader.message.data);
        require(reader.sequence > sequence && stamp > 0 && stamp >= last,
                "unset or out-of-order sensor stamp");
        if (receipt && allow_repeat && stamp == last) return false;
        sequence = reader.sequence;
        require(stamp > last, "repeated sensor stamp");
        require(receipt || stamp <= reader.stamp, "future ROS feedback");
        last = stamp;
        return true;
    }
};

struct Joints : Stream {
    std::vector<std::string> order;
    std::optional<Value> items, ok, manual, frame;
    std::optional<Stamp> measurement;
    std::string frame_id;
    std::vector<Value> columns;

    Joints(Reader& reader, PyObject* fields, PyObject* command, PyObject* config, bool receipt)
        : Stream(reader, fields, receipt) {
        auto* names = get(config, "order");
        require(PyTuple_CheckExact(names) || PyList_CheckExact(names), "expected ordered joint names");
        for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(names); ++i)
            order.push_back(text(PySequence_Fast_GET_ITEM(names, i)));
        require(!order.empty(), "empty feedback joint order");
        const auto& layout = reader.message.fields;
        if (auto* path = get(fields, "items", true)) items.emplace(layout, text(path), true);
        const auto& row = items ? ros_live::nested(*items->field) : layout;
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
    int64_t check() const {
        auto* msg = reader.message.data;
        require(!ok || ok->flag(msg), "device unavailable");
        require(!manual || !manual->flag(msg), "manual takeover");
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
        if (ros_live::Path(layout, path).field->is_array_) {
            components.emplace_back(layout, path, true);
        } else {
            for (size_t i = 0; i < n; ++i) components.emplace_back(layout, path + "." + "xyzw"[i]);
        }
        const auto cov = std::string(name) + "_covariance";
        for (size_t i = 0; i < layout.member_count_; ++i)
            if (cov == layout.members_[i].name_) covariance.emplace(layout, cov, true);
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
    Imu(Reader& reader, PyObject* fields, bool receipt)
        : Stream(reader, fields, receipt), orientation(reader.message.fields, fields, "orientation", 4),
          gyro(reader.message.fields, fields, "angular_velocity", 3),
          accel(reader.message.fields, fields, "linear_acceleration", 3) {}
    void check() const {
        const auto* msg = reader.message.data;
        orientation.check(msg);
        gyro.check(msg);
        accel.check(msg);
    }
};
}  // namespace ros_feedback

class RosFeedback {
    bool receipt;
    double age, skew, health;
    ros_feedback::Joints joints;
    std::optional<ros_feedback::Imu> imu;
    struct Snapshot {
        ros_feedback::Timing joint, inertial;
        int64_t measured = 0;
        std::exception_ptr fault;
    } latest;
    std::mutex mutex;

    RosFeedback(Node& node, PyObject* config, PyObject* io)
        : receipt(ros_live::get(io, "clocks") == Py_None),
          age(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_age_s")),
          skew(ros_feedback::seconds(ros_live::get(io, "freshness"), "max_skew_s")),
          health(ros_feedback::seconds(config, "health_s")),
          joints(ros_feedback::input(node, ros_live::get(config, "joint_index")),
                 ros_live::get(ros_live::get(io, "joint_state"), "fields"),
                 ros_live::get(ros_live::get(io, "joint_command"), "fields"), config, receipt) {
        ros_feedback::require(health > 0, "invalid sender health limit");
        auto* index = ros_live::get(config, "imu_index");
        if (index != Py_None) {
            auto& reader = ros_feedback::input(node, index);
            ros_feedback::require(&reader != &joints.reader, "duplicate feedback reader");
            if (receipt && !reader.staging) reader.staging.emplace(reader.type_name);
            imu.emplace(reader, ros_live::get(ros_live::get(io, "imu"), "fields"), receipt);
        }
        if (joints.reader.sequence) observe(joints.reader);
        if (imu && imu->reader.sequence) observe(imu->reader);
    }
public:
    RosFeedback(Node& node, PyObject* config)
        : RosFeedback(node, config, ros_live::get(config, "io")) {}

    // Called immediately after a successful take. Resolve and validate values
    // outside the cache lock. A duplicate IMU publication must not renew age.
    bool observe(Reader& reader) noexcept {
        try {
            if (&reader == &joints.reader) {
                if (!joints.advance(receipt, false)) return false;
                const auto measured = joints.check();
                std::lock_guard<std::mutex> lock(mutex);
                latest.joint = {reader.received, joints.last};
                latest.measured = measured;
            } else if (imu && &reader == &imu->reader) {
                if (!imu->advance(receipt, true)) return false;
                imu->check();
                std::lock_guard<std::mutex> lock(mutex);
                latest.inertial = {reader.received, imu->last};
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex);
            if (!latest.fault) latest.fault = std::current_exception();
        }
        return true;
    }

    int64_t check() {
        Snapshot current;
        {
            std::lock_guard<std::mutex> lock(mutex);
            current = latest;
        }
        if (current.fault) std::rethrow_exception(current.fault);
        const auto now = duration<double>(steady_clock::now().time_since_epoch()).count();
        const auto wall_ns = receipt ? 0 : duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
        const double joint_time = current.joint.time(receipt, now, wall_ns, age);
        ros_feedback::require(now - current.joint.received < health, "sender health stale");
        if (imu) {
            const double imu_time = current.inertial.time(receipt, now, wall_ns, age);
            ros_feedback::require(std::abs(imu_time - joint_time) <= skew, "sensor skew");
        }
        return current.measured;
    }
};
