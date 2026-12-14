#pragma once

// Included by ros.cpp after Message. Bind paths once while the GIL is held.
// Only the sender touches this message until the cached target is retired.
namespace ros_live {
using Field = omo_ros::field_detail::Field;

inline PyObject* get(PyObject* dict, const char* key, bool optional = false) {
    if (!dict || !PyDict_Check(dict)) throw std::runtime_error("expected a ROS mapping");
    auto* value = PyDict_GetItemString(dict, key);
    if (!value && !optional) throw std::runtime_error(std::string("missing ROS mapping: ") + key);
    return value;  // borrowed, including any explicit None
}

inline std::string text(PyObject* value) {
    Py_ssize_t n = 0;
    auto* data = value && PyUnicode_Check(value) ? PyUnicode_AsUTF8AndSize(value, &n) : nullptr;
    if (!data || !n || std::memchr(data, 0, n))
        throw std::runtime_error("expected non-empty ROS name or path");
    return {data, static_cast<size_t>(n)};
}

inline const Members& nested(const Field& member) {
    if (member.type_id_ != rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE ||
        !member.members_ || !member.members_->data)
        throw std::runtime_error(std::string("expected nested ROS message: ") + member.name_);
    return *static_cast<const Members*>(member.members_->data);
}

// Only the final component may be an array. No Python calls in path resolution.
struct Path {
    size_t offset = 0;
    const Field* field = nullptr;

    Path(const Members& root, const std::string& path) {
        auto* members = &root;
        for (size_t pos = 0;;) {
            auto end = path.find('.', pos);
            auto key = path.substr(pos, end - pos);
            size_t i = 0;
            while (i < members->member_count_ && key != members->members_[i].name_) ++i;
            if (i == members->member_count_) throw std::runtime_error("unknown ROS field: " + path);
            field = &members->members_[i];
            offset += field->offset_;
            if (end == std::string::npos) return;
            if (field->is_array_) throw std::runtime_error("unexpected ROS array in path: " + path);
            members = &ros_live::nested(*field);
            pos = end + 1;
        }
    }
};
}  // namespace ros_live

class RosCommandHeader {
    // Preserve the widths of vendor sequence fields, including narrower ones.
    struct Integer {
        void* ptr = nullptr;
        uint64_t maximum = 0;
        void (*store)(void*, uint64_t) = nullptr;

        template<class T> void bind() {
            maximum = static_cast<uint64_t>(std::numeric_limits<T>::max());
            store = [](void* p, uint64_t v) { *static_cast<T*>(p) = static_cast<T>(v); };
        }

        void resolve(Message& msg, const std::string& path) {
            using namespace rosidl_typesupport_introspection_cpp;
            ros_live::Path dest(msg.fields, path);
            if (dest.field->is_array_) throw std::runtime_error("expected scalar ROS header: " + path);
            ptr = static_cast<unsigned char*>(msg.data) + dest.offset;
            switch (dest.field->type_id_) {
                case ROS_TYPE_INT8: return bind<int8_t>();
                case ROS_TYPE_INT16: return bind<int16_t>();
                case ROS_TYPE_INT32: return bind<int32_t>();
                case ROS_TYPE_INT64: return bind<int64_t>();
                case ROS_TYPE_CHAR:
                case ROS_TYPE_OCTET:
                case ROS_TYPE_UINT8: return bind<uint8_t>();
                case ROS_TYPE_UINT16: return bind<uint16_t>();
                case ROS_TYPE_UINT32: return bind<uint32_t>();
                case ROS_TYPE_UINT64: return bind<uint64_t>();
                default: throw std::runtime_error("expected integer ROS header: " + path);
            }
        }
    };

    struct Time {
        Integer sec, nanosec;
        static constexpr int64_t billion = 1000000000;

        void resolve(Message& msg, const std::string& path) {
            sec.resolve(msg, path + ".sec");
            nanosec.resolve(msg, path + ".nanosec");
        }
        void check(int64_t ns) const {
            if (!sec.ptr) return;
            if (ns < 0 || ns / billion > std::numeric_limits<int32_t>::max() ||
                static_cast<uint64_t>(ns / billion) > sec.maximum ||
                static_cast<uint64_t>(ns % billion) > nanosec.maximum)
                throw std::runtime_error("ROS command timestamp out of range");
        }
        void write(int64_t ns) const {
            if (!sec.ptr) return;
            sec.store(sec.ptr, ns / billion);
            nanosec.store(nanosec.ptr, ns % billion);
        }
    };

    Integer sequence_;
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
        if (sequence_.ptr && (sequence > std::numeric_limits<uint32_t>::max() ||
                              sequence > sequence_.maximum))
            throw std::runtime_error("ROS command sequence out of range");
        stamp_.check(now_ns);
        measured_.check(measured_ns);
        if (sequence_.ptr) sequence_.store(sequence_.ptr, sequence);
        stamp_.write(now_ns);
        measured_.write(measured_ns);
    }
};
