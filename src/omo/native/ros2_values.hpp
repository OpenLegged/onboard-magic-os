#pragma once

namespace ros_live {
using Field = omo_ros::field_detail::Field;

inline bool integer_type(const Field& field) {
    using namespace rosidl_typesupport_introspection_cpp;
    switch (field.type_id_) {
        case ROS_TYPE_INT8: case ROS_TYPE_INT16: case ROS_TYPE_INT32: case ROS_TYPE_INT64:
        case ROS_TYPE_UINT8: case ROS_TYPE_UINT16: case ROS_TYPE_UINT32: case ROS_TYPE_UINT64:
            return true;
        default: return false;
    }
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

// Preserve the widths of vendor sequence fields, including narrower ones.
struct HeaderInteger {
    void* ptr = nullptr;
    uint64_t maximum = 0;
    void (*store)(void*, uint64_t) = nullptr;

    bool bound() const { return ptr; }
    void write(uint64_t n) const { store(ptr, n); }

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

namespace ros_feedback {
using namespace rosidl_typesupport_introspection_cpp;
inline void require(bool, const char*);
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
    bool integer() const { return ros_live::integer_type(*field); }
    int64_t joint_id(const void* msg, size_t i) const {
        // Integer identifiers above 2**53 cannot pass through number().
        using omo_ros::field_detail::as;
        const void* p = at(msg, i);
        uint64_t n;
        switch (field->type_id_) {
            case ROS_TYPE_INT8: n = as<int8_t>(p); break;
            case ROS_TYPE_INT16: n = as<int16_t>(p); break;
            case ROS_TYPE_INT32: n = as<int32_t>(p); break;
            case ROS_TYPE_INT64: n = as<int64_t>(p); break;
            case ROS_TYPE_UINT8: n = as<uint8_t>(p); break;
            case ROS_TYPE_UINT16: n = as<uint16_t>(p); break;
            case ROS_TYPE_UINT32: n = as<uint32_t>(p); break;
            case ROS_TYPE_UINT64: n = as<uint64_t>(p); break;
            default: throw std::runtime_error("expected integer ROS joint id");
        }
        require(n <= INT64_MAX, "ROS joint id out of range");
        return static_cast<int64_t>(n);
    }
    bool compound() const { return field->type_id_ == ROS_TYPE_MESSAGE; }
    const Members& nested() const { return ros_live::nested(*field); }
};

inline bool is_array(const Members& layout, const std::string& path) {
    return ros_live::Path(layout, path).field->is_array_;
}
inline bool has_field(const Members& layout, const std::string& key) {
    for (size_t i = 0; i < layout.member_count_; ++i)
        if (key == layout.members_[i].name_) return true;
    return false;
}
} // namespace ros_feedback

namespace ros_output {
// Resolve the generated field once. The sequence may move on each new
// decision, so only offsets and generated accessors are retained.
struct Budget {};
inline void clear(Message& message, Budget&) { message.reset(); }

struct Column : ros_live::Path {
    Column(const Members& layout, const std::string& path, bool array) : Path(layout, path) {
        if (field->is_array_ != array || (array && !field->get_function))
            throw std::runtime_error("command field shape differs from YAML: " + path);
    }
    const Members& nested() const { return ros_live::nested(*field); }
    void* base(void* data) const { return static_cast<unsigned char*>(data) + offset; }
    void resize(void* data, size_t size, Budget&) const {
        if (field->is_array_ && !omo_ros::field_detail::size_array(*field, base(data), size))
            throw std::runtime_error("invalid mapped command array size");
    }
    void* at(void* data, size_t i) const {
        if (!field->is_array_) return base(data);
        auto* result = field->get_function(base(data), i);
        if (!result) throw std::runtime_error("missing command array element");
        return result;
    }
    void name(void* data, size_t i, PyObject* value) const {
        if (field->type_id_ != rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING ||
            !omo_ros::field_detail::write_one(*field, at(data, i), value))
            throw std::runtime_error("expected ROS command string");
    }
    void joint_id(void* data, size_t i, PyObject* value) const {
        if (!ros_live::integer_type(*field) ||
            !omo_ros::field_detail::write_one(*field, at(data, i), value))
            throw std::runtime_error("invalid ROS command joint id");
    }
    void number(void* data, size_t i, double value) const {
        using namespace rosidl_typesupport_introspection_cpp;
        using omo_ros::field_detail::store_real;
        auto* p = at(data, i);
        if (field->type_id_ == ROS_TYPE_DOUBLE) {
            *static_cast<double*>(p) = value;
            return;
        }
        if (field->type_id_ == ROS_TYPE_FLOAT && store_real<float>(*field, p, value)) return;
        if (field->type_id_ == ROS_TYPE_LONG_DOUBLE && store_real<long double>(*field, p, value)) return;
        throw std::runtime_error("expected finite ROS command number");
    }
};
} // namespace ros_output
