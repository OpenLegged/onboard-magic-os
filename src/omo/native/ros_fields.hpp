#pragma once

// Convert initialized ROS C++ messages using their generated introspection
// metadata. All entry points require the GIL. The caller owns the ROS buffer
// and must discard a partially populated message on failure.
#include <Python.h>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>

namespace omo_ros {
using Members = rosidl_typesupport_introspection_cpp::MessageMembers;
inline PyObject* read_fields(const Members& members, const void* data);
inline bool write_fields(const Members& members, void* data, PyObject* dict);

namespace field_detail {
using namespace rosidl_typesupport_introspection_cpp;
using Field = MessageMember;
struct Decref {
    void operator()(PyObject* obj) const { Py_DECREF(obj); }
};
using Ref = std::unique_ptr<PyObject, Decref>;

inline bool error(const Field& field, const char* reason) {
    if (!PyErr_Occurred()) PyErr_Format(PyExc_ValueError, "ROS field %s: %s", field.name_, reason);
    return false;
}

inline const Members* nested(const Field& field) {
    if (field.members_ && field.members_->data)
        return static_cast<const Members*>(field.members_->data);
    error(field, "missing nested type support");
    return nullptr;
}

template<typename T>
inline T& as(void* ptr) { return *static_cast<T*>(ptr); }
template<typename T>
inline const T& as(const void* ptr) { return *static_cast<const T*>(ptr); }

inline PyObject* read_one(const Field& field, const void* ptr) {
    switch (field.type_id_) {
        case ROS_TYPE_BOOLEAN: return PyBool_FromLong(as<bool>(ptr));
        case ROS_TYPE_INT8: return PyLong_FromLong(as<int8_t>(ptr));
        case ROS_TYPE_INT16: return PyLong_FromLong(as<int16_t>(ptr));
        case ROS_TYPE_INT32: return PyLong_FromLong(as<int32_t>(ptr));
        case ROS_TYPE_INT64: return PyLong_FromLongLong(as<int64_t>(ptr));
        case ROS_TYPE_UINT8: return PyLong_FromLong(as<uint8_t>(ptr));
        case ROS_TYPE_UINT16: return PyLong_FromLong(as<uint16_t>(ptr));
        case ROS_TYPE_UINT32: return PyLong_FromUnsignedLong(as<uint32_t>(ptr));
        case ROS_TYPE_UINT64: return PyLong_FromUnsignedLongLong(as<uint64_t>(ptr));
        case ROS_TYPE_FLOAT: return PyFloat_FromDouble(as<float>(ptr));
        case ROS_TYPE_DOUBLE: return PyFloat_FromDouble(as<double>(ptr));
        case ROS_TYPE_LONG_DOUBLE: return PyFloat_FromDouble(static_cast<double>(as<long double>(ptr)));
        // Match rosidl_runtime_py.convert for char and byte fields.
        case ROS_TYPE_CHAR:
        case ROS_TYPE_OCTET: return PyUnicode_FromOrdinal(as<unsigned char>(ptr));
        case ROS_TYPE_WCHAR: return PyUnicode_FromOrdinal(as<char16_t>(ptr));
        case ROS_TYPE_STRING: {
            const auto& text = as<std::string>(ptr);
            return PyUnicode_DecodeUTF8(text.data(), text.size(), "strict");
        }
        case ROS_TYPE_WSTRING: {
            const auto& text = as<std::u16string>(ptr);
            int order = PY_BIG_ENDIAN ? 1 : -1;
            return PyUnicode_DecodeUTF16(reinterpret_cast<const char*>(text.data()),
                                         text.size() * sizeof(char16_t), "strict", &order);
        }
        case ROS_TYPE_MESSAGE: {
            auto* type = nested(field);
            return type ? read_fields(*type, ptr) : nullptr;
        }
        default:
            error(field, "unsupported type");
            return nullptr;
    }
}

template<typename T>
inline bool integer(const Field& field, void* ptr, PyObject* value) {
    if (!PyLong_CheckExact(value)) return error(field, "expected an integer");
    using Limits = std::numeric_limits<T>;
    if constexpr (std::is_signed_v<T>) {
        const auto n = PyLong_AsLongLong(value);
        if (PyErr_Occurred() || n < Limits::min() || n > Limits::max())
            return error(field, "integer out of range");
        as<T>(ptr) = static_cast<T>(n);
    } else {
        const auto n = PyLong_AsUnsignedLongLong(value);
        if (PyErr_Occurred() || n > Limits::max()) return error(field, "integer out of range");
        as<T>(ptr) = static_cast<T>(n);
    }
    return true;
}

template<typename T>
inline bool store_real(const Field& field, void* ptr, double n) {
    if (!std::isfinite(n) || std::abs(n) > std::numeric_limits<T>::max())
        return error(field, "expected a finite number in range");
    as<T>(ptr) = static_cast<T>(n);
    return true;
}

template<typename T>
inline bool real(const Field& field, void* ptr, PyObject* value) {
    if (!PyFloat_CheckExact(value) && !PyLong_CheckExact(value))
        return error(field, "expected a number");
    const auto n = PyFloat_AsDouble(value);
    return !PyErr_Occurred() && store_real<T>(field, ptr, n);
}

inline bool write_one(const Field& field, void* ptr, PyObject* value) {
    switch (field.type_id_) {
        case ROS_TYPE_BOOLEAN:
            if (!PyBool_Check(value)) return error(field, "expected a boolean");
            as<bool>(ptr) = value == Py_True;
            return true;
        case ROS_TYPE_INT8: return integer<int8_t>(field, ptr, value);
        case ROS_TYPE_INT16: return integer<int16_t>(field, ptr, value);
        case ROS_TYPE_INT32: return integer<int32_t>(field, ptr, value);
        case ROS_TYPE_INT64: return integer<int64_t>(field, ptr, value);
        case ROS_TYPE_UINT8: return integer<uint8_t>(field, ptr, value);
        case ROS_TYPE_UINT16: return integer<uint16_t>(field, ptr, value);
        case ROS_TYPE_UINT32: return integer<uint32_t>(field, ptr, value);
        case ROS_TYPE_UINT64: return integer<uint64_t>(field, ptr, value);
        case ROS_TYPE_FLOAT: return real<float>(field, ptr, value);
        case ROS_TYPE_DOUBLE: return real<double>(field, ptr, value);
        case ROS_TYPE_LONG_DOUBLE: return real<long double>(field, ptr, value);
        case ROS_TYPE_CHAR:
        case ROS_TYPE_OCTET:
        case ROS_TYPE_WCHAR: {
            const bool wide = field.type_id_ == ROS_TYPE_WCHAR;
            if (PyLong_CheckExact(value))
                return wide ? integer<char16_t>(field, ptr, value)
                            : integer<unsigned char>(field, ptr, value);
            if (!wide && PyBytes_CheckExact(value) && PyBytes_GET_SIZE(value) == 1) {
                as<unsigned char>(ptr) = static_cast<unsigned char>(PyBytes_AS_STRING(value)[0]);
                return true;
            }
            if (!PyUnicode_CheckExact(value) || PyUnicode_GET_LENGTH(value) != 1)
                return error(field, "expected a single character");
            auto c = PyUnicode_ReadChar(value, 0);
            if (c > (wide ? 65535u : 255u)) return error(field, "character out of range");
            if (wide) as<char16_t>(ptr) = static_cast<char16_t>(c);
            else as<unsigned char>(ptr) = static_cast<unsigned char>(c);
            return true;
        }
        case ROS_TYPE_STRING: {
            if (!PyUnicode_CheckExact(value)) return error(field, "expected a string");
            Py_ssize_t n;
            const char* text = PyUnicode_AsUTF8AndSize(value, &n);
            if (!text) return false;
            if (field.string_upper_bound_ && static_cast<size_t>(n) > field.string_upper_bound_)
                return error(field, "string too long");
            as<std::string>(ptr).assign(text, n);
            return true;
        }
        case ROS_TYPE_WSTRING: {
            if (!PyUnicode_CheckExact(value)) return error(field, "expected a string");
            Ref bytes(PyUnicode_AsEncodedString(value, PY_BIG_ENDIAN ? "utf-16-be" : "utf-16-le",
                                                "strict"));
            if (!bytes) return false;
            size_t n = PyBytes_GET_SIZE(bytes.get()) / sizeof(char16_t);
            if (field.string_upper_bound_ && n > field.string_upper_bound_)
                return error(field, "wide string too long");
            auto& text = as<std::u16string>(ptr);
            text.resize(n);
            std::memcpy(text.data(), PyBytes_AS_STRING(bytes.get()), n * sizeof(char16_t));
            return true;
        }
        case ROS_TYPE_MESSAGE: {
            auto* type = nested(field);
            return type && write_fields(*type, ptr, value);
        }
        default: return error(field, "unsupported type");
    }
}

inline bool valid_size(const Field& field, size_t n) {
    if (field.is_upper_bound_) return n <= field.array_size_;
    return !field.array_size_ || n == field.array_size_;
}

// Older introspection SDKs lack copy hooks for non-addressable elements.
// Never assume a particular sequence layout when the generated accessor is absent.
template<class T, class = void>
struct CopyHooks {
    static constexpr bool available = false;
};
template<class T>
struct CopyHooks<T, std::void_t<decltype(T::fetch_function), decltype(T::assign_function)>> {
    static constexpr bool available = true;
};

template<class T>
inline PyObject* read_array(const T& field, const void* ptr) {
    if (!field.size_function) {
        error(field, "missing sequence size function");
        return nullptr;
    }
    const auto n = field.size_function(ptr);
    if (n > static_cast<size_t>(PY_SSIZE_T_MAX) || !valid_size(field, n)) {
        error(field, "invalid sequence length");
        return nullptr;
    }
    Ref values(PyList_New(static_cast<Py_ssize_t>(n)));
    if (!values) return nullptr;
    for (size_t i = 0; i < n; ++i) {
        // vector<bool> has no addressable element. Use the generated copy hook.
        bool flag;
        const void* item = field.get_const_function ? field.get_const_function(ptr, i) : nullptr;
        if constexpr (CopyHooks<T>::available) {
            if (!item && field.type_id_ == ROS_TYPE_BOOLEAN && field.fetch_function) {
                field.fetch_function(ptr, i, &flag);
                item = &flag;
            }
        }
        if (!item) {
            error(field, "missing sequence reader");
            return nullptr;
        }
        auto* obj = read_one(field, item);
        if (!obj) return nullptr;
        PyList_SET_ITEM(values.get(), i, obj);
    }
    return values.release();
}

inline bool size_array(const Field& field, void* ptr, size_t n) {
    if (!valid_size(field, n)) return error(field, "invalid sequence length");
    if (!field.array_size_ || field.is_upper_bound_) {
        if (!field.resize_function) return error(field, "missing sequence resize function");
        field.resize_function(ptr, n);
    }
    if (!field.size_function || field.size_function(ptr) != n)
        return error(field, "failed to size sequence");
    return true;
}

template<class T>
inline bool write_array(const T& field, void* ptr, PyObject* values) {
    if (!PyList_CheckExact(values) && !PyTuple_CheckExact(values))
        return error(field, "expected a list or tuple");
    const auto n = static_cast<size_t>(PySequence_Fast_GET_SIZE(values));
    if (!size_array(field, ptr, n)) return false;
    for (size_t i = 0; i < n; ++i) {
        auto* value = PySequence_Fast_GET_ITEM(values, i);
        void* item = field.get_function ? field.get_function(ptr, i) : nullptr;
        if (item) {
            if (!write_one(field, item, value)) return false;
        } else if constexpr (CopyHooks<T>::available) {
            if (field.type_id_ != ROS_TYPE_BOOLEAN || !field.assign_function)
                return error(field, "missing sequence writer");
            bool flag;
            if (!write_one(field, &flag, value)) return false;
            field.assign_function(ptr, i, &flag);
        } else return error(field, "missing sequence writer");
    }
    return true;
}

inline const Field* member(const Members& members, PyObject* key) {
    for (size_t i = 0; i < members.member_count_; ++i)
        if (PyUnicode_CompareWithASCIIString(key, members.members_[i].name_) == 0)
            return &members.members_[i];
    return nullptr;
}
}  // namespace field_detail

inline PyObject* read_fields(const Members& members, const void* data) {
    field_detail::Ref result(PyDict_New());
    if (!result) return nullptr;
    for (size_t i = 0; i < members.member_count_; ++i) {
        const auto& field = members.members_[i];
        auto* ptr = static_cast<const unsigned char*>(data) + field.offset_;
        field_detail::Ref value(field.is_array_ ? field_detail::read_array(field, ptr)
                                                : field_detail::read_one(field, ptr));
        if (!value || PyDict_SetItemString(result.get(), field.name_, value.get()) < 0)
            return nullptr;
    }
    return result.release();
}

inline bool write_fields(const Members& members, void* data, PyObject* dict) {
    if (!PyDict_CheckExact(dict) && !PyODict_CheckExact(dict)) {
        PyErr_Format(PyExc_TypeError, "ROS %s: expected a dictionary", members.message_name_);
        return false;
    }
    // Iterate only supplied keys. Omitted fields keep their generated defaults.
    Py_ssize_t pos = 0;
    PyObject *key, *value;
    while (PyDict_Next(dict, &pos, &key, &value)) {
        if (!PyUnicode_CheckExact(key)) {
            PyErr_SetString(PyExc_TypeError, "ROS field names must be strings");
            return false;
        }
        const auto* match = field_detail::member(members, key);
        if (!match) {
            PyErr_Format(PyExc_ValueError, "ROS %s: unknown field %U", members.message_name_, key);
            return false;
        }
        const auto& field = *match;
        auto* ptr = static_cast<unsigned char*>(data) + field.offset_;
        if (field.is_array_ ? !field_detail::write_array(field, ptr, value)
                            : !field_detail::write_one(field, ptr, value)) return false;
    }
    return true;
}
}  // namespace omo_ros
