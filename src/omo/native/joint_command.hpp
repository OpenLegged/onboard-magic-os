#pragma once
#include "python_compat.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <utility>

namespace omo_joint {
struct Release { void operator()(PyObject* obj) const { Py_DECREF(obj); } };
using Ref = std::unique_ptr<PyObject, Release>;

inline bool tuple(PyObject* obj, Py_ssize_t length) {
    return obj && PyTuple_CheckExact(obj) && PyTuple_GET_SIZE(obj) == length;
}

// Paths are validated and split when CommandEncoder binds a project.
inline Ref read_path(PyObject* root, PyObject* path) {
    if (!PyTuple_CheckExact(path) || !PyTuple_GET_SIZE(path)) return {};
    Ref value(Py_NewRef(root));
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(path); ++i) {
        auto* key = PyTuple_GET_ITEM(path, i);
        // rosidl_runtime_py can return OrderedDict for generic messages.
        if (!PyUnicode_CheckExact(key) ||
            !(PyDict_CheckExact(value.get()) || PyODict_CheckExact(value.get()))) return {};
        value.reset(Py_XNewRef(PyDict_GetItemWithError(value.get(), key)));
        if (!value) return {};
    }
    return value;
}

inline bool number(PyObject* obj, double& result) {
    if (PyFloat_CheckExact(obj)) result = PyFloat_AS_DOUBLE(obj);
    else if (PyLong_CheckExact(obj)) {
        // Don't round integer bounds before comparing tau_min and tau_max.
        int overflow;
        auto n = PyLong_AsLongLongAndOverflow(obj, &overflow);
        if (overflow || n < -(1LL << 53) || n > (1LL << 53)) return false;
        result = static_cast<double>(n);
    } else return false;
    return std::isfinite(result);
}

// The target tuple describes available controller attributes. Each binding
// selects its own wire fields, regardless of what the other bindings use.
enum Field { Effort, Position, Velocity, Kp, Kd, Name };
constexpr const char* keys[] = {"effort", "position", "velocity", "kp", "kd", "name"};

inline int available_fields(PyObject* attrs) {
    if (!PyTuple_CheckExact(attrs)) return 0;
    switch (PyTuple_GET_SIZE(attrs)) {
        case 1: return 1;  // Effort
        case 7: return 5;  // PositionPd
        default: return 0;
    }
}

struct Columns {
    // A zero factor means the field is absent. Explicit factors are positive.
    std::array<double, 6> scale{};
    std::array<Field, 6> order{};

    bool add(Py_ssize_t slot, Field field, PyObject* factor) {
        if (scale[field]) return false;
        order[slot] = field;
        if (field == Name || field == Effort) scale[field] = 1.;
        else if (!factor || !number(factor, scale[field]) || scale[field] <= 0) return false;
        return true;
    }

    bool bind(PyObject* paths, PyObject* factors, PyObject* keys_tuple, int available) {
        if (!available || !PyTuple_CheckExact(paths) || !PyTuple_CheckExact(factors)) return false;
        const auto width = PyTuple_GET_SIZE(paths);
        if (width < 1 || width > available + 1 || !tuple(keys_tuple, width)) return false;
        Py_ssize_t next = 0;
        for (Py_ssize_t i = 0; i < width; ++i) {
            auto* value = PyTuple_GET_ITEM(keys_tuple, i);
            if (!PyUnicode_CheckExact(value)) return false;
            int key = 0;
            while (key <= Name && PyUnicode_CompareWithASCIIString(value, keys[key]) != 0) ++key;
            if (key != Name && key >= available) return false;
            PyObject* factor = nullptr;
            if (key != Name && key != Effort) {
                if (next == PyTuple_GET_SIZE(factors)) return false;
                factor = PyTuple_GET_ITEM(factors, next++);
            }
            if (!add(i, static_cast<Field>(key), factor)) return false;
        }
        return (width > 1 || !scale[Name]) && next == PyTuple_GET_SIZE(factors);
    }
};

struct Row {
    PyObject* name;  // borrowed from the mapping for the duration of write()
    std::array<double, 5> values;
    Ref integer_effort;
};

template<bool supervised>
inline bool convert(PyObject* mapping, PyObject* target, PyObject* attrs, const Columns& columns,
                    bool feedforward, Row& out) {
    const auto& scale = columns.scale;
    double sign, zero;
    auto* direction = PyTuple_GET_ITEM(mapping, 2);
    if (!number(direction, sign) || !number(PyTuple_GET_ITEM(mapping, 3), zero)) return false;
    if constexpr (!supervised) {
        if (sign != 1 && sign != -1) return false;
    }
    double v[7]{};
    const auto n = PyTuple_GET_SIZE(attrs);
    constexpr Py_ssize_t tau = 4;  // PositionPd: q_des, dq_des, kp, kd, tau_ff, tau_min, tau_max
    // A supervised frame has already passed the gain and torque limits.
    // Read only fields sent to the driver, including tau_ff only when used.
    const auto used = supervised && n != 1 ? tau + int(feedforward && scale[Effort]) : n;
    for (Py_ssize_t i = 0; i < used; ++i) {
        // q_des, dq_des, kp, kd appear in field order starting at Position.
        if (supervised && n != 1 && i < tau && !scale[Position + i]) continue;
        auto* attr = PyTuple_GET_ITEM(attrs, i);
        if (!PyUnicode_CheckExact(attr)) return false;
        Ref field(PyObject_GetAttr(target, attr));
        if (!field || !number(field.get(), v[i])) return false;
        // Sensor-coordinate calibration has integer direction +1. Preserve
        // integer feedforward values exactly like Python's 1 * tau_ff.
        if (!supervised && i == tau && feedforward && scale[Effort] && PyLong_CheckExact(direction) &&
            PyLong_CheckExact(field.get()) && sign == 1) out.integer_effort = std::move(field);
    }
    out.name = PyTuple_GET_ITEM(mapping, 0);
    if (n == 1) {
        out.values[0] = sign * v[0];
        return true;
    }
    if constexpr (!supervised) {
        if (v[2] < 0 || v[3] < 0 || v[5] > v[6]) return false;
    }
    out.values = {feedforward ? sign * v[tau] : 0.,
                  scale[Position] ? (sign * v[0] + zero) / scale[Position] : 0.,
                  scale[Velocity] ? sign * v[1] / scale[Velocity] : 0.,
                  v[2] * scale[Kp], v[3] * scale[Kd]};
    for (double value : out.values) if (!std::isfinite(value)) return false;
    return true;
}

// One conversion for both dictionary output and the ROS message buffer.
// The destination is consumed only after the complete traversal succeeds.
template<bool supervised, class Destination>
bool assemble(PyObject* plan, PyObject* by_name, PyObject* targets, PyObject* state, Destination& out) {
    if (!tuple(plan, 9) || !PyDict_CheckExact(by_name) || !PyDict_CheckExact(targets)) return false;
    auto* source = PyTuple_GET_ITEM(plan, 0);
    auto* name = PyTuple_GET_ITEM(plan, 1);
    auto* items = PyTuple_GET_ITEM(plan, 2);
    auto* paths = PyTuple_GET_ITEM(plan, 3);
    auto* factors = PyTuple_GET_ITEM(plan, 4);
    auto* feedforward = PyTuple_GET_ITEM(plan, 5);
    auto* type = PyTuple_GET_ITEM(plan, 6);
    auto* attrs = PyTuple_GET_ITEM(plan, 7);
    auto* selected = PyTuple_GET_ITEM(plan, 8);
    Columns columns;
    if (!PyBool_Check(feedforward) || !columns.bind(paths, factors, selected, available_fields(attrs))) return false;

    auto list = read_path(state, source == Py_None ? name : source);
    if (!list || !PyList_CheckExact(list.get())) return false;
    Ref order(PyList_AsTuple(list.get()));
    if (!order) return false;
    const auto count = PyTuple_GET_SIZE(order.get());
    if (count != PyDict_Size(by_name) || count != PyDict_Size(targets)) return false;

    Ref seen(PySet_New(nullptr));
    if (!seen || !out.begin(items, paths, count, columns)) return false;
    for (Py_ssize_t i = 0; i < count; ++i) {
        auto* entry = PyTuple_GET_ITEM(order.get(), i);
        auto label = source == Py_None ? Ref(Py_NewRef(entry)) : read_path(entry, name);
        if (!label || !PyUnicode_CheckExact(label.get()) ||
            PySet_Add(seen.get(), label.get()) < 0 || PySet_Size(seen.get()) != i + 1) return false;
        Ref mapping(Py_XNewRef(PyDict_GetItemWithError(by_name, label.get())));
        if (!tuple(mapping.get(), 4)) return false;
        auto* key = PyTuple_GET_ITEM(mapping.get(), 1);
        if (!PyUnicode_CheckExact(key)) return false;
        Ref target(Py_XNewRef(PyDict_GetItemWithError(targets, key)));
        if (!target || reinterpret_cast<PyObject*>(Py_TYPE(target.get())) != type) return false;
        Row row;
        if (!convert<supervised>(mapping.get(), target.get(), attrs, columns, feedforward == Py_True, row)
            || !out.write(i, row, columns)) return false;
    }
    return true;
}
}  // namespace omo_joint
