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

// Output columns: name, effort, then (for position PD) position, velocity, kp, kd.
struct Row {
    PyObject* name;  // borrowed from the mapping for the duration of write()
    std::array<double, 5> values;
    Ref integer_effort;
};

template<bool supervised>
inline bool convert(PyObject* mapping, PyObject* target, PyObject* attrs, const double* scale,
                    bool feedforward, Row& out) {
    double sign, zero;
    auto* direction = PyTuple_GET_ITEM(mapping, 2);
    if (!number(direction, sign) || !number(PyTuple_GET_ITEM(mapping, 3), zero)) return false;
    if constexpr (!supervised) {
        if (sign != 1 && sign != -1) return false;
    }
    double v[7];
    const auto n = PyTuple_GET_SIZE(attrs);
    // A supervised PD frame has already passed the gain and torque limits.
    // Read only fields sent to the driver, including tau_ff only when used.
    const auto used = supervised && n == 7 ? (feedforward ? 5 : 4) : n;
    for (Py_ssize_t i = 0; i < used; ++i) {
        auto* attr = PyTuple_GET_ITEM(attrs, i);
        if (!PyUnicode_CheckExact(attr)) return false;
        Ref field(PyObject_GetAttr(target, attr));
        if (!field || !number(field.get(), v[i])) return false;
        // Sensor-coordinate calibration has integer direction +1. Preserve
        // integer feedforward values exactly like Python's 1 * tau_ff.
        if (!supervised && n == 7 && i == 4 && feedforward && PyLong_CheckExact(direction) &&
            PyLong_CheckExact(field.get()) && sign == 1) out.integer_effort = std::move(field);
    }
    out.name = PyTuple_GET_ITEM(mapping, 0);
    if (n == 1) {
        out.values[0] = sign * v[0];
        return true;
    }
    const auto& [q, dq, kp, kd, tau, lo, hi] = v;
    if constexpr (!supervised) {
        if (kp < 0 || kd < 0 || lo > hi) return false;
    }
    out.values = {feedforward ? sign * tau : 0.0, (sign * q + zero) / scale[0],
                  sign * dq / scale[1], kp * scale[2], kd * scale[3]};
    for (double value : out.values) if (!std::isfinite(value)) return false;
    return true;
}

// One conversion for both dictionary output and the ROS message buffer.
// The destination is consumed only after the complete traversal succeeds.
template<bool supervised, class Destination>
bool assemble(PyObject* plan, PyObject* by_name, PyObject* targets, PyObject* state, Destination& out) {
    if (!tuple(plan, 8) || !PyDict_CheckExact(by_name) || !PyDict_CheckExact(targets)) return false;
    auto* source = PyTuple_GET_ITEM(plan, 0);
    auto* name = PyTuple_GET_ITEM(plan, 1);
    auto* items = PyTuple_GET_ITEM(plan, 2);
    auto* paths = PyTuple_GET_ITEM(plan, 3);
    auto* factors = PyTuple_GET_ITEM(plan, 4);
    auto* feedforward = PyTuple_GET_ITEM(plan, 5);
    auto* type = PyTuple_GET_ITEM(plan, 6);
    auto* attrs = PyTuple_GET_ITEM(plan, 7);
    if ((!tuple(paths, 2) && !tuple(paths, 6)) || !PyBool_Check(feedforward)) return false;
    const auto width = PyTuple_GET_SIZE(paths);
    if (!tuple(factors, width - 2) || !tuple(attrs, width == 6 ? 7 : 1)) return false;
    double scale[4];
    for (int j = 0; j < width - 2; ++j) {
        if (!number(PyTuple_GET_ITEM(factors, j), scale[j]) || scale[j] <= 0) return false;
    }

    auto list = read_path(state, source == Py_None ? name : source);
    if (!list || !PyList_CheckExact(list.get())) return false;
    Ref order(PyList_AsTuple(list.get()));
    if (!order) return false;
    const auto count = PyTuple_GET_SIZE(order.get());
    if (count != PyDict_Size(by_name) || count != PyDict_Size(targets)) return false;

    Ref seen(PySet_New(nullptr));
    if (!seen || !out.begin(items, paths, count)) return false;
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
        if (!convert<supervised>(mapping.get(), target.get(), attrs, scale, feedforward == Py_True, row)
            || !out.write(i, row)) return false;
    }
    return true;
}
}  // namespace omo_joint
