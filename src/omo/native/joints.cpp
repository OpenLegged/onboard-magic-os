#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <cmath>
#include <memory>
#include <utility>

namespace {
struct Release { void operator()(PyObject* obj) const { Py_DECREF(obj); } };
using Ref = std::unique_ptr<PyObject, Release>;

bool tuple(PyObject* obj, Py_ssize_t length) {
    return obj && PyTuple_CheckExact(obj) && PyTuple_GET_SIZE(obj) == length;
}

// Paths are validated and split when CommandEncoder binds a project.
Ref read_path(PyObject* root, PyObject* path) {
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

bool put(PyObject* dest, PyObject* path, PyObject* value) {
    if (!PyTuple_CheckExact(path)) return false;
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(path); ++i) {
        auto* key = PyTuple_GET_ITEM(path, i);
        if (!PyUnicode_CheckExact(key) || !PyDict_CheckExact(dest)) return false;
        if (i + 1 == PyTuple_GET_SIZE(path)) return PyDict_SetItem(dest, key, value) == 0;
        auto* child = PyDict_GetItemWithError(dest, key);
        if (!child) {
            if (PyErr_Occurred()) return false;
            Ref fresh(PyDict_New());
            if (!fresh || PyDict_SetItem(dest, key, fresh.get()) < 0) return false;
            child = fresh.get();
        }
        dest = child;
    }
    return false;
}

bool number(PyObject* obj, double& result) {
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
bool convert(PyObject* mapping, PyObject* target, PyObject* attrs, const double* scale,
             bool feedforward, Ref* out) {
    double sign, zero;
    auto* direction = PyTuple_GET_ITEM(mapping, 2);
    if (!number(direction, sign) || (sign != 1 && sign != -1) ||
        !number(PyTuple_GET_ITEM(mapping, 3), zero)) return false;
    double v[7];
    const auto n = PyTuple_GET_SIZE(attrs);
    for (Py_ssize_t i = 0; i < n; ++i) {
        auto* attr = PyTuple_GET_ITEM(attrs, i);
        if (!PyUnicode_CheckExact(attr)) return false;
        Ref field(PyObject_GetAttr(target, attr));
        if (!field || !number(field.get(), v[i])) return false;
        // Sensor-coordinate calibration has integer direction +1. Preserve
        // integer feedforward values exactly like Python's 1 * tau_ff.
        if (n == 7 && i == 4 && feedforward && PyLong_CheckExact(direction) &&
            PyLong_CheckExact(field.get()) && sign == 1) out[1] = std::move(field);
    }
    out[0].reset(Py_NewRef(PyTuple_GET_ITEM(mapping, 0)));
    if (n == 1) {
        out[1].reset(PyFloat_FromDouble(sign * v[0]));
        return bool(out[1]);
    }
    const auto& [q, dq, kp, kd, tau, lo, hi] = v;
    if (kp < 0 || kd < 0 || lo > hi) return false;
    double values[] = {feedforward ? sign * tau : 0.0, (sign * q + zero) / scale[0],
                       sign * dq / scale[1], kp * scale[2], kd * scale[3]};
    for (int j = 0; j < 5; ++j) {
        if (!std::isfinite(values[j])) return false;
        if (!out[j + 1]) out[j + 1].reset(PyFloat_FromDouble(values[j]));
        if (!out[j + 1]) return false;
    }
    return true;
}

// Only return complete frames. Unsupported layouts, subclasses and invalid
// values go through the portable encoder for its precise error messages.
Ref assemble(PyObject* plan, PyObject* by_name, PyObject* targets, PyObject* state) {
    if (!tuple(plan, 8) || !PyDict_CheckExact(by_name) || !PyDict_CheckExact(targets)) return {};
    auto* source = PyTuple_GET_ITEM(plan, 0);
    auto* name = PyTuple_GET_ITEM(plan, 1);
    auto* items = PyTuple_GET_ITEM(plan, 2);
    auto* paths = PyTuple_GET_ITEM(plan, 3);
    auto* factors = PyTuple_GET_ITEM(plan, 4);
    auto* feedforward = PyTuple_GET_ITEM(plan, 5);
    auto* type = PyTuple_GET_ITEM(plan, 6);
    auto* attrs = PyTuple_GET_ITEM(plan, 7);
    if ((!tuple(paths, 2) && !tuple(paths, 6)) || !PyBool_Check(feedforward)) return {};
    const auto width = PyTuple_GET_SIZE(paths);
    if (!tuple(factors, width - 2) || !tuple(attrs, width == 6 ? 7 : 1)) return {};
    double scale[4];
    for (int j = 0; j < width - 2; ++j) {
        if (!number(PyTuple_GET_ITEM(factors, j), scale[j]) || scale[j] <= 0) return {};
    }

    auto list = read_path(state, source == Py_None ? name : source);
    if (!list || !PyList_CheckExact(list.get())) return {};
    Ref order(PyList_AsTuple(list.get()));
    if (!order) return {};
    const auto count = PyTuple_GET_SIZE(order.get());
    if (count != PyDict_Size(by_name) || count != PyDict_Size(targets)) return {};

    Ref result(PyDict_New()), seen(PySet_New(nullptr)), rows, arrays[6];
    if (!result || !seen) return {};
    if (items != Py_None) {
        rows.reset(PyList_New(count));
        if (!rows) return {};
    } else {
        for (int j = 0; j < width; ++j) {
            arrays[j].reset(PyList_New(count));
            if (!arrays[j]) return {};
        }
    }
    for (Py_ssize_t i = 0; i < count; ++i) {
        auto* entry = PyTuple_GET_ITEM(order.get(), i);
        auto label = source == Py_None ? Ref(Py_NewRef(entry)) : read_path(entry, name);
        if (!label || !PyUnicode_CheckExact(label.get()) ||
            PySet_Add(seen.get(), label.get()) < 0 || PySet_Size(seen.get()) != i + 1) return {};
        Ref mapping(Py_XNewRef(PyDict_GetItemWithError(by_name, label.get())));
        if (!tuple(mapping.get(), 4)) return {};
        auto* key = PyTuple_GET_ITEM(mapping.get(), 1);
        if (!PyUnicode_CheckExact(key)) return {};
        Ref target(Py_XNewRef(PyDict_GetItemWithError(targets, key)));
        if (!target || reinterpret_cast<PyObject*>(Py_TYPE(target.get())) != type) return {};
        Ref values[6];
        if (!convert(mapping.get(), target.get(), attrs, scale, feedforward == Py_True, values)) return {};
        if (rows) {
            Ref row(PyDict_New());
            if (!row) return {};
            for (int j = 0; j < width; ++j) {
                if (!put(row.get(), PyTuple_GET_ITEM(paths, j), values[j].get())) return {};
            }
            PyList_SET_ITEM(rows.get(), i, row.release());
        } else {
            for (int j = 0; j < width; ++j) PyList_SET_ITEM(arrays[j].get(), i, values[j].release());
        }
    }
    if (rows) {
        if (!put(result.get(), items, rows.get())) return {};
    } else {
        for (int j = 0; j < width; ++j) {
            if (!put(result.get(), PyTuple_GET_ITEM(paths, j), arrays[j].get())) return {};
        }
    }
    return result;
}

PyObject* joint_command(PyObject*, PyObject* args) {
    PyObject *plan, *by_name, *targets, *state;
    if (!PyArg_UnpackTuple(args, "joint_command", 4, 4, &plan, &by_name, &targets, &state)) return nullptr;
    auto result = assemble(plan, by_name, targets, state);
    if (!result && !PyErr_Occurred()) Py_RETURN_NOTIMPLEMENTED;
    return result.release();
}
}  // namespace

PyMethodDef joint_methods[] = {
    {"joint_command", joint_command, METH_VARARGS, "Map ordered device joints to ROS command fields."},
    {nullptr, nullptr, 0, nullptr}
};
