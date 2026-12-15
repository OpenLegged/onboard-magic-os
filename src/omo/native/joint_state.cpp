// Map a complete ROS joint snapshot into the project's canonical joint order.
// Unsupported containers or invalid snapshots go back to Python for diagnostics.
#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"
#include <cmath>
#include <memory>
#include <unordered_map>
#include <vector>

namespace {
struct Decref {
    void operator()(PyObject* obj) const { Py_DECREF(obj); }
};
using Ref = std::unique_ptr<PyObject, Decref>;

// rosidl_runtime_py returns OrderedDict. Restrict keys to exact strings so
// lookup cannot invoke a user-defined comparison while holding borrowed refs.
bool mapping(PyObject* obj) {
    if (!obj || !(PyDict_CheckExact(obj) || PyODict_CheckExact(obj))) return false;
    Py_ssize_t pos = 0;
    PyObject* key;
    while (PyDict_Next(obj, &pos, &key, nullptr))
        if (!PyUnicode_CheckExact(key)) return false;
    return true;
}

// Compile each dotted field once per snapshot, including nested item fields.
struct Path {
    std::vector<Ref> keys;
    bool read(PyObject* path) {
        if (!path || !PyUnicode_CheckExact(path) || !PyUnicode_GET_LENGTH(path)) return false;
        const auto length = PyUnicode_GET_LENGTH(path);
        Py_ssize_t start = 0;
        for (;;) {
            auto dot = PyUnicode_FindChar(path, '.', start, length, 1);
            if (dot == -2) return false;
            Ref part(PyUnicode_Substring(path, start, dot < 0 ? length : dot));
            if (!part) return false;
            keys.emplace_back(std::move(part));
            if (dot < 0) return true;
            start = dot + 1;
        }
    }
    PyObject* get(PyObject* data) const {
        for (const auto& key : keys) {
            if (!mapping(data)) return nullptr;
            data = PyDict_GetItemWithError(data, key.get());
        }
        return data;
    }
};

bool number(PyObject* value, double& out) {
    if (!value) return false;
    if (PyFloat_CheckExact(value)) out = PyFloat_AS_DOUBLE(value);
    else if (PyLong_CheckExact(value)) {
        out = PyLong_AsDouble(value);
        if (out == -1.0 && PyErr_Occurred()) {
            if (PyErr_ExceptionMatches(PyExc_OverflowError)) PyErr_Clear();
            return false;
        }
    } else return false;
    return std::isfinite(out);
}

bool equals(PyObject* value, const char* text) {
    return value && PyUnicode_CheckExact(value) && PyUnicode_CompareWithASCIIString(value, text) == 0;
}

bool scale(PyObject* unit, const char* radians, const char* degrees, double& factor) {
    if (equals(unit, radians)) factor = 1.0;
    else if (equals(unit, degrees)) factor = 3.14159265358979323846 / 180.0;
    else return false;
    return true;
}

struct Hash {
    size_t operator()(PyObject* name) const { return static_cast<size_t>(PyObject_Hash(name)); }
};
struct Equal {
    bool operator()(PyObject* a, PyObject* b) const { return PyUnicode_Compare(a, b) == 0; }
};
struct Values {
    double q, dq, effort;
};
struct Joint {
    Ref name;
    Values values;
};

bool snapshot(PyObject* msg, PyObject* spec, PyObject* layout, PyObject* calibration,
              bool raw, std::vector<Joint>& result) {
    if (!mapping(spec) || !mapping(layout) || (!raw && !mapping(calibration))) return false;
    auto* fields = PyDict_GetItemString(spec, "fields");
    auto* units = PyDict_GetItemString(spec, "units");
    auto* order = PyDict_GetItemString(layout, "canonical_order");
    auto* vendors = PyDict_GetItemString(layout, "vendor_map");
    if (!mapping(fields) || !mapping(units) || !mapping(vendors) ||
        !order || !PyList_CheckExact(order)) return false;
    const auto size = PyList_GET_SIZE(order);
    if (size != PyDict_Size(vendors)) return false;

    double angle, speed;
    if (!scale(PyDict_GetItemString(units, "position"), "rad", "deg", angle) ||
        !scale(PyDict_GetItemString(units, "velocity"), "rad/s", "deg/s", speed) ||
        !equals(PyDict_GetItemString(units, "effort"), "Nm")) return false;

    auto* items = PyDict_GetItemString(fields, "items");
    PyObject* rows = nullptr;
    if (items) {
        Path path;
        if (!path.read(items)) return false;
        rows = path.get(msg);
        if (!rows || !PyList_CheckExact(rows) || PyList_GET_SIZE(rows) != size) return false;
    }
    const char* names[] = {"name", "position", "velocity", "effort"};
    Path paths[4];
    PyObject* columns[4]{};
    for (int i = 0; i < 4; ++i) {
        if (!paths[i].read(PyDict_GetItemString(fields, names[i]))) return false;
        if (!rows) {
            columns[i] = paths[i].get(msg);
            if (!columns[i] || !PyList_CheckExact(columns[i]) ||
                PyList_GET_SIZE(columns[i]) != size) return false;
        }
    }

    std::unordered_map<PyObject*, Values, Hash, Equal> by_name;
    by_name.reserve(size);
    for (Py_ssize_t i = 0; i < size; ++i) {
        auto value = [&](int j) {
            return rows ? paths[j].get(PyList_GET_ITEM(rows, i)) : PyList_GET_ITEM(columns[j], i);
        };
        auto* vendor = value(0);
        Values v;
        if (!vendor || !PyUnicode_CheckExact(vendor) ||
            !number(value(1), v.q) || !number(value(2), v.dq) || !number(value(3), v.effort) ||
            !by_name.emplace(vendor, v).second) return false;
    }

    result.reserve(size);
    for (Py_ssize_t i = 0; i < size; ++i) {
        auto* name = PyList_GET_ITEM(order, i);
        if (!name || !PyUnicode_CheckExact(name)) return false;
        auto* vendor = PyDict_GetItemWithError(vendors, name);
        if (!vendor || !PyUnicode_CheckExact(vendor)) return false;
        auto row = by_name.find(vendor);
        if (row == by_name.end()) return false;
        auto v = row->second;
        by_name.erase(row);
        v.q *= angle;
        if (!raw) {
            auto* correction = PyDict_GetItemWithError(calibration, name);
            double sign, zero;
            if (!mapping(correction) ||
                !number(PyDict_GetItemString(correction, "direction"), sign) ||
                !number(PyDict_GetItemString(correction, "zero_rad"), zero) ||
                (sign != -1 && sign != 1)) return false;
            v.q = sign * (v.q - zero);
            if (!std::isfinite(v.q)) return false;
            v.dq *= sign;
            v.effort *= sign;
        }
        v.dq *= speed;
        result.push_back({Ref(Py_NewRef(name)), v});
    }
    return true;
}

PyObject* joint_state(PyObject*, PyObject* args) {
    PyObject *msg, *spec, *layout, *calibration, *raw, *sample;
    if (!PyArg_UnpackTuple(args, "joint_state", 6, 6, &msg, &spec, &layout, &calibration,
                           &raw, &sample)) return nullptr;
    std::vector<Joint> joints;
    try {
        if (!PyBool_Check(raw) || !snapshot(msg, spec, layout, calibration, raw == Py_True, joints))
            return PyErr_Occurred() ? nullptr : Py_NewRef(Py_NotImplemented);
    } catch (const std::bad_alloc&) {
        return PyErr_NoMemory();
    }
    // Never hold borrowed row references across allocations or Python calls.
    Ref result(PyTuple_New(static_cast<Py_ssize_t>(joints.size())));
    if (!result) return nullptr;
    Py_ssize_t i = 0;
    for (const auto& joint : joints) {
        const auto& v = joint.values;
        auto* item = PyObject_CallFunction(sample, "Oddd", joint.name.get(), v.q, v.dq, v.effort);
        if (!item) return nullptr;
        PyTuple_SET_ITEM(result.get(), i, item);
        ++i;
    }
    return result.release();
}
}  // namespace

PyMethodDef joint_state_methods[] = {
    {"joint_state", joint_state, METH_VARARGS, "Map ROS joint readings to canonical JointSamples."},
    {nullptr, nullptr, 0, nullptr}
};
