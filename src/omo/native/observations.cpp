// Live graph data is mutable. Validate the frozen transform inputs by
// identity, including list elements (0.0 and -0.0 compare equal in Python).
#include "python_compat.hpp"
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>

namespace {
bool matches(PyObject* mapping, PyObject* expected) {
    if (!PyDict_CheckExact(mapping) || !PyTuple_CheckExact(expected) ||
        PyDict_Size(mapping) != PyTuple_GET_SIZE(expected)) return false;
    Py_ssize_t pos = 0, index = 0;
    PyObject *key, *value;
    while (PyDict_Next(mapping, &pos, &key, &value)) {
        PyObject* item = PyTuple_GET_ITEM(expected, index++);
        if (!item || !PyTuple_CheckExact(item) || PyTuple_GET_SIZE(item) != 2 ||
            PyTuple_GET_ITEM(item, 0) != key) return false;
        PyObject* saved = PyTuple_GET_ITEM(item, 1);
        if (saved == value) continue;
        if (!saved || !PyList_CheckExact(value) || !PyTuple_CheckExact(saved) ||
            PyList_GET_SIZE(value) != PyTuple_GET_SIZE(saved)) return false;
        for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(saved); ++i) {
            if (PyList_GET_ITEM(value, i) != PyTuple_GET_ITEM(saved, i)) return false;
        }
    }
    return true;
}

PyObject* unchanged(PyObject*, PyObject* args) {
    PyObject *binding, *saved, *config, *fields;
    if (!PyArg_UnpackTuple(args, "observation_unchanged", 4, 4, &binding, &saved, &config, &fields))
        return nullptr;
    return PyBool_FromLong(matches(binding, saved) && matches(config, fields));
}

PyObject* finite_coordinates(PyObject*, PyObject* values) {
    if (!PyTuple_CheckExact(values)) Py_RETURN_NOTIMPLEMENTED;
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(values); ++i) {
        PyObject* item = PyTuple_GET_ITEM(values, i);
        if (!item || !PyFloat_CheckExact(item)) Py_RETURN_NOTIMPLEMENTED;
        if (!std::isfinite(PyFloat_AS_DOUBLE(item))) Py_RETURN_FALSE;
    }
    Py_RETURN_TRUE;
}

struct Decref {
    void operator()(PyObject* obj) const { Py_DECREF(obj); }
};
using Ref = std::unique_ptr<PyObject, Decref>;

struct Vector {
    Py_buffer b{};
    ~Vector() { if (b.obj) PyBuffer_Release(&b); }
    bool read(PyObject* obj, PyObject* array, char format) {
        const Py_ssize_t width = format == 'f' ? sizeof(float) : sizeof(double);
        if (reinterpret_cast<PyObject*>(Py_TYPE(obj)) != array) return false;
        if (PyObject_GetBuffer(obj, &b, PyBUF_STRIDES | PyBUF_FORMAT) < 0) {
            // Some ndarray dtypes have no PEP 3118 format. Let the normal
            // SDK reader convert or reject them using its own validation.
            if (PyErr_ExceptionMatches(PyExc_BufferError) || PyErr_ExceptionMatches(PyExc_TypeError) ||
                PyErr_ExceptionMatches(PyExc_ValueError)) PyErr_Clear();
            return false;
        }
        return b.buf && b.ndim == 1 && b.itemsize == width && b.len > 0 &&
            b.format && b.format[0] == format && !b.format[1] && !b.suboffsets &&
            b.shape && b.strides && b.strides[0] == width && b.len % width == 0 &&
            b.shape[0] == b.len / width && reinterpret_cast<uintptr_t>(b.buf) % width == 0;
    }
    Py_ssize_t size() const { return b.shape[0]; }
    double coord(Py_ssize_t i) const { return static_cast<const double*>(b.buf)[i]; }
    float* values() const { return static_cast<float*>(b.buf); }
};

// Keep each Float32 conversion in the SDK, including the one immediately
// before gravity projection. Exceptional conversions keep NumPy's errstate.
bool rounded(double x, float& y) {
    if (!(std::abs(x) <= std::numeric_limits<float>::max()) ||
        (x != 0 && std::abs(x) < std::numeric_limits<float>::min())) return false;
    y = static_cast<float>(x);
    return true;
}

bool transform(float* values, Py_ssize_t n, PyObject* params, bool multiply) {
    if (!PyTuple_CheckExact(params)) return false;
    const auto count = PyTuple_GET_SIZE(params);
    if (!count) return true;
    if (count != 1 && count != n) return false;
    for (Py_ssize_t i = 0; i < n; ++i) {
        PyObject* item = PyTuple_GET_ITEM(params, count == 1 ? 0 : i);
        if (!PyFloat_CheckExact(item)) return false;
        const double k = PyFloat_AS_DOUBLE(item);
        if (!rounded(multiply ? values[i] * k : values[i] - k, values[i])) return false;
    }
    return true;
}

// The measured orientation and body rates are independent of the simulator's
// free joint. Both sources round to float32 before projecting gravity.
bool imu_slice(PyObject* imu, Py_ssize_t start, Py_ssize_t n, float* values) {
    if (!PyTuple_CheckExact(imu) || PyTuple_GET_SIZE(imu) != 7 || start > 7 - n) return false;
    for (Py_ssize_t i = 0; i < n; ++i) {
        auto* item = PyTuple_GET_ITEM(imu, start + i);
        if (!PyFloat_CheckExact(item) || !rounded(PyFloat_AS_DOUBLE(item), values[i])) return false;
    }
    return true;
}

bool fill(float* values, Py_ssize_t n, PyObject* field, Py_ssize_t start,
          const Vector& qpos, const Vector& qvel, PyObject* action, PyObject* array, PyObject* imu) {
    if (!PyUnicode_CheckExact(field) || start < 0) return false;
    auto is = [field](const char* name) { return PyUnicode_CompareWithASCIIString(field, name) == 0; };
    if (is("action")) {
        if (action == Py_None) {
            for (Py_ssize_t i = 0; i < n; ++i) values[i] = 0;
            return true;
        }
        Vector x;
        if (!x.read(action, array, 'f') || x.size() != n) return false;
        for (Py_ssize_t i = 0; i < n; ++i) {
            if (!std::isfinite(x.values()[i])) return false;
            values[i] = x.values()[i];
        }
        return true;
    }
    if (is("imu")) return imu_slice(imu, start, n, values);
    if (is("gravity") || is("imu-gravity")) {
        if (n != 3) return false;
        float q[4];
        if (is("imu-gravity")) {
            if (!imu_slice(imu, start, 4, q)) return false;
        } else {
            if (start > qpos.size() - 4) return false;
            for (int i = 0; i < 4; ++i)
                if (!rounded(qpos.coord(start + i), q[i])) return false;
        }
        const double w = q[0], x = q[1], y = q[2], z = q[3];
        return rounded(2 * (-z * x + w * y), values[0]) &&
               rounded(-2 * (z * y + w * x), values[1]) &&
               rounded(1 - 2 * (w * w + z * z), values[2]);
    }
    const Vector* x = is("qpos") ? &qpos : is("qvel") ? &qvel : nullptr;
    if (!x || start > x->size() - n) return false;
    for (Py_ssize_t i = 0; i < n; ++i)
        if (!rounded(x->coord(start + i), values[i])) return false;
    return true;
}

bool original(PyObject* proc, PyObject* name, PyObject* fn) {
    Ref method(PyObject_GetAttr(proc, name));
    return method && PyMethod_Check(method.get()) && PyMethod_GET_SELF(method.get()) == proc &&
           PyMethod_GET_FUNCTION(method.get()) == fn;
}

bool reusable(PyObject* slot, PyObject* array, PyObject* base) {
    if (Py_REFCNT(slot) != 1 || reinterpret_cast<PyObject*>(Py_TYPE(slot)) != array ||
        Py_TYPE(slot)->tp_weaklistoffset <= 0 || *PyObject_GET_WEAKREFS_LISTPTR(slot)) return false;
    Ref owner(PyObject_GetAttr(slot, base));
    return owner.get() == Py_None;
}

PyObject* fill_observations(PyObject*, PyObject* args) {
    PyObject *ops, *bindings, *pos, *vel, *action, *array, *imu = Py_None;
    if (!PyArg_UnpackTuple(args, "fill_observations", 6, 7,
                           &ops, &bindings, &pos, &vel, &action, &array, &imu)) return nullptr;
    if (!PyTuple_CheckExact(ops) || !PyList_CheckExact(bindings) ||
        PyTuple_GET_SIZE(ops) != PyList_GET_SIZE(bindings))
        Py_RETURN_FALSE;
    Vector qpos, qvel;
    if (!qpos.read(pos, array, 'd') || !qvel.read(vel, array, 'd')) {
        if (PyErr_Occurred()) return nullptr;
        Py_RETURN_FALSE;
    }
    Ref buffers(PyUnicode_InternFromString("output_buffers")), base(PyUnicode_InternFromString("base"));
    Ref setter(PyUnicode_InternFromString("set_data")), assign(PyUnicode_InternFromString("_set_output_data"));
    if (!buffers || !base || !setter || !assign) return nullptr;
    struct Pending { Ref outputs, staged; };
    constexpr Py_ssize_t small = 16;
    Pending local[small];
    std::unique_ptr<Pending[]> large;
    if (PyTuple_GET_SIZE(ops) > small) {
        large.reset(new (std::nothrow) Pending[PyTuple_GET_SIZE(ops)]);
        if (!large) return PyErr_NoMemory();
    }
    Pending* pending = large ? large.get() : local;
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(ops); ++i) {
        PyObject* op = PyTuple_GET_ITEM(ops, i);
        if (!PyTuple_CheckExact(op) || PyTuple_GET_SIZE(op) != 14 || i >= PyList_GET_SIZE(bindings))
            Py_RETURN_FALSE;
        auto get = [op](int index) { return PyTuple_GET_ITEM(op, index); };
        if (reinterpret_cast<PyObject*>(Py_TYPE(get(3))) != get(13) ||
            !matches(PyList_GET_ITEM(bindings, i), get(0)) || !matches(get(1), get(2)) ||
            !PyLong_CheckExact(get(7)) || !PyLong_CheckExact(get(8))) Py_RETURN_FALSE;
        if (!original(get(3), setter.get(), get(4)) || !original(get(3), assign.get(), get(5))) {
            if (PyErr_Occurred()) return nullptr;
            Py_RETURN_FALSE;
        }
        auto& [outputs, staged] = pending[i];
        outputs.reset(PyObject_GetAttr(get(3), buffers.get()));
        if (!outputs) return nullptr;
        if (!PyList_CheckExact(outputs.get()) || PyList_GET_SIZE(outputs.get()) != 1) Py_RETURN_FALSE;
        PyObject* slot = reusable(get(11), array, base.get()) ? get(11) :
                         reusable(get(12), array, base.get()) ? get(12) : nullptr;
        if (PyErr_Occurred()) return nullptr;
        if (!slot) Py_RETURN_FALSE;
        staged.reset(Py_NewRef(slot));
        Vector out;
        const auto start = PyLong_AsSsize_t(get(7)), n = PyLong_AsSsize_t(get(8));
        if (PyErr_Occurred()) return nullptr;
        if (!out.read(slot, array, 'f') || out.b.readonly || out.size() != n ||
            !fill(out.values(), n, get(6), start, qpos, qvel, action, array, imu) ||
            !transform(out.values(), n, get(9), false) || !transform(out.values(), n, get(10), true)) {
            if (PyErr_Occurred()) return nullptr;
            Py_RETURN_FALSE;
        }
    }
    // A changed binding or a custom callback must see ordinary SDK ordering.
    // Publish only when every reader accepted this frame.
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(ops); ++i) {
        if (PyList_SetItem(pending[i].outputs.get(), 0, pending[i].staged.release()) < 0) return nullptr;
    }
    Py_RETURN_TRUE;
}
}  // namespace

PyMethodDef observation_methods[] = {
    {"fill_observations", fill_observations, METH_VARARGS, "Fill a simulation or measurement batch."},
    {"observation_unchanged", unchanged, METH_VARARGS, "Check the static inputs to an observation reader."},
    {"finite_coordinates", finite_coordinates, METH_O, "Check a tuple of floating point coordinates."},
    {nullptr, nullptr, 0, nullptr}
};
