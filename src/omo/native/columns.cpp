#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"
#include <cmath>
#include <cstdint>

// Only inspect exact builtins here. Python handles subclasses and their
// overrides without letting callbacks mutate a list under our borrowed refs.
template<bool convert>
static PyObject* numeric_column(PyObject*, PyObject* values) {
    if (!PyList_CheckExact(values)) Py_RETURN_NOTIMPLEMENTED;
    const Py_ssize_t size = PyList_GET_SIZE(values);
    PyObject* result = convert ? PyTuple_New(size) : nullptr;
    if (convert && !result) return nullptr;
    auto abort_column = [result](PyObject* reason) {
        Py_XDECREF(result);
        return Py_XNewRef(reason);
    };
    // Tuple allocation can trigger garbage collection and Python finalizers.
    if (convert && PyList_GET_SIZE(values) != size) return abort_column(Py_NotImplemented);
    PyObject* invalid = convert ? Py_None : Py_False;
    for (Py_ssize_t i = 0; i < size; ++i) {
        PyObject* item = PyList_GET_ITEM(values, i);
        if (!item) return abort_column(invalid);
        double number;
        if (PyFloat_CheckExact(item)) {
            number = PyFloat_AS_DOUBLE(item);
        } else if (PyLong_CheckExact(item)) {
            number = PyLong_AsDouble(item);
            if (number == -1.0 && PyErr_Occurred()) {
                if (!PyErr_ExceptionMatches(PyExc_OverflowError)) return abort_column(nullptr);
                PyErr_Clear();
                return abort_column(invalid);
            }
        } else {
            return abort_column(PyBool_Check(item) ? invalid : Py_NotImplemented);
        }
        if (!std::isfinite(number)) return abort_column(invalid);
        if constexpr (convert) {
            PyObject* value = PyFloat_CheckExact(item) ? Py_NewRef(item) : PyFloat_FromDouble(number);
            if (!value) return abort_column(nullptr);
            PyTuple_SET_ITEM(result, i, value);
        }
    }
    return convert ? result : Py_NewRef(Py_True);
}

static PyObject* valid_indices(PyObject*, PyObject* args) {
    PyObject *values, *length;
    if (!PyArg_UnpackTuple(args, "valid_indices", 2, 2, &values, &length)) return nullptr;
    if (!PyList_CheckExact(values) || !PyLong_CheckExact(length)) Py_RETURN_NOTIMPLEMENTED;
    int overflow;
    const long bound = PyLong_AsLongAndOverflow(length, &overflow);
    if (overflow) Py_RETURN_NOTIMPLEMENTED;
    for (Py_ssize_t i = 0; i < PyList_GET_SIZE(values); ++i) {
        PyObject* item = PyList_GET_ITEM(values, i);
        if (!item || PyBool_Check(item)) Py_RETURN_FALSE;
        if (!PyLong_CheckExact(item)) Py_RETURN_NOTIMPLEMENTED;
        const long index = PyLong_AsLongAndOverflow(item, &overflow);
        if (overflow || index < 0 || index >= bound) Py_RETURN_FALSE;
    }
    Py_RETURN_TRUE;
}

// Validate the eight columns together while they are hot from the JSON
// decoder. Return false for *any* doubt: Python supplies the exact diagnostic,
// arbitrary-size integer comparisons and support for non-standard containers.
static PyObject* pd_columns(PyObject*, PyObject* args) {
    PyObject *data, *shape;
    if (!PyArg_UnpackTuple(args, "pd_columns", 2, 2, &data, &shape)) return nullptr;
    if (!PyTuple_CheckExact(data) || PyTuple_GET_SIZE(data) != 8 ||
        !PyTuple_CheckExact(shape) || PyTuple_GET_SIZE(shape) != 3) Py_RETURN_FALSE;
    PyObject* columns[8];
    for (int j = 0; j < 8; ++j) {
        columns[j] = PyTuple_GET_ITEM(data, j);
        if (!PyList_CheckExact(columns[j]) ||
            PyList_GET_SIZE(columns[j]) != PyList_GET_SIZE(columns[0])) Py_RETURN_FALSE;
    }
    auto n = PyList_GET_SIZE(columns[0]);
    if (!n) Py_RETURN_FALSE;
    long bounds[3];
    for (int j = 0; j < 3; ++j) {
        auto* limit = PyTuple_GET_ITEM(shape, j);
        if (!PyLong_CheckExact(limit)) Py_RETURN_FALSE;
        int overflow;
        bounds[j] = PyLong_AsLongAndOverflow(limit, &overflow);
        if (overflow) Py_RETURN_FALSE;
    }
    uint64_t used = 0;
    for (Py_ssize_t i = 0; i < n; ++i) {
        double values[5];
        for (int j = 0; j < 5; ++j) {
            auto* item = PyList_GET_ITEM(columns[j], i);
            if (PyFloat_CheckExact(item)) {
                values[j] = PyFloat_AS_DOUBLE(item);
                if (!std::isfinite(values[j])) Py_RETURN_FALSE;
            } else if (PyLong_CheckExact(item)) {
                int overflow;
                auto v = PyLong_AsLongLongAndOverflow(item, &overflow);
                if (overflow || v < -(1LL << 53) || v > (1LL << 53)) Py_RETURN_FALSE;
                values[j] = static_cast<double>(v);
            } else Py_RETURN_FALSE;
        }
        if (values[3] > values[4]) Py_RETURN_FALSE;
        for (int j = 0; j < 3; ++j) {
            auto* item = PyList_GET_ITEM(columns[5 + j], i);
            if (!PyLong_CheckExact(item)) Py_RETURN_FALSE;
            int overflow;
            const auto v = PyLong_AsLongAndOverflow(item, &overflow);
            if (overflow || v < 0 || v >= bounds[j]) Py_RETURN_FALSE;
            if (!j) {
                if (v >= 64 || (used & (uint64_t{1} << v))) Py_RETURN_FALSE;
                used |= uint64_t{1} << v;
            }
        }
    }
    Py_RETURN_TRUE;
}

PyMethodDef column_methods[] = {
    {"pd_columns", pd_columns, METH_VARARGS, "Prove all PD columns valid or defer to the full validator."},
    {"finite_column", numeric_column<false>, METH_O, "Check a finite numeric list."},
    {"float_column", numeric_column<true>, METH_O, "Return its tuple of floats or None."},
    {"valid_indices", valid_indices, METH_VARARGS, "Check integer indices against a bound."},
    {nullptr, nullptr, 0, nullptr}
};
