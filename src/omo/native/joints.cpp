#define PY_SSIZE_T_CLEAN
#include "joint_command.hpp"

namespace {
using omo_joint::Ref;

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

struct Dictionary {
    PyObject *items, *paths;
    Py_ssize_t width;
    Ref rows, arrays[6];

    bool begin(PyObject* dest, PyObject* columns, Py_ssize_t count, const omo_joint::Columns&) {
        items = dest;
        paths = columns;
        width = PyTuple_GET_SIZE(paths);
        if (items != Py_None) {
            rows.reset(PyList_New(count));
            return bool(rows);
        }
        for (int j = 0; j < width; ++j) {
            arrays[j].reset(PyList_New(count));
            if (!arrays[j]) return false;
        }
        return true;
    }

    bool write(Py_ssize_t i, omo_joint::Row& values, const omo_joint::Columns& selected) {
        Ref row(rows ? PyDict_New() : nullptr);
        if (rows && !row) return false;
        for (int j = 0; j < width; ++j) {
            Ref value;
            const auto field = selected.order[j];
            if (field == omo_joint::Name) value.reset(Py_NewRef(values.name));
            else if (field == omo_joint::Effort && values.integer_effort) value = std::move(values.integer_effort);
            else value.reset(PyFloat_FromDouble(values.values[field]));
            if (!value) return false;
            if (rows) {
                if (!put(row.get(), PyTuple_GET_ITEM(paths, j), value.get())) return false;
            } else {
                PyList_SET_ITEM(arrays[j].get(), i, value.release());
            }
        }
        if (rows) PyList_SET_ITEM(rows.get(), i, row.release());
        return true;
    }

    Ref result() {
        Ref data(PyDict_New());
        if (!data) return {};
        if (rows) {
            if (!put(data.get(), items, rows.get())) return {};
        } else {
            for (int j = 0; j < width; ++j)
                if (!put(data.get(), PyTuple_GET_ITEM(paths, j), arrays[j].get())) return {};
        }
        return data;
    }
};

PyObject* joint_command(PyObject*, PyObject* args) {
    PyObject *plan, *by_name, *targets, *state;
    if (!PyArg_UnpackTuple(args, "joint_command", 4, 4, &plan, &by_name, &targets, &state)) return nullptr;
    Dictionary dest;
    Ref result;
    if (omo_joint::assemble<false>(plan, by_name, targets, state, dest)) result = dest.result();
    if (!result && !PyErr_Occurred()) Py_RETURN_NOTIMPLEMENTED;
    return result.release();
}
}  // namespace

PyMethodDef joint_methods[] = {
    {"joint_command", joint_command, METH_VARARGS, "Map ordered device joints to ROS command fields."},
    {nullptr, nullptr, 0, nullptr}
};
