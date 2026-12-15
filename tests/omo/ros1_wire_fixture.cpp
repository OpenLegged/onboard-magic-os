// Exercise the native data path in memory without linking roscpp.
#define PY_SSIZE_T_CLEAN
#include "ros1_fields.hpp"

using namespace ros1_wire;

static PyObject* roundtrip(PyObject*, PyObject* args) {
    PyObject *schema, *input, *joints = Py_None;
    const char *path = nullptr, *operation = "";
    unsigned long long n = 0;
    if (!PyArg_ParseTuple(args, "OO|OsKs", &schema, &input, &joints, &path, &n, &operation))
        return nullptr;
    try {
        Layout layout(schema);
        Data data;
        if (PyBytes_Check(input)) {
            auto* p = reinterpret_cast<const uint8_t*>(PyBytes_AS_STRING(input));
            decode(layout, data, p, PyBytes_GET_SIZE(input));
        } else if (!populate(layout, &data, input, joints == Py_None ? nullptr : joints)) {
            if (PyErr_Occurred()) return nullptr;
            Py_RETURN_NOTIMPLEMENTED;
        }

        std::string op(operation);
        std::vector<uint8_t> bytes;
        if (op == "set") Value(layout, path).set_unsigned(&data, n);
        encode(layout, data, bytes);
        if (op == "inspect") {
            Value rows(layout, path, true);
            check(is_array(layout, path) && rows.compound(), "missing compound array");
            const auto* row = rows.at(&data, n);
            Value name(rows.nested(), "name"), effort(rows.nested(), "tau");
            return Py_BuildValue("nsdi", static_cast<Py_ssize_t>(rows.count(&data)),
                                 name.string(row).c_str(), effort.number(row),
                                 Value(layout, "enabled").flag(&data));
        }
        if (path && op != "set") {
            if (op == "truncate") bytes.pop_back();
            if (op == "reset") reset(layout, data);
            if (op == "decode") decode(layout, data, bytes.data(), bytes.size());
            Value(layout, path).patch_unsigned(&data, bytes, n);
        }
        decode(layout, data, bytes.data(), bytes.size());
        auto* result = read_fields(layout, &data);
        if (!result) return nullptr;
        return Py_BuildValue("Ny#", result, bytes.empty() ? "" : reinterpret_cast<char*>(bytes.data()),
                             static_cast<Py_ssize_t>(bytes.size()));
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return nullptr;
    }
}

static PyMethodDef methods[] = {
    {"roundtrip", roundtrip, METH_VARARGS, nullptr},
    {nullptr, nullptr, 0, nullptr}
};
static PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_ros1_wire_probe", nullptr, -1, methods,
    nullptr, nullptr, nullptr, nullptr
};
PyMODINIT_FUNC PyInit__ros1_wire_probe() { return PyModule_Create(&module); }
