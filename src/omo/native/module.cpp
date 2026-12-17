#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"

int add_plan_type(PyObject*);
PyObject* run_graph(PyObject*, PyObject*);
extern PyMethodDef column_methods[], math_methods[], wire_methods[], observation_methods[];
extern PyMethodDef joint_methods[], joint_state_methods[];

static PyMethodDef methods[] = {
    {"run_graph", run_graph, METH_VARARGS, "Execute a compiled BotLab plan for one step."},
    {nullptr, nullptr, 0, nullptr}
};

static PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_native", "OMO control and transport kernels.", 0, methods,
    nullptr, nullptr, nullptr, nullptr
};

OMO_MODULE_INIT PyInit__native() {
    PyObject* mod = PyModule_Create(&module);
    if (!mod) return nullptr;
    if (add_plan_type(mod) < 0 ||
        PyModule_AddFunctions(mod, column_methods) < 0 ||
        PyModule_AddFunctions(mod, math_methods) < 0 ||
        PyModule_AddFunctions(mod, observation_methods) < 0 ||
        PyModule_AddFunctions(mod, joint_methods) < 0 ||
        PyModule_AddFunctions(mod, joint_state_methods) < 0 ||
        PyModule_AddFunctions(mod, wire_methods) < 0) {
        Py_DECREF(mod);
        return nullptr;
    }
    return mod;
}
