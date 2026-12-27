#pragma once
#include <Python.h>

// Older Python.h did not export PyInit_* with -fvisibility=hidden.
#if !defined(Py_EXPORTED_SYMBOL) && defined(__GNUC__)
#define OMO_MODULE_INIT extern "C" __attribute__((visibility("default"))) PyObject*
#else
#define OMO_MODULE_INIT PyMODINIT_FUNC
#endif

// Build against the active CPython headers. Keep reference ownership and
// the positional vectorcall fast path identical on older interpreters.
#if PY_VERSION_HEX < 0x030A0000
static inline PyObject* Py_NewRef(PyObject* obj) {
    Py_INCREF(obj);
    return obj;
}

static inline PyObject* Py_XNewRef(PyObject* obj) {
    Py_XINCREF(obj);
    return obj;
}

static inline int PyModule_AddObjectRef(PyObject* module, const char* name, PyObject* value) {
    return PyObject_SetAttrString(module, name, value);
}
#endif

#if PY_VERSION_HEX < 0x03090000
// In CPython 3.8 the vectorcall API was provisional.
static inline PyObject* PyObject_Vectorcall(PyObject* callable, PyObject* const* args,
                                           size_t nargsf, PyObject* names) {
    return _PyObject_Vectorcall(callable, args, nargsf, names);
}

static inline PyObject* PyObject_CallOneArg(PyObject* callable, PyObject* arg) {
    return _PyObject_Vectorcall(callable, &arg, 1, nullptr);
}
#endif
