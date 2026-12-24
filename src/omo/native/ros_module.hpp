#pragma once

template<PyObject* (*f)(PyObject*)>
PyObject* call(PyObject*, PyObject* args) {
    try {
        return f(args);
    } catch (const std::exception& e) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_RuntimeError, e.what());
    } catch (...) {
        PyErr_SetString(PyExc_RuntimeError, "ROS transport failure");
    }
    return nullptr;
}

// An older receiver would ignore an unknown selector list and read by order.
inline PyObject* make_ros_module(PyModuleDef* definition) {
    PyObject* result = PyModule_Create(definition);
    if (result && (PyModule_AddIntConstant(result, "VENDOR_ROUTES", 1) < 0 ||
                   PyModule_AddIntConstant(result, "UNUSED_INPUTS", 1) < 0)) {
        Py_DECREF(result);
        return nullptr;
    }
    return result;
}
