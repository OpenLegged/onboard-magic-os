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
