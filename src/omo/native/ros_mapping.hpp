#pragma once

struct UnlockPython {
    PyThreadState* state = PyEval_SaveThread();
    ~UnlockPython() { PyEval_RestoreThread(state); }
};

namespace ros_live {
inline PyObject* get(PyObject* dict, const char* key, bool optional = false) {
    if (!dict || !PyDict_Check(dict)) throw std::runtime_error("expected a ROS mapping");
    auto* value = PyDict_GetItemString(dict, key);
    if (!value && !optional) throw std::runtime_error(std::string("missing ROS mapping: ") + key);
    return value;  // borrowed, including any explicit None
}

inline std::string text(PyObject* value) {
    Py_ssize_t n = 0;
    auto* data = value && PyUnicode_Check(value) ? PyUnicode_AsUTF8AndSize(value, &n) : nullptr;
    if (!data || !n || std::memchr(data, 0, n))
        throw std::runtime_error("expected non-empty ROS name or path");
    return {data, static_cast<size_t>(n)};
}

} // namespace ros_live
