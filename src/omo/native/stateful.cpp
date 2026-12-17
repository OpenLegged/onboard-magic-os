// Stateful plan nodes. A declined fast path must leave the processor ready
// for a single, ordinary Python compute() with the same live inputs.
#include "python_compat.hpp"

#include <cstdint>
#include <cstring>
#include <memory>

PyObject* plan_pd_math(PyObject *const *args);

namespace {
struct Decref {
    void operator()(PyObject* obj) const { Py_DECREF(obj); }
};
using Ref = std::unique_ptr<PyObject, Decref>;

Py_ssize_t number(PyObject* obj) {
    if (!obj || !PyLong_CheckExact(obj)) return -1;
    int overflow;
    const auto value = PyLong_AsLongLongAndOverflow(obj, &overflow);
    return overflow || value < 0 || value > PY_SSIZE_T_MAX ? -1 : static_cast<Py_ssize_t>(value);
}

struct View {
    Py_buffer b{};
    ~View() { if (b.obj) PyBuffer_Release(&b); }

    bool read(PyObject* obj, PyObject* array, char format = 'f') {
        if (reinterpret_cast<PyObject*>(Py_TYPE(obj)) != array ||
            PyObject_GetBuffer(obj, &b, PyBUF_FORMAT | PyBUF_STRIDES) < 0) return false;
        const Py_ssize_t width = format == 'f' ? sizeof(float) : sizeof(double);
        return b.buf && b.ndim == 1 && b.shape && b.strides && !b.suboffsets &&
               b.format && b.format[0] == format && !b.format[1] && b.itemsize == width &&
               b.strides[0] == width && b.len > 0 && b.len % width == 0 &&
               b.shape[0] == b.len / width && address() <= UINTPTR_MAX - b.len;
    }

    std::uintptr_t address() const { return reinterpret_cast<std::uintptr_t>(b.buf); }
    bool separate(const View& other) const {
        return address() + b.len <= other.address() || other.address() + other.b.len <= address();
    }
};
}  // namespace

// ('history', ndarray, ring, initial_fill, item_size, slots, sample_decimation)
bool plan_history(PyObject* proc, PyObject* params, PyObject* inputs, PyObject* output) {
    if (!PyTuple_CheckExact(params) || PyTuple_GET_SIZE(params) != 7 ||
        !PyList_CheckExact(inputs) || PyList_GET_SIZE(inputs) != 1) return false;
    PyObject* array = PyTuple_GET_ITEM(params, 1);
    PyObject* initial = PyTuple_GET_ITEM(params, 3);
    const auto width = number(PyTuple_GET_ITEM(params, 4));
    const auto slots = number(PyTuple_GET_ITEM(params, 5));
    const auto stride = number(PyTuple_GET_ITEM(params, 6));
    View x, ring, out, fill;
    if (width <= 0 || slots <= 0 || stride <= 0 ||
        !x.read(PyList_GET_ITEM(inputs, 0), array) || x.b.shape[0] != width ||
        !ring.read(PyTuple_GET_ITEM(params, 2), array) || ring.b.readonly ||
        ring.b.len % x.b.len || ring.b.len / x.b.len != slots ||
        !out.read(output, array) || out.b.readonly || out.b.len != ring.b.len ||
        !x.separate(ring) || !x.separate(out) || !ring.separate(out)) return false;

    // Reset and earlier Python fallback steps both change these counters.
    Ref state(PyObject_GenericGetDict(proc, nullptr));
    Ref cursor_key(PyUnicode_InternFromString("_cursor"));
    Ref count_key(PyUnicode_InternFromString("_step_count"));
    Ref sampled_key(PyUnicode_InternFromString("_has_sample"));
    if (!state || !PyDict_CheckExact(state.get()) || !cursor_key || !count_key || !sampled_key) return false;
    Ref old_cursor(Py_XNewRef(PyDict_GetItem(state.get(), cursor_key.get())));
    const auto cursor = number(old_cursor.get());
    const auto step = number(PyDict_GetItem(state.get(), count_key.get()));
    PyObject* sampled = PyDict_GetItem(state.get(), sampled_key.get());
    if (cursor < 0 || cursor >= slots || step < 0 || step == PY_SSIZE_T_MAX ||
        (sampled != Py_False && sampled != Py_True)) return false;
    const bool take = step % stride == 0;
    const bool first = take && sampled == Py_False;
    if (first && initial != Py_None &&
        (!fill.read(initial, array) || fill.b.len != x.b.len ||
         !fill.separate(ring) || !fill.separate(out))) return false;

    // Allocate before committing. The checked keys already hold plain ints
    // and bools, so updating them doesn't invoke processor callbacks.
    const auto next = take ? (cursor + 1) % slots : cursor;
    Ref count(PyLong_FromSsize_t(step + 1)), slot(take ? PyLong_FromSsize_t(next) : nullptr);
    if (!count || (take && !slot)) return false;
    if (first && PyDict_SetItem(state.get(), sampled_key.get(), Py_True) < 0) return false;
    if ((take && PyDict_SetItem(state.get(), cursor_key.get(), slot.get()) < 0) ||
        PyDict_SetItem(state.get(), count_key.get(), count.get()) < 0) {
        if (take) PyDict_SetItem(state.get(), cursor_key.get(), old_cursor.get());
        if (first) PyDict_SetItem(state.get(), sampled_key.get(), Py_False);
        return false;
    }
    auto* bytes = static_cast<char*>(ring.b.buf);
    if (first) {
        const void* value = initial == Py_None ? x.b.buf : fill.b.buf;
        for (Py_ssize_t i = 0; i < slots; ++i) std::memcpy(bytes + i * x.b.len, value, x.b.len);
    } else if (take) {
        std::memcpy(bytes + cursor * x.b.len, x.b.buf, x.b.len);
    }
    const auto start = next * x.b.len;
    const auto split = ring.b.len - start;
    std::memcpy(out.b.buf, bytes + start, split);
    std::memcpy(static_cast<char*>(out.b.buf) + split, bytes, start);
    return true;
}

// ('pd', ndarray, target_dof_pos, dof_count, kp64, kd64, effort_min64, effort_max64)
bool plan_position_pd(PyObject*, PyObject* params, PyObject* inputs, PyObject* output) {
    if (!PyTuple_CheckExact(params) || PyTuple_GET_SIZE(params) != 8 ||
        !PyList_CheckExact(inputs) || PyList_GET_SIZE(inputs) != 3) return false;
    PyObject* array = PyTuple_GET_ITEM(params, 1);
    PyObject* args[] = {
        PyList_GET_ITEM(inputs, 0), PyList_GET_ITEM(inputs, 1), PyList_GET_ITEM(inputs, 2),
        PyTuple_GET_ITEM(params, 4), PyTuple_GET_ITEM(params, 5),
        PyTuple_GET_ITEM(params, 6), PyTuple_GET_ITEM(params, 7), output,
    };
    View saved, source;
    if (!saved.read(PyTuple_GET_ITEM(params, 2), array) || saved.b.readonly ||
        saved.b.shape[0] != number(PyTuple_GET_ITEM(params, 3)) ||
        !source.read(args[0], array) || source.b.len != saved.b.len || !saved.separate(source)) return false;
    // Python stores the target before computing torque. We can postpone this
    // write until math succeeds only when no operand can see that change.
    for (int i = 1; i < 8; ++i) {
        View operand;
        if (!operand.read(args[i], array, i >= 3 && i <= 6 ? 'd' : 'f') ||
            !saved.separate(operand)) return false;
    }
    Ref ok(plan_pd_math(args));
    if (ok.get() != Py_True) return false;
    std::memcpy(saved.b.buf, source.b.buf, saved.b.len);
    return true;
}
