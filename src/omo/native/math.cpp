// Small, contiguous signals from BotLab's plan processors. A False return
// leaves output untouched so NumPy can handle other layouts and FP exceptions.
#include <Python.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {
struct View {
    Py_buffer b{};
    ~View() { if (b.obj) PyBuffer_Release(&b); }

    bool read(PyObject *obj, char format = 'f') {
        if (!PyObject_CheckBuffer(obj) || PyObject_GetBuffer(obj, &b, PyBUF_FORMAT | PyBUF_STRIDES) < 0)
            return false;
        const Py_ssize_t width = format == 'f' ? sizeof(float) : sizeof(double);
        const auto addr = reinterpret_cast<std::uintptr_t>(b.buf);
        return b.buf && b.ndim == 1 && b.shape && b.strides && !b.suboffsets &&
               b.format && b.format[0] == format && b.format[1] == '\0' &&
               b.itemsize == width && b.strides[0] == width && b.len > 0 &&
               b.len % width == 0 && b.shape[0] == b.len / width &&
               addr % width == 0 && addr <= UINTPTR_MAX - b.len;
    }

    bool separate(const View &other) const {
        const auto a = reinterpret_cast<std::uintptr_t>(b.buf);
        const auto c = reinterpret_cast<std::uintptr_t>(other.b.buf);
        return a + b.len <= c || c + other.b.len <= a;
    }

    Py_ssize_t size() const { return b.shape[0]; }
    float *floats() const { return static_cast<float *>(b.buf); }
    const double *doubles() const { return static_cast<const double *>(b.buf); }
};

PyObject *fallback() {
    if (PyErr_Occurred()) {
        if (!PyErr_ExceptionMatches(PyExc_BufferError) && !PyErr_ExceptionMatches(PyExc_ValueError) &&
            !PyErr_ExceptionMatches(PyExc_TypeError)) return nullptr;
        PyErr_Clear();
    }
    Py_RETURN_FALSE;
}

// Keep NumPy's configured overflow, invalid and underflow behavior. Stage
// short results on the stack so an exceptional lane never partly commits.
template<class Operation>
PyObject *arithmetic(const View &out, Operation op) {
    constexpr Py_ssize_t capacity = 256;
    if (out.size() > capacity) Py_RETURN_FALSE;
    float values[capacity];
    for (Py_ssize_t i = 0; i < out.size(); ++i) {
        double v = op(i);
        double magnitude = std::abs(v);
        if (!(magnitude <= std::numeric_limits<float>::max()) ||
            (v != 0 && magnitude < std::numeric_limits<float>::min())) Py_RETURN_FALSE;
        values[i] = static_cast<float>(v);
    }
    std::memcpy(out.b.buf, values, out.b.len);
    Py_RETURN_TRUE;
}

PyObject *affine(PyObject *, PyObject *const *args, Py_ssize_t argc) {
    View x, out;
    // Processor outputs are plain ndarrays. Input subclasses can carry
    // semantics such as a mask that are absent from the exported buffer.
    if (argc != 4 || Py_TYPE(args[0]) != Py_TYPE(args[3]) ||
        !x.read(args[0]) || !out.read(args[3]) || out.b.readonly ||
        x.size() != out.size() || !out.separate(x)) return fallback();
    if (x.size() == 1 && PyFloat_CheckExact(args[1]) && PyFloat_CheckExact(args[2])) {
        const double a = PyFloat_AS_DOUBLE(args[1]), b = PyFloat_AS_DOUBLE(args[2]);
        return arithmetic(out, [&](Py_ssize_t) { return x.floats()[0] * a + b; });
    }
    View scale, bias;
    if (!scale.read(args[1], 'd') || !bias.read(args[2], 'd') ||
        scale.size() != x.size() || bias.size() != x.size() ||
        !out.separate(scale) || !out.separate(bias)) return fallback();
    return arithmetic(out, [&](Py_ssize_t i) {
        return x.floats()[i] * scale.doubles()[i] + bias.doubles()[i];
    });
}

PyObject *vector_math(PyObject *, PyObject *const *args, Py_ssize_t argc) {
    View left, right, out;
    if (argc != 4 || !PyUnicode_CheckExact(args[0]) ||
        Py_TYPE(args[1]) != Py_TYPE(args[3]) || Py_TYPE(args[2]) != Py_TYPE(args[3]) || !left.read(args[1]) ||
        !right.read(args[2]) || !out.read(args[3]) || out.b.readonly ||
        (left.size() != 1 && left.size() != out.size()) ||
        (right.size() != 1 && right.size() != out.size()) ||
        (left.size() != out.size() && right.size() != out.size()) ||
        !out.separate(left) || !out.separate(right)) return fallback();
    auto apply = [&](auto op) {
        return arithmetic(out, [&](Py_ssize_t i) {
            return op(left.floats()[left.size() == 1 ? 0 : i], right.floats()[right.size() == 1 ? 0 : i]);
        });
    };
    if (PyUnicode_CompareWithASCIIString(args[0], "multiply") == 0)
        return apply([](double x, double y) { return x * y; });
    if (PyUnicode_CompareWithASCIIString(args[0], "add") == 0)
        return apply([](double x, double y) { return x + y; });
    if (PyUnicode_CompareWithASCIIString(args[0], "subtract") == 0)
        return apply([](double x, double y) { return x - y; });
    if (PyUnicode_CompareWithASCIIString(args[0], "divide") == 0)
        return apply([](double x, double y) { return y == 0 ? NAN : x / y; });
    Py_RETURN_FALSE;
}

PyObject *clamp(PyObject *, PyObject *const *args, Py_ssize_t argc) {
    View x, lo, hi, out;
    if (argc != 4 || Py_TYPE(args[0]) != Py_TYPE(args[3]) ||
        !x.read(args[0]) || !lo.read(args[1]) || !hi.read(args[2]) ||
        !out.read(args[3]) || out.b.readonly || x.size() != out.size() ||
        lo.size() != out.size() || hi.size() != out.size() ||
        !out.separate(x) || !out.separate(lo) || !out.separate(hi)) return fallback();
    // Only exact non-zero bounds are stored as float32 by ClampProcessor.
    // Let its normal validation report the first non-finite input index.
    for (Py_ssize_t i = 0; i < x.size(); ++i) {
        const float lo_i = lo.floats()[i], hi_i = hi.floats()[i];
        if (!std::isfinite(x.floats()[i]) || !std::isfinite(lo_i) || !std::isfinite(hi_i) ||
            lo_i == 0 || hi_i == 0 || lo_i > hi_i) Py_RETURN_FALSE;
    }
    for (Py_ssize_t i = 0; i < x.size(); ++i) {
        const float v = x.floats()[i], a = lo.floats()[i], b = hi.floats()[i];
        out.floats()[i] = v < a ? a : v > b ? b : v;
    }
    Py_RETURN_TRUE;
}

PyObject *mux(PyObject *, PyObject *const *args, Py_ssize_t argc) {
    constexpr Py_ssize_t capacity = 32;
    View out;
    if (argc != 3 || !PyList_CheckExact(args[0]) || !PyList_CheckExact(args[1]) ||
        !out.read(args[2]) || out.b.readonly) return fallback();
    const Py_ssize_t n = PyList_GET_SIZE(args[0]);
    if (n > capacity || n != PyList_GET_SIZE(args[1])) Py_RETURN_FALSE;
    // Validate every segment before writing any of them. In particular, an
    // aliased later input must observe the original sequential slice semantics.
    View inputs[capacity];
    Py_ssize_t pos = 0;
    for (Py_ssize_t i = 0; i < n; ++i) {
        PyObject *offset = PyList_GetItem(args[1], i);
        PyObject *x = PyList_GetItem(args[0], i);
        int overflow;
        if (!offset || !x || !PyLong_CheckExact(offset) ||
            PyLong_AsLongLongAndOverflow(offset, &overflow) != pos || overflow ||
            Py_TYPE(x) != Py_TYPE(args[2]) || !inputs[i].read(x) ||
            !out.separate(inputs[i]) || inputs[i].size() > out.size() - pos) return fallback();
        pos += inputs[i].size();
    }
    if (pos != out.size()) Py_RETURN_FALSE;
    float *dest = out.floats();
    for (Py_ssize_t i = 0; i < n; ++i) {
        std::memcpy(dest, inputs[i].b.buf, inputs[i].b.len);
        dest += inputs[i].size();
    }
    Py_RETURN_TRUE;
}

PyObject *position_pd(PyObject *, PyObject *const *args, Py_ssize_t argc) {
    View inputs[7], out;
    if (argc != 8 || !out.read(args[7]) || out.b.readonly) return fallback();
    for (int j = 0; j < 7; ++j) {
        if (Py_TYPE(args[j]) != Py_TYPE(args[7]) || !inputs[j].read(args[j], j < 3 ? 'f' : 'd') ||
            inputs[j].size() != out.size() || !out.separate(inputs[j])) return fallback();
    }
    return arithmetic(out, [&](Py_ssize_t i) -> double {
        const auto &[target, pos, vel, kp, kd, lo, hi] = inputs;
        const double error = double(target.floats()[i]) - pos.floats()[i];
        const double tau = error * kp.doubles()[i] - vel.floats()[i] * kd.doubles()[i];
        const double a = lo.doubles()[i], b = hi.doubles()[i];
        // Preserve non-finite torque errors before clipping. Let NumPy choose
        // the sign of zero at an equal clip boundary across supported versions.
        if (!std::isfinite(tau) || !std::isfinite(a) || !std::isfinite(b) ||
            a > b || (a == 0 && b == 0) || (tau == 0 && (a == 0 || b == 0))) return NAN;
        return tau < a ? a : tau > b ? b : tau;
    });
}

// CPython's method table stores all calling conventions in a PyCFunction.
// This intermediate cast is also valid with the Python 3.10 headers.
PyCFunction fastcall(PyObject *(*fn)(PyObject *, PyObject *const *, Py_ssize_t)) {
    return reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)(void)>(fn));
}
}  // namespace

// The compiled schedule and dynamic SDK processors share the exact kernels.
// Pass borrowed argument arrays directly, without building a Python call.
PyObject *plan_pd_math(PyObject *const *args) { return position_pd(nullptr, args, 8); }
PyObject *plan_affine(PyObject *const *args) { return affine(nullptr, args, 4); }
PyObject *plan_vector(PyObject *const *args) { return vector_math(nullptr, args, 4); }
PyObject *plan_clamp(PyObject *const *args) { return clamp(nullptr, args, 4); }
PyObject *plan_mux(PyObject *const *args) { return mux(nullptr, args, 3); }

PyMethodDef math_methods[] = {
    {"affine", fastcall(affine), METH_FASTCALL, nullptr},
    {"vector_math", fastcall(vector_math), METH_FASTCALL, nullptr},
    {"clamp", fastcall(clamp), METH_FASTCALL, nullptr},
    {"mux", fastcall(mux), METH_FASTCALL, nullptr},
    {"position_pd", fastcall(position_pd), METH_FASTCALL, nullptr},
    {nullptr, nullptr, 0, nullptr}
};
