// Mixed-precision clamp. The caller has checked the exact ndarray type.
#include <Python.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {
bool opposite_zeros(double a, double b) {
    return a == 0 && b == 0 && std::signbit(a) != std::signbit(b);
}

struct View {
    Py_buffer b{};
    ~View() { if (b.obj) PyBuffer_Release(&b); }

    bool read(PyObject* value, bool bound = false) {
        if (PyObject_GetBuffer(value, &b, PyBUF_FORMAT | PyBUF_STRIDES) < 0) return false;
        if (!b.buf || !b.format || !b.format[0] || b.format[1] || b.ndim != 1 ||
            !b.shape || !b.strides || b.suboffsets || b.len <= 0) return false;
        const Py_ssize_t width = bound && b.format[0] == 'd' ? sizeof(double) :
                                 b.format[0] == 'f' ? sizeof(float) : 0;
        return width && b.itemsize == width && b.strides[0] == width &&
               b.len % width == 0 && b.shape[0] == b.len / width &&
               address() % width == 0 && address() <= UINTPTR_MAX - b.len;
    }

    std::uintptr_t address() const { return reinterpret_cast<std::uintptr_t>(b.buf); }
    bool separate(const View& other) const {
        return address() + b.len <= other.address() || other.address() + other.b.len <= address();
    }
    double at(Py_ssize_t i) const {
        return b.format[0] == 'd' ? static_cast<const double*>(b.buf)[i]
                                  : static_cast<const float*>(b.buf)[i];
    }
};
}  // namespace

bool plan_clip(PyObject* source, PyObject* lo, PyObject* hi, PyObject* output) {
    constexpr Py_ssize_t capacity = 256;
    View x, lower, upper, out;
    if (Py_TYPE(source) != Py_TYPE(output) || Py_TYPE(lo) != Py_TYPE(output) ||
        Py_TYPE(hi) != Py_TYPE(output) || !x.read(source) || !lower.read(lo, true) ||
        !upper.read(hi, true) || !out.read(output) || out.b.readonly ||
        (lower.b.format[0] == 'f' && upper.b.format[0] == 'f') ||
        x.b.len != out.b.len || lower.b.shape[0] != x.b.shape[0] ||
        upper.b.shape[0] != x.b.shape[0] || x.b.shape[0] > capacity ||
        !out.separate(x) || !out.separate(lower) || !out.separate(upper)) return false;

    // Let NumPy decide signed-zero ties and signal exceptional casts. Nothing
    // is committed if even the final lane needs Python's validation.
    float values[capacity];
    for (Py_ssize_t i = 0; i < x.b.shape[0]; ++i) {
        const double v = x.at(i), a = lower.at(i), b = upper.at(i);
        if (!std::isfinite(v) || !std::isfinite(a) || !std::isfinite(b) || a > b ||
            opposite_zeros(v, a) || opposite_zeros(v, b) || opposite_zeros(a, b)) return false;
        const double result = v < a ? a : v > b ? b : v;
        const double magnitude = std::abs(result);
        if (magnitude > std::numeric_limits<float>::max() ||
            (result != 0 && magnitude < std::numeric_limits<float>::min())) return false;
        values[i] = static_cast<float>(result);
    }
    std::memcpy(out.b.buf, values, out.b.len);
    return true;
}
