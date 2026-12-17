// Fast path for compact, numeric BotLab JSON. Never guess at escapes, duplicate
// keys or uncommon representations. NotImplemented sends the *whole* message
// back to the existing strict JSON codec, including its duplicate-key checks.
#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <charconv>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

// libstdc++ 9 and 10 provide only the integer overloads of charconv.
// The codec holds the GIL, so use CPython's locale-independent binary64
// conversions there without dropping the rest of the native kernel.
#if defined(_GLIBCXX_RELEASE) && _GLIBCXX_RELEASE < 11
#define OMO_PY_FLOAT_CODEC
#endif

namespace {
constexpr unsigned max_depth = 16;

bool simple(char c) {
    return c >= ' ' && c < 127 && c != '"' && c != '\\';
}

// Only visit exact built-in types. No user conversions, buffer aliases or
// callbacks while traversing containers. Limit nesting even for cyclic input.
bool append(std::string& out, PyObject* value, unsigned depth) {
    if (depth > max_depth) return false;
    if (PyFloat_CheckExact(value)) {
        const double x = PyFloat_AS_DOUBLE(value);
        if (!std::isfinite(x)) return false;
        // Match Python's decimal/exponent thresholds and distinguish -0.0,
        // integer-valued floats and integer indices after a JSON round trip.
        const double ax = std::fabs(x);
        char text[48];
        // Gains and limits are often small whole numbers stored as doubles.
        // Keep the decimal point, including the sign of negative zero.
        if (ax < 1e9 && x == static_cast<int>(x)) {
            if (std::signbit(x)) out += '-';
            auto r = std::to_chars(text, text + sizeof(text), static_cast<int>(ax));
            out.append(text, r.ptr);
            out += ".0";
            return true;
        }
#ifdef OMO_PY_FLOAT_CODEC
        std::unique_ptr<char, decltype(&PyMem_Free)> decimal(
            PyOS_double_to_string(x, 'r', 0, Py_DTSF_ADD_DOT_0, nullptr), PyMem_Free);
        if (!decimal) return false;
        out += decimal.get();
#else
        const bool fixed = ax == 0 || (ax >= 1e-4 && ax < 1e16);
        auto r = std::to_chars(text, text + sizeof(text), x,
                               fixed ? std::chars_format::fixed : std::chars_format::scientific);
        if (r.ec != std::errc{}) return false;
        out.append(text, r.ptr);
        if (fixed && !std::memchr(text, '.', r.ptr - text)) out += ".0";
#endif
    } else if (PyLong_CheckExact(value)) {
        int overflow;
        const auto x = PyLong_AsLongLongAndOverflow(value, &overflow);
        if (overflow || PyErr_Occurred()) return false;
        char text[24];
        auto r = std::to_chars(text, text + sizeof(text), x);
        out.append(text, r.ptr);
    } else if (PyUnicode_CheckExact(value) && PyUnicode_IS_ASCII(value)) {
        auto data = reinterpret_cast<const char*>(PyUnicode_1BYTE_DATA(value));
        std::string_view s(data, PyUnicode_GET_LENGTH(value));
        for (char c : s) if (!simple(c)) return false;
        out += '"';
        out += s;
        out += '"';
    } else if (PyList_CheckExact(value)) {
        out += '[';
        for (Py_ssize_t i = 0; i < PyList_GET_SIZE(value); ++i) {
            if (i) out += ',';
            if (!append(out, PyList_GET_ITEM(value, i), depth + 1)) return false;
        }
        out += ']';
    } else if (PyDict_CheckExact(value)) {
        out += '{';
        Py_ssize_t pos = 0;
        PyObject *key, *item;
        while (PyDict_Next(value, &pos, &key, &item)) {
            if (out.back() != '{') out += ',';
            if (!PyUnicode_CheckExact(key) || !append(out, key, depth + 1)) return false;
            out += ':';
            if (!append(out, item, depth + 1)) return false;
        }
        out += '}';
    } else if (value == Py_None) out += "null";
    else if (value == Py_True) out += "true";
    else if (value == Py_False) out += "false";
    else return false;
    return true;
}

PyObject* encode(PyObject*, PyObject* value) {
    try {
        std::string out;
        out.reserve(2048);
        if (append(out, value, 0))
            return PyUnicode_DecodeASCII(out.data(), static_cast<Py_ssize_t>(out.size()), nullptr);
    } catch (const std::bad_alloc&) {
        return PyErr_NoMemory();
    } catch (const std::length_error&) {
        return PyErr_NoMemory();
    }
    if (PyErr_Occurred()) return nullptr;
    Py_RETURN_NOTIMPLEMENTED;
}

struct Drop { void operator()(PyObject* obj) const { Py_DECREF(obj); } };
using Ref = std::unique_ptr<PyObject, Drop>;

struct Reader {
    const char *p, *end;

    bool take(char c) {
        if (p == end || *p != c) return false;
        ++p;
        return true;
    }

    bool digits() {
        const char* start = p;
        while (p < end && *p >= '0' && *p <= '9') ++p;
        return p != start;
    }

    PyObject* number() {
        const char* start = p;
        const bool negative = take('-');
        const char* first = p;
        if (!take('0') && !digits()) return nullptr;
        const char* whole = p;
        bool floating = take('.');
        if (floating && !digits()) return nullptr;
        if (take('e') || take('E')) {
            floating = true;
            if (!take('-')) take('+');
            if (!digits()) return nullptr;
        }
        // A short integer, optionally followed by exactly ".0", needs no
        // rounding. All other decimals use the library binary64 converter.
        if (whole - first <= 9 && (!floating ||
                (p - whole == 2 && whole[0] == '.' && whole[1] == '0'))) {
            int n = 0;
            for (const char* d = first; d != whole; ++d) n = n * 10 + (*d - '0');
            if (floating) return PyFloat_FromDouble(negative ? -double(n) : double(n));
            return PyLong_FromLong(negative ? -n : n);
        }
        if (floating) {
#ifdef OMO_PY_FLOAT_CODEC
            // The ASCII Unicode buffer is NUL-terminated. Check the exact
            // token boundary even though the converter sees the suffix.
            char* stop = nullptr;
            const double x = PyOS_string_to_double(start, &stop, nullptr);
            if (PyErr_Occurred() || stop != p || !std::isfinite(x)) return nullptr;
#else
            double x;
            auto r = std::from_chars(start, p, x);
            if (r.ec != std::errc{} || r.ptr != p || !std::isfinite(x)) return nullptr;
#endif
            return PyFloat_FromDouble(x);
        }
        long long x;
        auto r = std::from_chars(start, p, x);
        if (r.ec != std::errc{} || r.ptr != p) return nullptr;
        return PyLong_FromLongLong(x);
    }

    PyObject* string() {
        if (!take('"')) return nullptr;
        const char* start = p;
        while (p < end && simple(*p)) ++p;
        if (!take('"')) return nullptr;
        return PyUnicode_DecodeASCII(start, p - start - 1, nullptr);
    }

    PyObject* read(unsigned depth) {
        if (depth > max_depth || p == end) return nullptr;
        if (*p == '"') return string();
        if (take('{')) {
            Ref result(PyDict_New());
            if (!result || take('}')) return result.release();
            do {
                Ref key(string());
                if (!key || !take(':')) return nullptr;
                Ref item(read(depth + 1));
                if (!item) return nullptr;
                const auto n = PyDict_GET_SIZE(result.get());
                if (PyDict_SetItem(result.get(), key.get(), item.get()) < 0 ||
                    PyDict_GET_SIZE(result.get()) == n) return nullptr;
            } while (take(','));
            return take('}') ? result.release() : nullptr;
        }
        if (take('[')) {
            Ref result(PyList_New(0));
            if (!result || take(']')) return result.release();
            do {
                Ref item(read(depth + 1));
                if (!item || PyList_Append(result.get(), item.get()) < 0) return nullptr;
            } while (take(','));
            return take(']') ? result.release() : nullptr;
        }
        if (end - p >= 4 && std::memcmp(p, "true", 4) == 0) { p += 4; Py_RETURN_TRUE; }
        if (end - p >= 4 && std::memcmp(p, "null", 4) == 0) { p += 4; Py_RETURN_NONE; }
        if (end - p >= 5 && std::memcmp(p, "false", 5) == 0) { p += 5; Py_RETURN_FALSE; }
        return number();
    }
};

PyObject* decode(PyObject*, PyObject* text) {
    if (!PyUnicode_CheckExact(text) || !PyUnicode_IS_ASCII(text)) Py_RETURN_NOTIMPLEMENTED;
    const char* start = reinterpret_cast<const char*>(PyUnicode_1BYTE_DATA(text));
    Reader reader{start, start + PyUnicode_GET_LENGTH(text)};
    Ref result(reader.read(0));
    if (PyErr_Occurred()) return nullptr;
    if (!result || reader.p != reader.end) Py_RETURN_NOTIMPLEMENTED;
    return result.release();
}

// A page normally sends a single complete envelope. Decode its quoted text
// without building the outer dict or scanning the embedded JSON twice. Match
// every byte of the wrapper. All other spellings go to the standard decoder.
PyObject* envelope(PyObject*, PyObject* packet) {
    if (!PyBytes_CheckExact(packet) || PyBytes_GET_SIZE(packet) < 4) Py_RETURN_NOTIMPLEMENTED;
    const auto* data = reinterpret_cast<const unsigned char*>(PyBytes_AS_STRING(packet));
    const auto length = (size_t(data[0]) << 24) | (size_t(data[1]) << 16) | (size_t(data[2]) << 8) | data[3];
    if (length != size_t(PyBytes_GET_SIZE(packet) - 4)) Py_RETURN_NOTIMPLEMENTED;
    std::string_view s(PyBytes_AS_STRING(packet) + 4, length);
    auto take = [&s](std::string_view part) {
        if (s.substr(0, part.size()) != part) return false;
        s.remove_prefix(part.size());
        return true;
    };
    const char* topic;
    if (take("{\"topic\": \"state\", \"text\": \"")) topic = "state";
    else if (take("{\"topic\": \"receipt\", \"text\": \"")) topic = "receipt";
    else Py_RETURN_NOTIMPLEMENTED;
    constexpr std::string_view suffix = "\", \"keep\": false}";
    if (s.size() < suffix.size() || s.substr(s.size() - suffix.size()) != suffix) Py_RETURN_NOTIMPLEMENTED;
    s.remove_suffix(suffix.size());
    std::unique_ptr<char[]> body(new (std::nothrow) char[s.size()]);
    if (!body) return PyErr_NoMemory();
    auto out = body.get();
    for (auto it = s.begin(); it != s.end(); ++it) {
        if (*it == '\\') {
            if (++it == s.end() || (*it != '"' && *it != '\\')) Py_RETURN_NOTIMPLEMENTED;
        } else if (!simple(*it)) Py_RETURN_NOTIMPLEMENTED;
        *out++ = *it;
    }
    Ref text(PyUnicode_DecodeASCII(body.get(), out - body.get(), nullptr));
    if (!text) return nullptr;
    return Py_BuildValue("(sOO)", topic, text.get(), Py_False);
}
} // namespace

PyMethodDef wire_methods[] = {
    {"decode_envelope", envelope, METH_O, "Unquote one ordinary browser envelope after the length check."},
    {"encode_json", encode, METH_O, "Serialize compact numeric JSON or return NotImplemented."},
    {"decode_json", decode, METH_O, "Decode compact JSON with unique keys or return NotImplemented."},
    {nullptr, nullptr, 0, nullptr}
};
