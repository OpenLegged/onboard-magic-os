// A Plan owns its immutable Python schedule and a flat C++ instruction stream.
// Only tuples own the borrowed references in the program. Never retain an
// address into a mutable list or ndarray across calls (including model.run).
#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <vector>

PyObject *plan_affine(PyObject *const *);
PyObject *plan_vector(PyObject *const *);
PyObject *plan_clamp(PyObject *const *);
PyObject *plan_mux(PyObject *const *);
bool plan_clip(PyObject *, PyObject *, PyObject *, PyObject *);
bool plan_history(PyObject *, PyObject *, PyObject *, PyObject *);
bool plan_position_pd(PyObject *, PyObject *, PyObject *, PyObject *);

namespace {
struct Decref { void operator()(PyObject *p) const { Py_DECREF(p); } };
using Ref = std::unique_ptr<PyObject, Decref>;
PyObject *at(PyObject *tuple, Py_ssize_t i) { return PyTuple_GET_ITEM(tuple, i); }
bool tuple_size(PyObject *obj, Py_ssize_t n) {
    return PyTuple_CheckExact(obj) && PyTuple_GET_SIZE(obj) == n;
}

enum class Op { Callback, Observation, Clock, Scalar, Motion, Reorder, Copy, Mux,
                Affine, Vector, Clamp, History, PD, Model };
struct Link {
    PyObject *source, *slot;
    Py_ssize_t from, to;
};
struct Guard { PyObject *owner, *name, *expected; };
struct Instruction {
    PyObject *id, *kind, *proc, *inputs;
    size_t first, end;
    Op op = Op::Callback;
    PyObject *cls = nullptr, *method = nullptr, *array = nullptr, *params = nullptr;
    size_t check = 0, until = 0;
    Py_ssize_t width = 0, rows = 0, start = 0;
    double factor = 0, bias = 0;
#if PY_VERSION_HEX < 0x030C0000
    // CPython 3.8 through 3.11 expose an invalidation counter for instance dicts.
    // Later versions simply check the live attributes.
    uint64_t dict_tag = 0;
    unsigned type_tag = 0;
#endif
};
// When the method, uses_frame and all instance fields were already checked,
// the pair of version tags can replace just those checks. Nested motion or
// controller objects, list items and all array buffers are still live.
uint64_t version(const Instruction &ins) {
#if PY_VERSION_HEX < 0x030C0000
    auto *type = Py_TYPE(ins.proc);
    if (reinterpret_cast<PyObject *>(type) != ins.cls ||
        type->tp_getattro != PyObject_GenericGetAttr || !type->tp_dictoffset ||
        !PyType_HasFeature(type, Py_TPFLAGS_VALID_VERSION_TAG)) return 0;
    Ref dict(PyObject_GenericGetDict(ins.proc, nullptr));
    if (dict && PyDict_CheckExact(dict.get()))
        return reinterpret_cast<PyDictObject *>(dict.get())->ma_version_tag;
#else
    (void)ins;
#endif
    return 0;
}
bool unchanged(const Instruction &ins, uint64_t tag) {
#if PY_VERSION_HEX < 0x030C0000
    return tag && ins.dict_tag == tag && Py_TYPE(ins.proc)->tp_version_tag == ins.type_tag;
#else
    (void)ins;
    (void)tag;
    return false;
#endif
}

struct Counts { Py_ssize_t direct = 0, model = 0, fallback = 0; };

struct Program {
    std::vector<Instruction> code;
    std::vector<Link> links;
    std::vector<Guard> guards;
    Counts counts;
    Ref buffers{PyUnicode_InternFromString("output_buffers")};
    Ref compute{PyUnicode_InternFromString("compute")};
    Ref uses_frame{PyUnicode_InternFromString("uses_frame")};

    bool compile(PyObject *steps, PyObject *ops);
    bool bind(Instruction &ins, PyObject *spec);
    PyObject *execute(PyObject *frame, PyObject *data);
};

bool bad(const char *why) {
    if (!PyErr_Occurred()) PyErr_SetString(PyExc_TypeError, why);
    return false;
}

bool Program::compile(PyObject *steps, PyObject *ops) {
    if (!buffers || !compute || !uses_frame) return false;
    if (!PyTuple_CheckExact(steps) ||
        (ops != Py_None && !tuple_size(ops, PyTuple_GET_SIZE(steps)))) return bad("invalid graph schedule");
    code.reserve(PyTuple_GET_SIZE(steps));
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(steps); ++i) {
        PyObject *step = at(steps, i);
        if (!tuple_size(step, 5) || !PyTuple_CheckExact(at(step, 3)) || !PyList_CheckExact(at(step, 4)))
            return bad("invalid graph step");
        const size_t first = links.size();
        PyObject *edges = at(step, 3);
        for (Py_ssize_t j = 0; j < PyTuple_GET_SIZE(edges); ++j) {
            PyObject *edge = at(edges, j);
            if (!tuple_size(edge, 3) || !PyLong_CheckExact(at(edge, 1)) || !PyLong_CheckExact(at(edge, 2)))
                return bad("invalid graph link");
            Py_ssize_t from = PyLong_AsSsize_t(at(edge, 1)), to = PyLong_AsSsize_t(at(edge, 2));
            if (from < 0 || to < 0) {
                if (!PyErr_Occurred()) PyErr_SetString(PyExc_IndexError, "negative graph slot");
                return false;
            }
            links.push_back({at(edge, 0), at(edge, 1), from, to});
        }
        code.push_back({at(step, 0), at(step, 1), at(step, 2), at(step, 4), first, links.size()});
        if (ops != Py_None && at(ops, i) != Py_None && !bind(code.back(), at(ops, i))) return false;
    }
    return true;
}

bool Program::bind(Instruction &ins, PyObject *spec) {
    if (!tuple_size(spec, 5) || !PyType_Check(at(spec, 0)) || !PyType_Check(at(spec, 2)) ||
        !PyTuple_CheckExact(at(spec, 3)) || !PyTuple_CheckExact(at(spec, 4)))
        return bad("invalid graph operation");
    ins.cls = at(spec, 0);
    ins.method = at(spec, 1);
    ins.array = at(spec, 2);
    ins.params = at(spec, 4);
    PyObject *checks = at(spec, 3), *p = ins.params;
    ins.check = guards.size();
    for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(checks); ++i) {
        PyObject *g = at(checks, i);
        if (!tuple_size(g, 3) || !PyUnicode_CheckExact(at(g, 1))) return bad("invalid graph guard");
        guards.push_back({at(g, 0), at(g, 1), at(g, 2)});
    }
    ins.until = guards.size();
    const Py_ssize_t n = PyTuple_GET_SIZE(p);
    if (!n || !PyUnicode_CheckExact(at(p, 0))) return bad("missing graph opcode");
    auto is = [p](const char *name) { return PyUnicode_CompareWithASCIIString(at(p, 0), name) == 0; };
    auto size = [p](int slot) -> Py_ssize_t {
        return PyLong_CheckExact(at(p, slot)) ? PyLong_AsSsize_t(at(p, slot)) : -1;
    };
    if (is("scalar") && n == 3 && PyFloat_CheckExact(at(p, 1)) && PyFloat_CheckExact(at(p, 2))) {
        ins.factor = PyFloat_AS_DOUBLE(at(p, 1));
        ins.bias = PyFloat_AS_DOUBLE(at(p, 2));
        ins.op = Op::Scalar;
    } else if (is("motion") && n == 6 && PyFloat_CheckExact(at(p, 3))) {
        ins.rows = size(2);
        ins.start = size(4);
        const auto stop = size(5);
        if (ins.rows <= 0 || ins.start < 0 || stop <= ins.start) return bad("invalid motion span");
        ins.width = stop - ins.start;
        ins.factor = PyFloat_AS_DOUBLE(at(p, 3));
        ins.op = Op::Motion;
    } else if (is("reorder") && n == 3 && (ins.width = size(2)) > 0) ins.op = Op::Reorder;
    else if (is("copy") && (n == 2 || n == 3) && (ins.width = size(1)) >= 0) ins.op = Op::Copy;
    else if (is("observation") && n == 1) ins.op = Op::Observation;
    else if (is("clock") && n == 3 && PyUnicode_CheckExact(at(p, 1)) && PyType_Check(at(p, 2))) ins.op = Op::Clock;
    else if (is("mux") && n == 2) ins.op = Op::Mux;
    else if (is("clamp") && n == 3) ins.op = Op::Clamp;
    else if (is("affine") && n == 3) ins.op = Op::Affine;
    else if (is("vector") && n == 4 && size(2) > 0 && size(3) > 0) ins.op = Op::Vector;
    else if (is("history") && n == 7) ins.op = Op::History;
    else if (is("pd") && n == 8) ins.op = Op::PD;
    else if (is("model") && n == 1) ins.op = Op::Model;
    else return bad("invalid graph opcode or operands");
    // Check the cross-language contract once, before executing any stateful node.
    if (!PyUnicode_CheckExact(ins.kind)) return bad("invalid graph kind");
    auto kind = [&ins](const char *name) { return PyUnicode_CompareWithASCIIString(ins.kind, name) == 0; };
    switch (ins.op) {
        case Op::Observation: {
            const char *name = PyUnicode_AsUTF8(ins.kind);
            if (name && !std::strncmp(name, "obs-", 4)) return true;
            break;
        }
        case Op::Clock: if (kind("proc-clock")) return true; break;
        case Op::Scalar: case Op::Affine: if (kind("proc-math")) return true; break;
        case Op::Vector: if (kind("proc-vector-math")) return true; break;
        case Op::Motion: if (kind("proc-motion-sample")) return true; break;
        case Op::Reorder: if (kind("proc-reorder")) return true; break;
        case Op::Mux: if (kind("proc-mux")) return true; break;
        case Op::Clamp: if (kind("proc-clamp")) return true; break;
        case Op::History: if (kind("proc-history")) return true; break;
        case Op::PD: if (kind("proc-pd")) return true; break;
        case Op::Model: if (kind("model-onnx")) return true; break;
        case Op::Copy: if (kind(n == 3 ? "out-mujoco" : "proc-action-hook")) return true; break;
        default: break;
    }
    return bad("graph opcode does not match node kind");
}

// Views only live until the current instruction returns. Use memcpy for
// potentially unaligned NumPy slices, including a read-only reference track.
struct View {
    Py_buffer b{};
    ~View() { if (b.obj) PyBuffer_Release(&b); }
    const char *bytes() const { return static_cast<const char *>(b.buf); }
    Py_ssize_t floats() const { return b.len / sizeof(float); }
    bool read(PyObject *obj, PyObject *array, int ndim = 1, bool indices = false) {
        if (reinterpret_cast<PyObject *>(Py_TYPE(obj)) != array ||
            PyObject_GetBuffer(obj, &b, PyBUF_FORMAT | PyBUF_C_CONTIGUOUS) < 0) return false;
        if (!b.buf || !b.shape || b.suboffsets || b.ndim != ndim || b.len <= 0 || !b.format) return false;
        if (indices) return b.itemsize == 8 && (std::strcmp(b.format, "l") == 0 ||
            std::strcmp(b.format, "q") == 0) && b.len / 8 == b.shape[0];
        return b.itemsize == sizeof(float) && std::strcmp(b.format, "f") == 0 &&
               (ndim == 2 || floats() == b.shape[0]);
    }
};

bool put_float(View &out, double value) {
    if (out.floats() != 1 || !(std::abs(value) <= std::numeric_limits<float>::max()) ||
        (value != 0 && std::abs(value) < std::numeric_limits<float>::min())) return false;
    const float rounded = static_cast<float>(value);
    std::memcpy(out.b.buf, &rounded, sizeof(float));
    return true;
}

bool gather(const Instruction &ins, const View &x, View &out) {
    View indices;
    if (x.floats() != ins.width || !indices.read(at(ins.params, 1), ins.array, 1, true) ||
        indices.b.shape[0] != out.floats()) return false;
    // Stage the entire gather, as NumPy advanced indexing does even if
    // the destination happens to alias the source or the indices.
    float staged[256];
    if (out.floats() > 256) return false;
    for (Py_ssize_t i = 0; i < out.floats(); ++i) {
        int64_t index;
        std::memcpy(&index, indices.bytes() + i * sizeof(index), sizeof(index));
        if (index < 0 || index >= ins.width) return false;
        std::memcpy(staged + i, x.bytes() + index * sizeof(float), sizeof(float));
    }
    std::memcpy(out.b.buf, staged, out.b.len);
    return true;
}

bool direct(const Instruction &ins, PyObject *inputs, PyObject *output, PyObject *frame) {
    PyObject *p = ins.params;
    const Py_ssize_t n = PyList_GET_SIZE(inputs);
    auto input = [inputs](int i) { return PyList_GET_ITEM(inputs, i); };
    for (Py_ssize_t i = 0; i < n; ++i) {
        if (reinterpret_cast<PyObject *>(Py_TYPE(input(i))) != ins.array) return false;
    }
    auto done = [](PyObject *result) {
        Ref status(result);
        return result == Py_True;
    };
    switch (ins.op) {
        case Op::PD: return plan_position_pd(ins.proc, p, inputs, output);
        case Op::History: return plan_history(ins.proc, p, inputs, output);
        case Op::Mux: {
            PyObject *args[] = {inputs, at(p, 1), output};
            return done(plan_mux(args));
        }
        case Op::Affine: case Op::Clamp: {
            if (n != 1) return false;
            PyObject *args[] = {input(0), at(p, 1), at(p, 2), output};
            if (ins.op == Op::Affine) return done(plan_affine(args));
            if (done(plan_clamp(args))) return true;
            return !PyErr_Occurred() && plan_clip(args[0], args[1], args[2], output);
        }
        case Op::Vector: {
            if (n != 2) return false;
            View left, right;
            if (!left.read(input(0), ins.array) || !right.read(input(1), ins.array) ||
                left.floats() != PyLong_AsSsize_t(at(p, 2)) ||
                right.floats() != PyLong_AsSsize_t(at(p, 3))) return false;
            PyObject *args[] = {at(p, 1), input(0), input(1), output};
            return done(plan_vector(args));
        }
        default: break;
    }
    View out;
    if (!out.read(output, ins.array) || out.b.readonly) return false;
    if (ins.op == Op::Clock) {
        // Only the SDK frame has known plain time/index fields. Let a custom
        // frame's properties run once, in the original processor.
        if (n || reinterpret_cast<PyObject *>(Py_TYPE(frame)) != at(p, 2)) return false;
        Ref value(PyObject_GetAttr(frame, at(p, 1)));
        if (!value || !(PyFloat_CheckExact(value.get()) || PyLong_CheckExact(value.get()))) return false;
        const double time = PyFloat_AsDouble(value.get());
        return time >= 0 && put_float(out, time);
    }
    View x;
    if (n != 1 || !x.read(input(0), ins.array)) return false;
    if (ins.op == Op::Reorder) return gather(ins, x, out);
    if (ins.op == Op::Copy) {
        if (x.floats() != ins.width || out.floats() != ins.width) return false;
        if (tuple_size(p, 3)) {
            PyObject *dims = at(p, 2);
            if (!PyList_CheckExact(dims) || PyList_GET_SIZE(dims) != 1 ||
                !PyLong_CheckExact(PyList_GET_ITEM(dims, 0)) ||
                PyLong_AsSsize_t(PyList_GET_ITEM(dims, 0)) != ins.width) return false;
        }
        std::memmove(out.b.buf, x.b.buf, out.b.len);
        return true;
    }
    if (x.floats() != 1) return false;
    float scalar;
    std::memcpy(&scalar, x.b.buf, sizeof(float));
    if (!std::isfinite(scalar)) return false;
    const double value = scalar * ins.factor;
    if (ins.op == Op::Scalar) return put_float(out, value + ins.bias);
    View frames;
    if (ins.op != Op::Motion || !std::isfinite(value) || !frames.read(at(p, 1), ins.array, 2) ||
        frames.b.shape[0] != ins.rows || out.floats() != ins.width) return false;
    const auto columns = frames.b.shape[1];
    if (columns < ins.start + ins.width || columns > frames.floats() / ins.rows) return false;
    const auto index = static_cast<Py_ssize_t>(std::clamp(value, 0., double(ins.rows - 1)) + 0.5);
    if (index < 0 || index >= ins.rows) return false;
    std::memmove(out.b.buf, frames.bytes() + (index * columns + ins.start) * sizeof(float), out.b.len);
    return true;
}

PyObject* compute_error(PyObject* id, PyObject* kind) {
    if (!PyErr_ExceptionMatches(PyExc_Exception)) return nullptr;
#if PY_VERSION_HEX >= 0x030C0000
    Ref cause(PyErr_GetRaisedException());
#else
    PyObject *type, *value, *tb;
    PyErr_Fetch(&type, &value, &tb);
    PyErr_NormalizeException(&type, &value, &tb);
    Ref cause(value), traceback(tb), cls(type);
    if (cause && tb && PyException_SetTraceback(value, tb) < 0) return nullptr;
#endif
    if (!cause) return nullptr;
    Ref detail(PyObject_Format(cause.get(), nullptr));
    if (!detail) return nullptr;
    Ref message(PyUnicode_FromFormat("Node %S (%S) compute failed: %U", id, kind, detail.get()));
    if (!message) return nullptr;
    Ref error(PyObject_CallOneArg(PyExc_ValueError, message.get()));
    if (!error) return nullptr;
    PyException_SetContext(error.get(), Py_NewRef(cause.get()));
    PyException_SetCause(error.get(), cause.release());
    // PyErr_SetObject would replace the context inside an outer except block.
#if PY_VERSION_HEX >= 0x030C0000
    PyErr_SetRaisedException(error.release());
#else
    PyErr_Restore(Py_NewRef(PyExc_ValueError), error.release(), nullptr);
#endif
    return nullptr;
}

bool record_outputs(PyObject* data, PyObject* id, PyObject* processor, PyObject* buffers) {
    Ref outputs(PyObject_GetAttr(processor, buffers));
    if (!outputs) return false;
    Ref it(PyObject_GetIter(outputs.get()));
    if (!it) return false;
    for (Py_ssize_t slot = 0; ; ++slot) {
        Ref value(PyIter_Next(it.get()));
        if (!value) return !PyErr_Occurred();
        Ref key(slot ? PyUnicode_FromFormat("%S_out-%zd", id, slot) : Py_NewRef(id));
        if (!key || PyObject_SetItem(data, key.get(), value.get()) < 0) return false;
    }
}

// Compare the live instance and method, including hooks attached after compile.
bool matches(const Instruction &ins, const std::vector<Guard> &guards, PyObject *method, bool cached) {
    if (!cached && (reinterpret_cast<PyObject *>(Py_TYPE(ins.proc)) != ins.cls ||
        !PyMethod_Check(method) || PyMethod_GET_SELF(method) != ins.proc ||
        PyMethod_GET_FUNCTION(method) != ins.method)) return false;
    for (size_t i = ins.check; i < ins.until; ++i) {
        const auto &g = guards[i];
        if (cached && g.owner == ins.proc) continue;
        Ref value(PyObject_GetAttr(g.owner, g.name));
        if (!value) return false;
        if (value.get() == g.expected) continue;
        if (!PyMethod_Check(value.get()) || !PyMethod_Check(g.expected) ||
            PyMethod_GET_SELF(value.get()) != PyMethod_GET_SELF(g.expected) ||
            PyMethod_GET_FUNCTION(value.get()) != PyMethod_GET_FUNCTION(g.expected)) return false;
    }
    return true;
}

bool connect(const Link &edge, const Instruction &ins, PyObject *data, PyObject *buffers) {
    Ref outputs(PyObject_GetAttr(edge.source, buffers));
    if (!outputs) return false;
    PyObject *inputs = ins.inputs;
    Ref value;
    if (PyList_CheckExact(outputs.get()) && edge.from < PyList_GET_SIZE(outputs.get())) {
        PyObject *item = PyList_GET_ITEM(outputs.get(), edge.from);
        if (data == Py_None && edge.to < PyList_GET_SIZE(inputs) &&
            item == PyList_GET_ITEM(inputs, edge.to)) return true;
        value.reset(Py_NewRef(item));
    } else {
        value.reset(PyObject_GetItem(outputs.get(), edge.slot));
    }
    if (!value) return false;
    PyObject *item = data == Py_None ? value.release() : Py_NewRef(value.get());
    if (PyList_SetItem(inputs, edge.to, item) < 0) return false;
    if (data != Py_None) {
        Ref key(PyUnicode_FromFormat("%S_in-%zd", ins.id, edge.to));
        if (!key || PyObject_SetItem(data, key.get(), value.get()) < 0) return false;
        if (!edge.to) {
            Ref alias(PyUnicode_FromFormat("%S_in", ins.id));
            if (!alias || PyObject_SetItem(data, alias.get(), value.get()) < 0) return false;
        }
    }
    return true;
}

PyObject *Program::execute(PyObject *frame, PyObject *data) {
    Counts current;
    Ref getattr(PyMapping_GetItemString(PyEval_GetBuiltins(), "getattr"));
    if (!getattr) return nullptr;
    for (auto &ins : code) {
        for (size_t j = ins.first; j < ins.end; ++j)
            if (!connect(links[j], ins, data, buffers.get())) return nullptr;
        const bool candidate = data == Py_None && ins.op != Op::Callback;
        const auto tag = candidate && frame != Py_None && ins.op != Op::Model &&
                         ins.op != Op::History ? version(ins) : 0;
        if (PyErr_Occurred()) return compute_error(ins.id, ins.kind);
        const bool cached = unchanged(ins, tag);
        int pass = cached && ins.op == Op::Clock;
        if (!cached && frame != Py_None) {
            PyObject *args[] = {ins.proc, uses_frame.get(), Py_False};
            Ref flag(PyObject_Vectorcall(getattr.get(), args, 3, nullptr));
            if (!flag || (pass = PyObject_IsTrue(flag.get())) < 0) return compute_error(ins.id, ins.kind);
        }
        Ref method(cached ? nullptr : PyObject_GetAttr(ins.proc, compute.get()));
        if (!cached && !method) return compute_error(ins.id, ins.kind);
        const bool compiled = candidate && bool(pass) == (ins.op == Op::Clock) &&
            matches(ins, guards, method.get(), cached);
#if PY_VERSION_HEX < 0x030C0000
        if (compiled && !cached && tag) {
            ins.dict_tag = tag;
            ins.type_tag = Py_TYPE(ins.proc)->tp_version_tag;
        }
#endif
        if (compiled && ins.op != Op::Model) {
            bool executed = ins.op == Op::Observation;
            if (!executed) {
                Ref outputs(PyObject_GetAttr(ins.proc, buffers.get()));
                if (outputs && PyList_CheckExact(outputs.get()) && PyList_GET_SIZE(outputs.get()) == 1) {
                    Ref out(Py_NewRef(PyList_GET_ITEM(outputs.get(), 0)));
                    if (reinterpret_cast<PyObject *>(Py_TYPE(out.get())) == ins.array)
                        executed = direct(ins, ins.inputs, out.get(), frame);
                }
            }
            if (executed) {
                ++current.direct;
                continue;
            }
        }
        // Fallback is local to this node. Never replay upstream inference,
        // history, scene events or user callbacks when a guard stops matching.
        if (PyErr_Occurred()) {
            if (!PyErr_ExceptionMatches(PyExc_AttributeError) && !PyErr_ExceptionMatches(PyExc_BufferError) &&
                !PyErr_ExceptionMatches(PyExc_ValueError) && !PyErr_ExceptionMatches(PyExc_OverflowError))
                return compute_error(ins.id, ins.kind);
            PyErr_Clear();
        }
        if (cached) {
            method.reset(PyObject_GetAttr(ins.proc, compute.get()));
            if (!method) return compute_error(ins.id, ins.kind);
        }
        Ref empty;
        if (ins.first == ins.end) {
            empty.reset(PyList_New(0));
            if (!empty) return nullptr;
        }
        PyObject *args[] = {empty ? empty.get() : ins.inputs, frame};
        Ref result(PyObject_Vectorcall(method.get(), args, pass ? 2 : 1, nullptr));
        if (!result) return compute_error(ins.id, ins.kind);
        result.reset();
        if (compiled && ins.op == Op::Model) ++current.model;
        else ++current.fallback;
        if (data != Py_None && !record_outputs(data, ins.id, ins.proc, buffers.get())) return nullptr;
    }
    counts = current;
    Py_RETURN_NONE;
}

// GC must see the schedule: processors can refer back to the owning session
// through Python hooks. Capsules alone would make those cycles permanent.
struct Plan {
    PyObject_HEAD
    PyObject *steps, *ops;
    Program *program;
};

int traverse(Plan *self, visitproc visit, void *arg) {
    Py_VISIT(self->steps);
    Py_VISIT(self->ops);
    return 0;
}
int clear(Plan *self) {
    delete self->program;
    self->program = nullptr;
    Py_CLEAR(self->steps);
    Py_CLEAR(self->ops);
    return 0;
}
void destroy(Plan *self) {
    PyObject_GC_UnTrack(self);
    clear(self);
    auto *type = Py_TYPE(self);
    type->tp_free(reinterpret_cast<PyObject *>(self));
    Py_DECREF(type);
}

PyObject *build(PyTypeObject *type, PyObject *args, PyObject *kwargs) {
    PyObject *steps, *ops;
    if (kwargs && PyDict_Size(kwargs)) return PyErr_Format(PyExc_TypeError, "expected positional plan arguments");
    if (!PyArg_ParseTuple(args, "OO:Plan", &steps, &ops)) return nullptr;
    try {
        auto program = std::make_unique<Program>();
        if (!program->compile(steps, ops)) return nullptr;
        auto *self = reinterpret_cast<Plan *>(type->tp_alloc(type, 0));
        if (!self) return nullptr;
        self->steps = Py_NewRef(steps);
        self->ops = Py_NewRef(ops);
        self->program = program.release();
        return reinterpret_cast<PyObject *>(self);
    } catch (const std::bad_alloc &) {
        return PyErr_NoMemory();
    } catch (const std::length_error &) {
        return PyErr_NoMemory();
    }
}

PyObject *run(Plan *self, PyObject *args) {
    PyObject *frame, *data;
    if (!PyArg_ParseTuple(args, "OO:run", &frame, &data)) return nullptr;
    if (!self->program) return PyErr_Format(PyExc_RuntimeError, "cleared plan");
    return self->program->execute(frame, data);
}
PyObject *stats(Plan *self, void *) {
    if (!self->program) return PyErr_Format(PyExc_RuntimeError, "cleared plan");
    const Counts &n = self->program->counts;
    return Py_BuildValue("{s:n,s:n,s:n,s:n}", "steps", PyTuple_GET_SIZE(self->steps),
                         "native", n.direct, "model", n.model, "fallback", n.fallback);
}

PyMethodDef methods[] = {
    {"run", reinterpret_cast<PyCFunction>(run), METH_VARARGS, "Run one control step."},
    {nullptr, nullptr, 0, nullptr}
};
PyGetSetDef fields[] = {
    {"stats", reinterpret_cast<getter>(stats), nullptr, "Dispatch counts for the last successful step.", nullptr},
    {nullptr, nullptr, nullptr, nullptr, nullptr}
};
PyType_Slot slots[] = {
    {Py_tp_new, reinterpret_cast<void *>(build)},
    {Py_tp_traverse, reinterpret_cast<void *>(traverse)},
    {Py_tp_clear, reinterpret_cast<void *>(clear)},
    {Py_tp_dealloc, reinterpret_cast<void *>(destroy)},
    {Py_tp_methods, methods}, {Py_tp_getset, fields}, {0, nullptr},
};
PyType_Spec type_spec = {
    "omo._native.Plan", sizeof(Plan), 0, Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC, slots,
};
}  // namespace

int add_plan_type(PyObject *module) {
    Ref type(PyType_FromSpec(&type_spec));
    return type ? PyModule_AddObjectRef(module, "Plan", type.get()) : -1;
}

// One-shot entry for raw schedule diagnostics. PlanExecutor compiles once.
PyObject *run_graph(PyObject *, PyObject *args) {
    PyObject *steps, *data, *frame, *ops = Py_None;
    if (!PyArg_ParseTuple(args, "OOO|O:run_graph", &steps, &data, &frame, &ops)) return nullptr;
    try {
        Program program;
        return program.compile(steps, ops) ? program.execute(frame, data) : nullptr;
    } catch (const std::bad_alloc &) {
        return PyErr_NoMemory();
    } catch (const std::length_error &) {
        return PyErr_NoMemory();
    }
}
