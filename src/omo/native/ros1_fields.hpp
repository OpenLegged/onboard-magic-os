#pragma once

// ROS 1 serializes fields in declaration order, without padding. Resolve
// generated Python classes once. Decoding, encoding and feedback path access
// require neither the GIL nor an installed C++ message package.
#include "joint_command.hpp"

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace ros1_wire {
struct Layout;

// A scalar retains its exact bits (including uint64 and negative zero).
// Nested messages and arrays reuse their storage across receives.
struct Data {
    uint64_t bits = 0;
    mutable size_t wire_offset = SIZE_MAX;  // integer position in the last encoded packet
    std::string text;
    std::vector<Data> children;
};

inline void check(bool ok, const char* problem) {
    if (!ok) throw std::runtime_error(problem);
}

enum class Kind { Signed, Unsigned, Real, Boolean, String, Message };
struct Field {
    std::string name;
    Kind kind;
    size_t width = 0;
    int64_t extent = -2;  // -2 scalar, -1 variable array, otherwise fixed size
    std::shared_ptr<const Layout> nested;
    bool time = false, nanos = false;

    bool array() const { return extent != -2; }
    bool integer() const { return kind == Kind::Signed || kind == Kind::Unsigned; }
    uint64_t mask() const { return UINT64_MAX >> (64 - width * 8); }
    uint64_t maximum() const { return nanos ? 999999999 : mask() >> (kind == Kind::Signed); }
    int64_t signed_number(uint64_t bits) const {
        // Sign-extend the low width bytes without signed overflow at INT64_MIN.
        return bits <= maximum() ? static_cast<int64_t>(bits) : -1 - static_cast<int64_t>(mask() - bits);
    }
    double real(uint64_t bits) const {
        double value;
        if (width == 4) {
            uint32_t truncated = static_cast<uint32_t>(bits);
            float single;
            std::memcpy(&single, &truncated, 4);
            value = single;
        } else std::memcpy(&value, &bits, 8);
        check(std::isfinite(value), "non-finite ROS 1 number");
        return value;
    }
    void set_real(Data& item, double value) const {
        check(std::isfinite(value), "non-finite ROS 1 number");
        if (width == 4) {
            check(std::abs(value) <= std::numeric_limits<float>::max(), "ROS 1 float32 overflow");
            const float single = static_cast<float>(value);
            uint32_t bits;
            std::memcpy(&bits, &single, 4);
            item.bits = bits;
        } else std::memcpy(&item.bits, &value, 8);
    }
};

inline std::string name_of(PyObject* obj) {
    Py_ssize_t n = 0;
    const char* text = PyUnicode_Check(obj) ? PyUnicode_AsUTF8AndSize(obj, &n) : nullptr;
    check(text && n && !std::memchr(text, 0, n), "invalid ROS 1 field name or type");
    return {text, static_cast<size_t>(n)};
}

struct Layout {
    std::vector<Field> fields;
    size_t minimum = 0;  // minimum bytes of one instance, excluding variable contents

    size_t find(const std::string& key) const {
        for (size_t i = 0; i < fields.size(); ++i) if (fields[i].name == key) return i;
        return fields.size();
    }

    explicit Layout(PyObject* schema, bool time = false, size_t depth = 0) {
        check(PyTuple_Check(schema) && depth < 100, "invalid ROS 1 message layout");
        for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(schema); ++i) {
            auto* row = PyTuple_GET_ITEM(schema, i);
            check(omo_joint::tuple(row, 4), "invalid ROS 1 slot");
            Field field{};
            field.name = name_of(PyTuple_GET_ITEM(row, 0));
            check(find(field.name) == fields.size(), "duplicate ROS 1 slot");
            const auto kind = name_of(PyTuple_GET_ITEM(row, 1));
            auto* count = PyTuple_GET_ITEM(row, 2);
            if (count != Py_None) {
                check(PyLong_CheckExact(count), "invalid ROS 1 array length");
                field.extent = PyLong_AsLongLong(count);
                check(!PyErr_Occurred() && field.extent >= -1 && field.extent <= UINT32_MAX,
                      "invalid ROS 1 array length");
            }
            auto* child = PyTuple_GET_ITEM(row, 3);
            if (child != Py_None) {
                field.kind = Kind::Message;
                field.time = kind == "time" || kind == "duration";
                field.nested = std::make_shared<Layout>(child, field.time, depth + 1);
            } else if (kind == "string") field.kind = Kind::String;
            else if (kind == "bool") { field.kind = Kind::Boolean; field.width = 1; }
            else if (kind == "float32" || kind == "float64") {
                field.kind = Kind::Real;
                field.width = kind == "float32" ? 4 : 8;
            } else {
                field.kind = kind[0] == 'u' || kind == "char" ? Kind::Unsigned : Kind::Signed;
                if (kind == "uint8" || kind == "int8" || kind == "char" || kind == "byte") field.width = 1;
                else if (kind == "uint16" || kind == "int16") field.width = 2;
                else if (kind == "uint32" || kind == "int32") field.width = 4;
                else if (kind == "uint64" || kind == "int64") field.width = 8;
                else throw std::runtime_error("unsupported ROS 1 type: " + kind);
                field.nanos = time && field.name == "nanosec";
            }
            const auto bytes = field.nested ? field.nested->minimum : field.width ? field.width : 4;
            const uint64_t increment = field.extent == -1 ? 4 : bytes * (field.array() ? field.extent : 1);
            check(increment <= UINT32_MAX - minimum, "oversized ROS 1 message layout");
            minimum += increment;
            fields.push_back(std::move(field));
        }
    }
};

inline bool has_field(const Layout& layout, const std::string& name) {
    return layout.find(name) != layout.fields.size();
}

struct Path {
    std::vector<size_t> indices;
    const Field* field = nullptr;

    Path(const Layout& layout, const std::string& name) {
        const Layout* current = &layout;
        for (size_t pos = 0;;) {
            const auto end = name.find('.', pos);
            auto i = current->find(name.substr(pos, end - pos));
            if (i == current->fields.size()) throw std::runtime_error("unknown ROS 1 field: " + name);
            indices.push_back(i);
            field = &current->fields[i];
            if (end == std::string::npos) return;
            check(!field->array() && field->nested, "invalid ROS 1 path through array or scalar");
            current = field->nested.get();
            pos = end + 1;
        }
    }
    const Data& resolve(const void* msg) const {
        auto* item = static_cast<const Data*>(msg);
        for (auto i : indices) item = &item->children.at(i);
        return *item;
    }
};

inline bool is_array(const Layout& layout, const std::string& name) {
    return Path(layout, name).field->array();
}

inline void write_integer(uint8_t* dest, size_t width, uint64_t n) {
    for (size_t i = 0; i < width; ++i) dest[i] = static_cast<uint8_t>(n >> (8 * i));
}

struct Value : Path {
    Value(const Layout& layout, const std::string& name, bool array = false) : Path(layout, name) {
        check(field->array() == array, "feedback field shape differs from YAML");
    }
    bool integer() const { return field->integer(); }
    bool compound() const { return field->nested != nullptr; }
    const Layout& nested() const {
        check(compound(), "expected nested ROS 1 message");
        return *field->nested;
    }
    size_t count(const void* msg) const { return field->array() ? resolve(msg).children.size() : 1; }
    const Data& item(const void* msg, size_t i = 0) const {
        const auto& value = resolve(msg);
        return field->array() ? value.children.at(i) : value;
    }
    const void* at(const void* msg, size_t i = 0) const { return &item(msg, i); }
    const std::string& string(const void* msg, size_t i = 0) const {
        check(field->kind == Kind::String, "expected string feedback");
        return item(msg, i).text;
    }
    int64_t joint_id(const void* msg, size_t i) const {
        const auto bits = item(msg, i).bits;
        // Reject two's-complement negative values before the narrowing cast.
        check(integer() && bits <= field->maximum() && bits <= INT64_MAX, "invalid ROS 1 joint id");
        return static_cast<int64_t>(bits);
    }
    bool flag(const void* msg) const {
        check(field->kind == Kind::Boolean && !field->array(), "expected boolean hardware status");
        return item(msg).bits != 0;
    }
    double number(const void* msg, size_t i = 0) const {
        auto bits = item(msg, i).bits;
        switch (field->kind) {
            case Kind::Real: return field->real(bits);
            case Kind::Signed: return static_cast<double>(field->signed_number(bits));
            case Kind::Unsigned: return static_cast<double>(bits);
            default: throw std::runtime_error("expected numeric ROS 1 feedback");
        }
    }
    void set_unsigned(void* msg, uint64_t n) const {
        check(integer() && !field->array() && n <= field->maximum(), "invalid ROS 1 header integer");
        const_cast<Data&>(resolve(msg)).bits = n;
    }
    uint8_t* wire_address(const void* msg, std::vector<uint8_t>& bytes) const {
        check(integer() && !field->array(), "invalid ROS 1 header integer");
        const auto offset = resolve(msg).wire_offset;
        check(offset <= bytes.size() && field->width <= bytes.size() - offset,
              "invalid ROS 1 packet offset");
        return bytes.data() + offset;
    }
    void patch_unsigned(const void* msg, std::vector<uint8_t>& bytes, uint64_t n) const {
        auto* dest = wire_address(msg, bytes);
        check(n <= field->maximum(), "invalid ROS 1 header integer");
        write_integer(dest, field->width, n);
    }
};

namespace detail {
// Bounds are checked before any wire-controlled allocation. The extra element
// budget covers sequences of empty messages, whose wire size is zero.
struct Budget {
    size_t left = 1024 * 1024;
    void resize(Data& data, size_t size) {
        check(size <= left, "ROS 1 message has too many elements");
        left -= size;
        data.children.resize(size);
    }
};

inline void defaults(const Layout& layout, Data& data, Budget& budget) {
    budget.resize(data, layout.fields.size());
    for (size_t i = 0; i < layout.fields.size(); ++i) {
        const auto& field = layout.fields[i];
        auto& slot = data.children[i];
        auto clear = [&](Data& item) {
            item.wire_offset = SIZE_MAX;
            if (field.nested) defaults(*field.nested, item, budget);
            else if (field.kind == Kind::String) item.text.clear();
            else item.bits = 0;
        };
        if (field.array()) {
            budget.resize(slot, field.extent < 0 ? 0 : field.extent);
            for (auto& item : slot.children) clear(item);
        } else clear(slot);
    }
}

struct Input : Budget {
    const uint8_t* p;
    size_t left_bytes;

    uint64_t take(size_t width) {
        check(width <= left_bytes, "truncated ROS 1 message");
        uint64_t n = 0;
        for (size_t i = 0; i < width; ++i) n |= uint64_t(p[i]) << (8 * i);
        left_bytes -= width;
        p += width;
        return n;
    }
    void read(const Layout& layout, Data& data) {
        resize(data, layout.fields.size());
        for (size_t i = 0; i < layout.fields.size(); ++i) {
            const auto& field = layout.fields[i];
            auto& slot = data.children[i];
            auto one = [&](Data& value) {
                value.wire_offset = SIZE_MAX;
                if (field.nested) read(*field.nested, value);
                else if (field.kind == Kind::String) {
                    const auto n = take(4);
                    check(n <= left_bytes, "truncated ROS 1 string");
                    value.text.assign(reinterpret_cast<const char*>(p), n);
                    p += n;
                    left_bytes -= n;
                } else {
                    value.bits = take(field.width);
                    if (field.kind == Kind::Real) field.real(value.bits);
                    if (field.kind == Kind::Boolean) check(value.bits <= 1, "invalid ROS 1 boolean");
                    if (field.nanos) check(value.bits < 1000000000, "invalid ROS 1 nanoseconds");
                }
            };
            if (!field.array()) one(slot);
            else {
                const auto n = field.extent < 0 ? take(4) : static_cast<uint64_t>(field.extent);
                const auto width = field.nested ? field.nested->minimum : field.width ? field.width : 4;
                check(!width || n <= left_bytes / width, "truncated ROS 1 array");
                resize(slot, n);
                for (auto& item : slot.children) one(item);
            }
        }
    }
};

struct Output {
    std::vector<uint8_t>& bytes;
    void put(uint64_t n, size_t width) {
        for (size_t i = 0; i < width; ++i) bytes.push_back(static_cast<uint8_t>(n >> (8 * i)));
    }
    void write(const Layout& layout, const Data& data) {
        for (size_t i = 0; i < layout.fields.size(); ++i) {
            const auto& field = layout.fields[i];
            const auto& slot = data.children.at(i);
            auto one = [&](const Data& value) {
                if (field.nested) write(*field.nested, value);
                else if (field.kind == Kind::String) {
                    put(value.text.size(), 4);
                    bytes.insert(bytes.end(), value.text.begin(), value.text.end());
                } else {
                    if (field.integer()) value.wire_offset = bytes.size();
                    put(value.bits, field.width);
                }
            };
            if (!field.array()) one(slot);
            else {
                if (field.extent == -1) put(slot.children.size(), 4);
                for (const auto& item : slot.children) one(item);
            }
        }
    }
};

using omo_joint::Ref;

inline PyObject* read(const Layout& layout, const Data& data) {
    Ref dict(PyDict_New());
    if (!dict) return nullptr;
    for (size_t i = 0; i < layout.fields.size(); ++i) {
        const auto& field = layout.fields[i];
        const auto& slot = data.children.at(i);
        auto one = [&](const Data& item) -> PyObject* {
            switch (field.kind) {
                case Kind::String: return PyUnicode_DecodeUTF8(item.text.data(), item.text.size(), nullptr);
                case Kind::Boolean: return PyBool_FromLong(item.bits);
                case Kind::Signed: return PyLong_FromLongLong(field.signed_number(item.bits));
                case Kind::Unsigned: return PyLong_FromUnsignedLongLong(item.bits);
                case Kind::Real: return PyFloat_FromDouble(field.real(item.bits));
                case Kind::Message: return read(*field.nested, item);
            }
            throw std::runtime_error("unknown ROS 1 type");
        };
        Ref value;
        if (!field.array()) value.reset(one(slot));
        else {
            value.reset(PyList_New(slot.children.size()));
            if (!value) return nullptr;
            for (size_t j = 0; j < slot.children.size(); ++j) {
                auto* element = one(slot.children[j]);
                if (!element) return nullptr;
                PyList_SET_ITEM(value.get(), j, element);
            }
        }
        if (!value || PyDict_SetItemString(dict.get(), field.name.c_str(), value.get()) < 0)
            return nullptr;
    }
    return dict.release();
}

inline void store_string(Data& slot, PyObject* obj) {
    Py_ssize_t n = 0;
    const auto* text = PyUnicode_CheckExact(obj) ? PyUnicode_AsUTF8AndSize(obj, &n) : nullptr;
    check(text && n <= UINT32_MAX, "expected ROS 1 string");
    slot.text.assign(text, n);
}

inline void size_array(const Field& field, Data& slot, Py_ssize_t count, Budget& budget) {
    if (field.extent != -1) {
        check(count == field.extent, "incorrect fixed ROS 1 array length");
        return;
    }
    budget.resize(slot, count);
    if (field.nested)
        for (auto& row : slot.children) defaults(*field.nested, row, budget);
}

inline void fill(const Layout& layout, Data& data, PyObject* dict, Budget& budget) {
    check(PyDict_Check(dict), "expected ROS 1 field mapping");
    PyObject *key, *value;
    Py_ssize_t pos = 0;
    while (PyDict_Next(dict, &pos, &key, &value)) {
        const auto name = name_of(key);
        const auto index = layout.find(name);
        if (index == layout.fields.size()) throw std::runtime_error("unknown ROS 1 field: " + name);
        const auto& field = layout.fields[index];
        auto& slot = data.children[index];
        auto one = [&](Data& item, PyObject* obj) {
            switch (field.kind) {
                case Kind::String:
                    return store_string(item, obj);
                case Kind::Boolean:
                    check(PyBool_Check(obj), "expected ROS 1 boolean");
                    item.bits = obj == Py_True;
                    return;
                case Kind::Signed: {
                    check(PyLong_CheckExact(obj), "expected ROS 1 integer");
                    const auto n = PyLong_AsLongLong(obj);
                    const auto max = static_cast<int64_t>(field.maximum());
                    check(!PyErr_Occurred() && n >= (field.nanos ? 0 : -1 - max) && n <= max,
                          "ROS 1 signed integer out of range");
                    item.bits = static_cast<uint64_t>(n) & field.mask();
                    return;
                }
                case Kind::Unsigned:
                    check(PyLong_CheckExact(obj), "expected ROS 1 integer");
                    item.bits = PyLong_AsUnsignedLongLong(obj);
                    check(!PyErr_Occurred() && item.bits <= field.maximum(),
                          "ROS 1 unsigned integer out of range");
                    return;
                case Kind::Real:
                    check(PyFloat_CheckExact(obj) || PyLong_CheckExact(obj), "expected ROS 1 number");
                    field.set_real(item, PyFloat_AsDouble(obj));
                    check(!PyErr_Occurred(), "ROS 1 real number out of range");
                    return;
                case Kind::Message:
                    if (field.time)
                        check(PyDict_Check(obj) && PyDict_Size(obj) == 2, "expected sec and nanosec");
                    return fill(*field.nested, item, obj, budget);
            }
        };
        if (!field.array()) one(slot, value);
        else {
            check(PyList_Check(value) || PyTuple_Check(value), "expected ROS 1 array");
            const auto count = PySequence_Fast_GET_SIZE(value);
            size_array(field, slot, count, budget);
            for (Py_ssize_t i = 0; i < count; ++i)
                one(slot.children[i], PySequence_Fast_GET_ITEM(value, i));
        }
    }
}

// Assemble a flat joint command directly in the generated sequence. Nested
// mappings use the ordinary Python command encoder when this returns false.
struct JointRows {
    const Layout& root;
    Data& data;
    Budget& budget;
    Data* rows = nullptr;
    const Layout* layout = nullptr;
    size_t columns[6] = {};
    Py_ssize_t width = 0;

    static size_t column(const Layout& layout, PyObject* path) {
        if (!omo_joint::tuple(path, 1)) return layout.fields.size();
        return layout.find(name_of(PyTuple_GET_ITEM(path, 0)));
    }
    bool begin(PyObject* items, PyObject* paths, Py_ssize_t count, const omo_joint::Columns& selected) {
        const auto index = column(root, items);
        if (index == root.fields.size()) return false;
        const auto& sequence = root.fields[index];
        if (!sequence.array() || !sequence.nested) return false;
        layout = sequence.nested.get();
        width = PyTuple_GET_SIZE(paths);
        for (Py_ssize_t i = 0; i < width; ++i) {
            const auto c = column(*layout, PyTuple_GET_ITEM(paths, i));
            if (c == layout->fields.size()) return false;
            const auto& field = layout->fields[c];
            const auto kind = selected.order[i] == omo_joint::Name ? Kind::String : Kind::Real;
            if (field.array() || field.kind != kind) return false;
            columns[i] = c;
        }
        rows = &data.children[index];
        size_array(sequence, *rows, count, budget);
        return true;
    }
    bool write(Py_ssize_t i, const omo_joint::Row& row, const omo_joint::Columns& selected) const {
        auto& fields = rows->children[i].children;
        for (Py_ssize_t j = 0; j < width; ++j) {
            const auto c = columns[j];
            const auto source = selected.order[j];
            if (source == omo_joint::Name) store_string(fields[c], row.name);
            else layout->fields[c].set_real(fields[c], row.values[source]);
        }
        return true;
    }
};
} // namespace detail

struct Column : Path {
    Column(const Layout& layout, const std::string& path, bool array) : Path(layout, path) {
        check(field->array() == array, "command field shape differs from YAML");
    }
    const Layout& nested() const {
        check(bool(field->nested), "expected nested ROS 1 command");
        return *field->nested;
    }
    Data& base(void* data) const {
        auto* slot = static_cast<Data*>(data);
        for (auto index : indices) slot = &slot->children.at(index);
        return *slot;
    }
    void resize(void* data, size_t size, detail::Budget& budget) const {
        if (field->array()) detail::size_array(*field, base(data), size, budget);
    }
    Data* at(void* data, size_t i) const {
        auto& slot = base(data);
        return field->array() ? &slot.children.at(i) : &slot;
    }
    void name(void* data, size_t i, PyObject* value) const {
        check(field->kind == Kind::String, "expected ROS 1 command string");
        detail::store_string(*at(data, i), value);
    }
    void joint_id(void* data, size_t i, PyObject* value) const {
        const auto n = PyLong_AsUnsignedLongLong(value);
        check(!PyErr_Occurred() && field->integer() && n <= field->maximum(),
              "invalid ROS 1 command joint id");
        at(data, i)->bits = n;
    }
    void number(void* data, size_t i, double value) const {
        check(field->kind == Kind::Real, "expected ROS 1 command number");
        field->set_real(*at(data, i), value);
    }
};

inline void reset(const Layout& layout, Data& data) {
    detail::Budget budget;
    detail::defaults(layout, data, budget);
}

inline void decode(const Layout& layout, Data& data, const uint8_t* bytes, size_t size) {
    check((bytes || !size) && size >= layout.minimum && size <= UINT32_MAX,
          "invalid ROS 1 message length");
    detail::Input input{{}, bytes, size};
    input.read(layout, data);
    check(!input.left_bytes, "trailing ROS 1 bytes");
}

inline void encode(const Layout& layout, const Data& data, std::vector<uint8_t>& bytes) {
    bytes.clear();
    bytes.reserve(layout.minimum);
    detail::Output{bytes}.write(layout, data);
    check(bytes.size() <= UINT32_MAX, "oversized ROS 1 message");
}

inline PyObject* read_fields(const Layout& layout, const void* data) {
    try {
        return detail::read(layout, *static_cast<const Data*>(data));
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return nullptr;
    }
}

inline bool populate(const Layout& layout, void* data, PyObject* dict, PyObject* joints = nullptr) {
    try {
        auto& message = *static_cast<Data*>(data);
        detail::Budget budget;
        detail::defaults(layout, message, budget);
        detail::fill(layout, message, dict, budget);
        if (!joints) return true;
        PyObject *plan, *by_name, *targets, *state;
        if (!PyArg_UnpackTuple(joints, "joint_command", 4, 4, &plan, &by_name, &targets, &state))
            return false;
        detail::JointRows rows{layout, message, budget};
        return omo_joint::assemble<true>(plan, by_name, targets, state, rows);
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return false;
    }
}
} // namespace ros1_wire
