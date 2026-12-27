// Exercise the native data path in memory without linking roscpp.
#define PY_SSIZE_T_CLEAN
#include "ros1_fields.hpp"
#include "periodic.hpp"
#include <atomic>

// Supply the minimal transport envelope for the production ROS 1/2 mapping
// code. No ROS installation, publisher or background thread is involved.
namespace {
#include "ros_mapping.hpp"
using Members = ros1_wire::Layout;
using MessageType = const Members*;
struct Message {
    const Members& fields;
    ros1_wire::Data* data = new ros1_wire::Data;
    explicit Message(MessageType layout) : fields(*layout) {}
    Message(Message&& other) noexcept : fields(other.fields), data(std::exchange(other.data, nullptr)) {}
    ~Message() { delete data; }
    void seal() {}
};
namespace omo_ros {
using ros1_wire::read_fields;
inline bool write_fields(const Members& schema, void* data, PyObject* fields) {
    return ros1_wire::populate(schema, data, fields);
}
}
int64_t ros_clock_ns() { return 10000000000LL; }
#include "ros_reader.hpp"
struct Writer {
    Message message;
    bool ready = false, publishing = false;
    uint64_t generation = 0;
};
struct Node {
    std::vector<std::unique_ptr<ReaderBuffer>> readers;
    std::shared_ptr<RosStream> stream;
    Writer& writer(size_t) { throw std::runtime_error("no transport"); }
};
Node& get(PyObject*) { throw std::runtime_error("no transport"); }
struct HeaderInteger {
    uint64_t maximum = 0;
    bool bound() const { return false; }
    void resolve(Message&, const std::string&) { throw std::runtime_error("no transport"); }
    void write(uint64_t) const {}
};
namespace ros_feedback {
using ros1_wire::Value;
using ros1_wire::has_field;
using ros1_wire::is_array;
}
#include "ros_command_header.hpp"
#include "ros_feedback.hpp"
struct RosStream {
    struct Port { ros_live::StreamWriters writers; };
    Port* port;
    RosFeedback* feedback;
    bool closing = false;
    bool writing() const { return false; }
};
bool stream_event(RosStream& stream, ReaderBuffer* reader) { return stream.feedback->observe(*reader); }
namespace ros_output {
using Budget = ros1_wire::detail::Budget;
using ros1_wire::Column;
inline void clear(Message& message, Budget& budget) {
    ros1_wire::detail::defaults(message.fields, *message.data, budget);
}
}
#include "ros_output_plan.hpp"

PyObject* feedback(PyObject*, PyObject* args) {
    PyObject *schema, *config, *messages;
    int monitor = 0;
    if (!PyArg_ParseTuple(args, "OOO!|p", &schema, &config, &PyList_Type, &messages, &monitor)) return nullptr;
    try {
        Members layout(schema);
        Node node;
        auto& reader = *node.readers.emplace_back(std::make_unique<ReaderBuffer>(&layout));
        RosFeedback input(node, config, monitor);
        RosStream stream{nullptr, &input};
        omo_joint::Ref results(PyList_New(0));
        if (!results) return nullptr;
        for (Py_ssize_t i = 0; i < PyList_GET_SIZE(messages); ++i) {
            if (!ros1_wire::populate(layout, reader.staging->data, PyList_GET_ITEM(messages, i))) return nullptr;
            reader.accept(&stream);
            omo_joint::Ref sample(input.sample());
            if (!sample || PyList_Append(results.get(), sample.get()) < 0) return nullptr;
        }
        return results.release();
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return nullptr;
    }
}

PyObject* command(PyObject*, PyObject* args) {
    PyObject *schema, *part, *type, *attrs, *targets;
    if (!PyArg_ParseTuple(args, "OOOOO!", &schema, &part, &type, &attrs, &PyDict_Type, &targets))
        return nullptr;
    try {
        Members layout(schema);
        Message msg(&layout);
        ros_output::Budget budget;
        ros_output::clear(msg, budget);
        omo_joint::Ref seen(PySet_New(nullptr));
        if (!seen) return nullptr;
        ros_output::Part output(layout, part, omo_joint::available_fields(attrs), seen.get());
        output.write(msg.data, budget, targets, type, attrs);
        return ros1_wire::read_fields(layout, msg.data);
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return nullptr;
    }
}
} // namespace

using namespace ros1_wire;

static PyObject* roundtrip(PyObject*, PyObject* args) {
    PyObject *schema, *input, *joints = Py_None;
    const char *path = nullptr, *operation = "";
    unsigned long long n = 0;
    if (!PyArg_ParseTuple(args, "OO|OsKs", &schema, &input, &joints, &path, &n, &operation))
        return nullptr;
    try {
        Layout layout(schema);
        Data data;
        if (PyBytes_Check(input)) {
            auto* p = reinterpret_cast<const uint8_t*>(PyBytes_AS_STRING(input));
            decode(layout, data, p, PyBytes_GET_SIZE(input));
        } else if (!populate(layout, &data, input, joints == Py_None ? nullptr : joints)) {
            if (PyErr_Occurred()) return nullptr;
            Py_RETURN_NOTIMPLEMENTED;
        }

        std::string op(operation);
        std::vector<uint8_t> bytes;
        if (op == "set") Value(layout, path).set_unsigned(&data, n);
        encode(layout, data, bytes);
        if (op == "inspect") {
            Value rows(layout, path, true);
            check(is_array(layout, path) && rows.compound(), "missing compound array");
            const auto* row = rows.at(&data, n);
            Value name(rows.nested(), "name"), effort(rows.nested(), "tau");
            return Py_BuildValue("nsdi", static_cast<Py_ssize_t>(rows.count(&data)),
                                 name.string(row).c_str(), effort.number(row),
                                 Value(layout, "enabled").flag(&data));
        }
        if (path && op != "set") {
            if (op == "truncate") bytes.pop_back();
            if (op == "reset") reset(layout, data);
            if (op == "decode") decode(layout, data, bytes.data(), bytes.size());
            Value(layout, path).patch_unsigned(&data, bytes, n);
        }
        decode(layout, data, bytes.data(), bytes.size());
        auto* result = read_fields(layout, &data);
        if (!result) return nullptr;
        return Py_BuildValue("Ny#", result, bytes.empty() ? "" : reinterpret_cast<char*>(bytes.data()),
                             static_cast<Py_ssize_t>(bytes.size()));
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, exc.what());
        return nullptr;
    }
}

static PyMethodDef methods[] = {
    {"roundtrip", roundtrip, METH_VARARGS, nullptr},
    {"feedback", feedback, METH_VARARGS, nullptr},
    {"command", command, METH_VARARGS, nullptr},
    {nullptr, nullptr, 0, nullptr}
};
static PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_ros1_wire_probe", nullptr, -1, methods,
    nullptr, nullptr, nullptr, nullptr
};
PyMODINIT_FUNC PyInit__ros1_wire_probe() { return PyModule_Create(&module); }
