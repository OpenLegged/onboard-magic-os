// Exercise the production reader and feedback cache without a ROS SDK or network.
#define PY_SSIZE_T_CLEAN
#include <atomic>
#include "periodic.hpp"
#include "ros1_fields.hpp"
#include "ros_mapping.hpp"

using Members = ros1_wire::Layout;
using MessageType = std::shared_ptr<Members>;
struct Message {
    const Members& fields;
    std::unique_ptr<ros1_wire::Data> storage;
    ros1_wire::Data* data;
    explicit Message(MessageType type)
        : fields(*type), storage(new ros1_wire::Data), data(storage.get()) {}
};
namespace omo_ros {
using ros1_wire::read_fields;
bool write_fields(const Members& layout, void* data, PyObject* values) {
    return ros1_wire::populate(layout, data, values, nullptr);
}
}
int64_t ros_clock_ns() { return 100000000000LL; }
#include "ros_reader.hpp"

struct Writer { bool ready = false; };
struct Node {
    std::vector<std::unique_ptr<ReaderBuffer>> readers;
    Writer& writer(size_t);
};
struct HeaderInteger {
    uint64_t maximum = 0;
    bool bound() const;
    void resolve(Message&, const std::string&);
    void write(uint64_t) const;
};
namespace ros_feedback {
using ros1_wire::Value;
using ros1_wire::has_field;
using ros1_wire::is_array;
}
#include "ros_command_header.hpp"
#include "ros_feedback.hpp"

struct RosStream { RosFeedback& feedback; };
bool stream_event(RosStream& stream, ReaderBuffer* reader) { return stream.feedback.observe(*reader); }

static PyObject* run(PyObject*, PyObject* args) {
    PyObject *schema, *config, *events;
    int monitor;
    if (!PyArg_ParseTuple(args, "OOOp", &schema, &config, &events, &monitor)) return nullptr;
    try {
        Node node;
        auto type = std::make_shared<Members>(schema);
        for (Py_ssize_t i = 0; i < PyList_Size(ros_live::get(config, "sources")); ++i)
            node.readers.emplace_back(new ReaderBuffer(type));
        RosFeedback feedback(node, config, monitor);
        RosStream stream{feedback};
        omo_joint::Ref result(PyList_New(0));
        ros_live::bind_endpoints(events, [&](size_t i, PyObject* packet) {
            auto& reader = *node.readers.at(i);
            if (!omo_ros::write_fields(*type, reader.staging->data, packet))
                throw std::runtime_error("invalid fixture packet");
            reader.accept(&stream);
            omo_joint::Ref sample(feedback.sample());
            if (!sample || PyList_Append(result.get(), sample.get())) throw std::runtime_error("sample failed");
        });
        return result.release();
    } catch (const std::exception& exc) {
        if (!PyErr_Occurred()) PyErr_SetString(PyExc_RuntimeError, exc.what());
        return nullptr;
    }
}
static PyMethodDef methods[] = {{"run", run, METH_VARARGS, nullptr}, {nullptr, nullptr, 0, nullptr}};
static PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_shared_feedback", nullptr, -1, methods, nullptr, nullptr, nullptr, nullptr
};
PyMODINIT_FUNC PyInit__shared_feedback() { return PyModule_Create(&module); }
