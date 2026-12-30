// Typed ROS 2 I/O for paired simulation and live adapters. No vendor headers.
#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rcl/graph.h>
#include <utility>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <chrono>
#include <algorithm>
#include <array>
#include <atomic>
#include <optional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "ros_typesupport.hpp"
#include "ros_fields.hpp"
#include "ros_joint_command.hpp"
#include "periodic.hpp"
#include "ros_dds_gid.hpp"

namespace {
using omo_ros::Members;
using namespace std::chrono;
constexpr char capsule_name[] = "omo.ros.node";

void check(rcl_ret_t result) {
    if (result == RCL_RET_OK) return;
    std::string error = rcl_get_error_string().str;
    rcl_reset_error();
    throw std::runtime_error(error);
}

void finish(rcl_ret_t result) noexcept {
    if (result != RCL_RET_OK) rcl_reset_error();
}

namespace typesupport = omo_ros::typesupport;

// Keep both shared libraries loaded until the endpoint and its message die.
struct Message {
    typesupport::Libraries libraries;
    const rosidl_message_type_support_t* type;
    const Members& fields;
    void* data = nullptr;

    explicit Message(const std::string& name)
        : libraries(typesupport::open_libraries(name)),
          type(typesupport::load(name, typesupport::cpp_id, *libraries.support)),
          fields(*static_cast<const Members*>(typesupport::load(
              name, typesupport::introspection_id, *libraries.introspection)->data)) {
        reset();
    }
    void seal() {}  // rcl serializes the generated message at publish.
    void reset() {
        if (data) fields.fini_function(data);
        else data = ::operator new(fields.size_of_);
        try {
            fields.init_function(data, rosidl_runtime_cpp::MessageInitialization::ALL);
        } catch (...) {
            ::operator delete(data);
            data = nullptr;
            throw;
        }
    }
    ~Message() {
        if (data) {
            fields.fini_function(data);
            ::operator delete(data);
        }
    }
    Message(const Message&) = delete;
    Message(Message&& other) noexcept
        : libraries(other.libraries), type(other.type),
          fields(other.fields), data(std::exchange(other.data, nullptr)) {}
};

int64_t ros_clock_ns() {
    return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
}
using MessageType = std::string;
#include "ros_reader.hpp"

using EndpointGid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

// Keep the full RMW representation. A participant prefix is not an endpoint.
EndpointGid parse_gid(const std::string& text) {
    EndpointGid gid{};
    if (text.size() != gid.size() * 2) throw std::runtime_error("DDS GID width differs from RMW");
    auto digit = [](char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        throw std::runtime_error("invalid DDS GID");
    };
    for (size_t i = 0; i < gid.size(); ++i)
        gid[i] = 16 * digit(text[2 * i]) + digit(text[2 * i + 1]);
    if (gid == EndpointGid{}) throw std::runtime_error("zero DDS GID");
    return gid;
}

struct Reader : ReaderBuffer {
    std::optional<EndpointGid> expected_gid;
    std::optional<EndpointGid> sample_gid;
    rcl_node_t* node;
    rcl_subscription_t sub = rcl_get_zero_initialized_subscription();

    Reader(rcl_node_t* owner, const char* type, const char* topic, rmw_qos_profile_t qos)
        : ReaderBuffer(type), node(owner) {
        auto options = rcl_subscription_get_default_options();
        options.qos = qos;
        check(rcl_subscription_init(&sub, node, message.type, topic, &options));
    }
    ~Reader() {
        finish(rcl_subscription_fini(&sub, node));
    }
    bool take(RosStream* stream) {
        std::lock_guard<std::mutex> lock(mutex);
        // A repeated sensor packet cannot replace an accepted sample, even if
        // Python has not yet asked for that sample.
        void* target = staging ? staging->data : message.data;
        rmw_message_info_t info{};
        const auto result = rcl_take(&sub, target, expected_gid ? &info : nullptr, nullptr);
        if (result == RCL_RET_SUBSCRIPTION_TAKE_FAILED) return false;
        check(result);
        if (expected_gid) {
            EndpointGid actual{};
            std::copy_n(info.publisher_gid.data, actual.size(), actual.begin());
            if (!sample_gid) {
                if (actual != *expected_gid && !omo_dds::resolve(node, info.publisher_gid, expected_gid->data()))
                    throw std::runtime_error("DDS sample publisher GID mismatch");
                sample_gid = actual;
            }
            if (*sample_gid != actual) throw std::runtime_error("DDS sample publisher changed");
        }
        return accept(stream);
    }
};

struct Writer {
    rcl_node_t* node;
    Message message;
    rcl_publisher_t pub = rcl_get_zero_initialized_publisher();
    uint64_t generation = 0;
    bool ready = false, publishing = false;

    Writer(rcl_node_t* owner, const char* type, const char* topic, rmw_qos_profile_t qos)
        : node(owner), message(type) {
        auto options = rcl_publisher_get_default_options();
        options.qos = qos;
        check(rcl_publisher_init(&pub, node, message.type, topic, &options));
    }
    void publish(const Message& image) { check(rcl_publish(&pub, image.data, nullptr)); }
    ~Writer() { if (node) finish(rcl_publisher_fini(&pub, node)); }
    void close() {
        check(rcl_publisher_fini(&pub, node));
        node = nullptr;
    }
};

struct Node {
    std::shared_ptr<RosStream> stream;
    rcl_context_t context = rcl_get_zero_initialized_context();
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_wait_set_t wait = rcl_get_zero_initialized_wait_set();
    std::vector<std::unique_ptr<Reader>> readers;
    std::vector<std::unique_ptr<Writer>> writers;
    bool active = false, opened = false, polling = false, initialized = false;
    size_t next = 0;

    void open(const char* name, const char* ns, bool local) {
        auto allocator = rcl_get_default_allocator();
        auto init = rcl_get_zero_initialized_init_options();
        check(rcl_init_options_init(&init, allocator));
        if (local) {
            auto* rmw = rcl_init_options_get_rmw_init_options(&init);
            if (!rmw) {
                finish(rcl_init_options_fini(&init));
                throw std::runtime_error("cannot restrict ROS discovery to localhost");
            }
#if __has_include(<rmw/discovery_options.h>)
            rmw->discovery_options.automatic_discovery_range = RMW_AUTOMATIC_DISCOVERY_RANGE_LOCALHOST;
#else
            rmw->localhost_only = RMW_LOCALHOST_ONLY_ENABLED;
#endif
        }
        auto result = rcl_init(0, nullptr, &init, &context);
        finish(rcl_init_options_fini(&init));
        check(result);
        active = true;
        auto options = rcl_node_get_default_options();
        options.enable_rosout = false;
        // This private context was initialized with argc=0. Humble requires
        // at least one parsed argument set when expanding node/topic names.
        check(rcl_node_init(&node, name, ns, &context, &options));
        opened = true;
        check(rcl_wait_set_init(&wait, 0, 0, 0, 0, 0, 0, &context, allocator));
        initialized = true;
    }
    ~Node() {
        stream.reset();  // join before invalidating publishers, subscriptions or the node
        if (initialized) finish(rcl_wait_set_fini(&wait));
        writers.clear();
        readers.clear();
        if (opened) finish(rcl_node_fini(&node));
        if (active) {
            finish(rcl_shutdown(&context));
            finish(rcl_context_fini(&context));
        }
    }
    Writer& writer(size_t i) {
        if (i >= writers.size() || !writers[i]) throw std::runtime_error("invalid ROS writer");
        if (writers[i]->publishing) throw std::runtime_error("ROS publisher busy");
        return *writers[i];
    }
    void prepare_wait(bool watch) {
        const auto n = readers.size();
        if (!n) throw std::runtime_error("no ROS subscriptions");
        if (wait.size_of_subscriptions != n || wait.size_of_guard_conditions != size_t(watch))
            check(rcl_wait_set_resize(&wait, n, watch, 0, 0, 0, 0));
        check(rcl_wait_set_clear(&wait));
        if (watch)
            check(rcl_wait_set_add_guard_condition(&wait, rcl_node_get_graph_guard_condition(&node), nullptr));
        for (auto& reader : readers) check(rcl_wait_set_add_subscription(&wait, &reader->sub, nullptr));
    }
    bool wait_ready(int64_t ns, bool watch) {
        prepare_wait(watch);
        const auto result = rcl_wait(&wait, ns);
        if (result == RCL_RET_TIMEOUT) return false;
        check(result);
        return true;
    }
    size_t take_ready(RosStream* owner, bool watch, bool drain) {
        if (watch && owner && wait.guard_conditions[0]) stream_event(*owner, nullptr);
        return take_ready_inputs(readers.size(), next, drain, [&](size_t i) {
            return wait.subscriptions[i] && readers[i]->take(owner);
        });
    }
};

void destroy_node(PyObject* value) {
    delete static_cast<Node*>(PyCapsule_GetPointer(value, capsule_name));
}

Node& get(PyObject* value) {
    auto* n = static_cast<Node*>(PyCapsule_GetPointer(value, capsule_name));
    if (!n) throw std::runtime_error("invalid ROS node");
    return *n;
}

#include "ros_mapping.hpp"
#include "ros2_values.hpp"
#include "ros_command_header.hpp"
#include "ros_feedback.hpp"
#include "ros_stream.hpp"
#include "ros_stream_api.hpp"
#include "ros_output_plan.hpp"


PyObject* open_node(PyObject* args) {
    const char *name, *ns;
    int local;
    if (!PyArg_ParseTuple(args, "ssp", &name, &ns, &local)) return nullptr;
    auto n = std::make_unique<Node>();
    n->open(name, ns, local);
    auto* capsule = PyCapsule_New(n.get(), capsule_name, destroy_node);
    if (capsule) n.release();
    return capsule;
}

// Resolve a project's command type before acquiring authority, without ever
// creating a publisher. Offline mapping tests may also supply sample values.
PyObject* check_message(PyObject* args) {
    const char* type;
    PyObject *values = nullptr, *joints = nullptr;
    if (!PyArg_ParseTuple(args, "s|O!O", &type, &PyDict_Type, &values, &joints)) return nullptr;
    Message message(type);
    if (!values) Py_RETURN_NONE;
    if (!omo_ros::populate(message.fields, message.data, values, joints)) {
        if (PyErr_Occurred()) return nullptr;
        Py_RETURN_NOTIMPLEMENTED;
    }
    return omo_ros::read_fields(message.fields, message.data);
}

PyObject* endpoint(PyObject* args) {
    PyObject* obj;
    const char *type, *topic;
    int write, depth, reliable, transient;
    if (!PyArg_ParseTuple(args, "Opssipp", &obj, &write, &type, &topic, &depth,
                          &reliable, &transient)) return nullptr;
    auto& n = get(obj);
    if (n.stream) throw std::runtime_error("cannot add endpoints during periodic publishing");
    auto qos = rmw_qos_profile_default;
    if (depth < 1) throw std::runtime_error("invalid ROS history depth");
    qos.depth = depth;
    qos.reliability = reliable ? RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
    qos.durability = transient ? RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL : RMW_QOS_POLICY_DURABILITY_VOLATILE;
    if (write) {
        n.writers.emplace_back(std::make_unique<Writer>(&n.node, type, topic, qos));
        return PyLong_FromSize_t(n.writers.size() - 1);
    }
    if (n.polling) throw std::runtime_error("cannot add subscriptions during a spin");
    n.readers.emplace_back(std::make_unique<Reader>(&n.node, type, topic, qos));
    return PyLong_FromSize_t(n.readers.size() - 1);
}

PyObject* count(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    size_t size = 0;
    check(rcl_publisher_get_subscription_count(&get(obj).writer(index).pub, &size));
    return PyLong_FromSize_t(size);
}

PyObject* bind_dds_reader(PyObject* args) {
    PyObject *obj, *value;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "OnO", &obj, &index, &value)) return nullptr;
    auto& n = get(obj);
    if (n.stream || n.polling) throw std::runtime_error("cannot bind active DDS reader");
    auto& reader = *n.readers.at(index);
    if (reader.sequence || reader.expected_gid) throw std::runtime_error("DDS reader already bound or used");
    reader.expected_gid = parse_gid(ros_live::text(value));
    Py_RETURN_NONE;
}

PyObject* graph(PyObject* args) {
    PyObject* obj;
    const char* topic;
    int publishers;
    if (!PyArg_ParseTuple(args, "Osp", &obj, &topic, &publishers)) return nullptr;
    auto& n = get(obj);
    auto allocator = rcl_get_default_allocator();
    auto info = rcl_get_zero_initialized_topic_endpoint_info_array();
    auto query = publishers ? rcl_get_publishers_info_by_topic : rcl_get_subscriptions_info_by_topic;
    check(query(&n.node, &allocator, topic, false, &info));
    auto* rows = PyList_New(info.size);
    for (size_t i = 0; rows && i < info.size; ++i) {
        const auto& p = info.info_array[i];
        const auto& q = p.qos_profile;
        auto* row = Py_BuildValue("(sssiiKy#)", p.node_name, p.node_namespace, p.topic_type,
                                  static_cast<int>(q.reliability), static_cast<int>(q.durability),
                                  static_cast<unsigned long long>(q.depth),
                                  reinterpret_cast<const char*>(p.endpoint_gid), static_cast<Py_ssize_t>(RMW_GID_STORAGE_SIZE));
        if (row) PyList_SET_ITEM(rows, i, row);
        else Py_CLEAR(rows);
    }
    finish(rcl_topic_endpoint_info_array_fini(&info, &allocator));
    return rows;
}

PyObject* nodes(PyObject* args) {
    PyObject* obj;
    if (!PyArg_ParseTuple(args, "O", &obj)) return nullptr;
    auto names = rcutils_get_zero_initialized_string_array();
    auto spaces = rcutils_get_zero_initialized_string_array();
    check(rcl_get_node_names(&get(obj).node, rcl_get_default_allocator(), &names, &spaces));
    auto* rows = PyList_New(names.size);
    for (size_t i = 0; rows && i < names.size; ++i) {
        auto* pair = Py_BuildValue("(ss)", names.data[i], spaces.data[i]);
        if (pair) PyList_SET_ITEM(rows, i, pair);
        else Py_CLEAR(rows);
    }
    finish(rcutils_string_array_fini(&names));
    finish(rcutils_string_array_fini(&spaces));
    return rows;
}

#include "ros_module.hpp"
PyMethodDef methods[] = {
#include "ros_methods.inc"
    {"bind_dds_reader", call<bind_dds_reader>, METH_VARARGS, nullptr},
    {"graph", call<graph>, METH_VARARGS, nullptr},
    {"nodes", call<nodes>, METH_VARARGS, nullptr},
    {nullptr, nullptr, 0, nullptr}
};

PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_ros_native", "OMO ROS 2 topic transport.", 0, methods,
    nullptr, nullptr, nullptr, nullptr
};
}  // namespace

OMO_MODULE_INIT PyInit__ros_native() { return make_ros_module(&module); }
