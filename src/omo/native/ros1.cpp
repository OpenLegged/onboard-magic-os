// ROS 1 topics. Generated Python classes supply the wire schema at bind time.
// roscpp owns TCPROS and the native loops never call Python to process a packet.
#define PY_SSIZE_T_CLEAN
#include "python_compat.hpp"
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <ros/message_event.h>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <map>
#include <vector>
#include "periodic.hpp"
#include "ros1_fields.hpp"

namespace {
using namespace std::chrono;
#include "ros_mapping.hpp"
using Members = ros1_wire::Layout;
using Data = ros1_wire::Data;
constexpr char capsule_name[] = "omo.ros1.node";

struct Schema {
    std::string type, md5, definition;
    Members layout;
    explicit Schema(PyObject* arg) : layout(fields(arg)) {
        type = text(arg, 0);
        md5 = text(arg, 1);
        definition = text(arg, 2);
        if (type.empty() || md5.size() != 32) throw std::runtime_error("invalid ROS 1 type or MD5");
    }
    static PyObject* fields(PyObject* arg) {
        if (!PyTuple_Check(arg) || PyTuple_GET_SIZE(arg) != 4)
            throw std::runtime_error("expected generated ROS 1 message schema");
        return PyTuple_GET_ITEM(arg, 3);
    }
    static std::string text(PyObject* arg, size_t index) {
        auto* value = PyUnicode_AsUTF8(PyTuple_GET_ITEM(arg, index));
        if (!value) throw std::runtime_error("invalid ROS 1 schema metadata");
        return value;
    }
};
using Type = std::shared_ptr<const Schema>;

// AdvertiseOptions and SubscribeOptions carry the exact generated MD5 and type.
// Only the roscpp serializer needs this transport envelope.
struct Packet {
    Type schema;
    std::vector<uint8_t> bytes;
    const std::string& __getMD5Sum() const { return schema->md5; }
    const std::string& __getDataType() const { return schema->type; }

    uint32_t serializationLength() const {
        if (bytes.size() > UINT32_MAX - 4u) throw std::runtime_error("oversize ROS 1 message");
        return static_cast<uint32_t>(bytes.size());
    }
    void serialize(uint8_t* dest, uint32_t) const {
        if (!bytes.empty()) std::memcpy(dest, bytes.data(), bytes.size());
    }
    void deserialize(uint8_t* src, uint32_t size) { bytes.assign(src, src + size); }
};
} // namespace

namespace ros::serialization {
template<> struct Serializer<Packet> {
    template<class Stream> static void write(Stream& s, const Packet& p) {
        p.serialize(s.advance(p.serializationLength()), 0);
    }
    template<class Stream> static void read(Stream& s, Packet& p) {
        const auto n = s.getLength();
        p.deserialize(s.advance(n), n);
    }
    static uint32_t serializedLength(const Packet& p) { return p.serializationLength(); }
};
} // namespace ros::serialization

namespace {
namespace omo_ros {
using ros1_wire::populate;
using ros1_wire::read_fields;
inline bool write_fields(const Members& layout, void* data, PyObject* dict) {
    return populate(layout, data, dict, nullptr);
}
} // namespace omo_ros

struct Message {
    Packet packet;
    const Members& fields;
    Data* data;
    explicit Message(Type t) : packet{t, {}}, fields(t->layout), data(new Data) {}
    ~Message() { delete data; }
    Message(const Message&) = delete;
    Message(Message&& other) noexcept
        : packet{other.packet.schema, std::move(other.packet.bytes)}, fields(other.fields),
          data(std::exchange(other.data, nullptr)) {}
    void reset() {
        if (!data) data = new Data;
        // populate() initializes every field, including omitted defaults.
    }
    void seal() { ros1_wire::encode(fields, *data, packet.bytes); }
};

int64_t ros_clock_ns() { return static_cast<int64_t>(ros::Time::now().toNSec()); }
using MessageType = Type;
#include "ros_reader.hpp"

struct InputWaitSet {
    std::mutex mutex;
    std::condition_variable changed;
    size_t pending = 0;
};

// One roscpp SubscriptionQueue per reader. roscpp adds a callback for each
// queued item, but not when replacing an item at the configured depth. Keep
// the notifications here and leave the packets in roscpp until take().
struct InputQueue final : ros::CallbackQueueInterface {
    InputWaitSet& inputs;
    ros::CallbackInterfacePtr callback;
    uint64_t owner = 0;
    size_t queued = 0;
    bool ready = false;  // snapshot owned by the single polling thread

    explicit InputQueue(InputWaitSet& inputs) : inputs(inputs) {}

    void addCallback(const ros::CallbackInterfacePtr& cb, uint64_t id) override {
        std::lock_guard<std::mutex> lock(inputs.mutex);
        if (!callback) {
            callback = cb;
            owner = id;
        }
        ++queued;
        if (++inputs.pending == 1) inputs.changed.notify_one();
    }
    void removeByID(uint64_t id) override {
        std::lock_guard<std::mutex> lock(inputs.mutex);
        if (owner != id) return;
        inputs.pending -= queued;
        queued = 0;
        callback.reset();
    }
    bool dispatch() {
        if (!ready) return false;
        ros::CallbackInterfacePtr cb;
        {
            std::lock_guard<std::mutex> lock(inputs.mutex);
            if (!queued) return false;
            cb = callback;
            --queued;
            --inputs.pending;
        }
        // Never hold the wait-set lock while entering roscpp or decoding.
        const auto result = cb->call();
        if (result == ros::CallbackInterface::TryAgain) {
            std::lock_guard<std::mutex> lock(inputs.mutex);
            if (callback == cb) {
                ++queued;
                ++inputs.pending;
            }
        }
        return result == ros::CallbackInterface::Success;
    }
};

struct Reader : ReaderBuffer {
    using Event = ros::MessageEvent<const Packet>;
    std::string expected;
    int latched = -1;
    int64_t transport_ns = 0;
    double taken_at = 0;
    InputQueue queue;
    std::optional<Event> pending;
    ros::Subscriber sub;

    Reader(ros::NodeHandle& node, InputWaitSet& inputs,
           Type type, const std::string& topic, int depth)
        : ReaderBuffer(type), queue(inputs) {
        ros::SubscribeOptions options(topic, depth, type->md5, type->type);
        options.transport_hints.tcpNoDelay();
        options.callback_queue = &queue;
        options.helper = boost::make_shared<ros::SubscriptionCallbackHelperT<const Event&>>(
            [this](const Event& event) { pending.emplace(event); });
        UnlockPython release;
        sub = node.subscribe(options);
        if (!sub) throw std::runtime_error("ROS 1 subscription failed for " + topic);
    }

    bool take(RosStream* stream) {
        if (!queue.dispatch() || !pending) return false;
        const auto event = std::move(*pending);
        pending.reset();
        const auto& header = event.getConnectionHeader();
        auto field = [&](const char* name) -> std::string {
            const auto it = header.find(name);
            return it == header.end() ? "" : it->second;
        };
        if ((!expected.empty() && field("callerid") != expected) ||
            field("type") != type_name->type || field("md5sum") != type_name->md5)
            throw std::runtime_error("unexpected ROS 1 publisher or message definition");
        auto latch = field("latching");
        if (latched >= 0 && (latch.empty() ? "0" : latch) != (latched ? "1" : "0"))
            throw std::runtime_error("ROS 1 latching differs from sim2real.yaml");
        const auto& bytes = event.getMessage()->bytes;
        std::lock_guard<std::mutex> lock(mutex);
        ros1_wire::decode(message.fields, *(staging ? staging->data : message.data), bytes.data(), bytes.size());
        if (!accept(stream)) return false;
        transport_ns = static_cast<int64_t>(event.getReceiptTime().toNSec());
        taken_at = received;
        return true;
    }
};

// Subscriber status callbacks run independently of policy and receive ticks.
// Once bound, losing the selected receiver permanently revokes this writer.
struct Links {
    std::mutex mutex;
    std::map<std::string, int> counts;
    std::string receiver;
    std::atomic<bool> connected{false}, lost{false};
    // A callback may outlive the stream or race with the next binding.
    std::shared_ptr<std::atomic<bool>> group_revoked;

    void revoke() {
        lost = true;
        if (auto group = std::atomic_load(&group_revoked)) group->store(true);
    }

    void change(const std::string& name, int increment) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto count = counts[name] += increment;
        if (!count) counts.erase(name);
        if (name != receiver) return;
        connected = count == 1;
        if (count != 1) revoke();
    }
    void bind(const std::string& name) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!receiver.empty() || name.empty()) throw std::runtime_error("invalid ROS 1 receiver binding");
        receiver = name;
        connected = counts[name] == 1;
    }
    void check() {
        if (!ros::ok() || lost || !connected) {
            revoke();
            throw std::runtime_error("ROS 1 writer revoked or driver disconnected");
        }
    }
};

struct Writer {
    Message message;
    std::shared_ptr<Links> links = std::make_shared<Links>();
    ros::Publisher pub;
    uint64_t generation = 0;
    bool ready = false, publishing = false;
    Writer(ros::NodeHandle& node, ros::CallbackQueue& status, Type type,
           const std::string& topic, int depth, bool latch) : message(type) {
        auto notify = [state=links](int direction) {
            return [state, direction](const ros::SingleSubscriberPublisher& peer) {
                state->change(peer.getSubscriberName(), direction);
            };
        };
        ros::AdvertiseOptions options(topic, depth, type->md5, type->type,
                                      type->definition, notify(1), notify(-1));
        options.callback_queue = &status;
        options.latch = latch;
        UnlockPython release;
        pub = node.advertise(options);
        if (!pub) throw std::runtime_error("ROS 1 advertisement failed for " + topic);
    }
    size_t count() {
        if (links->receiver.empty()) return pub.getNumSubscribers();
        return links->connected && !links->lost && pub.getNumSubscribers() ? 1 : 0;
    }
    void publish(const Message& image) {
        if (!links->receiver.empty()) links->check();
        pub.publish(image.packet);
    }
    void close() {
        publishing = true;
        UnlockPython release;
        pub.shutdown();
    }
};

struct Node {
    ros::NodeHandle handle;
    InputWaitSet inputs;
    ros::CallbackQueue status;
    ros::AsyncSpinner spinner{1, &status};
    std::vector<std::unique_ptr<Reader>> readers;
    std::vector<std::unique_ptr<Writer>> writers;
    std::shared_ptr<RosStream> stream;
    size_t next = 0;
    bool polling = false;

    Node() { spinner.start(); }
    ~Node() {
        for (auto& reader : readers) Py_CLEAR(reader->snapshot);
        UnlockPython release;
        stream.reset();
        spinner.stop();
        writers.clear();
        readers.clear();
    }
    Writer& writer(size_t i) {
        if (i >= writers.size() || !writers[i]) throw std::runtime_error("invalid ROS writer");
        if (writers[i]->publishing) throw std::runtime_error("ROS publisher busy");
        return *writers[i];
    }
    bool wait_ready(int64_t ns, bool) {
        if (!ros::ok()) throw std::runtime_error("ROS 1 node shut down");
        std::unique_lock<std::mutex> lock(inputs.mutex);
        if (!inputs.pending && (ns <= 0 || !inputs.changed.wait_for(
                lock, nanoseconds(ns), [&] { return inputs.pending != 0; }))) return false;
        for (auto& r : readers) r->queue.ready = r->queue.queued != 0;
        return true;
    }
    size_t take_ready(RosStream* owner, bool, bool drain) {
        return take_ready_inputs(readers.size(), next, drain, [&](size_t i) {
            return readers[i]->take(owner);
        });
    }
};

Node& get(PyObject* obj) {
    auto* n = static_cast<Node*>(PyCapsule_GetPointer(obj, capsule_name));
    if (!n) throw std::runtime_error("invalid ROS 1 node");
    return *n;
}

namespace ros_feedback {
using ros1_wire::Value;
using ros1_wire::has_field;
using ros1_wire::is_array;
} // namespace ros_feedback

// Wire offsets depend on the variable strings and arrays in this target.
// Bind to its serialized bytes after seal(). They remain stable until retirement.
struct HeaderInteger {
    uint8_t* ptr = nullptr;
    uint64_t maximum = 0;
    size_t width = 0;

    bool bound() const { return ptr; }
    void resolve(Message& msg, const std::string& path) {
        ros1_wire::Value dest(msg.fields, path);
        ptr = dest.wire_address(msg.data, msg.packet.bytes);
        maximum = dest.field->maximum();
        width = dest.field->width;
    }
    void write(uint64_t n) const { ros1_wire::write_integer(ptr, width, n); }
};
#include "ros_command_header.hpp"
#include "ros_feedback.hpp"

struct StreamPort {
    ros_live::StreamWriters writers;
    RosFeedback& feedback;
    std::shared_ptr<std::atomic<bool>> group_revoked;
    StreamPort(Node& n, Writer& w, PyObject* config, RosFeedback& inputs) : writers(w), feedback(inputs) {
        using ros_live::get;
        using ros_live::text;
        auto match = [](PyObject* spec, const std::string& topic, const std::string& node, const Type& schema) {
            auto type = text(get(spec, "type"));
            const auto sep = type.find("/msg/");
            if (text(get(spec, "topic")) != topic || text(get(spec, "node")) != node ||
                sep == std::string::npos || type.erase(sep, 4) != schema->type)
                throw std::runtime_error("mismatched ROS 1 periodic endpoint: " + topic);
        };
        if (auto* sources = get(config, "sources", true)) {
            ros_live::bind_endpoints(sources, [&](size_t i, PyObject* spec) {
                const auto& r = *n.readers.at(i);
                match(spec, r.sub.getTopic(), r.expected, r.type_name);
            });
        }
        if (auto* entries = get(config, "writers", true)) {
            writers.bind(n, entries, [&](Writer& writer, PyObject* spec) {
                match(spec, writer.pub.getTopic(), writer.links->receiver, writer.message.packet.schema);
            });
        }
        if (writers.mapped.size() > 1) {
            group_revoked = std::make_shared<std::atomic<bool>>(false);
            for (auto& output : writers.mapped)
                std::atomic_store(&output.writer.links->group_revoked, group_revoked);
        }
        verify();
    }
    void verify() {
        if (feedback.disconnected) throw std::runtime_error("ROS 1 receiver failed");
        if (writers.mapped.empty()) return writers.first.links->check();
        for (const auto& output : writers.mapped) output.writer.links->check();
    }
    RosFeedback& connected() { verify(); return feedback; }
    int64_t measurement() { return connected().check().measured; }
    template<class Check>
    void check_packet(bool, Check& check) {
        if (!group_revoked) return;
        feedback.check();
        check();
        if (feedback.disconnected) throw std::runtime_error("ROS 1 receiver failed");
        // A lost writer invalidates the rest of this packet group permanently.
        if (group_revoked->load()) throw std::runtime_error("ROS 1 writer revoked or driver disconnected");
    }
};

#include "ros_stream_api.hpp"

namespace ros_output {
using Budget = ros1_wire::detail::Budget;
inline void clear(Message& message, Budget& budget) {
    message.reset();
    ros1_wire::detail::defaults(message.fields, *message.data, budget);
}

struct Column : ros1_wire::Path {
    Column(const Members& layout, const std::string& path, bool array) : Path(layout, path) {
        ros1_wire::check(field->array() == array, "command field shape differs from YAML");
    }
    const Members& nested() const {
        ros1_wire::check(bool(field->nested), "expected nested ROS 1 command");
        return *field->nested;
    }
    Data& base(void* data) const {
        auto* slot = static_cast<Data*>(data);
        for (auto index : indices) slot = &slot->children.at(index);
        return *slot;
    }
    void resize(void* data, size_t size, Budget& budget) const {
        if (field->array()) ros1_wire::detail::size_array(*field, base(data), size, budget);
    }
    Data* at(void* data, size_t i) const {
        auto& slot = base(data);
        return field->array() ? &slot.children.at(i) : &slot;
    }
    void name(void* data, size_t i, PyObject* value) const {
        ros1_wire::check(field->kind == ros1_wire::Kind::String, "expected ROS 1 command string");
        ros1_wire::detail::store_string(*at(data, i), value);
    }
    void number(void* data, size_t i, double value) const {
        ros1_wire::check(field->kind == ros1_wire::Kind::Real, "expected ROS 1 command number");
        field->set_real(*at(data, i), value);
    }
};
} // namespace ros_output
#include "ros_output_plan.hpp"


PyObject* open_node(PyObject* args) {
    const char* name;
    if (!PyArg_ParseTuple(args, "s", &name)) return nullptr;
    std::unique_ptr<Node> node;
    {
        // Master I/O must not hold the interpreter lock. A Python Master
        // can run in this very process during isolated HIL tests.
        UnlockPython release;
        static std::mutex initialization;
        std::lock_guard<std::mutex> lock(initialization);
        if (!ros::isInitialized()) {
            ros::init(ros::M_string{}, name, ros::init_options::AnonymousName |
                      ros::init_options::NoSigintHandler | ros::init_options::NoRosout);
            ros::master::setRetryTimeout(ros::WallDuration(1.));
            // Keep the process-wide roscpp context across paired HIL runs.
            ros::start();
        }
        if (!ros::ok()) throw std::runtime_error("ROS 1 context is shut down");
        node = std::make_unique<Node>();
    }
    auto* capsule = PyCapsule_New(node.get(), capsule_name, [](PyObject* obj) {
        delete static_cast<Node*>(PyCapsule_GetPointer(obj, capsule_name));
    });
    if (capsule) node.release();
    return capsule;
}

PyObject* name(PyObject*) { return PyUnicode_FromString(ros::this_node::getName().c_str()); }
PyObject* now_ns(PyObject*) { return PyLong_FromLongLong(ros_clock_ns()); }
PyObject* shutdown_context(PyObject*) {
    if (ros::isStarted()) {
        UnlockPython release;
        ros::shutdown();
    }
    Py_RETURN_NONE;
}

PyObject* check_message(PyObject* args) {
    PyObject *schema, *values = nullptr, *joints = nullptr;
    if (!PyArg_ParseTuple(args, "O|O!O", &schema, &PyDict_Type, &values, &joints)) return nullptr;
    Message message(std::make_shared<Schema>(schema));
    if (!values) Py_RETURN_NONE;
    message.reset();
    if (!omo_ros::populate(message.fields, message.data, values, joints)) {
        if (PyErr_Occurred()) return nullptr;
        Py_RETURN_NOTIMPLEMENTED;
    }
    message.seal();
    ros1_wire::decode(message.fields, *message.data, message.packet.bytes.data(), message.packet.bytes.size());
    return ros1_wire::read_fields(message.fields, message.data);
}

PyObject* endpoint(PyObject* args) {
    PyObject *obj, *schema;
    const char* topic;
    int write, depth, latch;
    if (!PyArg_ParseTuple(args, "OpOsip", &obj, &write, &schema, &topic, &depth, &latch)) return nullptr;
    auto& n = get(obj);
    if (n.stream) throw std::runtime_error("cannot add endpoints during periodic publishing");
    if (depth < 1) throw std::runtime_error("invalid ROS history depth");
    auto type = std::make_shared<Schema>(schema);
    if (write) {
        n.writers.emplace_back(std::make_unique<Writer>(n.handle, n.status, type, topic, depth, latch));
        return PyLong_FromSize_t(n.writers.size() - 1);
    }
    if (n.polling) throw std::runtime_error("cannot add subscriptions during a spin");
    auto reader = std::make_unique<Reader>(n.handle, n.inputs, type, topic, depth);
    // subscribe() releases the GIL. A poll may now be scanning the wait set.
    if (n.polling || n.stream) {
        UnlockPython release;
        reader.reset();
        throw std::runtime_error("cannot add subscriptions during a spin or stream");
    }
    n.readers.emplace_back(std::move(reader));
    return PyLong_FromSize_t(n.readers.size() - 1);
}

// Diagnostic only. Match the generation against latest() before measuring
// queue delay. This timestamp never renews or backdates the watchdog.
PyObject* transport_receipt(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    auto& r = *get(obj).readers.at(index);
    std::lock_guard<std::mutex> lock(r.mutex);
    // Handoff can restore an inspected sample on a repeated sensor stamp.
    if (!r.sequence || r.received != r.taken_at) Py_RETURN_NONE;
    return Py_BuildValue("(KL)", static_cast<unsigned long long>(r.sequence),
                         static_cast<long long>(r.transport_ns));
}

PyObject* bind_input(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    const char* expected;
    int latched;
    if (!PyArg_ParseTuple(args, "Onsi", &obj, &index, &expected, &latched)) return nullptr;
    auto& n = get(obj);
    auto& r = *n.readers.at(index);
    if (n.polling || n.stream || !r.expected.empty() || !*expected)
        throw std::runtime_error("invalid ROS 1 input binding");
    r.expected = expected;
    r.latched = latched;
    Py_RETURN_NONE;
}

PyObject* bind_writer(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    const char* name;
    if (!PyArg_ParseTuple(args, "Ons", &obj, &index, &name)) return nullptr;
    get(obj).writer(index).links->bind(name);
    Py_RETURN_NONE;
}

PyObject* revoke_writer(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    // The monitor can revoke while a publish has released the GIL.
    auto& writer = get(obj).writers.at(index);
    if (!writer) throw std::runtime_error("ROS 1 writer withdrawn");
    writer->links->revoke();
    Py_RETURN_NONE;
}

PyObject* count(PyObject* args) {
    PyObject* obj;
    Py_ssize_t index;
    if (!PyArg_ParseTuple(args, "On", &obj, &index)) return nullptr;
    return PyLong_FromSize_t(get(obj).writer(index).count());
}

#include "ros_module.hpp"
PyMethodDef methods[] = {
#include "ros_methods.inc"
    {"name", call<name>, METH_NOARGS, nullptr},
    {"now_ns", call<now_ns>, METH_NOARGS, nullptr},
    {"transport_receipt", call<transport_receipt>, METH_VARARGS, nullptr},
    {"shutdown", call<shutdown_context>, METH_NOARGS, nullptr},
    {"bind_input", call<bind_input>, METH_VARARGS, nullptr},
    {"bind_writer", call<bind_writer>, METH_VARARGS, nullptr},
    {"revoke_writer", call<revoke_writer>, METH_VARARGS, nullptr},
    {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_ros1_native", "OMO ROS 1 topic transport.", 0, methods,
    nullptr, nullptr, nullptr, nullptr
};
} // namespace
OMO_MODULE_INIT PyInit__ros1_native() { return PyModule_Create(&module); }
