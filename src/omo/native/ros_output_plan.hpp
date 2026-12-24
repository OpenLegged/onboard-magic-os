#pragma once

// A plan is tied to one stream and lives on the Python side of the handoff.
// Resolve selectors and generated field accessors at bind time. A new decision
// goes directly from validated targets to the writers' private ROS buffers.
// The periodic thread only sees the sealed messages, never the plan or GIL.
namespace ros_output {
using omo_joint::Ref;
using ros_live::text;
using ros_live::get;
using ros_feedback::require;

struct Part {
    Ref rows, ids;
    std::optional<Column> items, names, id;
    std::vector<Column> values;
    omo_joint::Columns columns;
    bool feedforward;

    Part(const Members& layout, PyObject* part, int available, PyObject* seen) {
        PyObject *scalar, *joints, *fields, *factors, *forward, *identifiers = nullptr;
        require(PyArg_UnpackTuple(part, "mapped command part", 5, 6,
                                  &scalar, &joints, &fields, &factors, &forward, &identifiers),
                "invalid mapped command part");
        require(PyBool_Check(forward), "invalid command feedforward flag");
        feedforward = forward == Py_True;
        require(PyBool_Check(scalar) && PyTuple_CheckExact(joints) && PyTuple_GET_SIZE(joints) > 0,
                "missing mapped command joints");
        rows.reset(Py_NewRef(joints));
        if (auto* path = get(fields, "items", true)) items.emplace(layout, text(path), true);
        require(scalar == Py_False || (!items && omo_joint::tuple(joints, 1)), "invalid scalar command");
        const auto& entity = items ? items->nested() : layout;
        const bool array = scalar == Py_False && !items;
        if (auto* path = get(fields, "name", true)) names.emplace(entity, text(path), array);
        if (auto* path = get(fields, "id", true)) {
            require(omo_joint::tuple(identifiers, PyTuple_GET_SIZE(joints)), "invalid command joint ids");
            id.emplace(entity, text(path), array);
            ids.reset(Py_NewRef(identifiers));
        } else require(!identifiers, "missing command id field");
        for (int j = 0; j < available; ++j) {
            const auto key = omo_joint::keys[j];
            auto* path = get(fields, key, true);
            if (!path) continue;
            auto* factor = j == omo_joint::Effort ? nullptr : get(factors, key);
            require(columns.add(values.size(), static_cast<omo_joint::Field>(j), factor),
                    "invalid command unit scale");
            values.emplace_back(entity, text(path), array);
        }
        require(!values.empty(), "missing numeric command fields");
        for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(joints); ++i) {
            if (ids) {
                auto* value = PyTuple_GET_ITEM(ids.get(), i);
                require((items && value == Py_None) ||
                            (PyLong_CheckExact(value) && PyLong_AsLongLong(value) >= 0 && !PyErr_Occurred()),
                        "invalid command joint id");
            }
            auto* mapping = PyTuple_GET_ITEM(joints, i);
            double sign;
            require(omo_joint::tuple(mapping, 4) && PyUnicode_CheckExact(PyTuple_GET_ITEM(mapping, 0))
                    && PyUnicode_CheckExact(PyTuple_GET_ITEM(mapping, 1))
                    && omo_joint::number(PyTuple_GET_ITEM(mapping, 2), sign) && std::abs(sign) == 1,
                    "invalid mapped joint calibration");
            // One target can supply different fields to several topics.
            require(PySet_Add(seen, PyTuple_GET_ITEM(mapping, 1)) == 0, "invalid mapped joint name");
        }
    }

    void write(void* msg, Budget& budget, PyObject* targets, PyObject* type, PyObject* attrs) const {
        const auto n = PyTuple_GET_SIZE(rows.get());
        if (items) items->resize(msg, n, budget);
        else {
            if (names) names->resize(msg, n, budget);
            if (id) id->resize(msg, n, budget);
            for (const auto& column : values) column.resize(msg, n, budget);
        }
        for (Py_ssize_t i = 0; i < n; ++i) {
            auto* mapping = PyTuple_GET_ITEM(rows.get(), i);
            auto* key = PyTuple_GET_ITEM(mapping, 1);
            Ref target(Py_XNewRef(PyDict_GetItemWithError(targets, key)));
            omo_joint::Row row;
            require(target && reinterpret_cast<PyObject*>(Py_TYPE(target.get())) == type &&
                    omo_joint::convert<true>(mapping, target.get(), attrs, columns, feedforward, row),
                    "missing or invalid mapped command target");
            void* data = items ? items->at(msg, i) : msg;
            if (names) names->name(data, i, row.name);
            if (ids) {
                auto* value = PyTuple_GET_ITEM(ids.get(), i);
                // A non-ID item keeps its freshly initialized message default.
                if (value != Py_None) id->joint_id(data, i, value);
            }
            for (size_t j = 0; j < values.size(); ++j)
                values[j].number(data, i, row.values[columns.order[j]]);
        }
    }
};

struct Packet {
    std::optional<Column> frame;
    Ref frame_id;
    std::vector<Part> parts;

    Packet(const Members& layout, PyObject* spec, int available, PyObject* seen) {
        PyObject *path, *id, *bindings;
        require(PyArg_UnpackTuple(spec, "mapped command packet", 3, 3, &path, &id, &bindings),
                "invalid mapped command packet");
        if (path != Py_None) {
            require(PyUnicode_CheckExact(id), "missing mapped frame_id");
            frame.emplace(layout, text(path), false);
            frame_id.reset(Py_NewRef(id));
        }
        require(PyTuple_CheckExact(bindings) && PyTuple_GET_SIZE(bindings) > 0, "missing command bindings");
        for (Py_ssize_t i = 0; i < PyTuple_GET_SIZE(bindings); ++i)
            parts.emplace_back(layout, PyTuple_GET_ITEM(bindings, i), available, seen);
    }
};

// Attribute reads can re-enter Python. Hold all slots until the entire
// decision is encoded, including when a later slot fails conversion.
struct Batch {
    std::vector<ros_live::StreamWriters::Output>& writers;
    explicit Batch(decltype(writers) group) : writers(group) {
        for (auto& item : writers) require(!item.writer.publishing, "ROS publisher busy");
        for (auto& item : writers) {
            item.writer.publishing = true;
            item.writer.ready = false;
        }
    }
    ~Batch() {
        for (auto& item : writers) item.writer.publishing = false;
    }
};

struct Plan {
    std::weak_ptr<RosStream> owner;
    Ref type, attrs;
    std::vector<Packet> packets;
    Py_ssize_t joints = 0;

    Plan(const std::shared_ptr<RosStream>& stream, PyObject* layout, PyObject* target,
         PyObject* attributes)
        : owner(stream), type(Py_NewRef(target)), attrs(Py_NewRef(attributes)) {
        const auto available = omo_joint::available_fields(attributes);
        require(PyType_Check(target) && available, "invalid mapped target type");
        const auto& writers = stream->port->writers.mapped;
        require(!writers.empty() && omo_joint::tuple(layout, writers.size()), "mapped writer count mismatch");
        Ref seen(PySet_New(nullptr));
        require(bool(seen), "cannot allocate command joint set");
        for (size_t i = 0; i < writers.size(); ++i)
            packets.emplace_back(writers[i].writer.message.fields, PyTuple_GET_ITEM(layout, i),
                                 available, seen.get());
        joints = PySet_Size(seen.get());
    }

    PyObject* prepare(const std::shared_ptr<RosStream>& stream, PyObject* targets) const {
        require(owner.lock() == stream && stream && stream->writing(), "stale mapped writer plan");
        auto& writers = stream->port->writers.mapped;
        Batch busy(writers);
        require(PyDict_CheckExact(targets) && PyDict_Size(targets) == joints, "mapped target count mismatch");
        Ref tokens(PyTuple_New(writers.size()));
        if (!tokens) return nullptr;
        for (size_t i = 0; i < writers.size(); ++i) {
            auto& writer = writers[i].writer;
            auto& msg = writer.message;
            Budget budget;
            clear(msg, budget);
            const auto& packet = packets[i];
            if (packet.frame) packet.frame->name(msg.data, 0, packet.frame_id.get());
            for (const auto& part : packet.parts)
                part.write(msg.data, budget, targets, type.get(), attrs.get());
            msg.seal();
            auto* token = PyLong_FromUnsignedLongLong(++writer.generation);
            if (!token) return nullptr;
            PyTuple_SET_ITEM(tokens.get(), i, token);
        }
        // No partial set is eligible for submission after a conversion failure.
        require(!stream->closing, "mapped writer stopped during conversion");
        for (auto& item : writers) item.writer.ready = true;
        return tokens.release();
    }
};

constexpr char plan_name[] = "omo.ros.command_plan";
inline void destroy_plan(PyObject* obj) {
    delete static_cast<Plan*>(PyCapsule_GetPointer(obj, plan_name));
}

inline PyObject* bind(PyObject* args) {
    PyObject *node, *layout, *type, *attrs;
    if (!PyArg_ParseTuple(args, "OOOO", &node, &layout, &type, &attrs)) return nullptr;
    auto stream = ::get(node).stream;
    require(stream && stream->writing(), "no live periodic writer");
    auto plan = std::make_unique<Plan>(stream, layout, type, attrs);
    auto* result = PyCapsule_New(plan.get(), plan_name, destroy_plan);
    if (result) plan.release();
    return result;
}

inline PyObject* prepare(PyObject* args) {
    PyObject *node, *obj, *targets;
    if (!PyArg_ParseTuple(args, "OOO", &node, &obj, &targets)) return nullptr;
    auto* plan = static_cast<Plan*>(PyCapsule_GetPointer(obj, plan_name));
    if (!plan) return nullptr;
    auto stream = ::get(node).stream;
    return plan->prepare(stream, targets);
}
} // namespace ros_output
