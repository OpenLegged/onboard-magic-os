#pragma once

#include "joint_command.hpp"
#include "ros_fields.hpp"

namespace omo_ros {

// A flat sequence of ROS joint messages. Resolve columns once per new
// target and write converted values without allocating Python rows or floats.
struct JointRows {
    using Field = field_detail::Field;
    const Members& root;
    void* data;
    const Field* sequence = nullptr;
    const Field* columns[6] = {};
    Py_ssize_t width = 0;

    static const Field* column(const Members& members, PyObject* path) {
        if (!omo_joint::tuple(path, 1)) return nullptr;
        auto* key = PyTuple_GET_ITEM(path, 0);
        return PyUnicode_CheckExact(key) ? field_detail::member(members, key) : nullptr;
    }

    bool begin(PyObject* items, PyObject* paths, Py_ssize_t count, const omo_joint::Columns& selected) {
        using namespace rosidl_typesupport_introspection_cpp;
        sequence = column(root, items);
        if (!sequence || !sequence->is_array_ || !sequence->get_function ||
            sequence->type_id_ != ROS_TYPE_MESSAGE) return false;
        auto* members = field_detail::nested(*sequence);
        if (!members) return false;
        width = PyTuple_GET_SIZE(paths);
        for (Py_ssize_t j = 0; j < width; ++j) {
            auto* field = column(*members, PyTuple_GET_ITEM(paths, j));
            if (!field || field->is_array_) return false;
            if (selected.order[j] == omo_joint::Name
                    ? field->type_id_ != ROS_TYPE_STRING
                    : field->type_id_ != ROS_TYPE_FLOAT && field->type_id_ != ROS_TYPE_DOUBLE)
                return false;
            columns[j] = field;
        }
        data = static_cast<unsigned char*>(data) + sequence->offset_;
        return field_detail::size_array(*sequence, data, count);
    }

    bool write(Py_ssize_t i, const omo_joint::Row& row, const omo_joint::Columns& selected) const {
        auto* base = static_cast<unsigned char*>(sequence->get_function(data, i));
        if (!base) return false;
        for (Py_ssize_t j = 0; j < width; ++j) {
            const auto& field = *columns[j];
            auto* ptr = base + field.offset_;
            const auto source = selected.order[j];
            if (source == omo_joint::Name) {
                if (!field_detail::write_one(field, ptr, row.name)) return false;
                continue;
            }
            const double value = row.values[source];  // conversion already checked finiteness
            if (field.type_id_ == rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE)
                field_detail::as<double>(ptr) = value;
            else if (!field_detail::store_real<float>(field, ptr, value)) return false;
        }
        return true;
    }
};

inline bool populate(const Members& members, void* data, PyObject* fields, PyObject* joints) {
    if (!write_fields(members, data, fields)) return false;
    if (!joints) return true;
    PyObject *plan, *by_name, *targets, *state;
    if (!PyArg_UnpackTuple(joints, "joint_command", 4, 4, &plan, &by_name, &targets, &state))
        return false;
    JointRows rows{members, data};
    return omo_joint::assemble<true>(plan, by_name, targets, state, rows);
}

}  // namespace omo_ros
