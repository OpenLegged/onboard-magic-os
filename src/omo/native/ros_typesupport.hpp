#pragma once

#include <memory>
#include <stdexcept>
#include <string>
#include <rosidl_runtime_c/message_type_support_struct.h>
#if __has_include(<rclcpp/typesupport_helpers.hpp>)
#include <rclcpp/typesupport_helpers.hpp>
#else
#include <rcpputils/find_library.hpp>
#include <rcpputils/shared_library.hpp>
#endif

namespace omo_ros::typesupport {
inline constexpr char cpp_id[] = "rosidl_typesupport_cpp";
inline constexpr char introspection_id[] = "rosidl_typesupport_introspection_cpp";

struct Libraries {
    std::shared_ptr<rcpputils::SharedLibrary> support, introspection;
};

#if __has_include(<rclcpp/typesupport_helpers.hpp>)
using rclcpp::get_typesupport_handle;

inline Libraries open_libraries(const std::string& name) {
    // rclcpp resolves both libraries from the package's ament prefix.
    return {rclcpp::get_typesupport_library(name, cpp_id),
            rclcpp::get_typesupport_library(name, introspection_id)};
}
#else
// Older SDKs export the generated ROSIDL entry points without rclcpp helpers.
inline Libraries open_libraries(const std::string& name) {
    const auto sep = name.find("/msg/");
    const std::string letters = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ";
    const auto valid = [&](const std::string& part) {
        return !part.empty() && letters.find(part.front()) != std::string::npos &&
            part.find_first_not_of(letters + "_0123456789") == std::string::npos;
    };
    if (sep == std::string::npos || !valid(name.substr(0, sep)) || !valid(name.substr(sep + 5)))
        throw std::runtime_error("Expected package/msg/Type, got " + name);

    const auto resolve = [&](const char* id) {
        const auto library = name.substr(0, sep) + "__" + id;
        const auto path = rcpputils::find_library_path(library);
        if (path.empty()) throw std::runtime_error("Cannot find ROSIDL library " + library);
        return path;
    };
    // Each lookup returns the first match. Never pair a partial overlay with a
    // different message layout from an underlay. Compare install paths before
    // dlopen, keeping colcon's symlinks inside the same install directory.
    const auto support = resolve(cpp_id);
    const auto introspection = resolve(introspection_id);
    if (support.substr(0, support.rfind('/')) != introspection.substr(0, introspection.rfind('/')))
        throw std::runtime_error("ROSIDL libraries for " + name + " come from different directories: " +
                                 support + " and " + introspection);
    return {std::make_shared<rcpputils::SharedLibrary>(support),
            std::make_shared<rcpputils::SharedLibrary>(introspection)};
}

inline const rosidl_message_type_support_t* get_typesupport_handle(
        const std::string& name, const std::string& id, rcpputils::SharedLibrary& library) {
    const auto sep = name.find("/msg/");
    const auto symbol = id + "__get_message_type_support_handle__" +
        name.substr(0, sep) + "__msg__" + name.substr(sep + 5);
    using Getter = const rosidl_message_type_support_t* (*)();
    auto getter = reinterpret_cast<Getter>(library.get_symbol(symbol));
    return getter ? getter() : nullptr;
}
#endif

inline const rosidl_message_type_support_t* load(
        const std::string& name, const std::string& id, rcpputils::SharedLibrary& library) {
    const auto* handle = get_typesupport_handle(name, id, library);
    // A single-backend ROSIDL build forwards the generic getter directly to
    // that backend. Only introspection data is cast to MessageMembers here.
    if (!handle || !handle->typesupport_identifier || !*handle->typesupport_identifier ||
        !handle->data || !handle->func ||
        (id == introspection_id && id != handle->typesupport_identifier))
        throw std::runtime_error("Invalid " + id + " handle for " + name);
    return handle;
}
}  // namespace omo_ros::typesupport
