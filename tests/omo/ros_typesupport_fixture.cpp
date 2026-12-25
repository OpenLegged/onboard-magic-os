// Exercise the production loader with SDK lookups supplied by this fixture.
#include <cassert>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

struct rosidl_message_type_support_t {
    const char* typesupport_identifier;
    const void* data;
    void (*func)();
};
static int opened = 0;
static rosidl_message_type_support_t handle{"rosidl_typesupport_cpp", &opened, [] {}};

namespace rcpputils {
std::map<std::string, std::string> paths;
std::string find_library_path(const std::string& name) { return paths.at(name); }

struct SharedLibrary {
    std::string path;
    explicit SharedLibrary(const std::string& path) : path(path) { ++opened; }
    void* get_symbol(const std::string& symbol) {
        assert(symbol == path.substr(path.rfind('/') + 1) + "__get_message_type_support_handle__demo__msg__State");
        return reinterpret_cast<void*>(+[] { return static_cast<const rosidl_message_type_support_t*>(&handle); });
    }
};
}  // namespace rcpputils

namespace rclcpp {
std::shared_ptr<rcpputils::SharedLibrary> get_typesupport_library(const std::string&, const std::string& id) {
    return std::make_shared<rcpputils::SharedLibrary>("/ament/" + id);
}
const rosidl_message_type_support_t* get_typesupport_handle(
        const std::string&, const std::string&, rcpputils::SharedLibrary&) {
    return &handle;
}
}  // namespace rclcpp

#include "ros_typesupport.hpp"

template<class F>
void rejects(F action, const std::string& reason) {
    try {
        action();
    } catch (const std::runtime_error& e) {
        if (std::string(e.what()).find(reason) != std::string::npos) return;
        throw;
    }
    throw std::logic_error("expected failure: " + reason);
}

int main() {
    using namespace omo_ros::typesupport;
    const std::string name = "demo/msg/State";
#ifndef WITH_RCLCPP_HELPERS
    auto& support = rcpputils::paths["demo__rosidl_typesupport_cpp"];
    auto& introspection = rcpputils::paths["demo__rosidl_typesupport_introspection_cpp"];
    support = "/overlay/rosidl_typesupport_cpp";
    rejects([&] { open_libraries(name); }, "Cannot find");
    introspection = "/underlay/rosidl_typesupport_introspection_cpp";
    rejects([&] { open_libraries(name); }, "different directories");
    support = "/underlay/rosidl_typesupport_cpp";
    introspection = "/overlay/rosidl_typesupport_introspection_cpp";
    rejects([&] { open_libraries(name); }, "different directories");
    assert(opened == 0);
    support = "/overlay/rosidl_typesupport_cpp";
#endif
    auto libs = open_libraries(name);
    assert(opened == 2);
    auto generic = [&] { return load(name, cpp_id, *libs.support); };
    auto fields = [&] { return load(name, introspection_id, *libs.introspection); };
    assert(generic() == &handle);
    handle.typesupport_identifier = "rosidl_typesupport_fastrtps_cpp";
    assert(generic() == &handle);
    rejects(fields, "Invalid rosidl_typesupport_introspection_cpp");
    handle.typesupport_identifier = introspection_id;
    assert(generic() == &handle && fields() == &handle);
    handle.typesupport_identifier = nullptr;
    rejects(generic, "Invalid rosidl_typesupport_cpp");
    handle.typesupport_identifier = introspection_id;
    handle.data = nullptr;
    rejects(fields, "Invalid rosidl_typesupport_introspection_cpp");
    handle.data = &opened;
    handle.func = nullptr;
    rejects(generic, "Invalid rosidl_typesupport_cpp");
}
