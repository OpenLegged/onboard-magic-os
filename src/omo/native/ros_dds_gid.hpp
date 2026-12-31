#pragma once

// Some Cyclone RMW versions put a process-local publication handle in
// rmw_message_info_t, but a GUID in the graph. Resolve the first sample via
// Cyclone's matched-publication API, never by accepting an arbitrary first ID.
#if defined(__linux__) && __has_include(<dds/dds.h>)
#include <dds/dds.h>
#include <dlfcn.h>
#endif

namespace omo_dds {
#if defined(__linux__) && __has_include(<dds/dds.h>)
template<class Query, class Parent>
std::vector<dds_entity_t> children(Query query, Parent parent) {
    const auto count = query(parent, nullptr, 0);
    if (count <= 0) return {};
    std::vector<dds_entity_t> ids(count);
    if (query(parent, ids.data(), ids.size()) != count) return {};
    return ids;
}
#endif

inline bool resolve(const rcl_node_t* node, const rmw_gid_t& sample, const uint8_t* expected) {
#if defined(__linux__) && __has_include(<dds/dds.h>)
    if (!sample.implementation_identifier ||
        std::strcmp(sample.implementation_identifier, "rmw_cyclonedds_cpp") != 0) return false;
    dds_instance_handle_t handle{};
    std::memcpy(&handle, sample.data, sizeof(handle));
    if (!handle || std::any_of(sample.data + sizeof(handle), sample.data + RMW_GID_STORAGE_SIZE,
                               [](uint8_t b) { return b != 0; })) return false;
    // Resolve only against the active RMW's dependencies. Do not load another
    // Cyclone installation or assume an internal rmw_subscription_t layout.
    auto close = [](void* lib) { dlclose(lib); };
    std::unique_ptr<void, decltype(close)> lib(
        dlopen("librmw_cyclonedds_cpp.so", RTLD_NOLOAD | RTLD_LAZY), close);
    if (!lib) return false;
    auto participants = reinterpret_cast<decltype(&dds_lookup_participant)>(
        dlsym(lib.get(), "dds_lookup_participant"));
    auto list = reinterpret_cast<decltype(&dds_get_children)>(dlsym(lib.get(), "dds_get_children"));
    auto publication = reinterpret_cast<decltype(&dds_get_matched_publication_data)>(
        dlsym(lib.get(), "dds_get_matched_publication_data"));
    auto release = reinterpret_cast<void (*)(dds_builtintopic_endpoint_t*)>(
        dlsym(lib.get(), "dds_builtintopic_free_endpoint"));
    auto free_memory = reinterpret_cast<decltype(&dds_free)>(dlsym(lib.get(), "dds_free"));
    auto delete_qos = reinterpret_cast<decltype(&dds_delete_qos)>(dlsym(lib.get(), "dds_delete_qos"));
    if (!participants || !list || !publication || !(release || (free_memory && delete_qos))) return false;
    // Cyclone 0.7 (ROS 2 Foxy) exports no dds_builtintopic_free_endpoint. Its
    // rmw releases the public struct's members the way the newer helper does.
    const auto discard = [&](dds_builtintopic_endpoint_t* endpoint) {
        if (release) return release(endpoint);
        free_memory(endpoint->topic_name);
        free_memory(endpoint->type_name);
        delete_qos(endpoint->qos);
        free_memory(endpoint);
    };
    size_t domain = 0;
    if (rcl_node_get_domain_id(node, &domain) != RCL_RET_OK) return false;
    bool matched = false;
    for (auto participant : children(participants, static_cast<dds_domainid_t>(domain))) {
        for (auto subscriber : children(list, participant)) {
            for (auto reader : children(list, subscriber)) {
                auto* endpoint = publication(reader, handle);
                if (!endpoint) continue;
                const auto& key = endpoint->key.v;
                const bool same = std::equal(std::begin(key), std::end(key), expected)
                    && std::all_of(expected + sizeof(key), expected + RMW_GID_STORAGE_SIZE,
                                   [](uint8_t b) { return b == 0; });
                discard(endpoint);
                if (!same) return false;
                matched = true;
            }
        }
    }
    return matched;
#else
    (void)node;
    (void)sample;
    (void)expected;
    return false;
#endif
}
}  // namespace omo_dds
