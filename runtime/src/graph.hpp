#pragma once

#include "json.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <vector>

namespace omo::rt {

// Views are borrowed from the DOM only while compiling. The controller keeps
// the resulting operations, with no JSON, resource lookup or sorting per tick.
struct Node {
    std::string id, type;
    json::Value data;
    std::vector<std::size_t> inputs;
};

struct Graph {
    explicit Graph(json::Value document);
    std::optional<json::Value> resolve(json::Value raw) const;
    std::filesystem::path model_path(const std::filesystem::path& root, const std::string& id) const;

    std::string robot;
    json::Value config;
    std::size_t joints;
    double hz;
    std::map<std::string, json::Value> resources;
    std::vector<Node> nodes;
};

}  // namespace omo::rt
