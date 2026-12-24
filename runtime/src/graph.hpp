#pragma once

#include "limits.hpp"

#include <filesystem>
#include <map>
#include <optional>
#include <variant>
#include <vector>

namespace omo::rt {

// Resource references usually point into the DOM. The symmetric PD budget
// derived from limits.effort is a computed numeric vector.
using Parameter = std::variant<json::Value, std::vector<double>>;

// Views are borrowed from the DOM only while compiling. The controller keeps
// the resulting operations, with no JSON, resource lookup or sorting per tick.
struct Node {
    std::string id, type;
    json::Value data;
    std::vector<std::size_t> inputs;
};

struct Graph {
    explicit Graph(json::Value document);
    std::optional<Parameter> resolve(json::Value raw) const;
    std::filesystem::path model_path(const std::filesystem::path& root, const std::string& id) const;

    std::string robot;
    json::Value config;
    std::size_t joints;
    double hz;
    PresetLimits limits;
    std::map<std::string, json::Value> resources;
    std::vector<Node> nodes;
};

}  // namespace omo::rt
