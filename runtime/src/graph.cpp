#include "graph.hpp"

#include <charconv>
#include <queue>

namespace omo::rt {
using namespace json;
namespace fs = std::filesystem;

namespace {
std::size_t input_port(const std::string& name) {
    require(name.size() > 3 && name.compare(0, 3, "in-") == 0, "invalid input port");
    std::size_t index = 0;
    auto end = name.data() + name.size();
    auto parsed = std::from_chars(name.data() + 3, end, index);
    require(parsed.ec == std::errc{} && parsed.ptr == end && (name.size() == 4 || name[3] != '0'),
            "invalid input port");
    return index;
}

struct Vertex {
    Node node;
    std::map<std::size_t, std::string> sources;
    std::vector<std::string> targets;
    std::size_t pending = 0;
    std::size_t index = 0;
};

std::vector<Node> sort_nodes(Value plan, Value runtime) {
    auto output = field(plan, "output");
    require(!has(output, "kind") || str(output, "kind") == "position-pd",
            "only position PD is supported, raw and torque control are unsupported");
    only(output, {"kind", "pdNodeId", "policyActionNodeId"});
    auto pd = str(output, "pdNodeId"), action = str(output, "policyActionNodeId");

    std::set<std::string> required, types, edge_ids;
    auto capabilities = field(runtime, "requiredNodeTypes").get_array().value();
    for (auto item : capabilities)
        require(required.insert(string(item)).second, "duplicate required node type");

    std::map<std::string, Vertex> graph;
    auto nodes = field(plan, "nodes").get_array().value();
    require(nodes.size() > 0 && nodes.size() <= 4096, "invalid node count");
    std::string sink;
    for (auto item : nodes) {
        only(item, {"id", "type", "data"});
        auto id = str(item, "id"), type = str(item, "type");
        require(graph.try_emplace(id).second, "duplicate node");
        graph.at(id).node = {id, type, field(item, "data"), {}};
        types.insert(type);
        if (type == "out-mujoco") {
            require(sink.empty(), "multiple outputs");
            sink = id;
        }
        require((id == action) == (type == "proc-action-hook"), "wrong action node");
        require((id == pd) == (type == "proc-pd"), "wrong PD node");
    }
    require(!sink.empty() && graph.count(pd) && graph.count(action), "missing output node");
    require(required == types, "requiredNodeTypes differs from graph");

    auto edges = field(plan, "edges").get_array().value();
    require(edges.size() <= 16384, "too many edges");
    for (auto edge : edges) {
        only(edge, {"id", "source", "target", "sourcePort", "targetPort"});
        require(edge_ids.insert(str(edge, "id")).second, "duplicate edge");
        auto src = str(edge, "source"), dst = str(edge, "target");
        require(graph.count(src) && graph.count(dst), "unknown edge endpoint");
        require(str(edge, "sourcePort") == "out-0", "unsupported source port");
        auto port = input_port(str(edge, "targetPort"));
        auto& vertex = graph.at(dst);
        require(vertex.sources.emplace(port, src).second, "duplicate input port");
        require(src != sink && ((dst == sink) == (src == pd)), "invalid output wiring");
        graph.at(src).targets.push_back(dst);
        ++vertex.pending;
    }

    std::queue<std::string> ready;
    for (auto& [id, vertex] : graph) {
        require(id == sink || !vertex.targets.empty(), "disconnected node");
        if (vertex.pending == 0) ready.push(id);
    }
    std::vector<Node> ordered;
    while (!ready.empty()) {
        auto& vertex = graph.at(ready.front());
        ready.pop();
        for (auto& [port, src] : vertex.sources) {
            require(port == vertex.node.inputs.size(), "missing input port");
            vertex.node.inputs.push_back(graph.at(src).index);
        }
        vertex.index = ordered.size();
        ordered.push_back(std::move(vertex.node));
        for (auto& id : vertex.targets)
            if (--graph.at(id).pending == 0) ready.push(id);
    }
    require(ordered.size() == graph.size(), "cycle in control plan");
    return ordered;
}
}  // namespace

Graph::Graph(Value document) {
    check_keys(document);
    only(document, {"manifest", "compiledController"});
    auto manifest = field(document, "manifest");
    auto envelope = field(document, "compiledController");
    only(envelope, {"kind", "version", "runtime", "projectDigest", "plan"});
    auto runtime = field(envelope, "runtime");
    only(runtime, {"abi", "engine", "simulator", "requiredNodeTypes"});
    auto plan = field(envelope, "plan");
    only(plan, {"version", "robot", "nodes", "edges", "output"});
    auto settings = field(manifest, "runtime");
    require(count(field(manifest, "botlab")) == 1 && count(field(envelope, "version")) == 1 &&
            count(field(plan, "version")) == 1 && count(field(runtime, "abi")) == 1 &&
            str(envelope, "kind") == "policy-controller-plan" &&
            str(runtime, "engine") == "botlab-simulation-engine" &&
            str(runtime, "simulator") == "mujoco" && str(settings, "simulator") == "mujoco",
            "unsupported control plan version, simulator or ABI");
    auto digest = str(envelope, "projectDigest");
    require(digest.size() == 64 && digest.find_first_not_of("0123456789abcdef") == std::string::npos,
            "invalid projectDigest");
    hz = field(settings, "controlHz").get_double().value();
    require(std::isfinite(hz) && hz > 0, "invalid controlHz");
    robot = str(plan, "robot");
    auto list = field(manifest, "resources").get_array().value();
    for (auto item : list) {
        auto id = str(item, "id");
        require(resources.emplace(id, item).second, "duplicate resource");
        auto kind = str(item, "kind");
        require((kind == "robot") == (id == robot), "expected one matching robot");
        if (kind == "scene" && has(item, "config"))
            require(!has(field(item, "config"), "effects"), "scene callbacks are unsupported");
    }
    require(resources.count(robot), "missing robot");
    config = field(resources.at(robot), "config");
    joints = count(field(config, "actionDimension"));
    limits = PresetLimits(config, joints);
    nodes = sort_nodes(plan, runtime);
}

std::optional<Parameter> Graph::resolve(Value raw) const {
    if (!raw.is_object()) return raw;
    only(raw, {"$botlab", "resource", "field"});
    auto kind = str(raw, "$botlab");
    require(str(raw, "resource") == robot, "unknown robot reference");
    if (kind == "default-joint-positions") {
        if (has(config, "defaultJointPositions")) return field(config, "defaultJointPositions");
        require(!has(config, "presetVersion") || field(config, "presetVersion").get_uint64().value() == 1,
                "defaultJointPositions required by controller");
        const auto offset = field(config, "jointQposOffset").get_uint64().value();
        auto qpos = field(config, "initialQpos").get_array().value();
        require(offset <= qpos.size() && joints <= qpos.size() - offset, "initialQpos too short for joint positions");
        std::vector<double> values;
        for (std::size_t i = 0; i < joints; ++i) values.push_back(qpos.at(offset + i).value().get_double().value());
        return values;
    }
    require(kind == "resource-config" || kind == "optional-resource-config",
            "unsupported configuration reference");
    auto name = str(raw, "field");
    if (name == "effortLimit" && !limits.effort.empty()) return limits.symmetric_effort();
    if (!has(config, name) && kind == "optional-resource-config") return std::nullopt;
    auto value = field(config, name);
    if (!limits.names.empty() && (name == "kp" || name == "kd") && value.is_number())
        return std::vector<double>(joints, value.get_double().value());
    return value;
}

fs::path Graph::model_path(const fs::path& root, const std::string& id) const {
    require(resources.count(id), "model resource not found");
    auto item = resources.at(id);
    require(str(item, "kind") == "model", "expected model resource");
    auto provider = has(item, "provider") ? str(item, "provider") : "auto";
    require(provider == "auto" || provider == "cpu", "only CPU models supported");
    auto name = str(item, "source");
    fs::path path(name);
    require(path.is_relative() && name.find_first_of("\\:") == std::string::npos,
            "model path must be relative");
    for (const auto& component : path)
        require(component != ".." && component != ".", "invalid model path");
    auto full = fs::canonical(root / path);
    auto relative = full.lexically_relative(root);
    require(!relative.empty() && *relative.begin() != ".." && fs::is_regular_file(full),
            "model must be a file inside the plan directory");
    return full;
}

}  // namespace omo::rt
