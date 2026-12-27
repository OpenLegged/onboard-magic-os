#include <omo/model.hpp>
#include <omo/runtime.hpp>

#include "graph.hpp"

#include <functional>
#include <numeric>

namespace omo::rt {
using namespace json;
namespace fs = std::filesystem;

namespace {
using Indices = std::vector<std::size_t>;
using Compute = std::function<void(const Feedback&, Vector&)>;
struct Operation {
    Vector value;
    Compute compute;
};

Indices indices(const Parameter& raw, std::size_t size) {
    require(std::holds_alternative<Value>(raw), "expected array of indices");
    auto array = std::get<Value>(raw).get_array().value();
    require(array.size() > 0 && array.size() <= 65536, "invalid gather length");
    Indices result;
    for (auto item : array) {
        auto index = item.get_uint64().value();
        require(index < size, "index out of range");
        result.push_back(index);
    }
    return result;
}

Vector operand(const Parameter& parameter, std::size_t size, bool broadcast_single = false) {
    if (auto values = std::get_if<std::vector<double>>(&parameter)) {
        require(values->size() == size, "wrong array dimension");
        for (auto x : *values) require(std::abs(x) <= std::numeric_limits<float>::max(), "expected a finite float");
        return Vector(values->begin(), values->end());
    }
    auto raw = std::get<Value>(parameter);
    if (broadcast_single && raw.is_array() && raw.get_array().value().size() == 1)
        raw = raw.at(0).value();
    if (raw.is_number()) return Vector(size, number(raw));
    Vector v(size);
    read_vector(raw, v);
    return v;
}

// Bound comparisons happen in double precision. A float target can lie just
// beyond a decimal limit even when converting the limit to float hides it.
std::vector<double> bounds(const Parameter& parameter, std::size_t size) {
    if (auto values = std::get_if<std::vector<double>>(&parameter)) {
        require(values->size() == size, "wrong bound dimension");
        return *values;
    }
    auto raw = std::get<Value>(parameter);
    if (raw.is_number()) return std::vector<double>(size, raw.get_double().value());
    auto array = raw.get_array().value();
    require(array.size() == size, "wrong bound dimension");
    std::vector<double> values;
    for (auto item : array) values.push_back(item.get_double().value());
    return values;
}

template<class T>
void copy(const std::vector<T>& from, std::vector<T>& to) {
    require(from.size() == to.size(), "buffer size changed");
    std::copy(from.begin(), from.end(), to.begin());
}

using Binary = float (*)(float, float);
Binary arithmetic(const std::string& op) {
    if (op == "add") return [](float a, float b) { return a + b; };
    if (op == "subtract") return [](float a, float b) { return a - b; };
    if (op == "multiply") return [](float a, float b) { return a * b; };
    if (op == "divide") return [](float a, float b) {
        require(b != 0, "division by zero");
        return a / b;
    };
    throw std::invalid_argument("unsupported vector operation");
}
}  // namespace

struct Plan::Impl {
    const std::size_t n;
    const double hz;
    bool orientation = false, gyro = false, first = true, failed = false;
    Vector previous;
    std::vector<double> kp, kd, limit, lower, upper, last_position;
    PresetLimits limits;
    // Calls are serialized. Each use copies the result into a distinct signal.
    std::map<fs::path, Model> models;
    std::vector<Operation> ops;
    const Vector* action = nullptr;
    const Vector* target = nullptr;
    std::size_t budget = 4 * 1024 * 1024;

    Impl(Graph graph, const fs::path& directory) : n(graph.joints), hz(graph.hz) {
        auto config = graph.config;
        // Plans with an explicit limits.position historically checked targets
        // when the switch was omitted. The old top-level alias never opted in.
        const bool check = has(config, "limitPdTargetToJointRange")
            ? field(config, "limitPdTargetToJointRange").get_bool().value()
            : !graph.limits.position.empty();
        if (!check)
            graph.limits.position.clear();
        else if (graph.limits.position.empty() && has(config, "jointPositionLimits"))
            configure_legacy_ranges(config);
        ops.reserve(graph.nodes.size());  // input pointers remain stable
        for (auto& node : graph.nodes) {
            try {
                ops.push_back(compile(graph, node, directory));
                if (node.type == "proc-action-hook") action = &ops.back().value;
            } catch (const std::exception& e) {
                throw std::invalid_argument("node " + node.id + " (" + node.type + "): " + e.what());
            }
        }
        require(action && target, "missing controller output");
        if (!previous.empty()) require(previous.size() == action->size(), "action width mismatch");
        limits = std::move(graph.limits);
        limits.check_pd(kp, kd, limit);
        if (!limits.slew.empty()) last_position.resize(n);
    }

    void configure_legacy_ranges(Value config) {
        auto names = field(config, "jointNames").get_array().value();
        auto ranges = field(config, "jointPositionLimits");
        require(names.size() == n && ranges.get_object().value().size() == n, "wrong range count");
        std::set<std::string> seen;
        for (auto item : names) {
            auto name = string(item);
            require(seen.insert(name).second, "duplicate joint name");
            auto pair = field(ranges, name);
            if (pair.is_null()) {
                lower.push_back(std::numeric_limits<double>::lowest());
                upper.push_back(std::numeric_limits<double>::max());
                continue;
            }
            require(pair.is_array(), "expected joint range pair");
            auto range = bounds(pair, 2);
            require(range[0] <= range[1], "inverted joint range");
            lower.push_back(range[0]);
            upper.push_back(range[1]);
        }
    }

    Vector buffer(std::size_t width) {
        require(width && width <= 65536 && width <= budget, "plan exceeds signal budget");
        budget -= width;
        return Vector(width);
    }

    Operation history(Value data, const Vector& input, const Node& source) {
        only(data, {"stackSize", "order", "stackMode", "initialFillValue",
                    "sourceBufferSize", "sampleOffsets"});
        auto mode = str(data, "stackMode");
        require(mode == "isaacgym" || mode == "isaaclab", "unsupported history layout");
        Indices segments;
        if (mode == "isaaclab" && source.type == "proc-mux") {
            for (auto i : source.inputs) segments.push_back(ops[i].value.size());
        } else {
            segments.push_back(input.size());
        }
        auto order = str(data, "order");
        require(order == "oldest-first" || order == "newest-first", "invalid history order");
        auto size = count(field(data, "stackSize"));
        auto slots = has(data, "sourceBufferSize") ? count(field(data, "sourceBufferSize")) : size;
        auto width = input.size();
        require(slots >= size && slots <= 65536 / width, "invalid history buffer");
        Indices offsets;
        if (has(data, "sampleOffsets")) {
            auto values = field(data, "sampleOffsets").get_array().value();
            require(values.size() == size, "invalid sampleOffsets length");
            for (auto item : values) {
                auto delta = item.get_int64().value();
                require(delta < 0 && delta >= -static_cast<int64_t>(slots), "invalid sample offset");
                offsets.push_back(slots - static_cast<std::size_t>(-delta));
            }
        } else {
            for (std::size_t i = 0; i < size; ++i)
                offsets.push_back(order == "oldest-first" ? slots - size + i : slots - i - 1);
        }
        Vector fill;
        if (has(data, "initialFillValue")) fill = operand(field(data, "initialFillValue"), width, true);
        return {buffer(size * width),
            [this, &input, slots, width, offsets, segments, fill, ring = buffer(slots * width),
             cursor = std::size_t{0}](const Feedback&, Vector& out) mutable {
                if (first) {
                    cursor = 0;
                    const auto& initial = fill.empty() ? input : fill;
                    for (std::size_t j = 0; j < slots; ++j)
                        std::copy(initial.begin(), initial.end(), ring.begin() + j * width);
                } else {
                    std::copy(input.begin(), input.end(), ring.begin() + cursor * width);
                }
                cursor = (cursor + 1) % slots;
                auto dest = out.begin();
                std::size_t start = 0;
                for (auto length : segments) {
                    for (auto offset : offsets) {
                        auto slot = (cursor + offset) % slots;
                        dest = std::copy_n(ring.begin() + slot * width + start, length, dest);
                    }
                    start += length;
                }
            }};
    }

    void configure_pd(const Graph& g, const Node& node) {
        auto data = node.data;
        only(data, {"pdType", "kps", "kds", "effortLimit", "ctrlIndices"});
        auto& pos = g.nodes[node.inputs[1]];
        auto& vel = g.nodes[node.inputs[2]];
        require(pos.type == "obs-dof-pos" && vel.type == "obs-dof-vel", "PD needs raw feedback");
        only(pos.data, {"dim"});
        only(vel.data, {"dim"});
        auto native_order = [&](const Parameter& raw) {
            auto order = indices(raw, n);
            require(order.size() == n, "wrong actuator count");
            for (std::size_t i = 0; i < n; ++i)
                require(order[i] == i, "nonidentity actuator mapping is unsupported");
        };
        // Do not let a literal ctrlIndices override hide a different preset mapping.
        if (!g.limits.names.empty() && has(g.config, "actuatorJointOrder"))
            native_order(field(g.config, "actuatorJointOrder"));
        if (has(data, "ctrlIndices")) {
            if (auto raw = g.resolve(field(data, "ctrlIndices"))) native_order(*raw);
        }
        auto parameter = [&](Key key) {
            auto value = bounds(g.resolve(field(data, key)).value(), n);
            for (double x : value)
                require(x >= 0 && x <= std::numeric_limits<float>::max(), "invalid gain or effort limit");
            return value;
        };
        kp = parameter("kps");
        kd = parameter("kds");
        limit = parameter("effortLimit");
        target = &ops[node.inputs[0]].value;
        require(target->size() == n, "PD target width mismatch");
    }

    Operation compile(const Graph& g, const Node& node, const fs::path& root) {
        auto& type = node.type;
        auto data = node.data;
        auto arity = [&](std::size_t required) {
            require(node.inputs.size() == required, "wrong number of inputs");
        };
        auto resolve = [&](Key key) { return g.resolve(field(data, key)).value(); };
        auto dim = [&] { return count(field(data, "dim")); };
        if (type == "proc-pd") {
            require(str(data, "pdType") == "position", "only position PD is supported");
            require(!has(data, "kpsInputSlot") && !has(data, "kdsInputSlot"),
                    "dynamic PD gains are unsupported");
            arity(3);
            configure_pd(g, node);
            return {};
        }
        if (type == "out-mujoco") {
            arity(1);
            only(data, {});
            return {};
        }
        if (type.compare(0, 4, "obs-") == 0) arity(0);
        if (type == "obs-constant") {
            only(data, {"dim", "values"});
            auto values = buffer(dim());
            auto raw = resolve("values");
            if (auto item = std::get_if<Value>(&raw)) read_vector(*item, values);
            else copy(operand(raw, values.size()), values);
            return {std::move(values), {}};
        }
        if (type == "obs-dof-pos" || type == "obs-dof-vel") {
            only(data, {"dim", "indices", "defaultAngles", "scale"});
            require(dim() == n, "joint count mismatch");
            Indices order(n);
            std::iota(order.begin(), order.end(), 0);
            if (has(data, "indices")) order = indices(resolve("indices"), n);
            require(order.size() == n, "joint order width mismatch");
            auto zero = has(data, "defaultAngles") ? operand(resolve("defaultAngles"), n, true) : Vector(n);
            auto scale = has(data, "scale") ? operand(resolve("scale"), n, true) : Vector(n, 1);
            return {buffer(n), [order, zero, scale, position = type == "obs-dof-pos"]
                    (const Feedback& f, Vector& out) {
                const auto& values = position ? f.position : f.velocity;
                for (std::size_t i = 0; i < out.size(); ++i) {
                    auto k = order[i];
                    out[i] = (values[k] - zero[k]) * scale[k];
                }
            }};
        }
        if (type == "obs-actions") {
            only(data, {"dim"});
            require(dim() == n, "previous action width mismatch");
            previous.resize(n);
            return {buffer(n), [this](const Feedback&, Vector& out) { copy(previous, out); }};
        }
        if (type == "obs-projected-gravity") {
            only(data, {"dim", "targetKind"});
            require(dim() == 3 && str(data, "targetKind") == "root", "expected root gravity");
            orientation = true;
            return {buffer(3), [](const Feedback& f, Vector& out) {
                // Match OMO's measured-state projection, including small IMU norm errors.
                const double w = f.orientation[0], x = f.orientation[1];
                const double y = f.orientation[2], z = f.orientation[3];
                out[0] = static_cast<float>(2 * (w*y - z*x));
                out[1] = static_cast<float>(-2 * (z*y + w*x));
                out[2] = static_cast<float>(1 - 2 * (w*w + z*z));
            }};
        }
        if (type == "obs-base-ang-vel") {
            only(data, {"dim", "velocitySource", "rootAngularVelocityFrame", "scale"});
            require(dim() == 3 && str(data, "velocitySource") == "root" &&
                    str(data, "rootAngularVelocityFrame") == "body", "expected body angular velocity");
            gyro = true;
            auto scale = has(data, "scale") ? operand(resolve("scale"), 3, true) : Vector(3, 1);
            return {buffer(3), [scale](const Feedback& f, Vector& out) {
                for (std::size_t i = 0; i < 3; ++i) out[i] = scale[i] * f.angular_velocity[i];
            }};
        }
        if (type == "proc-mux") {
            only(data, {"channels"});
            arity(count(field(data, "channels")));
            std::size_t total = 0;
            std::vector<const Vector*> sources;
            for (auto i : node.inputs) {
                sources.push_back(&ops[i].value);
                total += ops[i].value.size();
            }
            return {buffer(total), [sources](const Feedback&, Vector& out) {
                auto it = out.begin();
                for (auto v : sources) it = std::copy(v->begin(), v->end(), it);
            }};
        }

        arity(type == "proc-vector-math" ? 2 : 1);
        const auto& a = ops[node.inputs[0]].value;
        auto size = a.size();
        if (type == "proc-vector-math") {
            only(data, {"operation"});
            const auto& b = ops[node.inputs[1]].value;
            require(size == b.size() || size == 1 || b.size() == 1, "incompatible dimensions");
            auto apply = arithmetic(str(data, "operation"));
            return {buffer(std::max(size, b.size())), [&a, &b, apply](const Feedback&, Vector& out) {
                for (std::size_t i = 0; i < out.size(); ++i)
                    out[i] = apply(a[a.size() == 1 ? 0 : i], b[b.size() == 1 ? 0 : i]);
            }};
        }
        if (type == "proc-history") return history(data, a, g.nodes[node.inputs[0]]);
        if (type == "proc-reorder") {
            only(data, {"indices"});
            auto order = indices(resolve("indices"), size);
            return {buffer(order.size()), [&a, order](const Feedback&, Vector& out) {
                for (std::size_t i = 0; i < out.size(); ++i) out[i] = a[order[i]];
            }};
        }
        if (type == "proc-math") {
            auto op = str(data, "operation");
            Vector scale(size, 1), offset(size);
            if (op == "affine") {
                only(data, {"operation", "scale", "offset"});
                scale = operand(resolve("scale"), size);
                offset = operand(resolve("offset"), size);
            } else {
                only(data, {"operation", "value"});
                require(op == "add" || op == "multiply", "unsupported math operation");
                (op == "add" ? offset : scale) = operand(resolve("value"), size);
            }
            return {buffer(size), [&a, scale, offset](const Feedback&, Vector& out) {
                for (std::size_t i = 0; i < out.size(); ++i)
                    out[i] = static_cast<float>(double(a[i]) * scale[i] + offset[i]);
            }};
        }
        if (type == "proc-clamp") {
            only(data, {"min", "max"});
            auto low = bounds(resolve("min"), size), high = bounds(resolve("max"), size);
            for (std::size_t i = 0; i < size; ++i) require(low[i] <= high[i], "inverted clamp");
            return {buffer(size), [&a, low, high](const Feedback&, Vector& out) {
                for (std::size_t i = 0; i < out.size(); ++i)
                    out[i] = static_cast<float>(std::clamp(double(a[i]), low[i], high[i]));
            }};
        }
        if (type == "model-onnx") {
            only(data, {"resourceId"});
            auto path = g.model_path(root, str(data, "resourceId"));
            auto& model = models.try_emplace(path, path).first->second;
            require(model.input_size() == size, "ONNX input dimension mismatch");
            return {buffer(model.output_size()), [&a, &model](const Feedback&, Vector& out) {
                model.run(a.data(), out.data());
            }};
        }
        if (type == "proc-action-hook") {
            only(data, {});
            return {buffer(size), [&a](const Feedback&, Vector& out) { copy(a, out); }};
        }
        throw std::invalid_argument("unsupported node type");
    }

    void step(const Feedback& f, Command& cmd) {
        require(!failed, "previous step failed, reset required");
        failed = true;
        require(valid_feedback(f, n), "invalid feedback");
        for (auto& op : ops) {
            if (!op.compute) continue;
            op.compute(f, op.value);
            for (auto x : op.value) require(std::isfinite(x), "non-finite node output");
        }
        // Old plans may clip to a model range. New preset limits reject invalid
        // commands and always check q_des after all graph operations.
        require(cmd.position.size() == n, "buffer size changed");
        for (std::size_t i = 0; i < n; ++i) {
            double q = (*target)[i];
            if (!lower.empty()) q = std::clamp(q, lower[i], upper[i]);
            if (!limits.position.empty()) q = limits.position[i].position_target(q, limits.names[i]);
            if (!first && !limits.slew.empty()) {
                double rate = std::abs(q - last_position[i]) * hz;
                Range{0, limits.slew[i]}.check(rate, limits.names[i], "q_des slew");
            }
            cmd.position[i] = q;
        }
        copy(kp, cmd.kp);
        copy(kd, cmd.kd);
        copy(limit, cmd.effort_limit);
        cmd.torque_speed = limits.torque_speed;
        std::fill(cmd.velocity.begin(), cmd.velocity.end(), 0);
        std::fill(cmd.feedforward.begin(), cmd.feedforward.end(), 0);
        update_effort(f, cmd);
        if (!previous.empty()) copy(*action, previous);
        if (!last_position.empty()) copy(cmd.position, last_position);
        first = failed = false;
    }
};

Plan::Plan(const fs::path& file) {
    require(fs::is_regular_file(file) && fs::file_size(file) <= 16 * 1024 * 1024,
            "expected a control plan file up to 16 MiB");
    simdjson::dom::parser parser;
    auto path = fs::canonical(file);
    auto root = parser.load(path.string()).value();
    impl_ = std::make_unique<Impl>(Graph(root), path.parent_path());
}
Plan::~Plan() = default;
std::size_t Plan::joints() const noexcept { return impl_->n; }
double Plan::control_hz() const noexcept { return impl_->hz; }
bool Plan::needs_orientation() const noexcept { return impl_->orientation; }
bool Plan::needs_angular_velocity() const noexcept { return impl_->gyro; }
void Plan::step(const Feedback& f, Command& out) { impl_->step(f, out); }
void Plan::reset() noexcept {
    std::fill(impl_->previous.begin(), impl_->previous.end(), 0);
    impl_->failed = false;
    impl_->first = true;
}

}  // namespace omo::rt
