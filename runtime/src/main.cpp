#include <omo/runtime.hpp>

#include "bench.hpp"
#include "json.hpp"

#include <charconv>
#include <iomanip>
#include <iostream>

namespace {
using namespace omo::rt;
using namespace omo::rt::json;

template<class T>
void write(const char* key, const std::vector<T>& values) {
    std::cout << std::setprecision(std::numeric_limits<T>::max_digits10) << '"' << key << "\":[";
    for (std::size_t i = 0; i < values.size(); ++i)
        std::cout << (i ? "," : "") << values[i];
    std::cout << ']';
}

void replay(Plan& plan) {
    simdjson::dom::parser parser;
    Command cmd(plan.joints());
    std::string line;
    std::size_t row = 0;
    while (std::getline(std::cin, line)) {
        ++row;
        try {
            auto input = parser.parse(line).value();
            check_keys(input);
            if (has(input, "reset")) {
                only(input, {"reset"});
                require(field(input, "reset").get_bool().value(), "expected reset=true");
                plan.reset();
                continue;
            }
            only(input, {"position", "velocity", "orientation", "angular_velocity"});
            Feedback sample(plan.joints());
            read_vector(field(input, "position"), sample.position);
            read_vector(field(input, "velocity"), sample.velocity);
            if (plan.needs_orientation() || has(input, "orientation"))
                read_vector(field(input, "orientation"), sample.orientation);
            if (plan.needs_angular_velocity() || has(input, "angular_velocity"))
                read_vector(field(input, "angular_velocity"), sample.angular_velocity);
            plan.step(sample, cmd);
            std::cout << '{';
            write("position", cmd.position);
            std::cout << ',';
            write("velocity", cmd.velocity);
            std::cout << ',';
            write("kp", cmd.kp);
            std::cout << ',';
            write("kd", cmd.kd);
            std::cout << ',';
            write("feedforward", cmd.feedforward);
            std::cout << ',';
            write("effort_limit", cmd.effort_limit);
            std::cout << ',';
            write("effort", cmd.effort);
            std::cout << "}\n";
        } catch (const std::exception& e) {
            throw std::invalid_argument("sample " + std::to_string(row) + ": " + e.what());
        }
    }
    require(std::cin.eof(), "failed to read replay");
}

std::size_t positive(std::string_view value) {
    std::size_t n = 0;
    auto end = value.data() + value.size();
    auto result = std::from_chars(value.data(), end, n);
    require(result.ec == std::errc{} && result.ptr == end && n, "expected positive integer");
    return n;
}
}  // namespace

int main(int argc, char** argv) try {
    std::string_view mode = argc > 1 ? argv[1] : "";
    if (!((argc == 3 && (mode == "check" || mode == "replay")) || (argc == 5 && mode == "bench"))) {
        std::cerr << "Usage: omo-runtime check PLAN | replay PLAN < samples.jsonl"
                     " | bench PLAN COMMANDS COMMAND_HZ\n";
        return 2;
    }
    omo::rt::Plan plan(argv[2]);
    std::cout << std::setprecision(std::numeric_limits<float>::max_digits10) << std::boolalpha;
    if (mode == "bench") return omo::rt::bench(plan, positive(argv[3]), positive(argv[4]));
    if (mode == "check") {
        std::cout << "{\"joints\":" << plan.joints() << ",\"control_hz\":" << plan.control_hz()
                  << ",\"orientation\":" << plan.needs_orientation()
                  << ",\"angular_velocity\":" << plan.needs_angular_velocity() << "}\n";
    } else {
        replay(plan);
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << "omo-runtime: " << e.what() << '\n';
    return 1;
}
