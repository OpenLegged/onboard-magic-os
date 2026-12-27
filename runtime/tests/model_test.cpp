#include "omo/model.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using omo::rt::Model;
namespace fs = std::filesystem;

namespace {

void require(bool condition, const char* what) {
    if (!condition) throw std::runtime_error(what);
}

template <class Call> void rejects(const std::string& expected, Call call) {
    try {
        call();
    } catch (const std::exception& error) {
        if (std::string(error.what()).find(expected) != std::string::npos) return;
        throw;
    }
    throw std::runtime_error("Expected failure: " + expected);
}

// Small ONNX protobuf fixtures keep this test independent of Python and
// protobuf. Tags and lengths here are always single-byte varints.
std::string field(int id, const std::string& bytes) {
    require(id < 16 && bytes.size() < 128, "test fixture field exceeds one byte");
    return std::string{char(id * 8 + 2), char(bytes.size())} + bytes;
}

std::string graph(const std::string& op, const std::string& shape, int dtype = 1, bool extra_output = false) {
    auto type = field(1, std::string{'\x08', char(dtype)} + field(2, shape));
    auto value = [&](const char* name) { return field(1, name) + field(2, type); };
    auto node = field(1, "x");
    if (op == "Add") node += field(1, "z");
    node += field(2, "y") + field(4, op);
    auto body = field(1, node) + field(2, "test") + field(11, value("x"));
    if (op == "Add") body += field(11, value("z"));
    body += field(12, value("y"));
    if (extra_output) body += field(12, value("x"));
    return "\x08\x09" + field(7, body) + field(8, "\x10\x14");
}

struct Fixture {
    fs::path dir = fs::temp_directory_path() /
        ("omo-model-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

    Fixture() { require(fs::create_directory(dir), "failed to create model fixture directory"); }
    ~Fixture() {
        std::error_code ignored;
        fs::remove_all(dir, ignored);
    }

    fs::path write(const std::string& bytes) const {
        auto path = dir / "test.onnx";
        std::ofstream file(path, std::ios::binary);
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        file.close();
        return path;
    }
};

void run_tests(const fs::path& assets) {
    Model identity(assets / "identity.onnx");
    Model negate(assets / "negate.onnx");
    require(identity.input_size() == 1 && identity.output_size() == 1, "identity tensor size");
    require(negate.input_size() == 1 && negate.output_size() == 1, "negate tensor size");
    for (float input : {1.0f, -3.75f, 0.0f}) {
        float output = 42;
        identity.run(&input, &output);
        require(output == input, "identity result mismatch");
        negate.run(&output, &output);
        require(output == -input, "negate result mismatch");
    }
    float out = 42;
    for (float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
        rejects("Non-finite ONNX input", [&] { identity.run(&bad, &out); });
    rejects("non-null", [&] { identity.run(nullptr, &out); });
    rejects("non-null", [&] { identity.run(&out, nullptr); });
    require(out == 42, "invalid input mutated output");

    rejects("External ONNX tensor", [&] { Model model(assets / "external_weights.onnx"); });
    Fixture fixture;
    rejects("ONNX model", [&] { Model model(fixture.dir / "missing.onnx"); });
    rejects("Truncated ONNX", [&] { Model model(fixture.write("\x3a\x0f")); });
    rejects("varint", [&] { Model model(fixture.write(std::string(10, char(0xff)))); });
    // An external tensor under NodeProto.attribute.t must also be rejected.
    auto constant = field(7, field(1, field(5, field(5, "\x70\x01"))));
    rejects("External ONNX tensor", [&] { Model model(fixture.write(constant)); });

    auto one = field(1, "\x08\x01");
    auto two = field(1, "\x08\x02");
    auto dynamic = field(1, field(2, "n"));
    rejects("one input", [&] { Model model(fixture.write(graph("Add", one))); });
    rejects("one output", [&] { Model model(fixture.write(graph("Identity", one, 1, true))); });
    rejects("float32", [&] { Model model(fixture.write(graph("Identity", two, 7))); });
    rejects("rank", [&] { Model model(fixture.write(graph("Identity", one + one + two))); });
    rejects("static", [&] { Model model(fixture.write(graph("Identity", two + one))); });
    rejects("static", [&] { Model model(fixture.write(graph("Identity", one + dynamic))); });

    // Dimension field 1 followed by the protobuf varint for 65536 or 65537.
    auto limit = field(1, "\x08\x80\x80\x04");
    auto oversized = field(1, "\x08\x81\x80\x04");
    Model maximum(fixture.write(graph("Identity", one + limit)));
    require(maximum.input_size() == 65536 && maximum.output_size() == 65536, "maximum width");
    rejects("exceeds 65536", [&] { Model model(fixture.write(graph("Identity", oversized))); });

    Model vector(fixture.write(graph("Identity", two)));
    require(vector.input_size() == 2 && vector.output_size() == 2, "vector tensor size");
    float in[] = {7, -8}, result[] = {0, 0};
    vector.run(in, result);
    require(result[0] == 7 && result[1] == -8, "vector identity result mismatch");

    Model exponential(fixture.write(graph("Exp", one)));
    float overflow = 1000;
    rejects("Non-finite ONNX output", [&] { exponential.run(&overflow, &out); });
    require(out == 42, "non-finite inference mutated output");
    float zero = 0;
    exponential.run(&zero, &out);
    require(out == 1, "model did not recover after non-finite output");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        require(argc == 2, "usage: model_test <assets-directory>");
        run_tests(argv[1]);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
