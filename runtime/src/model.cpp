#include "omo/model.hpp"

#include <stdexcept>

#ifdef OMO_WITH_ONNX
#include <onnxruntime_c_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>
#include <vector>
#endif

namespace omo::rt {
#ifdef OMO_WITH_ONNX
namespace {

// Traverse only TensorProto-bearing fields, before passing the same bytes
// to ORT. Matches src/botlab/hil/_onnx.py and ONNX's onnx.proto. Looking at
// graph initializers alone would miss constants inside attributes/subgraphs.
enum class Message { model, training, function, graph, node, attribute, sparse, tensor, skip };

Message child(Message parent, uint32_t field) {
    using M = Message;
    switch (parent) {
        case M::model:
            if (field == 7) return M::graph;
            if (field == 20) return M::training;
            if (field == 25) return M::function;
            break;
        case M::training:
            if (field == 1 || field == 2) return M::graph;
            break;
        case M::function:
            if (field == 7) return M::node;
            if (field == 11) return M::attribute;
            break;
        case M::graph:
            if (field == 1) return M::node;
            if (field == 5) return M::tensor;
            if (field == 15) return M::sparse;
            break;
        case M::node:
            if (field == 5) return M::attribute;
            break;
        case M::attribute:
            if (field == 5 || field == 10) return M::tensor;
            if (field == 6 || field == 11) return M::graph;
            if (field == 22 || field == 23) return M::sparse;
            break;
        case M::sparse:
            if (field == 1 || field == 2) return M::tensor;
            break;
        default: break;
    }
    return M::skip;
}

uint64_t varint(std::string_view& bytes) {
    uint64_t value = 0;
    for (unsigned shift = 0; shift < 64 && !bytes.empty(); shift += 7) {
        auto byte = static_cast<unsigned char>(bytes.front());
        bytes.remove_prefix(1);
        if (shift == 63 && byte > 1) break;
        value |= uint64_t(byte & 127) << shift;
        if (byte < 128) return value;
    }
    throw std::runtime_error("Invalid ONNX protobuf varint");
}

void require_embedded(std::string_view bytes, Message kind, unsigned depth = 0) {
    if (depth > 64) throw std::runtime_error("ONNX nesting exceeds 64 levels");
    while (!bytes.empty()) {
        const auto tag = varint(bytes);
        if (tag < 8 || tag > UINT32_MAX) throw std::runtime_error("Invalid ONNX protobuf tag");
        const auto field = static_cast<uint32_t>(tag >> 3);
        const auto wire = tag & 7;
        if (kind == Message::tensor && (field == 13 || field == 14)) {
            if (field == 13 || wire != 0 || varint(bytes) != 0)
                throw std::runtime_error("External ONNX tensor data is unsupported");
            continue;
        }
        if (wire == 0) {
            varint(bytes);
            continue;
        }
        if (wire != 1 && wire != 2 && wire != 5)
            throw std::runtime_error("Unsupported ONNX protobuf wire type");
        const auto length = wire == 2 ? varint(bytes) : (wire == 1 ? 8 : 4);
        if (length > bytes.size()) throw std::runtime_error("Truncated ONNX protobuf");
        if (wire == 2) {
            auto nested = child(kind, field);
            if (nested != Message::skip) require_embedded(bytes.substr(0, length), nested, depth + 1);
        }
        bytes.remove_prefix(length);
    }
}

std::string read_model(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const auto count = file.tellg();
    if (count <= 0 || count > std::numeric_limits<int32_t>::max())
        throw std::runtime_error("Missing, empty or oversized ONNX model: " + path.string());
    std::string bytes(static_cast<std::size_t>(count), '\0');
    if (!file.seekg(0).read(bytes.data(), count))
        throw std::runtime_error("Cannot read ONNX model: " + path.string());
    require_embedded(bytes, Message::model);
    return bytes;
}

const OrtApi& ort() {
    static const OrtApi* api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    if (!api) throw std::runtime_error("Installed ONNX Runtime is older than the requested C API");
    return *api;
}

void check(OrtStatus* status) {
    if (!status) return;
    std::unique_ptr<OrtStatus, decltype(ort().ReleaseStatus)> error(status, ort().ReleaseStatus);
    throw std::runtime_error(std::string("ONNX Runtime: ") + ort().GetErrorMessage(error.get()));
}

template <class T> struct Handle {
    explicit Handle(void (ORT_API_CALL *release)(T*)) : release_(release) {}
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    ~Handle() { if (ptr) release_(ptr); }
    T* ptr = nullptr;
private:
    void (ORT_API_CALL *release_)(T*);
};

struct Tensor {
    std::vector<float> buffer;
    Handle<OrtValue> value{ort().ReleaseValue};

    void bind(OrtSession* session, OrtIoBinding* binding, const OrtMemoryInfo* memory, bool input) {
        const auto& api = ort();
        Handle<OrtTypeInfo> type{api.ReleaseTypeInfo};
        auto type_of = input ? api.SessionGetInputTypeInfo : api.SessionGetOutputTypeInfo;
        check(type_of(session, 0, &type.ptr));
        const OrtTensorTypeAndShapeInfo* info = nullptr;
        check(api.CastTypeInfoToTensorInfo(type.ptr, &info));
        if (!info) throw std::runtime_error("Expected an ONNX tensor");
        ONNXTensorElementDataType dtype;
        check(api.GetTensorElementType(info, &dtype));
        if (dtype != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            throw std::runtime_error("ONNX input and output must be float32");

        std::size_t rank;
        check(api.GetDimensionsCount(info, &rank));
        std::array<int64_t, 2> dims{};
        if (rank != 1 && rank != 2) throw std::runtime_error("ONNX tensor must have rank 1 or 2");
        check(api.GetDimensions(info, dims.data(), rank));
        if ((rank == 2 && dims[0] != 1) || dims[rank - 1] <= 0)
            throw std::runtime_error("Expected static ONNX shape [N] or [1,N] with N > 0");
        // The graph enforces this per signal, but tensor allocation happens first.
        if (dims[rank - 1] > 65536)
            throw std::runtime_error("ONNX tensor width exceeds 65536 elements");
        buffer.resize(static_cast<std::size_t>(dims[rank - 1]));
        check(api.CreateTensorWithDataAsOrtValue(memory, buffer.data(), buffer.size() * sizeof(float),
                                                dims.data(), rank, dtype, &value.ptr));

        OrtAllocator* allocator = nullptr;
        check(api.GetAllocatorWithDefaultOptions(&allocator));
        char* raw = nullptr;
        auto name_of = input ? api.SessionGetInputName : api.SessionGetOutputName;
        check(name_of(session, 0, allocator, &raw));
        auto release = [allocator](char* name) { allocator->Free(allocator, name); };
        const std::unique_ptr<char, decltype(release)> name(raw, release);
        if (input) check(api.BindInput(binding, name.get(), value.ptr));
        else check(api.BindOutput(binding, name.get(), value.ptr));
    }
};

void require_finite(const float* p, std::size_t count, const char* message) {
    if (!std::all_of(p, p + count, [](float x) { return std::isfinite(x); }))
        throw std::runtime_error(message);
}

}  // namespace

struct Model::Impl {
    Handle<OrtEnv> env{ort().ReleaseEnv};
    Handle<OrtSession> session{ort().ReleaseSession};
    Handle<OrtRunOptions> run_options{ort().ReleaseRunOptions};
    Handle<OrtMemoryInfo> memory{ort().ReleaseMemoryInfo};
    Tensor input, output;
    Handle<OrtIoBinding> binding{ort().ReleaseIoBinding};

    explicit Impl(const std::filesystem::path& path) {
        const auto& api = ort();
        auto bytes = read_model(path);
        check(api.CreateEnv(ORT_LOGGING_LEVEL_WARNING, "omo", &env.ptr));
        check(api.DisableTelemetryEvents(env.ptr));
        Handle<OrtSessionOptions> options{api.ReleaseSessionOptions};
        check(api.CreateSessionOptions(&options.ptr));
        check(api.SetIntraOpNumThreads(options.ptr, 1));
        check(api.SetInterOpNumThreads(options.ptr, 1));
        check(api.AddSessionConfigEntry(options.ptr, "session.load_model_format", "ONNX"));
        check(api.CreateSessionFromArray(env.ptr, bytes.data(), bytes.size(), options.ptr, &session.ptr));
        std::size_t inputs, outputs, initializers;
        check(api.SessionGetInputCount(session.ptr, &inputs));
        check(api.SessionGetOutputCount(session.ptr, &outputs));
        check(api.SessionGetOverridableInitializerCount(session.ptr, &initializers));
        if (inputs != 1 || outputs != 1 || initializers != 0)
            throw std::runtime_error("ONNX model needs one input, one output and no overridable weights");
        check(api.CreateRunOptions(&run_options.ptr));
        check(api.CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory.ptr));
        check(api.CreateIoBinding(session.ptr, &binding.ptr));
        input.bind(session.ptr, binding.ptr, memory.ptr, true);
        output.bind(session.ptr, binding.ptr, memory.ptr, false);
    }
};

Model::Model(const std::filesystem::path& path) : impl_(std::make_unique<Impl>(path)) {}
std::size_t Model::input_size() const { return impl_->input.buffer.size(); }
std::size_t Model::output_size() const { return impl_->output.buffer.size(); }

void Model::run(const float* in, float* out) {
    if (!in || !out) throw std::invalid_argument("ONNX tensor pointers must be non-null");
    require_finite(in, input_size(), "Non-finite ONNX input");
    std::copy_n(in, input_size(), impl_->input.buffer.data());
    check(ort().RunWithBinding(impl_->session.ptr, impl_->run_options.ptr, impl_->binding.ptr));
    const auto& result = impl_->output.buffer;
    require_finite(result.data(), result.size(), "Non-finite ONNX output");
    std::copy(result.begin(), result.end(), out);
}

#else
struct Model::Impl {};

namespace {
[[noreturn]] void disabled() {
    throw std::runtime_error("ONNX support is disabled. Rebuild with -DOMO_WITH_ONNX=ON");
}
}  // namespace

Model::Model(const std::filesystem::path&) { disabled(); }
std::size_t Model::input_size() const { disabled(); }
std::size_t Model::output_size() const { disabled(); }
void Model::run(const float*, float*) { disabled(); }
#endif

Model::~Model() = default;
}  // namespace omo::rt
