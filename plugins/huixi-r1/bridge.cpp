// SPDX-License-Identifier: Apache-2.0
// Native REF engine for the system-installed R1 SDK. No Python ABI dependency.
#include <hxilbuf.h>
#include <rhino_api.h>
#include <rhino_diagnostic.h>

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
// Private Unix socket, little-endian on R1. SDK logs never enter this channel.
void transfer(int fd, void* data, size_t size, bool write) {
    char* cursor = static_cast<char*>(data);
    while (size) {
        auto n = write ? send(fd, cursor, size, MSG_NOSIGNAL) : recv(fd, cursor, size, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) throw std::runtime_error("RPU transport closed");
        cursor += n;
        size -= n;
    }
}
void send_word(int fd, uint32_t value) { transfer(fd, &value, sizeof(value), true); }
void send_string(int fd, const char* value) {
    auto len = std::strlen(value);
    if (len > 4096) throw std::runtime_error("RPU message too long");
    send_word(fd, len);
    transfer(fd, const_cast<char*>(value), len, true);
}

void check(RhinoStatus_t status, const char* op) {
    if (!status) return;
    auto code = RHINO_GET_STATUS_CODE(status);
    RhinoConsumeStatus(status);
    throw std::runtime_error(std::string(op) + " failed, Rhino status " + std::to_string(code));
}
void hx(HxilError status, const char* op) {
    if (status != HxilError_Success)
        throw std::runtime_error(std::string(op) + " failed, HxIL status " + std::to_string(status));
}
void discard(RhinoStatus_t result) {
    if (result) RhinoConsumeStatus(result);
}
#define RT(call) check((call), #call)
#define HX(call) hx((call), #call)

struct Attributes {
    HxilBufAttrList list{};
    ~Attributes() { if (list) HxilBufAttrListFree(list); }
};

struct Port {
    const char* name;
    uint32_t rank;
    uint64_t shape[8];
};

struct Buffer {
    HxilBufObj object{};
    void* data{};
    size_t bytes{};
    Port port{};

    ~Buffer() { if (object) HxilBufObjFree(object); }

    void init(HxilBufModule module, RhinoTensorHandle_t tensor) {
        RhinoDataType_e dtype{};
        RhinoDimension_t shape{}, stride{};
        uint64_t capacity{};
        RT(RhinoGetTensorName(&port.name, tensor));
        RT(RhinoGetTensorDataType(&dtype, tensor));
        RT(RhinoGetTensorSize(&shape, tensor));
        RT(RhinoGetTensorStep(&stride, tensor));
        RT(RhinoGetTensorMemSize(&capacity, tensor));
        if (!port.name || !*port.name || dtype != kRhinoDataTypeF32 || !shape.dim_num
            || shape.dim_num > 8 || stride.dim_num != shape.dim_num)
            throw std::runtime_error("Expected named static float32 REF ports of rank 1..8");
        port.rank = shape.dim_num;
        uint64_t count = 1;
        for (int axis = int(port.rank) - 1; axis >= 0; --axis) {
            auto dim = shape.val[axis];
            if (!dim || (dim > 1 && stride.val[axis] != count)
                || dim > capacity / sizeof(float) / count)
                throw std::runtime_error("Invalid or strided REF tensor");
            port.shape[axis] = dim;
            count *= dim;
        }
        bytes = count * sizeof(float);
        const HxilMemRegion region = HxilBufMemRegion_High;
        const HxilBufType type = HxilBufType_RawBuffer;
        const bool enable = true;
        const auto perm = HxilBufAccessPerm_ReadWrite;
        const uint64_t alignment = 4096;
        HxilBufAttrKeyValuePair attrs[] = {
            {HxilBufGeneralAttrKey_DmabufHeapRegion, &region, sizeof(region)},
            {HxilBufGeneralAttrKey_Types, &type, sizeof(type)},
            {HxilBufGeneralAttrKey_NeedCpuAccess, &enable, sizeof(enable)},
            {HxilBufGeneralAttrKey_RequiredPerm, &perm, sizeof(perm)},
            {HxilBufGeneralAttrKey_EnableCpuCache, &enable, sizeof(enable)},
            {HxilBufRawBufferAttrKey_Size, &capacity, sizeof(capacity)},
            {HxilBufRawBufferAttrKey_Align, &alignment, sizeof(alignment)},
        };
        Attributes requested, conflict;
        HX(HxilBufAttrListCreate(module, &requested.list));
        HX(HxilBufAttrListSetAttrs(requested.list, attrs, std::size(attrs)));
        HX(HxilBufAttrListReconcileAndObjAlloc(&requested.list, 1, &object, &conflict.list));
        HX(HxilBufObjGetCpuPtr(object, &data));
        RT(RhinoRPUAddrWarmUp(RhinoRPUAddr_t(object)));
    }
    void sync() { HX(HxilBufObjFlushCpuCacheRange(object, 0, bytes)); }
};

struct Engine {
    HxilBufModule memory{};
    RhinoRuntime_t runtime{};
    RhinoModuleHandle_t model{};
    RhinoFunctionHandle_t function{};
    RhinoResourceBudget_t budget{};
    RhinoStream_t stream{};
    RhinoEvent_t completed{};
    bool has_budget = false;
    std::vector<std::unique_ptr<Buffer>> buffers;
    std::vector<RhinoRPUAddr_t> inputs, outputs;

    ~Engine() {
        // The SDK synchronizes an outstanding submission on stream destruction.
        if (stream.opaque) discard(RhinoDestroyStream(&stream));
        if (completed.opaque) discard(RhinoDestroyEvent(&completed));
        if (has_budget) discard(RhinoDestroyResourceBudget(&budget));
        buffers.clear();
        if (model.opaque) discard(RhinoOffloadModule(&model));
        if (runtime.opaque) discard(RhinoDestroyRuntime(&runtime));
        if (memory) HxilBufModuleClose(memory);
    }

    void ports(bool output) {
        uint32_t count = 0;
        auto get_count = output ? RhinoGetFunctionOutputNum : RhinoGetFunctionInputNum;
        auto get_tensor = output ? RhinoGetFunctionOutputTensorHandle : RhinoGetFunctionInputTensorHandle;
        RT(get_count(&count, function));
        if (!count || count > 256) throw std::runtime_error("Invalid REF tensor count");
        for (uint32_t i = 0; i < count; ++i) {
            RhinoTensorHandle_t tensor{};
            RT(get_tensor(&tensor, function, i));
            auto buffer = std::make_unique<Buffer>();
            buffer->init(memory, tensor);
            (output ? outputs : inputs).emplace_back(buffer->object);
            buffers.emplace_back(std::move(buffer));
        }
    }

    void init(const void* blob, uint64_t size) {
        RhinoVersion_t supported{}, file{};
        RT(RhinoGetSupportedRefVersion(&supported));
        RT(RhinoGetRefVersionFromBuffer(&file, blob, size));
        if (supported.major != file.major || supported.minor != file.minor || supported.patch != file.patch)
            throw std::runtime_error("REF schema differs from the installed RhinoRT");
        HX(HxilBufModuleOpen(&memory));
        RT(RhinoCreateRuntime(&runtime, nullptr, nullptr));
        RT(RhinoLoadModuleFromSystemMem(&model, blob, size, runtime));
        uint32_t count{};
        RT(RhinoGetFunctionNum(&count, model));
        if (count != 1) throw std::runtime_error("Expected a single REF function");
        RT(RhinoGetFunctionHandles(&function, model));
        ports(false);
        ports(true);
        RT(RhinoCreateResourceBudget(&budget, &function, 1));
        has_budget = true;
        RT(RhinoCreateStream(&stream, runtime, budget, 0));
        RT(RhinoCreateEvent(&completed, runtime, 0));
    }

    void serve(int fd) {
        send_word(fd, 0); // No initialization error.
        send_word(fd, inputs.size());
        send_word(fd, outputs.size());
        for (auto& buffer : buffers) {
            auto& port = buffer->port;
            send_string(fd, port.name);
            send_word(fd, port.rank);
            transfer(fd, port.shape, port.rank * sizeof(uint64_t), true);
        }
        char request;
        while (recv(fd, &request, 1, 0) == 1 && request == 'R') {
            for (size_t i = 0; i < inputs.size(); ++i) {
                auto& buffer = *buffers[i];
                transfer(fd, buffer.data, buffer.bytes, false);
                buffer.sync();
            }
            RT(RhinoEnqueueAsync(function, inputs.data(), outputs.data(), stream, nullptr, nullptr, &completed));
            RT(RhinoEventSynchronize(completed, 1000000));
            for (size_t i = inputs.size(); i < buffers.size(); ++i) buffers[i]->sync();
            send_word(fd, 0);
            for (size_t i = inputs.size(); i < buffers.size(); ++i)
                transfer(fd, buffers[i]->data, buffers[i]->bytes, true);
        }
    }
};
} // namespace

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    int fd = std::atoi(argv[1]);
    try {
        std::ifstream input(argv[2], std::ios::binary | std::ios::ate);
        auto length = input.tellg();
        if (length <= 0) throw std::runtime_error("Cannot read REF");
        std::vector<char> blob(static_cast<size_t>(length));
        if (!input.seekg(0).read(blob.data(), length)) throw std::runtime_error("Short REF read");
        Engine engine;
        engine.init(blob.data(), blob.size());
        engine.serve(fd);
        return 0;
    } catch (const std::exception& e) {
        try { send_string(fd, e.what()); } catch (...) {}
        return 1;
    }
}
