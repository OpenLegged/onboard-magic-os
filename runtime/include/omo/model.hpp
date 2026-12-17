#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>

namespace omo::rt {

// Fixed-size CPU tensors. A session owns its input/output buffers, so calls
// on one Model must be serialized. in and out may alias.
class Model {
public:
    explicit Model(const std::filesystem::path& path);
    ~Model();
    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;

    std::size_t input_size() const;
    std::size_t output_size() const;
    void run(const float* in, float* out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace omo::rt
