#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <vector>

namespace omo::rt {

using Vector = std::vector<float>;

// Calibrated simulator joint order. Device adapters own all wire conversions.
struct Feedback {
    Vector position, velocity;
    std::array<float, 4> orientation{1, 0, 0, 0};  // wxyz
    std::array<float, 3> angular_velocity{};
    explicit Feedback(std::size_t joints) : position(joints), velocity(joints) {}
};

struct Command {
    // Keep clipped endpoints in the same precision as the configured joint ranges.
    std::vector<double> position;
    Vector velocity, kp, kd, feedforward, effort_limit, effort;
    explicit Command(std::size_t joints)
        : position(joints), velocity(joints), kp(joints), kd(joints),
          feedforward(joints), effort_limit(joints), effort(joints) {}
};

bool valid_feedback(const Feedback&, std::size_t joints) noexcept;

// Recompute saturated PD effort using the latest sample, even between policy updates.
void update_effort(const Feedback&, Command&);

class Controller {
public:
    virtual ~Controller() = default;
    virtual std::size_t joints() const noexcept = 0;
    virtual double control_hz() const noexcept = 0;
    virtual bool needs_orientation() const noexcept { return false; }
    virtual bool needs_angular_velocity() const noexcept { return false; }
    virtual void step(const Feedback&, Command&) = 0;
    virtual void reset() noexcept = 0;
};

class Plan final : public Controller {
public:
    explicit Plan(const std::filesystem::path& file);
    ~Plan() override;
    std::size_t joints() const noexcept override;
    double control_hz() const noexcept override;
    bool needs_orientation() const noexcept override;
    bool needs_angular_velocity() const noexcept override;
    void step(const Feedback&, Command&) override;
    void reset() noexcept override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace omo::rt
