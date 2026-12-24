#include <omo/runtime.hpp>

#include <iostream>
#include <limits>
#include <stdexcept>

using namespace omo::rt;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(#condition); } while (false)

template<typename F>
void rejects(F test) {
    try { test(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("invalid input accepted");
}

int main(int argc, char** argv) try {
    CHECK(argc == 2);
    Plan plan(argv[1]);
    CHECK(plan.joints() == 2 && plan.control_hz() == 50);
    Feedback sample(2);
    Command cmd(2);
    const auto positions = cmd.position.data();
    const auto efforts = cmd.effort.data();
    for (int i = 0; i < 10000; ++i) {
        sample.position[0] = i % 2 ? 1.75f : 0;
        sample.position[1] = i % 2 ? -1.875f : 0;
        plan.step(sample, cmd);
        CHECK(positions == cmd.position.data() && efforts == cmd.effort.data());
        CHECK(cmd.effort[0] == (i % 2 ? -5 : 5));
        CHECK(cmd.effort[1] == (i % 2 ? 7 : -7));
    }

    sample.position[0] = std::numeric_limits<float>::infinity();
    rejects([&] { plan.step(sample, cmd); });
    sample.position[0] = 0;
    rejects([&] { plan.step(sample, cmd); });
    plan.reset();
    plan.step(sample, cmd);
    cmd.position[0] = std::numeric_limits<double>::infinity();
    rejects([&] { update_effort(sample, cmd); });
    cmd.position.pop_back();
    rejects([&] { plan.step(sample, cmd); });
    plan.reset();
    cmd = Command(2);
    cmd.kd.pop_back();
    rejects([&] { plan.step(sample, cmd); });
    rejects([&] { update_effort(sample, cmd); });

    cmd = Command(2);
    cmd.kp[0] = 1;
    cmd.effort_limit[0] = 3;
    cmd.feedforward[0] = 1;
    cmd.position[0] = -2;
    update_effort(sample, cmd);
    CHECK(cmd.effort[0] == -1);
    cmd.feedforward[0] = std::numeric_limits<float>::quiet_NaN();
    rejects([&] { update_effort(sample, cmd); });
    return 0;
} catch (const std::exception& e) {
    std::cerr << "graph test failed: " << e.what() << '\n';
    return 1;
}
