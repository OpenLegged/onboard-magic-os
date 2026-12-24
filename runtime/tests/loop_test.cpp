#include <omo/loop.hpp>

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace omo::rt;
using namespace std::chrono_literals;

namespace {

// Keep checks enabled in release builds.
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(#condition); } while (false)

constexpr LoopOptions options{250, 50ms, 12ms, 30ms};

struct ManualClock final : Clock {
    TimePoint time{};
    TimePoint now() const noexcept override { return time; }
    void sleep_until(TimePoint deadline) override {
        CHECK(deadline > time);
        time = deadline;
    }
};

struct Board final : Device {
    ManualClock clock;
    bool granted = true, read_ok = true, publish_ok = true, confirmed = true;
    int reads = 0, stops = 0;
    std::size_t request_after = 0;
    bool omit_imu = false;
    std::chrono::nanoseconds write_time{};
    const float* input_buffer = nullptr;
    const float* output_buffer = nullptr;
    std::function<void(Feedback&, TimePoint&)> change_sample;
    struct Write { TimePoint time, deadline; float effort; };
    std::vector<Write> writes;

    bool authorized() const noexcept override { return granted; }
    bool stop_requested() const noexcept override { return request_after && writes.size() >= request_after; }
    bool stop_and_confirm() noexcept override {
        ++stops;
        return granted && confirmed;
    }
    bool read(Feedback& f, TimePoint& timestamp) override {
        CHECK(granted);
        if (!reads) input_buffer = f.position.data();
        CHECK(input_buffer == f.position.data());
        const float index = static_cast<float>(reads++);
        f.position[0] = index * .25f;
        f.velocity[0] = index * .125f;
        if (!omit_imu) {
            f.orientation = {0, 1, 0, 0};
            f.angular_velocity = {index, 0, 0};
        }
        timestamp = clock.now();
        if (change_sample) change_sample(f, timestamp);
        return read_ok;
    }
    bool publish(const Command& c, TimePoint until) override {
        CHECK(granted && !stop_requested() && until > clock.now());
        if (writes.empty()) output_buffer = c.effort.data();
        CHECK(output_buffer == c.effort.data());
        writes.push_back({clock.now(), until, c.effort[0]});
        clock.time += write_time;
        return publish_ok;
    }
};

struct Policy final : Controller {
    int resets = 0;
    std::function<void(Command&)> during_update;
    std::size_t joints() const noexcept override { return 1; }
    double control_hz() const noexcept override { return 50; }
    bool needs_orientation() const noexcept override { return true; }
    bool needs_angular_velocity() const noexcept override { return true; }
    void reset() noexcept override { ++resets; }
    void step(const Feedback& f, Command& c) override {
        CHECK(f.orientation[1] == 1 && f.angular_velocity[0] == f.position[0] * 4);
        c.position[0] = f.position[0] + .5f;
        c.velocity[0] = .25f;
        c.kp[0] = 8;
        c.kd[0] = 2;
        c.feedforward[0] = .5f;
        c.effort_limit[0] = 2;
        if (during_update) during_update(c);
    }
};

struct Rig {
    Board board;
    Policy policy;
    ControlLoop loop;
    explicit Rig(LoopOptions config = options) : loop(policy, board, config, board.clock) {}
};

void rates_and_effort() {
    Rig rig;
    CHECK(rig.loop.step());
    CHECK(rig.board.stops == 0);
    const auto result = rig.loop.run(6);
    CHECK(result.reason == StopReason::completed && result.stop_confirmed);
    CHECK(rig.policy.resets == 1 && result.updates == 2 && result.commands == 7);
    CHECK(rig.board.reads == 7 && rig.board.writes.size() == 7);
    // Between the two policy calls, fresh positions and velocities change the
    // applied effort, including saturation in both directions.
    const float expected[] = {2, 2, .5f, -1.75f, -2, 2, 1.5f};
    for (std::size_t i = 0; i < rig.board.writes.size(); ++i) {
        const auto& write = rig.board.writes[i];
        CHECK(write.time == TimePoint{} + 4ms * static_cast<int>(i));
        CHECK(write.effort == expected[i]);
    }
    CHECK(!rig.loop.step() && rig.loop.stop().reason == StopReason::completed);
    CHECK(rig.board.stops == 1);
}

void speed_derating_between_updates() {
    Rig rig;
    const float velocities[] = {1, 2, 3, -3};
    rig.board.change_sample = [&](Feedback& f, TimePoint&) {
        f.position[0] = f.angular_velocity[0] = 0;
        f.velocity[0] = velocities[rig.board.reads - 1];
    };
    rig.policy.during_update = [](Command& c) {
        c.kd[0] = 0;
        c.torque_speed = std::make_shared<const std::vector<TorqueSpeed>>(
            std::vector<TorqueSpeed>{{2, 1, 3}});
    };
    auto result = rig.loop.run(4);
    CHECK(result.reason == StopReason::completed && result.updates == 1);
    const float expected[] = {2, 1, 0, 2};
    for (std::size_t i = 0; i < 4; ++i) CHECK(rig.board.writes[i].effort == expected[i]);
}

void skip_missed_slots() {
    Rig rig;
    CHECK(rig.loop.step());
    rig.board.clock.time += 25ms;
    CHECK(rig.loop.step() && rig.loop.step());
    CHECK(rig.loop.result().updates == 2);
    CHECK(rig.board.writes[1].time == TimePoint{} + 25ms);
    CHECK(rig.board.writes[2].time == TimePoint{} + 29ms);
    CHECK(rig.loop.stop().stop_confirmed);

    Rig equal({50, 50ms, 12ms, 30ms});
    equal.board.change_sample = [&](Feedback&, TimePoint&) {
        if (equal.board.reads == 1) equal.board.clock.time += 1ms;
    };
    CHECK(equal.loop.run(4).updates == 4);

    Rig overrun({50, 100ms, 40ms, 80ms});
    overrun.board.write_time = 25ms;
    CHECK(overrun.loop.step());
    overrun.board.write_time = 0ms;
    overrun.board.clock.time += 21ms;
    CHECK(overrun.loop.run(2).updates == 3);

    Rig delayed({50, 100ms, 40ms, 80ms});
    CHECK(delayed.loop.step());
    delayed.board.clock.time += 41ms;
    CHECK(delayed.loop.run(3).updates == 4);
}

void deadlines() {
    Rig renewed({50, 100ms, 40ms, 30ms});
    CHECK(renewed.loop.run(2).commands == 2);
    CHECK(renewed.board.writes[1].deadline == TimePoint{} + 50ms);

    Rig held({250, 50ms, 12ms, 9ms});
    const auto expired = held.loop.run(5);
    CHECK(expired.reason == StopReason::target_expired && expired.stop_confirmed);
    CHECK(expired.updates == 1 && expired.commands == 3);
    CHECK(held.board.writes[0].deadline == TimePoint{} + 9ms);
    CHECK(held.board.writes[1].deadline == TimePoint{} + 9ms);
    CHECK(held.board.writes[2].deadline == TimePoint{} + 9ms);
    CHECK(held.board.clock.now() == TimePoint{} + 9ms);

    Rig late;
    CHECK(late.loop.step());
    late.board.clock.time += 20ms;
    late.policy.during_update = [&](Command&) { late.board.clock.time += 10ms; };
    CHECK(!late.loop.step() && late.loop.result().reason == StopReason::target_expired);
    CHECK(late.board.writes.size() == 1 && late.board.stops == 1);

    Rig stale;
    stale.policy.during_update = [&](Command&) { stale.board.clock.time += 50ms; };
    CHECK(stale.loop.run(1).reason == StopReason::stale_feedback);
    CHECK(stale.board.writes.empty() && stale.board.stops == 1);

    Rig cached({250, 8ms, 12ms, 30ms});
    cached.board.change_sample = [](Feedback&, TimePoint& time) { time = TimePoint{}; };
    CHECK(cached.loop.run(3).reason == StopReason::stale_feedback);
    CHECK(cached.board.writes.size() == 2 && cached.board.writes[1].deadline == TimePoint{} + 8ms);

    Rig slow;
    slow.board.write_time = 12ms;
    CHECK(slow.loop.run(2).reason == StopReason::command_expired);
    CHECK(slow.board.stops == 1 && slow.board.writes.size() == 1);
}

void ownership_and_stop() {
    Rig denied;
    denied.board.granted = false;
    const auto before = denied.loop.run();
    CHECK(before.reason == StopReason::unauthorized && !before.stop_requested && !before.stop_confirmed);
    CHECK(denied.board.reads == 0 && denied.board.writes.empty() && denied.board.stops == 0);

    Rig revoked;
    revoked.policy.during_update = [&](Command&) { revoked.board.granted = false; };
    const auto after = revoked.loop.run(1);
    CHECK(after.reason == StopReason::unauthorized && after.stop_requested && !after.stop_confirmed);
    CHECK(revoked.board.writes.empty() && revoked.board.stops == 1);

    Rig cancelled;
    cancelled.board.request_after = 8;
    const auto unbounded = cancelled.loop.run();
    CHECK(unbounded.reason == StopReason::requested && unbounded.commands == 8);
    CHECK(unbounded.stop_confirmed && cancelled.board.stops == 1);

    Rig failed;
    failed.board.publish_ok = failed.board.confirmed = false;
    const auto result = failed.loop.run(2);
    CHECK(result.reason == StopReason::publish_failed && !result.stop_confirmed);
    CHECK(result.commands == 0 && failed.board.writes.size() == 1 && failed.board.stops == 1);

    Board board;
    Policy policy;
    {
        ControlLoop loop(policy, board, options, board.clock);
        CHECK(loop.step());
    }
    CHECK(board.stops == 1);
}

void invalid_data() {
    Rig missing;
    CHECK(missing.loop.step());
    missing.board.omit_imu = true;
    CHECK(!missing.loop.step() && missing.loop.result().reason == StopReason::invalid_feedback);
    CHECK(missing.board.writes.size() == 1 && missing.board.stops == 1);

    Rig failed;
    failed.board.read_ok = false;
    CHECK(failed.loop.run(1).reason == StopReason::read_failed);
    CHECK(failed.board.stops == 1 && failed.board.writes.empty());
    for (auto corrupt : {
        +[](Feedback& f, TimePoint&) { f.orientation = {}; },
        +[](Feedback& f, TimePoint&) { f.orientation[1] = 1.0005f; },
        +[](Feedback& f, TimePoint&) { f.angular_velocity[2] = std::numeric_limits<float>::infinity(); },
        +[](Feedback& f, TimePoint&) { f.position.clear(); },
        +[](Feedback&, TimePoint& time) { time += 1ms; },
    }) {
        Rig rig;
        rig.board.change_sample = corrupt;
        CHECK(rig.loop.run(1).reason == StopReason::invalid_feedback);
        CHECK(rig.board.stops == 1 && rig.board.writes.empty());
    }
    Rig bad;
    bad.policy.during_update = [](Command& c) { c.kp[0] = -1; };
    CHECK(bad.loop.run(1).reason == StopReason::invalid_command);
    CHECK(bad.board.stops == 1 && bad.board.writes.empty());
}

void exceptions_and_configuration() {
    Rig rig;
    rig.policy.during_update = [](Command&) { throw std::logic_error("policy failure"); };
    try {
        rig.loop.run(1);
        CHECK(false);
    } catch (const std::logic_error&) {
        CHECK(rig.loop.result().reason == StopReason::error);
        CHECK(rig.loop.result().stop_confirmed && rig.board.stops == 1);
    }
    for (auto config : {LoopOptions{49, 2ms, 2ms, 2ms}, LoopOptions{50, 0ms, 2ms, 2ms},
                        LoopOptions{50, 2ms, 0ms, 2ms}, LoopOptions{50, 2ms, 2ms, 0ms}}) {
        try {
            Rig invalid(config);
            CHECK(false);
        } catch (const std::invalid_argument&) {}
    }
}

}  // namespace

int main() {
    try {
        rates_and_effort();
        speed_derating_between_updates();
        skip_missed_slots();
        deadlines();
        ownership_and_stop();
        invalid_data();
        exceptions_and_configuration();
    } catch (const std::exception& error) {
        std::cerr << "loop test failed: " << error.what() << '\n';
        return 1;
    }
}
