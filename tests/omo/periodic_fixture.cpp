// Only the synthetic payload below knows how to "publish" in this test.
#include "periodic.hpp"
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using omo::monotonic;

static void require(bool ok, const char* what) {
    if (!ok) throw std::logic_error(what);
}

template<class F>
static void fails(F action, const std::string& expected) {
    try {
        action();
    } catch (const std::runtime_error& error) {
        if (std::string(error.what()).find(expected) != std::string::npos) return;
        throw;
    }
    throw std::logic_error("expected failure: " + expected);
}

struct Sink {
    struct Record { int id; uint64_t sequence; double time; };
    std::vector<Record> rows;
    std::mutex lock;
    std::condition_variable changed;
    std::function<void(uint64_t)> preparing, publishing, between;

    struct Target {
        Sink& sink;
        const int id;
        mutable uint64_t sequence = 0;

        void prepare(uint64_t next) const {
            if (sink.preparing) sink.preparing(next);
            sequence = next;
        }
        void record() const {
            if (sink.publishing) sink.publishing(sequence);
            std::lock_guard<std::mutex> guard(sink.lock);
            sink.rows.push_back({id, sequence, monotonic()});
            sink.changed.notify_all();
        }
        template<class Check>
        void publish(Check check) const {
            record();
            if (sink.between) {
                sink.between(sequence);
                check();
                record();
            }
        }
    };

    std::unique_ptr<const Target> image(int id) { return std::make_unique<Target>(Target{*this, id}); }
    void await(size_t count, double after = 0) {
        std::unique_lock<std::mutex> guard(lock);
        require(changed.wait_for(guard, 2s, [&] {
            return rows.size() >= count && rows.back().time >= after;
        }), "missing publication");
    }
};

struct Writer : omo::Periodic<Sink::Target> {
    using Periodic::Periodic;
    omo::FirstWrite submit(std::unique_ptr<const Sink::Target> image, double until) {
        offer(std::move(image), until);
        return take(true).value();
    }
};

static void handoff() {
    Sink sink;
    Writer writer(200, 0, monotonic() + 5);
    const double initial_deadline = monotonic() + .1;
    auto first = writer.submit(sink.image(1), initial_deadline);
    // An accepted target with no replacement timeout outlives its delivery budget.
    sink.await(3, initial_deadline);
    auto second = writer.submit(sink.image(2), monotonic() + 2);
    const auto split = second.previous.last;
    sink.await(split + 3);
    const auto final = writer.stop();
    writer.check_error();
    require(writer.attempted_write() && sink.rows.size() == final.last, "wrong total");
    require(!first.previous.last && split >= 3 && second.previous.gap > 0 && final.gap > 0,
            "incorrect per-target counters");
    for (size_t i = 0; i < sink.rows.size(); ++i) {
        const auto& row = sink.rows[i];
        require(row.id == (i < split ? 1 : 2) && row.sequence == i + 1, "mixed or reordered output");
    }
    require(first.before <= sink.rows[0].time && sink.rows[0].time <= first.after &&
            second.before <= sink.rows[split].time && sink.rows[split].time <= second.after,
            "receipt must refer to the first successful publication of each target");
    fails([&] { writer.submit(sink.image(3), monotonic() + 2); }, "stopped");
    require(writer.stop().last == final.last, "repeated stop changed counters");
}

static void timeout(bool lease) {
    Sink sink;
    // A long first preparation must not spend the target's replacement time.
    if (!lease) sink.preparing = [](uint64_t seq) {
        if (seq == 1) std::this_thread::sleep_for(150ms);
    };
    const double original = monotonic() + .10;
    Writer writer(200, lease ? 0 : .12, lease ? original : original + 4);
    const auto first = writer.submit(sink.image(1), monotonic() + 2);
    const double deadline = lease ? original + .15 : first.after + .12;
    if (lease) {
        writer.heartbeat(deadline);
        fails([&] { writer.heartbeat(original); }, "lease");
        sink.await(2, original);
    } else {
        sink.await(2);
    }
    // A periodic resend does not renew either timer. Even a new proposal
    // after expiry must observe the original fault.
    std::this_thread::sleep_for(std::chrono::duration<double>(deadline - monotonic() + .015));
    const char* reason = lease ? "control link lost" : "expired since first publish";
    fails([&] { writer.submit(sink.image(2), monotonic() + 1); }, reason);
    const auto final = writer.stop();
    fails([&] { writer.check_error(); }, reason);
    require(final.last == sink.rows.size() && sink.rows.back().id == 1, "expired target replaced");
}

static void in_flight() {
    Sink sink;
    sink.publishing = [](uint64_t) { std::this_thread::sleep_for(150ms); };
    Writer writer(200, 0, monotonic() + 5);
    const double deadline = monotonic() + .1;
    const auto receipt = writer.submit(sink.image(1), deadline);
    const auto summary = writer.stop();
    // A blocking transport can complete after expiry. The confirmed send
    // remains counted for cleanup, and a second send must never occur.
    require(receipt.before < deadline && deadline < receipt.after, "wrong confirmation timestamp");
    require(writer.attempted_write() && summary.last == 1 && sink.rows.size() == 1, "lost publication");
    fails([&] { writer.check_error(); }, "expired during publish");
}

static void failure(const std::string& stage) {
    Sink sink;
    const bool repeat = stage == "repeat";
    const bool publish = stage == "publish";
    const bool late = stage == "delivery";
    const std::string reason = late ? "expired before publish" : "injected " + stage;
    std::promise<void> failed;
    const auto fault = [&](uint64_t seq) {
        if (repeat && seq == 1) return;
        failed.set_value();
        if (late) std::this_thread::sleep_for(100ms);
        else throw std::runtime_error(reason);
    };
    (publish ? sink.publishing : sink.preparing) = fault;
    Writer writer(200, 0, monotonic() + 5);
    const auto submit = [&] { writer.submit(sink.image(1), monotonic() + (late ? .05 : 2)); };
    if (repeat) {
        submit();
        require(failed.get_future().wait_for(2s) == std::future_status::ready, "no repeat");
    } else {
        fails(submit, reason);
    }
    const auto result = writer.stop();
    fails([&] { writer.check_error(); }, reason);
    require(writer.attempted_write() == (publish || repeat), "incorrect write-attempt flag");
    require(result.last == (repeat ? 1u : 0u) && result.last == sink.rows.size(), "false confirmation");
}

static void async_receipt() {
    Sink sink;
    std::promise<void> entered, release;
    auto unblock = release.get_future();
    sink.publishing = [&](uint64_t seq) {
        if (seq != 1) return;
        entered.set_value();
        require(unblock.wait_for(2s) == std::future_status::ready, "offer blocked on publication");
    };
    Writer writer(500, 0, monotonic() + 5);
    writer.offer(sink.image(1), monotonic() + 3);
    entered.get_future().get();
    require(!writer.take(), "queueing a target cannot confirm publication");
    bool interrupted = false;
    require(!writer.take(true, &interrupted) && interrupted, "blocked receipt did not yield for cancellation");
    fails([&] { writer.offer(sink.image(2), monotonic() + 1); }, "concurrent");
    release.set_value();
    sink.await(2);
    fails([&] { writer.offer(sink.image(2), monotonic() + 1); }, "concurrent");
    const auto receipt = writer.take();
    require(receipt && !receipt->previous.last && !writer.take(), "receipt must be consumed once");
    writer.offer(sink.image(2), monotonic() + 3);
    sink.await(4, monotonic() + .015);
    auto final = writer.stop();
    const auto second = writer.take();
    require(second && second->previous.last >= 2 && final.last > second->previous.last,
            "stop lost a successful first write");
    require(!writer.take(), "duplicate stop receipt");
}

static void gap_breakdown() {
    Sink sink;
    sink.preparing = [](uint64_t seq) { if (seq == 2) std::this_thread::sleep_for(30ms); };
    sink.publishing = [](uint64_t seq) { if (seq == 2) std::this_thread::sleep_for(10ms); };
    Writer writer(500, 0, monotonic() + 5);
    writer.submit(sink.image(1), monotonic() + 2);
    sink.await(3);
    const auto w = writer.stop();
    require(w.prepare >= .029 && w.publish >= .009 && w.late >= 0, "missing gap costs");
    const auto planned = w.gap - w.prepare - w.publish - w.late;
    require(planned >= -1e-8 && planned <= .002001, "costs refer to different publications");
}

static void stop_during_prepare() {
    Sink sink;
    std::promise<void> entered, cancelled;
    auto released = cancelled.get_future();
    sink.preparing = [&](uint64_t) {
        entered.set_value();
        require(released.wait_for(2s) == std::future_status::ready, "stop did not wake submit");
    };
    Writer writer(200, 0, monotonic() + 5);
    auto first = std::async(std::launch::async, [&] {
        fails([&] { writer.submit(sink.image(1), monotonic() + 4); }, "stopped");
        cancelled.set_value();
    });
    entered.get_future().get();
    fails([&] { writer.submit(sink.image(2), monotonic() + 1); }, "concurrent");
    auto result = writer.stop();
    first.get();
    writer.check_error();
    require(!writer.attempted_write() && !result.last && sink.rows.empty(), "published after cancellation");
}

static void batch(const std::string& name) {
    Sink sink;
    std::promise<void> release;
    auto released = release.get_future();
    sink.between = [&](uint64_t sequence) {
        if (sequence == 1)
            require(released.wait_for(2s) == std::future_status::ready, "blocked first packet");
    };
    const double deadline = monotonic() + .15;
    Writer writer(10, 0, name == "batch_lease" ? deadline : deadline + 3);
    writer.offer(sink.image(1), name == "batch_expired" ? deadline : deadline + 2);
    sink.await(1);
    require(!writer.take(), "a partial frame cannot earn a receipt");
    if (name == "batch") {
        release.set_value();
        auto receipt = writer.take(true);
        auto summary = writer.stop();
        require(receipt && summary.last && sink.rows.size() >= 2, "missing complete batch");
        require(sink.rows[0].sequence == sink.rows[1].sequence && sink.rows[1].time <= receipt->after,
                "first receipt precedes the last packet");
        return;
    }
    if (name == "batch_stop") {
        // stop() wakes the receipt waiter before joining the blocked writer.
        auto waiter = std::async(std::launch::async, [&] {
            fails([&] { writer.take(true); }, "stopped");
            release.set_value();
        });
        writer.stop();
        waiter.get();
        fails([&] { writer.check_error(); }, "stopped");
    } else {
        std::this_thread::sleep_for(std::chrono::duration<double>(deadline - monotonic() + .01));
        release.set_value();
        fails([&] { writer.take(true); }, name == "batch_lease" ? "control link lost" : "expired");
    }
    require(!writer.stop().last && !writer.take() && writer.attempted_write() && sink.rows.size() == 1,
            "a cancelled or expired batch must not finish");
}

static void slew() {
    Sink sink;
    Writer writer(500., 1., monotonic() + 2.);
    const auto first = writer.submit(sink.image(1), monotonic() + 1.);
    const double earliest = first.after + .035;
    fails([&] { writer.offer(sink.image(2), earliest, earliest); }, "invalid");
    writer.offer(sink.image(2), earliest + .5, earliest);
    const auto second = writer.take(true).value();
    writer.stop();
    require(second.before >= earliest && second.previous.last > 1, "slew deadline ignored or repeats lost");
    for (const auto& row : sink.rows)
        require(row.id == 1 || row.time >= earliest, "published before slew deadline");
}

static void duration(bool pending) {
    Sink sink;
    // Deliberately spend more than the entire duration on the first write.
    // Its completion, not the offer or start of publish, anchors the interval.
    if (pending) sink.publishing = [](uint64_t sequence) {
        if (sequence == 1) std::this_thread::sleep_for(100ms);
    };
    constexpr double duration_s = .06;
    Writer writer(pending ? 1. : 5., 0., monotonic() + 5., duration_s);
    const auto first = writer.submit(sink.image(1), monotonic() + 2.);
    if (pending) {
        writer.offer(sink.image(2), monotonic() + 2.);
        require(!writer.take(true), "publication confirmed after duration");
        require(monotonic() >= first.after + duration_s, "duration spent before first receipt");
        require(monotonic() < first.after + .75, "waiter slept until the next slot");
    } else {
        // No further producer calls. The native writer must stop itself
        // before the next regular slot, even with target timeout disabled.
        std::this_thread::sleep_for(250ms);
        writer.offer(sink.image(2), monotonic() + 2.);
        require(!writer.take(true), "late target restarted completed session");
    }
    const auto total = writer.stop();
    writer.check_error();
    require(total.last == 1 && sink.rows.size() == 1 && sink.rows.front().id == 1,
            "bounded session emitted another target or repeat");
}

static void fresh_only() {
    Sink sink;
    Writer writer(500., .5, monotonic() + 1., 0., false);
    writer.submit(sink.image(1), monotonic() + .25);
    std::this_thread::sleep_for(15ms);
    const auto ack = writer.submit(sink.image(2), monotonic() + .25);
    const auto total = writer.stop();
    writer.check_error();
    require(ack.previous.last == 1 && total.last == 2 && sink.rows.size() == 2 &&
            sink.rows[1].id == 2, "replayed a target requiring new drive limits");
}

int main(int argc, char** argv) {
    try {
        const std::string name = argc == 2 ? argv[1] : "";
        if (name == "handoff") handoff();
        else if (name == "slew") slew();
        else if (name == "fresh_only") fresh_only();
        else if (name == "duration" || name == "duration_pending") duration(name == "duration_pending");
        else if (name == "lease" || name == "target") timeout(name == "lease");
        else if (name == "in_flight") in_flight();
        else if (name == "async") async_receipt();
        else if (name == "gap") gap_breakdown();
        else if (name == "stop") stop_during_prepare();
        else if (name.rfind("batch", 0) == 0) batch(name);
        else if (name == "invalid") {
            fails([] { Writer writer(0, 0, monotonic() + 1); }, "invalid");
            fails([] { Writer writer(10, -1, monotonic() + 1); }, "invalid");
            fails([] { Writer writer(10, 0, monotonic() - 1); }, "invalid");
            fails([] { Writer writer(10, 0, monotonic() + 1, -.1); }, "invalid");
            fails([] { Writer writer(10, 0, monotonic() + 1, std::numeric_limits<double>::infinity()); }, "invalid");
        } else failure(name);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
