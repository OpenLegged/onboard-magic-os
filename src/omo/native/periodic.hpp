#pragma once

// This scheduler owns the only writer. A caller can offer one new validated
// image and wait for its first publication; it never queues old targets.
// Neither the clock nor repeated writes depend on a Python callback.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace omo {
using Steady = std::chrono::steady_clock;
inline double monotonic() {
    return std::chrono::duration<double>(Steady::now().time_since_epoch()).count();
}

struct Writes {
    uint64_t last = 0;
    double longest = 0;
    double gap = 0;
};

struct FirstWrite {
    Writes previous;
    double before, after;
};

// Target's joint data are private and never mutated once handed off. The
// transport may refresh its per-write envelope (timestamp, sequence, etc.).
template<class Target>
class Periodic {
    using Lock = std::unique_lock<std::mutex>;
    const double period, timeout;
    std::mutex mutex;
    std::condition_variable event;
    double lease, held_until = std::numeric_limits<double>::infinity();
    bool stopping = false, busy = false, attempted = false;
    std::exception_ptr fault;
    std::unique_ptr<const Target> pending;
    double pending_until = 0;
    Writes writes{};
    FirstWrite receipt{};
    std::thread thread;

    static auto instant(double t) {
        return Steady::time_point(std::chrono::duration_cast<Steady::duration>(
            std::chrono::duration<double>(t)));
    }
    void gate(double now, double expiry) const {
        if (now >= lease) throw std::runtime_error("control link lost");
        if (now >= held_until) throw std::runtime_error("command expired since first publish");
        if (now >= expiry) throw std::runtime_error("command expired before publish");
    }
    void run() noexcept {
        try {
            std::unique_ptr<const Target> active;
            double due = 0., last = 0.;
            Lock lock(mutex);
            while (!stopping) {
                if (!active && !pending) {
                    event.wait(lock);
                    continue;
                }
                const double now = monotonic();
                const double expiry = pending ? pending_until : std::numeric_limits<double>::infinity();
                gate(now, expiry);
                if (now < due) {
                    event.wait_until(lock, instant(std::min({due, expiry, held_until, lease})));
                    continue;
                }
                const bool first = bool(pending);
                if (first) active = std::move(pending);
                const uint64_t next = writes.last + 1;
                lock.unlock();
                active->prepare(next);
                lock.lock();
                if (stopping) break;
                const double before = monotonic();
                gate(before, expiry);
                attempted = true;
                lock.unlock();
                active->publish();
                const double after = monotonic();
                lock.lock();
                if (first) {
                    receipt = {writes, before, after};
                    writes = {};
                    held_until = timeout > 0 ? after + timeout : std::numeric_limits<double>::infinity();
                }
                writes.last = next;
                writes.longest = std::max(writes.longest, after - before);
                if (last) writes.gap = std::max(writes.gap, after - last);
                last = after;
                // Anchor to the beginning of the slot. Never add a period
                // of sleep to preparation, and never replay missed slots.
                if (!due || now >= due + period) due = now;
                due += period;
                if (first) {
                    busy = false;
                    event.notify_all();
                }
                if (after >= expiry) throw std::runtime_error("command expired during publish");
            }
        } catch (...) {
            Lock lock(mutex);
            fault = std::current_exception();
            stopping = true;
            event.notify_all();
        }
    }
    void ready() const {
        if (fault) std::rethrow_exception(fault);
        if (stopping) throw std::runtime_error("periodic writer stopped");
    }

public:
    Periodic(double hz, double timeout_s, double lease_until)
        : period(1. / hz), timeout(timeout_s), lease(lease_until) {
        if (!std::isfinite(period) || period <= 0 || !std::isfinite(timeout) || timeout < 0 ||
            !std::isfinite(lease) || lease <= monotonic())
            throw std::runtime_error("invalid periodic writer timing or lease");
        thread = std::thread([this] { run(); });
    }
    ~Periodic() { stop(); }
    void heartbeat(double until) {
        Lock lock(mutex);
        ready();
        if (!std::isfinite(until) || until < lease || monotonic() >= lease)
            throw std::runtime_error("invalid or expired control lease");
        lease = until;
    }
    FirstWrite submit(std::unique_ptr<const Target> next, double until) {
        Lock lock(mutex);
        ready();
        if (busy || !next || !std::isfinite(until))
            throw std::runtime_error("invalid or concurrent target");
        busy = true;
        pending_until = until;
        pending = std::move(next);
        event.notify_all();
        event.wait(lock, [this] { return !busy || stopping; });
        if (busy) ready();
        return receipt;
    }
    Writes stop() {
        {
            Lock lock(mutex);
            stopping = true;
            event.notify_all();
        }
        if (thread.joinable()) thread.join();
        return writes;
    }
    bool attempted_write() const { return attempted; } // only after join
    void check_error() const { if (fault) std::rethrow_exception(fault); } // only after join
};
} // namespace omo
