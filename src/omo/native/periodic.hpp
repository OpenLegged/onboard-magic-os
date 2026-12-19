#pragma once

// This scheduler owns all writers for a frame. A caller can offer one new validated
// image and collect its first-publication receipt later; it never queues old targets.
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
#include <optional>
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
    // All three durations refer to the same longest gap. The rest of
    // that interval was planned sleep until the next command slot.
    double late = 0, prepare = 0, publish = 0;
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
    const double period, timeout, duration;
    const bool repeat;
    std::mutex mutex;
    std::condition_variable event;
    double lease, held_until = std::numeric_limits<double>::infinity();
    bool stopping = false, busy = false, attempted = false, completed = false;
    std::exception_ptr fault;
    std::unique_ptr<const Target> pending;
    double pending_until = 0, pending_from = 0;
    Writes writes{};
    std::optional<FirstWrite> receipt;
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
            double due = 0., last = 0., end = std::numeric_limits<double>::infinity();
            Lock lock(mutex);
            while (!stopping) {
                if (!active && !pending) {
                    event.wait(lock);
                    continue;
                }
                const double now = monotonic();
                const double expiry = pending ? pending_until : std::numeric_limits<double>::infinity();
                if (now >= end) break;
                gate(now, expiry);
                // A speed-dependent drive limit requires a newly evaluated
                // image per slot. The clock and expiry gates are identical.
                const double wake = active && repeat ? due :
                    pending ? std::max(due, pending_from) : std::numeric_limits<double>::infinity();
                if (now < wake) {
                    event.wait_until(lock, instant(std::min({wake, expiry, held_until, lease, end})));
                    continue;
                }
                // A precomputed target may still be inside its slew interval.
                // Only the previous, unexpired image can fill an earlier slot.
                const bool first = pending && now >= pending_from;
                if (first) active = std::move(pending);
                const uint64_t next = writes.last + 1;
                lock.unlock();
                active->prepare(next);
                lock.lock();
                if (stopping) break;
                const double before = monotonic();
                if (before >= end) break;
                gate(before, expiry);
                attempted = true;
                lock.unlock();
                // A multi-topic frame earns one receipt, only after all its
                // writes complete. Never hold the lock over transport calls.
                active->publish([&] {
                    Lock guard(mutex);
                    ready();
                    gate(monotonic(), expiry);
                });
                const double after = monotonic();
                lock.lock();
                if (!last && duration > 0) end = after + duration;
                if (first) {
                    receipt = FirstWrite{writes, before, after};
                    writes = {};
                    held_until = timeout > 0 ? after + timeout : std::numeric_limits<double>::infinity();
                }
                writes.last = next;
                writes.longest = std::max(writes.longest, after - before);
                if (last && after - last > writes.gap) {
                    writes.gap = after - last;
                    writes.late = now - std::max(last, due);
                    writes.prepare = before - now;
                    writes.publish = after - before;
                }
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
            // A bounded session ends at a frame boundary. Never start another
            // batch after its duration, even if the producer has stalled.
            if (!stopping) {
                completed = true;
                busy = false;
                event.notify_all();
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
    Periodic(double hz, double timeout_s, double lease_until, double duration_s = 0., bool repeat = true)
        : period(1. / hz), timeout(timeout_s), duration(duration_s), repeat(repeat), lease(lease_until) {
        if (!std::isfinite(period) || period <= 0 || !std::isfinite(timeout) || timeout < 0 ||
            !std::isfinite(duration) || duration < 0 ||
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
    void offer(std::unique_ptr<const Target> next, double until, double earliest = 0) {
        Lock lock(mutex);
        ready();
        if (busy || receipt || !next || !std::isfinite(until) ||
            !std::isfinite(earliest) || earliest < 0 || (earliest && earliest >= until))
            throw std::runtime_error("invalid or concurrent target");
        if (completed) return;
        busy = true;
        pending_from = earliest;
        pending_until = until;
        pending = std::move(next);
        // An active writer already has its next wake scheduled. Only the
        // first target (or an earlier expiry) needs to interrupt that wait.
        if (!repeat || !attempted || until < monotonic() + period) event.notify_one();
    }
    std::optional<FirstWrite> take(bool wait = false, bool* interrupted = nullptr) {
        Lock lock(mutex);
        if (wait) {
            auto available = [this] { return !busy || stopping; };
            if (!interrupted) event.wait(lock, available);
            else *interrupted = !event.wait_for(lock, std::chrono::milliseconds(2), available);
        }
        if (!receipt && wait) ready();
        return std::exchange(receipt, std::nullopt);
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
