// g2m/layer/stage_timer.h - opt-in wall-clock stage timers for deriver code (first user: roads.geom, docs/pipeline/roads.md
// "Where the time goes").
//
// OFF by default and free when off: a StageTimer reads one process-wide atomic pointer (relaxed) and does nothing when it
// is null - no clock read, no allocation, no lock; the instrumented code computes exactly what it computed before, so
// derived bytes and every hash are unchanged (the golden stays). ON: install a StageSink for a measurement; every stage
// adds (calls, ns) under the sink's mutex, from any thread. Stage names are string literals; a nested stage is written
// "outer.inner", and its time is part of the outer stage's (inclusive times; StageSink::exclusive_ns subtracts the children).
// A measurement is meant for ONE derivation at a time (a tool that derives a tile with the sink installed, then removes it);
// with several derivations in flight the sink sums them all.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace g2m {

class StageSink {
public:
    struct Entry {
        std::string name;
        std::uint64_t calls = 0;
        std::uint64_t ns = 0; // inclusive
        std::uint64_t allocs = 0; // inclusive operator-new count (only when a thread installed t_alloc_counter)
    };
    void add(const char* name, std::uint64_t ns, std::uint64_t allocs = 0) {
        std::lock_guard lock(mu_);
        for (Entry& e : entries_)
            if (e.name == name) {
                ++e.calls;
                e.ns += ns;
                e.allocs += allocs;
                return;
            }
        entries_.push_back(Entry{name, 1, ns, allocs});
    }
    std::vector<Entry> entries() const {
        std::lock_guard lock(mu_);
        return entries_;
    }
    void clear() {
        std::lock_guard lock(mu_);
        entries_.clear();
    }
    // Inclusive ns of `name` minus the inclusive ns of its direct children ("name.x" with no further dot).
    static std::uint64_t exclusive_allocs(const std::vector<Entry>& all, const Entry& e) {
        std::uint64_t children = 0;
        const std::string prefix = e.name + ".";
        for (const Entry& c : all)
            if (c.name.size() > prefix.size() && c.name.compare(0, prefix.size(), prefix) == 0 && c.name.find('.', prefix.size()) == std::string::npos)
                children += c.allocs;
        return e.allocs > children ? e.allocs - children : 0;
    }
    static std::uint64_t exclusive_ns(const std::vector<Entry>& all, const Entry& e) {
        std::uint64_t children = 0;
        const std::string prefix = e.name + ".";
        for (const Entry& c : all)
            if (c.name.size() > prefix.size() && c.name.compare(0, prefix.size(), prefix) == 0 &&
                c.name.find('.', prefix.size()) == std::string::npos)
                children += c.ns;
        return e.ns > children ? e.ns - children : 0;
    }

private:
    mutable std::mutex mu_;
    std::vector<Entry> entries_;
};

namespace detail {
inline std::atomic<StageSink*> g_stage_sink{nullptr};
inline thread_local StageSink* t_stage_sink = nullptr;   // per-thread override (set_thread_stage_sink): wins over the process-wide sink
inline thread_local const std::uint64_t* t_alloc_counter = nullptr; // census only: a running operator-new count of this thread; stages then record their allocations
}

// Installs (or, with nullptr, removes) the process-wide sink. Not reference counted; one measurement at a time.
inline void set_stage_sink(StageSink* sink) noexcept { detail::g_stage_sink.store(sink, std::memory_order_release); }

// Installs (or removes) a sink for THIS thread only; while set it is used instead of the process-wide one. For measurements
// with several derivations in flight (one sink per worker thread, merged afterwards).
inline void set_thread_stage_sink(StageSink* sink) noexcept { detail::t_stage_sink = sink; }

class StageTimer {
public:
    explicit StageTimer(const char* name) noexcept
        : sink_(detail::t_stage_sink ? detail::t_stage_sink : detail::g_stage_sink.load(std::memory_order_relaxed)), name_(name) {
        if (sink_) {
            start_ = std::chrono::steady_clock::now();
            if (detail::t_alloc_counter) start_allocs_ = *detail::t_alloc_counter;
        }
    }
    ~StageTimer() {
        if (sink_)
            sink_->add(name_, static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - start_).count()),
                detail::t_alloc_counter ? *detail::t_alloc_counter - start_allocs_ : 0);
    }
    StageTimer(const StageTimer&) = delete;
    StageTimer& operator=(const StageTimer&) = delete;

private:
    StageSink* sink_;
    const char* name_;
    std::chrono::steady_clock::time_point start_{};
    std::uint64_t start_allocs_ = 0;
};

} // namespace g2m
