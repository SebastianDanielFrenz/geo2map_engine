// g2m/core/cancel.h - cooperative cancel of a running derivation (item K).
//
// A Server owns one atomic flag (Server::cancel_derives). Around every deriver call it installs a CancelScope on the
// calling thread; deriver code deep in free functions (closure rounds, lane solve, junctions, height builders) asks
// cancel_requested() BETWEEN steps - one relaxed load of a thread-local pointer, never inside an innermost loop - and returns
// cancelled_error() when it is true. A cancelled derive writes nothing: the server never reaches cache_put for it and reports
// it as cancelled (not a failure, not cached). With no scope installed, or the flag never set, nothing changes.
#pragma once

#include "g2m/core/result.h"
#include <atomic>

namespace g2m {

namespace detail {
inline const std::atomic<bool>*& cancel_flag_slot() noexcept {
    static thread_local const std::atomic<bool>* flag = nullptr;
    return flag;
}
} // namespace detail

// True when the flag installed on this thread is set. Cheap: one thread-local read and one relaxed atomic load.
inline bool cancel_requested() noexcept {
    const std::atomic<bool>* f = detail::cancel_flag_slot();
    return f != nullptr && f->load(std::memory_order_relaxed);
}

inline Error cancelled_error() { return make_error(ErrorCode::Cancelled, "cancelled"); }

// RAII: installs `flag` for the calling thread (nullptr = none); restores the previous one on exit (scopes nest).
class CancelScope {
public:
    explicit CancelScope(const std::atomic<bool>* flag) noexcept : previous_(detail::cancel_flag_slot()) { detail::cancel_flag_slot() = flag; }
    ~CancelScope() { detail::cancel_flag_slot() = previous_; }
    CancelScope(const CancelScope&) = delete;
    CancelScope& operator=(const CancelScope&) = delete;

private:
    const std::atomic<bool>* previous_;
};

} // namespace g2m
