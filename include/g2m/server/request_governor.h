// g2m/server/request_governor.h - how a source is treated by the client side of on-demand acquisition (docs/pipeline/
// acquisition.md, increment 6; plan 5.5 and 5.8): GovernedFetcher wraps an IFetcher and enforces, per source and per host,
// the data-file limits (data/acquisition/limits.json):
//
//   - max_requests_per_second_per_host   token bucket (burst = one second's worth)
//   - max_concurrent_requests_per_host   in-flight requests of one host
//   - max_bytes_per_hour_per_source / max_bytes_per_day_per_source
//                                        hard budgets over sliding windows; a request is admitted only if its body can fit
//                                        (range length, or max_body_bytes, or max_file_bytes), reserved up front, settled
//                                        with the real size afterwards - so a window never exceeds its budget
//   - retries on transport errors, 408, 429 and 5xx: retry_max_attempts including the first, exponential backoff from
//     retry_base_s capped at retry_max_s with full jitter (a seeded generator: same seed, same delays), a Retry-After
//     that is larger wins; no other 4xx is ever retried
//   - circuit breaker: circuit_open_after_failures consecutive failed fetches (retries exhausted) to one host open the
//     circuit for circuit_open_s; while open no request leaves; the first request after that is the half-open probe
//
// A request that does not leave (open circuit, exhausted budget) answers a synthetic HTTP 503 with retry_after_s set and
// FetchResponse::local_refusal = true; callers treat it as Unavailable and ask again later. Time and sleeping go through
// IGovernorClock so tests run on a fake clock. Thread safety: fetch() may be called concurrently.
#pragma once

#include "g2m/server/acquisition_config.h"
#include "g2m/server/fetcher.h"

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>

namespace g2m {

class IGovernorClock {
public:
    virtual ~IGovernorClock() = default;
    virtual std::int64_t now_ms() = 0;            // monotonic
    virtual void sleep_ms(std::int64_t ms) = 0;   // must advance now_ms() by at least ms
};

class SystemGovernorClock final : public IGovernorClock {
public:
    std::int64_t now_ms() override;
    void sleep_ms(std::int64_t ms) override;
};

struct GovernorStats {
    std::uint64_t attempts = 0;           // requests that left (every attempt, retries included)
    std::uint64_t retries = 0;
    std::uint64_t local_refusals = 0;     // answered without leaving: open circuit or exhausted budget
    std::uint64_t circuit_opened = 0;
    std::uint64_t bytes = 0;              // response body bytes
};

// "http://host:port/path" or "https://host/path" -> "host:port" / "host"; empty if not a URL.
std::string governor_host_of(const std::string& url);

class GovernedFetcher final : public IFetcher {
public:
    GovernedFetcher(IFetcher& inner, SourceLimits limits, IGovernorClock& clock, std::uint64_t jitter_seed = 1);

    Result<FetchResponse> fetch(const FetchRequest& request) override;

    GovernorStats stats() const;
    // Bytes counted in the last hour / day at the clock's now (for tests and the status query).
    std::uint64_t bytes_last_hour() const;
    std::uint64_t bytes_last_day() const;
    bool circuit_open(const std::string& host) const;

private:
    struct Host {
        double tokens = 0;
        std::int64_t last_refill_ms = 0;
        bool refilled = false;
        int in_flight = 0;
        int consecutive_failures = 0;
        std::int64_t open_until_ms = 0;   // 0 = closed
        bool probing = false;             // the half-open probe is out
    };
    struct Spent { std::int64_t at_ms; std::uint64_t bytes; };

    // Decision for one attempt: Go (slot taken, tokens spent, bytes reserved), or a refusal with its retry-after.
    struct Admission { bool go = false; std::int64_t wait_ms = 0; std::uint32_t retry_after_s = 0; bool never = false; };
    Admission admit(const std::string& host, std::uint64_t reserve, bool* probe);
    void settle(const std::string& host, std::uint64_t reserved, std::uint64_t actual, bool probe);
    std::uint64_t window_used(std::int64_t window_ms, std::int64_t now) const;
    static bool retryable(int status);
    std::int64_t backoff_ms(int attempt, std::uint32_t retry_after_s);

    IFetcher& inner_;
    SourceLimits lim_;
    IGovernorClock& clock_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::map<std::string, Host> hosts_;
    std::deque<Spent> spent_;             // settled bytes, oldest first (kept for the longest window)
    std::uint64_t reserved_ = 0;          // bytes of requests in flight
    std::uint64_t rng_;
    GovernorStats stats_;
};

} // namespace g2m
