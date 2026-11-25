#include "g2m/server/request_governor.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>

namespace g2m {

namespace {

constexpr std::int64_t kHourMs = 3600LL * 1000;
constexpr std::int64_t kDayMs = 24 * kHourMs;

std::uint64_t splitmix(std::uint64_t& s) {
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

std::uint32_t ceil_s(std::int64_t ms) { return static_cast<std::uint32_t>(std::max<std::int64_t>(1, (ms + 999) / 1000)); }

} // namespace

std::int64_t SystemGovernorClock::now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void SystemGovernorClock::sleep_ms(std::int64_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

std::string governor_host_of(const std::string& url) {
    const auto scheme = url.find("://");
    if (scheme == std::string::npos) return {};
    const auto start = scheme + 3;
    const auto end = url.find_first_of("/?#", start);
    return url.substr(start, end == std::string::npos ? std::string::npos : end - start);
}

GovernedFetcher::GovernedFetcher(IFetcher& inner, SourceLimits limits, IGovernorClock& clock, std::uint64_t jitter_seed)
    : inner_(inner), lim_(limits), clock_(clock), rng_(jitter_seed) {}

bool GovernedFetcher::retryable(int status) { return status == 408 || status == 429 || (status >= 500 && status <= 599); }

std::uint64_t GovernedFetcher::window_used(std::int64_t window_ms, std::int64_t now) const {
    std::uint64_t used = 0;
    for (const auto& s : spent_)
        if (now - s.at_ms < window_ms) used += s.bytes;
    return used;
}

GovernedFetcher::Admission GovernedFetcher::admit(const std::string& host, std::uint64_t reserve, bool* probe) {
    std::unique_lock lock(mu_);
    for (;;) {
        const std::int64_t now = clock_.now_ms();
        Host& h = hosts_[host];
        Admission a;
        // circuit breaker: open, then half-open with one probe
        if (h.open_until_ms != 0) {
            if (now < h.open_until_ms) {
                a.retry_after_s = ceil_s(h.open_until_ms - now);
                return a;
            }
            if (h.probing) {
                a.retry_after_s = 1;
                return a;
            }
        }
        // byte budgets over sliding windows; the in-flight reservations count
        for (const auto& [window, budget] : {std::pair<std::int64_t, std::int64_t>{kHourMs, lim_.max_bytes_per_hour_per_source},
                                              std::pair<std::int64_t, std::int64_t>{kDayMs, lim_.max_bytes_per_day_per_source}}) {
            const std::uint64_t used = window_used(window, now) + reserved_;
            if (used + reserve <= static_cast<std::uint64_t>(budget)) continue;
            // when do enough old bytes leave the window? oldest first
            std::uint64_t need = used + reserve - static_cast<std::uint64_t>(budget), freed = 0;
            std::int64_t wait = 1000;
            for (const auto& s : spent_) {
                if (now - s.at_ms >= window) continue;
                freed += s.bytes;
                if (freed >= need) { wait = s.at_ms + window - now; break; }
            }
            a.retry_after_s = std::max(a.retry_after_s, ceil_s(wait));
        }
        if (a.retry_after_s != 0) return a;
        // concurrency: wait for a slot (other fetches finish and notify)
        if (h.in_flight >= lim_.max_concurrent_requests_per_host) {
            cv_.wait_for(lock, std::chrono::milliseconds(20));
            continue;
        }
        // token bucket, burst = one second's worth
        const double rate = static_cast<double>(lim_.max_requests_per_second_per_host);
        if (!h.refilled) {
            h.tokens = rate;
            h.last_refill_ms = now;
            h.refilled = true;
        } else {
            h.tokens = std::min(rate, h.tokens + static_cast<double>(now - h.last_refill_ms) / 1000.0 * rate);
            h.last_refill_ms = now;
        }
        if (h.tokens < 1.0) {
            a.wait_ms = static_cast<std::int64_t>(std::ceil((1.0 - h.tokens) / rate * 1000.0));
            lock.unlock();
            clock_.sleep_ms(std::max<std::int64_t>(1, a.wait_ms));
            lock.lock();
            continue;
        }
        h.tokens -= 1.0;
        ++h.in_flight;
        reserved_ += reserve;
        *probe = h.open_until_ms != 0;   // open_until set and elapsed: this is the half-open probe
        if (*probe) h.probing = true;
        a.go = true;
        return a;
    }
}

void GovernedFetcher::settle(const std::string& host, std::uint64_t reserved, std::uint64_t actual, bool) {
    std::lock_guard lock(mu_);
    Host& h = hosts_[host];
    --h.in_flight;
    reserved_ -= reserved;
    const std::int64_t now = clock_.now_ms();
    if (actual > 0) spent_.push_back({now, actual});
    while (!spent_.empty() && now - spent_.front().at_ms >= kDayMs) spent_.pop_front();
    stats_.bytes += actual;
    cv_.notify_all();
}

std::int64_t GovernedFetcher::backoff_ms(int attempt, std::uint32_t retry_after_s) {
    std::lock_guard lock(mu_);
    std::int64_t cap = static_cast<std::int64_t>(lim_.retry_base_s) * 1000;
    for (int i = 1; i < attempt && cap < static_cast<std::int64_t>(lim_.retry_max_s) * 1000; ++i) cap *= 2;
    cap = std::min<std::int64_t>(cap, static_cast<std::int64_t>(lim_.retry_max_s) * 1000);
    const std::int64_t jitter = static_cast<std::int64_t>(splitmix(rng_) % static_cast<std::uint64_t>(cap + 1));   // full jitter
    return std::max<std::int64_t>(jitter, static_cast<std::int64_t>(retry_after_s) * 1000);
}

Result<FetchResponse> GovernedFetcher::fetch(const FetchRequest& request) {
    const std::string host = governor_host_of(request.url);
    if (host.empty()) return make_error(ErrorCode::InvalidArgument, "governed fetch: not a URL: " + request.url);
    std::uint64_t reserve = request.range ? request.range->last - request.range->first + 1
                            : request.max_body_bytes != 0 ? request.max_body_bytes
                                                          : static_cast<std::uint64_t>(lim_.max_file_bytes);
    if (reserve > static_cast<std::uint64_t>(lim_.max_bytes_per_hour_per_source) || reserve > static_cast<std::uint64_t>(lim_.max_bytes_per_day_per_source))
        return make_error(ErrorCode::LimitExceeded, "governed fetch: the request alone is larger than a byte budget");

    for (int attempt = 1;; ++attempt) {
        bool probe = false;
        const Admission a = admit(host, reserve, &probe);
        if (!a.go) {
            {
                std::lock_guard lock(mu_);
                ++stats_.local_refusals;
            }
            FetchResponse r;
            r.http_status = 503;
            r.retry_after_s = a.retry_after_s;
            r.local_refusal = true;
            return r;
        }
        {
            std::lock_guard lock(mu_);
            ++stats_.attempts;
        }
        auto r = inner_.fetch(request);
        settle(host, reserve, r ? r->body.size() : 0, probe);
        const bool failed = !r || retryable(r->http_status);
        if (!failed) {
            std::lock_guard lock(mu_);
            Host& h = hosts_[host];
            h.consecutive_failures = 0;
            h.open_until_ms = 0;
            h.probing = false;
            return r;
        }
        if (attempt < lim_.retry_max_attempts && !probe) {
            const std::int64_t wait = backoff_ms(attempt, r ? r->retry_after_s : 0);
            {
                std::lock_guard lock(mu_);
                ++stats_.retries;
            }
            clock_.sleep_ms(wait);
            continue;
        }
        std::lock_guard lock(mu_);
        Host& h = hosts_[host];
        ++h.consecutive_failures;
        if (probe || h.consecutive_failures >= lim_.circuit_open_after_failures) {
            h.open_until_ms = clock_.now_ms() + static_cast<std::int64_t>(lim_.circuit_open_s) * 1000;
            h.probing = false;
            h.consecutive_failures = 0;
            ++stats_.circuit_opened;
        }
        return r;
    }
}

GovernorStats GovernedFetcher::stats() const {
    std::lock_guard lock(mu_);
    return stats_;
}
std::uint64_t GovernedFetcher::bytes_last_hour() const {
    std::lock_guard lock(mu_);
    return window_used(kHourMs, clock_.now_ms());
}
std::uint64_t GovernedFetcher::bytes_last_day() const {
    std::lock_guard lock(mu_);
    return window_used(kDayMs, clock_.now_ms());
}
bool GovernedFetcher::circuit_open(const std::string& host) const {
    std::lock_guard lock(mu_);
    const auto it = hosts_.find(host);
    return it != hosts_.end() && it->second.open_until_ms != 0 && clock_.now_ms() < it->second.open_until_ms;
}

} // namespace g2m
