// Failure behaviour of the client side of on-demand acquisition (docs/pipeline/acquisition.md, increment 6): retries with
// backoff and Retry-After, the circuit breaker, byte budgets, the rate limit, concurrency, and the deterministic queue.
// An in-memory scripted fetcher and a fake clock stand in for the network and for time; nothing leaves the process.
//
// Recorded sabotages (each fails the named case):
//   - retryable() also true for 404                                          -> "no retry for other 4xx"
//   - the byte-budget check skipped                                          -> "byte budgets hold"
//   - the circuit never opening                                              -> "the circuit opens ..."

#include "g2m/server/acquisition_queue.h"
#include "g2m/server/request_governor.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <thread>

using namespace g2m;

namespace {

struct FakeClock final : IGovernorClock {
    std::int64_t t = 1'000'000;
    std::vector<std::int64_t> sleeps;
    std::int64_t now_ms() override { return t; }
    void sleep_ms(std::int64_t ms) override { sleeps.push_back(ms); t += ms; }
};

// answer(call index) -> a response or an error; body_bytes sizes the 200 bodies
struct Scripted final : IFetcher {
    std::function<Result<FetchResponse>(int)> answer;
    std::vector<std::pair<std::int64_t, std::size_t>> received;   // (clock time, bytes) of every answered call
    FakeClock* clock = nullptr;
    int calls = 0;
    Result<FetchResponse> fetch(const FetchRequest&) override {
        auto r = answer(calls++);
        if (r && clock) received.emplace_back(clock->t, r->body.size());
        return r;
    }
};

FetchResponse status(int s, std::uint32_t retry_after = 0, std::size_t body = 0) {
    FetchResponse r;
    r.http_status = s;
    r.retry_after_s = retry_after;
    r.body.assign(body, 0);
    return r;
}

SourceLimits limits() {
    SourceLimits l;
    l.max_concurrent_requests_per_host = 4;
    l.max_requests_per_second_per_host = 1000;
    l.max_bytes_per_hour_per_source = std::int64_t{1} << 40;
    l.max_bytes_per_day_per_source = std::int64_t{1} << 41;
    l.max_file_bytes = 1 << 20;
    l.retry_max_attempts = 4;
    l.retry_base_s = 1;
    l.retry_max_s = 60;
    l.circuit_open_after_failures = 5;
    l.circuit_open_s = 120;
    return l;
}

const char* kUrl = "http://source.test:8080/file";

} // namespace

TEST_CASE("governor: host names", "[acquisition][governor]") {
    CHECK(governor_host_of("https://download.mapterhorn.com/a/b.pmtiles") == "download.mapterhorn.com");
    CHECK(governor_host_of("http://127.0.0.1:8080/x?y#z") == "127.0.0.1:8080");
    CHECK(governor_host_of("not a url").empty());
}

TEST_CASE("governor: transport errors, 408, 429 and 5xx are retried with backoff; Retry-After wins when larger", "[acquisition][governor]") {
    FakeClock clock;
    Scripted inner;
    inner.clock = &clock;
    inner.answer = [](int i) -> Result<FetchResponse> {
        if (i == 0) return make_error(ErrorCode::Io, "connection reset");
        if (i == 1) return status(503);
        if (i == 2) return status(429, 30);
        return status(200, 0, 10);
    };
    auto l = limits();
    l.retry_max_attempts = 5;
    GovernedFetcher g(inner, l, clock, 7);
    auto r = g.fetch(FetchRequest{kUrl});
    REQUIRE(r.ok());
    CHECK(r->http_status == 200);
    CHECK(inner.calls == 4);
    CHECK(g.stats().retries == 3);
    REQUIRE(clock.sleeps.size() == 3);
    CHECK(clock.sleeps[0] <= 1000);      // base 1 s, full jitter
    CHECK(clock.sleeps[1] <= 2000);      // doubled
    CHECK(clock.sleeps[2] >= 30000);     // Retry-After 30 s beats the jitter (cap 4 s)

    // same seed, same delays; another seed, other delays
    const auto run = [&](std::uint64_t seed) {
        FakeClock c;
        Scripted in;
        in.answer = [](int i) -> Result<FetchResponse> { return i < 3 ? Result<FetchResponse>(status(503)) : Result<FetchResponse>(status(200)); };
        GovernedFetcher gg(in, limits(), c, seed);
        REQUIRE(gg.fetch(FetchRequest{kUrl}).ok());
        return c.sleeps;
    };
    CHECK(run(5) == run(5));
    CHECK(run(5) != run(6));
}

TEST_CASE("governor: no retry for other 4xx; retries stop at retry_max_attempts", "[acquisition][governor]") {
    FakeClock clock;
    for (const int code : {400, 403, 404, 412}) {
        Scripted inner;
        inner.answer = [code](int) -> Result<FetchResponse> { return status(code); };
        GovernedFetcher g(inner, limits(), clock);
        auto r = g.fetch(FetchRequest{kUrl});
        REQUIRE(r.ok());
        CHECK(r->http_status == code);
        CHECK(inner.calls == 1);
    }
    Scripted down;
    down.answer = [](int) -> Result<FetchResponse> { return status(503); };
    GovernedFetcher g(down, limits(), clock);
    auto r = g.fetch(FetchRequest{kUrl});
    REQUIRE(r.ok());
    CHECK(r->http_status == 503);
    CHECK(down.calls == 4);   // including the first
}

TEST_CASE("governor: the circuit opens after consecutive failures, answers Unavailable, half-opens with one probe", "[acquisition][governor]") {
    FakeClock clock;
    Scripted inner;
    bool up = false;
    inner.answer = [&](int) -> Result<FetchResponse> { return up ? Result<FetchResponse>(status(200)) : Result<FetchResponse>(status(503)); };
    auto l = limits();
    l.retry_max_attempts = 1;
    l.circuit_open_after_failures = 3;
    GovernedFetcher g(inner, l, clock);
    for (int i = 0; i < 3; ++i) CHECK(g.fetch(FetchRequest{kUrl})->http_status == 503);
    CHECK(g.circuit_open("source.test:8080"));
    CHECK(g.stats().circuit_opened == 1);

    const int before = inner.calls;
    auto refused = g.fetch(FetchRequest{kUrl});
    REQUIRE(refused.ok());
    CHECK(refused->local_refusal);
    CHECK(refused->http_status == 503);
    CHECK(refused->retry_after_s >= 119);
    CHECK(refused->retry_after_s <= 120);
    CHECK(inner.calls == before);   // nothing left the process

    // after the open time the first request is the probe; a failing probe re-opens at once
    clock.t += 121'000;
    CHECK(g.fetch(FetchRequest{kUrl})->http_status == 503);
    CHECK(inner.calls == before + 1);
    CHECK(g.circuit_open("source.test:8080"));
    CHECK(g.fetch(FetchRequest{kUrl})->local_refusal);

    // a succeeding probe closes it and resets the count
    clock.t += 121'000;
    up = true;
    auto probe = g.fetch(FetchRequest{kUrl});
    REQUIRE(probe.ok());
    CHECK(probe->http_status == 200);
    CHECK_FALSE(g.circuit_open("source.test:8080"));
    CHECK(g.fetch(FetchRequest{kUrl})->http_status == 200);
}

TEST_CASE("governor: byte budgets hold - no window of an hour or a day exceeds its budget", "[acquisition][governor]") {
    FakeClock clock;
    Scripted inner;
    inner.clock = &clock;
    constexpr std::size_t kMB = 1 << 20;
    inner.answer = [&](int) -> Result<FetchResponse> { return status(206, 0, kMB); };
    auto l = limits();
    l.max_bytes_per_hour_per_source = 10 * static_cast<std::int64_t>(kMB);
    l.max_bytes_per_day_per_source = 60 * static_cast<std::int64_t>(kMB);
    GovernedFetcher g(inner, l, clock);

    FetchRequest req{kUrl};
    req.range = FetchRange{0, kMB - 1};
    const std::int64_t start = clock.t;
    int refusals = 0;
    // ask continuously for 30 simulated hours; on a refusal wait the advised time
    while (clock.t - start < 30LL * 3600 * 1000) {
        auto r = g.fetch(req);
        REQUIRE(r.ok());
        clock.t += 1000;   // a request every second at most, so a missing budget check cannot loop forever
        if (r->local_refusal) {
            ++refusals;
            REQUIRE(r->retry_after_s >= 1);
            clock.t += static_cast<std::int64_t>(r->retry_after_s) * 1000;
        }
    }
    CHECK(refusals > 0);
    // brute-force every window over what the "network" actually delivered
    const auto worst = [&](std::int64_t window_ms) {
        std::size_t best = 0;
        for (std::size_t i = 0; i < inner.received.size(); ++i) {
            std::size_t sum = 0;
            for (std::size_t j = i; j < inner.received.size() && inner.received[j].first - inner.received[i].first < window_ms; ++j) sum += inner.received[j].second;
            best = std::max(best, sum);
        }
        return best;
    };
    CHECK(worst(3600LL * 1000) <= static_cast<std::size_t>(l.max_bytes_per_hour_per_source) * 101 / 100);
    CHECK(worst(24 * 3600LL * 1000) <= static_cast<std::size_t>(l.max_bytes_per_day_per_source) * 101 / 100);
    CHECK(worst(24 * 3600LL * 1000) >= static_cast<std::size_t>(l.max_bytes_per_day_per_source) * 80 / 100);   // and the budget is actually used

    // a request that alone exceeds a budget is an error, never a refusal to retry
    FetchRequest huge{kUrl};
    huge.range = FetchRange{0, 100 * kMB};
    CHECK_FALSE(g.fetch(huge).ok());
}

TEST_CASE("governor: requests per second per host", "[acquisition][governor]") {
    FakeClock clock;
    Scripted inner;
    inner.answer = [](int) -> Result<FetchResponse> { return status(200); };
    auto l = limits();
    l.max_requests_per_second_per_host = 2;
    GovernedFetcher g(inner, l, clock);
    const std::int64_t start = clock.t;
    for (int i = 0; i < 10; ++i) REQUIRE(g.fetch(FetchRequest{kUrl}).ok());
    // a burst of 2, then one request per 500 ms: 8 more take 4 s
    CHECK(clock.t - start >= 3500);
    CHECK(clock.t - start <= 4600);
    // another host has its own bucket
    const std::int64_t mid = clock.t;
    REQUIRE(g.fetch(FetchRequest{"http://other.test/x"}).ok());
    CHECK(clock.t == mid);
}

TEST_CASE("governor: concurrent requests per host never exceed the limit", "[acquisition][governor]") {
    SystemGovernorClock clock;
    std::atomic<int> now_in{0}, max_in{0};
    struct Slow final : IFetcher {
        std::atomic<int>& now_in; std::atomic<int>& max_in;
        Slow(std::atomic<int>& a, std::atomic<int>& b) : now_in(a), max_in(b) {}
        Result<FetchResponse> fetch(const FetchRequest&) override {
            const int n = ++now_in;
            int m = max_in.load();
            while (n > m && !max_in.compare_exchange_weak(m, n)) {}
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            --now_in;
            return status(200);
        }
    } inner(now_in, max_in);
    auto l = limits();
    l.max_concurrent_requests_per_host = 3;
    GovernedFetcher g(inner, l, clock);
    std::vector<std::thread> threads;
    std::atomic<int> errors{0};   // Catch2 assertions are not thread safe: workers only count
    for (int t = 0; t < 12; ++t)
        threads.emplace_back([&] {
            for (int i = 0; i < 5; ++i)
                if (!g.fetch(FetchRequest{kUrl}).ok()) ++errors;
        });
    for (auto& t : threads) t.join();
    CHECK(errors == 0);
    CHECK(max_in <= 3);
    CHECK(max_in == 3);   // and the limit was actually reached
    CHECK(g.stats().attempts == 60);
}

// ---- the queue ---------------------------------------------------------------------------------------------------

namespace {
TileKey qkey(int x, int y) { return TileKey{geo::UtmZone{32, geo::Hemisphere::North}, 2, x, y}; }
std::vector<AcquireItem> drain(AcquisitionQueue& q) {
    std::vector<AcquireItem> out;
    while (auto i = q.pop()) { out.push_back(*i); q.done(*i); }
    return out;
}
} // namespace

TEST_CASE("queue order: nearest interest point first, ties by key, independent of insertion order", "[acquisition][queue]") {
    const InterestPoint here{geo::UtmZone{32, geo::Hemisphere::North}, 100 * 1024.0 + 512, 200 * 1024.0 + 512};   // centre of key (100,200)
    const InterestPoint pts[] = {here};
    std::vector<TileKey> keys;
    for (int y = 195; y <= 205; ++y)
        for (int x = 95; x <= 105; ++x) keys.push_back(qkey(x, y));

    AcquisitionQueue base(1000);
    for (const auto& k : keys) CHECK(base.push("mapterhorn", k, pts) == PushOutcome::Queued);
    const auto expect = drain(base);
    REQUIRE(expect.size() == keys.size());
    CHECK(expect.front().key == qkey(100, 200));                                    // nearest first
    CHECK(expect[1].key == qkey(100, 199));                                          // equal distance: smaller packed key (y first) wins
    for (std::size_t i = 1; i < expect.size(); ++i)
        CHECK(AcquisitionQueue::distance_squared(expect[i - 1].key, pts) <= AcquisitionQueue::distance_squared(expect[i].key, pts));

    // any insertion order gives the same drain order
    for (std::uint64_t seed = 1; seed <= 20; ++seed) {
        auto shuffled = keys;
        std::uint64_t s = seed * 2654435761u;
        for (std::size_t i = shuffled.size() - 1; i > 0; --i) {
            s = s * 6364136223846793005ULL + 1442695040888963407ULL;
            std::swap(shuffled[i], shuffled[(s >> 33) % (i + 1)]);
        }
        AcquisitionQueue q(1000);
        for (const auto& k : shuffled) q.push("mapterhorn", k, pts);
        CHECK(drain(q) == expect);
    }

    // 12 threads pushing disjoint slices: the same order
    AcquisitionQueue conc(1000);
    std::vector<std::thread> threads;
    for (int t = 0; t < 12; ++t)
        threads.emplace_back([&, t] {
            for (std::size_t i = static_cast<std::size_t>(t); i < keys.size(); i += 12) conc.push("mapterhorn", keys[i], pts);
        });
    for (auto& t : threads) t.join();
    CHECK(drain(conc) == expect);
}

TEST_CASE("queue: single flight, a size limit, and reprioritising", "[acquisition][queue]") {
    const InterestPoint a{geo::UtmZone{32, geo::Hemisphere::North}, 10 * 1024.0, 10 * 1024.0};
    const InterestPoint b{geo::UtmZone{32, geo::Hemisphere::North}, 900 * 1024.0, 900 * 1024.0};
    const InterestPoint pa[] = {a}, pb[] = {b};
    AcquisitionQueue q(3);
    CHECK(q.push("mapterhorn", qkey(10, 10), pa) == PushOutcome::Queued);
    CHECK(q.push("mapterhorn", qkey(10, 10), pa) == PushOutcome::AlreadyQueued);
    CHECK(q.push("osm", qkey(10, 10), pa) == PushOutcome::Queued);   // another source is another remote object
    CHECK(q.push("mapterhorn", qkey(900, 900), pa) == PushOutcome::Queued);
    CHECK(q.push("mapterhorn", qkey(5, 5), pa) == PushOutcome::Full);
    CHECK(q.queued() == 3);

    q.reprioritize(pb);   // the player moved: the far corner is now nearest
    auto first = q.pop();
    REQUIRE(first.has_value());
    CHECK(first->key == qkey(900, 900));
    CHECK(q.in_flight() == 1);
    CHECK(q.push("mapterhorn", qkey(900, 900), pb) == PushOutcome::AlreadyQueued);   // in flight counts
    CHECK(q.push("mapterhorn", qkey(5, 5), pb) == PushOutcome::Full);                 // in flight also fills the queue
    q.done(*first);
    CHECK(q.push("mapterhorn", qkey(900, 900), pb) == PushOutcome::Queued);          // finished: may be asked again (the ledger answers)
}
