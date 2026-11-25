// AcquiringUpstream and its Server integration (docs/pipeline/acquisition.md, increment 8): the upstream that makes a raw
// tile appear on demand, the served-tile gate in front of "hand out a tile" (503 + Retry-After while an input is not
// final), the status query. No network: the acquirers are scripted fakes and the fetcher only counts calls.
//
// Recorded sabotages (verified by hand, each fails the named cases):
//   - fetch() without the `enabled` check                                  -> "disabled: ..." (acquirer created, queue filled)
//   - AcquiringUpstream::needs_network() returning false                   -> "an offline server ..." (the upstream is called)
//   - Server::tile() without apply_gate                                    -> "the served gate: ..." (a tile with a missing halo is handed out)
//   - queue.push() called with an empty interest list                     -> "the queue serves the key nearest an interest point first"
//   - fetch() ignoring the frozen flag                                     -> "a frozen source: ..."
//   - the failure back-off (failed_until) never consulted                  -> "a failed acquisition: ..." (retried at once)

#include "g2m/server/acquiring_upstream.h"
#include "g2m/client/in_process_transport.h"
#include "g2m/server/server.h"
#include "g2m/server/tile_batch.h"

#include "server_test_util.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <thread>

using namespace g2m;
using g2m_test::TempDir;
using g2m_test::home_tile;

namespace {

const std::string kOsmLayer(kSrcOsmLayer);
const std::string kScope = "acq";

std::unique_ptr<TileStore> open_tile_store(const TempDir& d, const std::string& name) {
    TileStoreConfig c;
    c.dir = d.path();
    c.name = name;
    auto s = TileStore::open(c);
    REQUIRE(s);
    return std::move(*s);
}

OriginHash hash_str(const std::string& s) {
    return Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(s.data()), s.size()));
}

class CountingFetcher final : public IFetcher {
public:
    Result<FetchResponse> fetch(const FetchRequest&) override {
        ++calls;
        FetchResponse r;
        r.http_status = 404;
        return r;
    }
    std::atomic<int> calls{0};
};

// Scripted acquirer: writes the raw tile and the ledger row exactly like a real one would.
struct Script {
    AcquisitionStore* store = nullptr;
    TileStore* raw = nullptr;
    std::int64_t pin_id = 0;
    std::uint32_t layer_version = 1;
    std::atomic<int> created{0};
    std::atomic<int> acquired{0};
    std::atomic<IFetcher*> fetcher{nullptr};
    std::mutex mu;
    std::vector<std::uint64_t> order;          // packed keys in acquire order
    std::set<std::uint64_t> fail_once;         // fail the first attempt of these keys
    std::set<std::uint64_t> no_data;           // tombstone these keys
    bool frozen = false;
    std::function<void()> on_first_acquire;    // runs inside the first acquire (to hold the worker)
    std::atomic<bool> first_done{false};
    RawProgress progress;
    std::string create_error;
};

class FakeRaw final : public IRawAcquirer {
public:
    explicit FakeRaw(Script& s) : s_(s) {}
    Result<RawOutcome> acquire(const TileKey& key, std::int64_t now) override {
        ++s_.acquired;
        {
            std::lock_guard lock(s_.mu);
            s_.order.push_back(key.packed());
        }
        if (s_.on_first_acquire && !s_.first_done.exchange(true)) s_.on_first_acquire();
        bool fail = false;
        {
            std::lock_guard lock(s_.mu);
            fail = s_.fail_once.erase(key.packed()) > 0;
        }
        if (fail) return make_error(ErrorCode::Busy, "scripted failure");
        LedgerRequest req;
        req.source_id = "osm";
        req.raw_key = key.packed();
        req.pin_id = s_.pin_id;
        req.created_at = now;
        if (s_.no_data.count(key.packed())) {
            req.kind = AcquisitionKind::Tombstone;
            req.reason = "ocean";
            auto a = s_.store->append_ledger(req, {});
            if (!a.ok()) return a.error();
            return RawOutcome::NoData;
        }
        const std::string tag = "origin " + std::to_string(key.x) + "," + std::to_string(key.y);
        const std::vector<std::uint8_t> blob(tag.begin(), tag.end());
        auto h = s_.store->put_origin(blob, now);
        if (!h.ok()) return h.error();
        const OriginHash hs[] = {*h};
        auto a = s_.store->append_ledger(req, hs);
        if (!a.ok()) return a.error();
        const auto body = g2m_test::make_body(key.packed(), 200);
        auto p = s_.raw->put(TileAddress{kScope, kOsmLayer, key}, g2m_test::make_header(kOsmLayer, key, body, s_.layer_version), body);
        if (!p.ok()) return p.error();
        return RawOutcome::Imported;
    }
    bool frozen() const override { return s_.frozen; }
    std::string frozen_reason() const override { return "remote changed (scripted)"; }
    RawProgress progress() const override { return s_.progress; }
private:
    Script& s_;
};

struct Rig {
    TempDir dir{"acq_up"};
    std::unique_ptr<TileStore> sources = open_tile_store(dir, "sources");
    std::unique_ptr<TileStore> raw = open_tile_store(dir, "raw");
    std::unique_ptr<AcquisitionStore> store;
    Script script;
    CountingFetcher fetcher;
    ReleaseManifest release;
    std::int64_t world = 0;
    std::int64_t clock_now = 1000;

    Rig() {
        AcquisitionStoreConfig c;
        c.dir = dir.path() / "acq";
        auto st = AcquisitionStore::open(c);
        REQUIRE(st.ok());
        store = std::move(*st);
        auto pin = store->put_source_pin("osm:test", hash_str("extract"), "{}", 1);
        REQUIRE(pin.ok());
        auto w = store->create_world("{\"v\":1}", "{}", 1);
        REQUIRE(w.ok());
        REQUIRE(store->add_world_pin(w->id, *pin).ok());
        REQUIRE(store->seal_world(w->id).ok());
        world = w->id;
        script.store = store.get();
        script.raw = raw.get();
        script.pin_id = pin->id;
        // A release whose osm layer covers x = 349..353 (placeholder tiles; the server never reads them).
        for (int dx = -1; dx <= 3; ++dx) {
            const auto body = g2m_test::make_body(7 + dx, 200);
            const TileKey k = home_tile(dx, 0);
            REQUIRE(sources->put(TileAddress{"snap", kOsmLayer, k}, g2m_test::make_header(kOsmLayer, k, body), body));
        }
        LocalReleaseParams p;
        p.source_scope = "snap";
        p.world_seed = 1;
        p.sources = {ReleaseSource{"synthetic", "2026-11-24", "none", "test", false}};
        auto m = make_local_release(*sources, p);
        REQUIRE(m);
        release = *m;
        const ReleaseLayer* l = release.find_layer(kOsmLayer);
        REQUIRE(l);
        script.layer_version = l->desc.id.version;
    }

    AcquiringUpstreamConfig upstream_config(bool enabled) {
        AcquiringUpstreamConfig c;
        c.enabled = enabled;
        c.store = store.get();
        c.raw = raw.get();
        AcquiringSource s;
        s.source_id = "osm";
        s.layer = kOsmLayer;
        s.scope = kScope;
        s.create = [this](IFetcher& f, std::int64_t) -> Result<std::unique_ptr<IRawAcquirer>> {
            ++script.created;
            script.fetcher = &f;
            if (!script.create_error.empty()) return make_error(ErrorCode::Busy, script.create_error);
            return std::unique_ptr<IRawAcquirer>(std::make_unique<FakeRaw>(script));
        };
        c.sources.push_back(std::move(s));
        c.retry_after_s = 5;
        c.failure_retry_after_s = 30;
        c.clock = [this] { return clock_now; };
        return c;
    }

    ServerConfig server_config(IUpstream& up, bool offline) {
        ServerConfig c;
        c.offline = offline;
        c.fetcher = &fetcher;
        c.upstreams = {&up};
        c.retry_after_s = 5;
        return c;
    }
};

TileResponse get(Server& s, const ReleaseId& rid, const TileKey& k) {
    return s.tile(TileRequest{rid, kOsmLayer, k, std::nullopt});
}

// A gate over the osm layer: the tile reads its 3x3 neighbourhood of source "osm".
void enable_gate(ServerConfig& c, ServedGate& gate, std::int64_t clock) {
    c.served_gate = &gate;
    c.clock = [clock] { return clock; };
    c.served_inputs = [](const std::string& layer, const TileKey& key, std::vector<RequiredInput>& in,
                         std::vector<std::string>& src) {
        if (layer != kSrcOsmLayer) return false;
        for (const auto& h : halo_keys(key, 1)) in.push_back({"osm", h.packed()});
        src = {"osm"};
        return true;
    };
}

} // namespace

TEST_CASE("acquiring upstream: disabled makes no request, creates nothing, answers 404", "[acquisition][upstream]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(false));
    Server server(r.server_config(up, false));
    REQUIRE(server.add_release(r.release, "snap"));
    const auto res = get(server, r.release.rid, home_tile(1, 0));
    CHECK(res.meta.status == Status::NotFound);
    CHECK(r.script.created == 0);
    CHECK(r.script.acquired == 0);
    CHECK(r.fetcher.calls == 0);
    CHECK(up.wait_idle(std::chrono::milliseconds(50)));
    CHECK_FALSE(up.acquisition_status().enabled);
}

TEST_CASE("acquiring upstream: an enabled upstream with no request makes no request and creates no acquirer", "[acquisition][upstream]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    CHECK(up.wait_idle(std::chrono::milliseconds(50)));
    CHECK(r.script.created == 0);
    CHECK(r.fetcher.calls == 0);
    const auto st = up.acquisition_status();
    CHECK(st.enabled);
    REQUIRE(st.sources.size() == 1);
    CHECK(st.sources[0].phase == "idle");
}

TEST_CASE("acquiring upstream: a missing tile is queued (503 Retry-After), acquired, then served; the server's fetcher is used", "[acquisition][upstream]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    Server server(r.server_config(up, false));
    REQUIRE(server.add_release(r.release, "snap"));
    const TileKey k = home_tile(1, 0);
    const auto first = get(server, r.release.rid, k);
    CHECK(first.meta.status == Status::Unavailable);
    CHECK(first.meta.retry_after_s == 5);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(r.script.created == 1);
    CHECK(r.script.fetcher == &r.fetcher);
    const auto second = get(server, r.release.rid, k);
    REQUIRE(second.meta.status == Status::Ok);
    CHECK(r.script.acquired == 1);
    const auto body = g2m_test::make_body(k.packed(), 200);
    auto parsed = parse_container(second.container);
    REQUIRE(parsed);
    CHECK(std::vector<std::uint8_t>(parsed->body.begin(), parsed->body.end()) == body);
    const auto st = up.acquisition_status();
    REQUIRE(st.sources.size() == 1);
    CHECK(st.sources[0].imported == 1);
    CHECK(st.sources[0].queued == 0);
}

TEST_CASE("acquiring upstream: an offline server never calls it and gives it no fetcher", "[acquisition][upstream][offline]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    Server server(r.server_config(up, true));
    REQUIRE(server.add_release(r.release, "snap"));
    const auto res = get(server, r.release.rid, home_tile(1, 0));
    CHECK(res.meta.status == Status::Unavailable);
    CHECK(res.meta.degraded);
    CHECK(up.wait_idle(std::chrono::milliseconds(50)));
    CHECK(r.script.created == 0);
    CHECK(r.script.acquired == 0);
    CHECK(r.fetcher.calls == 0);
}

TEST_CASE("acquiring upstream: the same key requested twice is acquired once", "[acquisition][upstream]") {
    Rig r;
    std::mutex m;
    std::condition_variable cv;
    bool release_worker = false;
    r.script.on_first_acquire = [&] {
        std::unique_lock lock(m);
        cv.wait(lock, [&] { return release_worker; });
    };
    AcquiringUpstream up(r.upstream_config(true));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    const TileKey k = home_tile(1, 0);
    CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Unavailable);
    // wait until the worker holds the key
    for (int i = 0; i < 400 && r.script.acquired == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    REQUIRE(r.script.acquired == 1);
    for (int i = 0; i < 5; ++i) CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Unavailable);
    {
        std::lock_guard lock(m);
        release_worker = true;
    }
    cv.notify_all();
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(r.script.acquired == 1);
    CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Found);
}

TEST_CASE("acquiring upstream: the queue serves the key nearest an interest point first", "[acquisition][upstream]") {
    Rig r;
    std::mutex m;
    std::condition_variable cv;
    bool release_worker = false;
    r.script.on_first_acquire = [&] {
        std::unique_lock lock(m);
        cv.wait(lock, [&] { return release_worker; });
    };
    AcquiringUpstream up(r.upstream_config(true));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    const TileKey blocker = home_tile(-1, 0), far_key = home_tile(1, 0), near_key = home_tile(3, 0), mid_key = home_tile(2, 0);
    InterestPoint ip;
    ip.zone = near_key.zone;
    ip.easting = (near_key.x + 0.5) * 1024.0;
    ip.northing = (near_key.y + 0.5) * 1024.0;
    up.set_interest_points({ip});
    up.fetch(ctx, kOsmLayer, blocker);
    for (int i = 0; i < 400 && r.script.acquired == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    REQUIRE(r.script.acquired == 1);
    up.fetch(ctx, kOsmLayer, far_key);
    up.fetch(ctx, kOsmLayer, mid_key);
    up.fetch(ctx, kOsmLayer, near_key);
    {
        std::lock_guard lock(m);
        release_worker = true;
    }
    cv.notify_all();
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    std::lock_guard lock(r.script.mu);
    REQUIRE(r.script.order.size() == 4);
    CHECK(r.script.order[0] == blocker.packed());
    CHECK(r.script.order[1] == near_key.packed());
    CHECK(r.script.order[2] == mid_key.packed());
    CHECK(r.script.order[3] == far_key.packed());
}

TEST_CASE("acquiring upstream: a tombstone answers 404 and is final", "[acquisition][upstream]") {
    Rig r;
    const TileKey k = home_tile(1, 0);
    r.script.no_data.insert(k.packed());
    AcquiringUpstream up(r.upstream_config(true));
    Server server(r.server_config(up, false));
    REQUIRE(server.add_release(r.release, "snap"));
    CHECK(get(server, r.release.rid, k).meta.status == Status::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(get(server, r.release.rid, k).meta.status == Status::NotFound);
    CHECK(r.script.acquired == 1);
    CHECK(up.acquisition_status().sources[0].no_data == 1);
}

TEST_CASE("acquiring upstream: a frozen source answers NotFound for keys not acquired before, known keys still serve", "[acquisition][upstream]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    const TileKey known = home_tile(1, 0), fresh = home_tile(2, 0);
    up.fetch(ctx, kOsmLayer, known);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    r.script.frozen = true;
    CHECK(up.fetch(ctx, kOsmLayer, known).kind == UpstreamReply::Kind::Found);
    CHECK(up.fetch(ctx, kOsmLayer, fresh).kind == UpstreamReply::Kind::NotFound);
    CHECK(r.script.acquired == 1);
    const auto st = up.acquisition_status();
    CHECK(st.sources[0].frozen);
    CHECK(st.sources[0].phase == "frozen");
    CHECK(st.sources[0].last_error == "remote changed (scripted)");
}

TEST_CASE("acquiring upstream: a failed acquisition backs off, then is retried", "[acquisition][upstream]") {
    Rig r;
    const TileKey k = home_tile(1, 0);
    r.script.fail_once.insert(k.packed());
    AcquiringUpstream up(r.upstream_config(true));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(r.script.acquired == 1);
    r.clock_now += 10;   // inside the back-off window: no new attempt
    const auto during = up.fetch(ctx, kOsmLayer, k);
    CHECK(during.kind == UpstreamReply::Kind::Unavailable);
    CHECK(during.retry_after_s == 30);
    CHECK(during.message.find("scripted failure") != std::string::npos);
    CHECK(up.wait_idle(std::chrono::milliseconds(100)));
    CHECK(r.script.acquired == 1);
    auto st = up.acquisition_status();
    CHECK(st.sources[0].failed == 1);
    CHECK(st.sources[0].phase == "failed");
    r.clock_now += 100;  // past the back-off: the key is queued again and succeeds
    CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(r.script.acquired == 2);
    CHECK(up.fetch(ctx, kOsmLayer, k).kind == UpstreamReply::Kind::Found);
}

TEST_CASE("acquiring upstream: an acquirer that cannot be created is a failure with its message, not a crash", "[acquisition][upstream]") {
    Rig r;
    r.script.create_error = "index fetch failed";
    AcquiringUpstream up(r.upstream_config(true));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    CHECK(up.fetch(ctx, kOsmLayer, home_tile(1, 0)).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    const auto st = up.acquisition_status();
    CHECK(st.sources[0].failed == 1);
    CHECK(st.sources[0].last_error == "index fetch failed");
}

TEST_CASE("acquiring upstream: the status carries the acquirer's progress while it works", "[acquisition][upstream][status]") {
    Rig r;
    std::mutex m;
    std::condition_variable cv;
    bool release_worker = false;
    r.script.progress.phase = "downloading";
    r.script.progress.detail = "hessen";
    r.script.progress.bytes_done = 210;
    r.script.progress.bytes_total = 348;
    r.script.on_first_acquire = [&] {
        std::unique_lock lock(m);
        cv.wait(lock, [&] { return release_worker; });
    };
    AcquiringUpstream up(r.upstream_config(true));
    ServerConfig sc = r.server_config(up, false);
    sc.acquisition = &up;
    Server server(sc);
    REQUIRE(server.add_release(r.release, "snap"));
    CHECK(get(server, r.release.rid, home_tile(1, 0)).meta.status == Status::Unavailable);
    for (int i = 0; i < 400 && r.script.acquired == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    REQUIRE(r.script.acquired == 1);
    const AcquisitionStatus st = server.acquisition_status();
    CHECK(st.enabled);
    REQUIRE(st.sources.size() == 1);
    CHECK(st.sources[0].source_id == "osm");
    CHECK(st.sources[0].layer == kOsmLayer);
    CHECK(st.sources[0].phase == "downloading");
    CHECK(st.sources[0].detail == "hessen");
    CHECK(st.sources[0].bytes_done == 210);
    CHECK(st.sources[0].bytes_total == 348);
    {
        std::lock_guard lock(m);
        release_worker = true;
    }
    cv.notify_all();
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
}

TEST_CASE("server: without an acquisition status source the status is empty and disabled", "[acquisition][status]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    Server server(r.server_config(up, false));
    const AcquisitionStatus st = server.acquisition_status();
    CHECK_FALSE(st.enabled);
    CHECK(st.sources.empty());
}

TEST_CASE("the served gate: a tile whose halo is not final answers 503 Retry-After and records nothing", "[acquisition][upstream][served]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    ServedGate gate(*r.store, r.world);
    ServerConfig sc = r.server_config(up, false);
    enable_gate(sc, gate, 4242);
    Server server(sc);
    REQUIRE(server.add_release(r.release, "snap"));
    const TileKey k = home_tile(1, 0);
    CHECK(get(server, r.release.rid, k).meta.status == Status::Unavailable);   // being acquired
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    const auto pending = get(server, r.release.rid, k);                          // found, but the halo is not final
    CHECK(pending.meta.status == Status::Unavailable);
    CHECK(pending.meta.retry_after_s == 5);
    CHECK(pending.container.empty());
    auto served = r.store->find_served(r.world, kOsmLayer, k.packed());
    REQUIRE(served.ok());
    CHECK_FALSE(served->has_value());
    // the eight neighbours become final (tombstones: definitely no data)
    for (const auto& h : halo_keys(k, 1)) {
        if (h == k) continue;
        LedgerRequest req;
        req.source_id = "osm";
        req.raw_key = h.packed();
        req.pin_id = r.script.pin_id;
        req.kind = AcquisitionKind::Tombstone;
        req.reason = "ocean";
        req.created_at = 5;
        REQUIRE(r.store->append_ledger(req, {}).ok());
    }
    const auto ok = get(server, r.release.rid, k);
    REQUIRE(ok.meta.status == Status::Ok);
    served = r.store->find_served(r.world, kOsmLayer, k.packed());
    REQUIRE(served.ok());
    REQUIRE(served->has_value());
    CHECK((*served)->etag == *ok.meta.etag);
    CHECK((*served)->first_served_at == 4242);
    CHECK((*served)->sources == std::vector<std::string>{"osm"});
    const auto again = get(server, r.release.rid, k);   // the same bytes, recorded once
    CHECK(again.meta.status == Status::Ok);
    CHECK(again.container == ok.container);
}

TEST_CASE("the served gate: a key already served with other bytes is refused (500), never changed", "[acquisition][upstream][served]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    ServedGate gate(*r.store, r.world);
    ServerConfig sc = r.server_config(up, false);
    enable_gate(sc, gate, 1);
    Server server(sc);
    REQUIRE(server.add_release(r.release, "snap"));
    const TileKey k = home_tile(1, 0);
    for (const auto& h : halo_keys(k, 1)) {
        LedgerRequest req;
        req.source_id = "osm";
        req.raw_key = h.packed();
        req.pin_id = r.script.pin_id;
        req.kind = AcquisitionKind::Tombstone;
        req.reason = "ocean";
        req.created_at = 5;
        if (h == k) { r.script.no_data.clear(); continue; }
        REQUIRE(r.store->append_ledger(req, {}).ok());
    }
    const std::string src[] = {"osm"};
    REQUIRE(r.store->record_served(r.world, kOsmLayer, k.packed(), hash_str("other bytes"), src, 1).ok());
    CHECK(get(server, r.release.rid, k).meta.status == Status::Unavailable);   // acquiring the tile itself
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    const auto refused = get(server, r.release.rid, k);
    CHECK(refused.meta.status == Status::Internal);
    CHECK(refused.container.empty());
    const auto still = r.store->find_served(r.world, kOsmLayer, k.packed());
    REQUIRE(still.ok());
    CHECK((*still)->etag == hash_str("other bytes"));
}

TEST_CASE("the served gate: a pack answers 503 for a gated tile that is not final", "[acquisition][upstream][served]") {
    Rig r;
    AcquiringUpstream up(r.upstream_config(true));
    ServedGate gate(*r.store, r.world);
    ServerConfig sc = r.server_config(up, false);
    enable_gate(sc, gate, 1);
    Server server(sc);
    REQUIRE(server.add_release(r.release, "snap"));
    const TileKey k = home_tile(1, 0);
    for (int dx = -1; dx <= 3; ++dx) get(server, r.release.rid, home_tile(dx, 0));   // queue every covered tile
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    const auto h = server.hashes(HashesRequest{r.release.rid, kOsmLayer, pack_of(k)});
    CHECK(h.meta.status == Status::Unavailable);
    CHECK(h.meta.retry_after_s >= 1);
}

namespace {
// A scripted fallback acquirer: counts its calls and acquires nothing.
class FakeFallback final : public IRawAcquirer {
public:
    explicit FakeFallback(std::atomic<int>& acquired) : acquired_(acquired) {}
    Result<RawOutcome> acquire(const TileKey&, std::int64_t) override {
        ++acquired_;
        return RawOutcome::NoData;
    }
    bool frozen() const override { return false; }
    std::string frozen_reason() const override { return {}; }
    RawProgress progress() const override { return {}; }
private:
    std::atomic<int>& acquired_;
};

const std::string kFallbackLayer = "g2m.src.elev.glo30";

AcquiringUpstreamConfig with_fallback(Rig& r, std::atomic<int>& created, std::atomic<int>& acquired) {
    auto c = r.upstream_config(true);
    AcquiringSource s;
    s.source_id = "glo";
    s.layer = kFallbackLayer;
    s.scope = kScope;
    s.fallback_for = "osm";   // the scripted primary
    s.create = [&](IFetcher&, std::int64_t) -> Result<std::unique_ptr<IRawAcquirer>> {
        ++created;
        return std::unique_ptr<IRawAcquirer>(std::make_unique<FakeFallback>(acquired));
    };
    c.sources.push_back(std::move(s));
    return c;
}
} // namespace

TEST_CASE("fallback source: queued only where the primary has a tombstone (or is frozen), never where it has data or has not answered", "[acquisition][upstream][fallback]") {
    Rig r;
    std::atomic<int> created{0}, acquired{0};
    AcquiringUpstream up(with_fallback(r, created, acquired));
    UpstreamContext ctx;
    ctx.fetcher = &r.fetcher;
    const TileKey undecided = home_tile(1, 0), served = home_tile(2, 0), none = home_tile(3, 0), frozen_key = home_tile(4, 0);

    // The primary has not answered: Unavailable, nothing created, nothing acquired.
    const auto a = up.fetch(ctx, kFallbackLayer, undecided);
    CHECK(a.kind == UpstreamReply::Kind::Unavailable);
    CHECK(up.wait_idle(std::chrono::milliseconds(50)));
    CHECK(created == 0);

    // The primary has data for the key: NotFound, never acquired.
    {
        const std::string tag = "primary data";
        const std::vector<std::uint8_t> blob(tag.begin(), tag.end());
        auto h = r.store->put_origin(blob, 1);
        REQUIRE(h.ok());
        LedgerRequest req;
        req.source_id = "osm";
        req.raw_key = served.packed();
        req.pin_id = r.script.pin_id;
        req.created_at = 1;
        const OriginHash hs[] = {*h};
        REQUIRE(r.store->append_ledger(req, hs).ok());
    }
    CHECK(up.fetch(ctx, kFallbackLayer, served).kind == UpstreamReply::Kind::NotFound);
    CHECK(up.wait_idle(std::chrono::milliseconds(50)));
    CHECK(created == 0);

    // A tombstone: the fallback is queued and runs.
    {
        LedgerRequest req;
        req.source_id = "osm";
        req.raw_key = none.packed();
        req.pin_id = r.script.pin_id;
        req.kind = AcquisitionKind::Tombstone;
        req.reason = "ocean";
        req.created_at = 1;
        REQUIRE(r.store->append_ledger(req, {}).ok());
    }
    CHECK(up.fetch(ctx, kFallbackLayer, none).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(created == 1);
    CHECK(acquired == 1);

    // A frozen primary without a row for the key: the fallback applies.
    REQUIRE(r.store->record_source_event("osm", 0, "frozen", "{}", 2).ok());
    CHECK(up.fetch(ctx, kFallbackLayer, frozen_key).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(10)));
    CHECK(acquired == 2);
    // ...but still not where the primary has data.
    CHECK(up.fetch(ctx, kFallbackLayer, served).kind == UpstreamReply::Kind::NotFound);
    CHECK(acquired == 2);
}

// ---- batched tile fetch (docs/pipeline/acquisition.md "Batched fetch") ----
// Sabotages (recorded): run_tile_batch stopping at the first non-Data item fails "mixed batch"; the ServedGate skipped inside
// the batch is impossible by construction (it only calls the single path), see the batch tests in tests/http.

namespace {

struct BatchRig {
    Rig r;
    std::unique_ptr<AcquiringUpstream> up;
    std::unique_ptr<ServedGate> gate;
    std::unique_ptr<Server> server;
    TileKey served_key = home_tile(1, 0);       // its halo is final: served
    TileKey ring_key = home_tile(3, 0);         // found, but its halo is not final: pending
    TileKey tomb_key = home_tile(-1, 0);        // a tombstone: no data
    TileKey outside_key = home_tile(40, 40);    // outside the release's coverage

    BatchRig() {
        r.script.no_data.insert(tomb_key.packed());
        up = std::make_unique<AcquiringUpstream>(r.upstream_config(true));
        gate = std::make_unique<ServedGate>(*r.store, r.world);
        ServerConfig sc = r.server_config(*up, false);
        enable_gate(sc, *gate, 777);
        server = std::make_unique<Server>(sc);
        REQUIRE(server->add_release(r.release, "snap"));
        for (const TileKey& k : {served_key, ring_key, tomb_key}) get(*server, r.release.rid, k);   // queue them
        REQUIRE(up->wait_idle(std::chrono::seconds(10)));
        for (const auto& h : halo_keys(served_key, 1)) {
            if (h == served_key) continue;
            LedgerRequest req;
            req.source_id = "osm";
            req.raw_key = h.packed();
            req.pin_id = r.script.pin_id;
            req.kind = AcquisitionKind::Tombstone;
            req.reason = "ocean";
            req.created_at = 5;
            REQUIRE(r.store->append_ledger(req, {}).ok());
        }
    }
    std::vector<BatchItem> items() const {
        return {BatchItem{kOsmLayer, served_key, std::nullopt}, BatchItem{kOsmLayer, ring_key, std::nullopt},
                BatchItem{kOsmLayer, tomb_key, std::nullopt},   BatchItem{kOsmLayer, outside_key, std::nullopt},
                BatchItem{kOsmLayer, served_key, std::nullopt}};
    }
    // The ledger without the world id: what two rigs must agree on.
    std::vector<std::string> ledger() {
        auto all = r.store->list_served(r.world);
        REQUIRE(all.ok());
        std::vector<std::string> out;
        for (const auto& rec : *all) {
            std::string line = rec.layer + "/" + std::to_string(rec.key) + "/" + to_hex(std::span<const std::uint8_t>(rec.etag.data(), rec.etag.size())) + "/" +
                               std::to_string(rec.first_served_at);
            for (const auto& src : rec.sources) line += "/" + src;
            out.push_back(line);
        }
        return out;
    }
};

} // namespace

TEST_CASE("batch: a gated batch equals N single calls: bodies, ETags, ledger rows; a pending ring does not fail the others", "[acquisition][batch][served]") {
    BatchRig singles, batched;
    const auto items = singles.items();
    std::vector<TileResponse> one;
    for (const auto& it : items) one.push_back(singles.server->tile(TileRequest{singles.r.release.rid, it.layer, it.key, it.if_none_match}));

    InProcessTransport transport(*batched.server);
    const auto res = run_tile_batch(transport, BatchRequest{batched.r.release.rid, batched.items()}, 64);
    REQUIRE(res.ok());
    REQUIRE(res->size() == items.size());
    std::map<BatchState, int> states;
    for (std::size_t i = 0; i < items.size(); ++i) {
        INFO("item " << i);
        const BatchResult& b = (*res)[i];
        states[b.state]++;
        CHECK(b.state == batch_state_of(one[i].meta.status));
        CHECK(b.meta.etag == one[i].meta.etag);
        CHECK(b.meta.retry_after_s == one[i].meta.retry_after_s);
        CHECK(b.container == one[i].container);
    }
    CHECK((*res)[0].state == BatchState::Data);         // served
    CHECK((*res)[1].state == BatchState::Pending);      // the ring is not final: 503, nothing recorded
    CHECK((*res)[1].meta.retry_after_s == 5);
    CHECK((*res)[2].state == BatchState::Tombstone);
    CHECK((*res)[3].state == BatchState::Tombstone);
    CHECK((*res)[4].container == (*res)[0].container);  // the duplicate
    CHECK(states[BatchState::Data] == 2);
    // the served ledger is the singles' ledger: exactly the one served tile, once
    CHECK(batched.ledger() == singles.ledger());
    CHECK(batched.ledger().size() == 1);
    CHECK(batched.r.script.acquired == singles.r.script.acquired);
}

TEST_CASE("batch: concurrent batches (1 vs N workers) leave the same ledger and answers", "[acquisition][batch][served][determinism]") {
    BatchRig one_worker, many;
    InProcessTransport t1(*one_worker.server), tn(*many.server);
    const BatchRequest req1{one_worker.r.release.rid, one_worker.items()};
    const auto ref = run_tile_batch(t1, req1, 64);
    REQUIRE(ref.ok());

    const BatchRequest reqn{many.r.release.rid, many.items()};
    std::vector<std::thread> pool;
    std::vector<std::vector<BatchResult>> got(8);
    std::atomic<int> bad{0};
    for (std::size_t w = 0; w < got.size(); ++w)
        pool.emplace_back([&, w] {
            for (int round = 0; round < 5; ++round) {
                auto r = run_tile_batch(tn, reqn, 64);
                if (!r.ok()) { ++bad; return; }
                got[w] = std::move(*r);
            }
        });
    for (auto& t : pool) t.join();
    CHECK(bad == 0);
    for (const auto& g : got) {
        REQUIRE(g.size() == ref->size());
        for (std::size_t i = 0; i < g.size(); ++i) {
            CHECK(g[i].state == (*ref)[i].state);
            CHECK(g[i].container == (*ref)[i].container);
            CHECK(g[i].meta.etag == (*ref)[i].meta.etag);
        }
    }
    CHECK(many.ledger() == one_worker.ledger());
}
