// Two releases with different layer sets over the SAME source scope and ONE derived store, served by one process and read
// concurrently (item "map release", first step): the derived store is addressed by (release id, layer, key), so a row written
// for one release must never answer for the other, both manifests stay intact, and a layer one release lacks is NotFound there.
// Covers one Server holding both releases and two Servers (one per release) sharing the one TileStore.

#include "g2m/client/in_process_transport.h"
#include "g2m/server/server.h"

#include "server_test_util.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <thread>

using namespace g2m;
using g2m_test::TempDir;
using g2m_test::home_tile;

namespace {

const std::string kLc(kSrcLandcoverLayer);
const std::string kOsm(kSrcOsmLayer);
const std::string kSum = "test.sum";
const std::string kDiff = "test.diff";

std::unique_ptr<TileStore> open_store(const TempDir& d, const std::string& name) {
    TileStoreConfig c;
    c.dir = d.path();
    c.name = name;
    auto s = TileStore::open(c);
    REQUIRE(s);
    return std::move(*s);
}

void put_raw(TileStore& s, const std::string& scope, const std::string& layer, const TileKey& k) {
    const auto body = g2m_test::make_body(content_hash(std::vector<std::uint8_t>(layer.begin(), layer.end()))[0] * 1000003ull + k.packed(), 200);
    REQUIRE(s.put(TileAddress{scope, layer, k}, g2m_test::make_header(layer, k, body), body));
}

// A pure deriver over the given input layers; counts its calls. `tag` makes the two layers' bytes differ.
class TestDeriver final : public IDeriver {
public:
    TestDeriver(std::string name, std::vector<std::string> inputs, std::uint8_t tag) : tag_(tag) {
        desc_.id = LayerId{std::move(name), 1};
        desc_.kind = LayerKind::Baked;
        desc_.encoding = 0x8001;
        desc_.levels = level_bit(kRawTileLevel);
        desc_.inputs = std::move(inputs);
        std::sort(desc_.inputs.begin(), desc_.inputs.end());
        desc_.content = "test layer";
        config_[0] = tag;
    }
    const LayerDesc& output() const override { return desc_; }
    ContentHash config_hash() const override { return config_; }
    std::vector<InputTileRef> inputs_for(const TileKey& t) const override {
        std::vector<InputTileRef> r;
        for (const std::string& in : desc_.inputs) r.push_back(InputTileRef{in, t});
        return r;
    }
    Result<DeriveResult> derive(const DeriveRequest& req) const override {
        calls++;
        TileBody b;
        b.encoding = desc_.encoding;
        b.encoding_version = 1;
        Section s{1, SectionCodec::Zstd, {}};
        s.data.push_back(tag_);
        for (const InputTile& in : req.inputs)
            if (in.header) s.data.insert(s.data.end(), in.header->body_hash.begin(), in.header->body_hash.end());
        b.sections.push_back(std::move(s));
        auto body = encode_body(b);
        if (!body) return body.error();
        DeriveResult r;
        r.body = std::move(*body);
        return r;
    }
    mutable std::atomic<int> calls{0};

private:
    LayerDesc desc_;
    ContentHash config_{};
    std::uint8_t tag_;
};

struct World {
    TempDir dir{"tworel"};
    std::unique_ptr<TileStore> sources = open_store(dir, "sources");
    std::unique_ptr<TileStore> derived = open_store(dir, "derived");
    TestDeriver sum{kSum, {kLc, kOsm}, 0x11};
    TestDeriver diff{kDiff, {kOsm}, 0x22};
    ReleaseManifest a, b;   // a = {test.sum}, b = {test.sum, test.diff}: same scope, different layer sets

    World() {
        for (int dx = 0; dx < 3; ++dx) put_raw(*sources, "snap1", kLc, home_tile(dx, 0));
        for (int dx = 0; dx < 2; ++dx) put_raw(*sources, "snap1", kOsm, home_tile(dx, 0));
        const auto make = [&](std::vector<const IDeriver*> derivers) {
            LocalReleaseParams p;
            p.source_scope = "snap1";
            p.world_seed = 42;
            p.derivers = std::move(derivers);
            p.sources = {ReleaseSource{"synthetic", "2026-09-25", "none", "test", false}};
            auto m = make_local_release(*sources, p);
            REQUIRE(m);
            return *m;
        };
        a = make({&sum});
        b = make({&sum, &diff});
    }
};

TileResponse get_tile(Server& s, const ReleaseId& rid, const std::string& layer, const TileKey& k) {
    return s.tile(TileRequest{rid, layer, k, std::nullopt});
}

std::vector<std::string> layer_names(const ReleaseManifest& m) {
    std::vector<std::string> n;
    for (const ReleaseLayer& l : m.layers) n.push_back(l.desc.id.name);
    return n;
}

bool has(const std::vector<std::string>& v, const std::string& s) { return std::find(v.begin(), v.end(), s) != v.end(); }

} // namespace

TEST_CASE("two releases (different layer sets, one source scope) share one derived store without cross-talk", "[server][release]") {
    World w;
    REQUIRE(w.a.rid != w.b.rid);
    REQUIRE(has(layer_names(w.a), kSum));
    REQUIRE_FALSE(has(layer_names(w.a), kDiff));
    REQUIRE(has(layer_names(w.b), kSum));
    REQUIRE(has(layer_names(w.b), kDiff));
    const std::string hex_a = to_hex(w.a.rid), hex_b = to_hex(w.b.rid);

    LocalSourceUpstream local(*w.sources);
    ServerConfig c;
    c.derived_store = w.derived.get();
    c.upstreams = {&local};
    c.derivers = {&w.sum, &w.diff};
    Server s(c);
    REQUIRE(s.add_release(w.a, "snap1"));
    REQUIRE(s.add_release(w.b, "snap1"));

    // Cold and concurrent: 4 threads per release hammer the shared layer, the second release's own layer included.
    std::atomic<int> bad{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < 8; ++t) {
        threads.emplace_back([&, t] {
            const ReleaseManifest& mine = (t % 2 == 0) ? w.a : w.b;
            for (int i = 0; i < 40; ++i) {
                const int dx = (i + t) % 3;
                const TileResponse r = get_tile(s, mine.rid, kSum, home_tile(dx, 0));
                if (r.meta.status != Status::Ok) { bad++; continue; }
                auto v = parse_container(r.container);
                if (!v || v->header.rid != mine.rid) bad++;
                if (mine.rid == w.b.rid && dx < 2 && get_tile(s, mine.rid, kDiff, home_tile(dx, 0)).meta.status != Status::Ok) bad++;
                if (mine.rid == w.a.rid && get_tile(s, mine.rid, kDiff, home_tile(dx % 2, 0)).meta.status != Status::NotFound) bad++;   // a lacks the layer
            }
        });
    }
    for (auto& th : threads) th.join();
    CHECK(bad == 0);
    // Each release derived each of its tiles once, and never answered for the other: 3 sum tiles x 2 releases, 2 diff tiles x 1.
    CHECK(w.sum.calls == 6);
    CHECK(w.diff.calls == 2);

    // The store holds the rows under their own release id only.
    for (int dx = 0; dx < 3; ++dx) {
        for (const std::string& hex : {hex_a, hex_b}) {
            auto row = w.derived->get(TileAddress{hex, kSum, home_tile(dx, 0)});
            REQUIRE(row);
            CHECK(*row);
        }
    }
    for (int dx = 0; dx < 2; ++dx) {
        auto in_a = w.derived->get(TileAddress{hex_a, kDiff, home_tile(dx, 0)});
        auto in_b = w.derived->get(TileAddress{hex_b, kDiff, home_tile(dx, 0)});
        REQUIRE(in_a);
        REQUIRE(in_b);
        CHECK_FALSE(*in_a);
        CHECK(*in_b);
    }

    // Manifests are intact and both releases are live.
    const auto ma = s.release_manifest(ReleaseManifestRequest{w.a.rid});
    const auto mb = s.release_manifest(ReleaseManifestRequest{w.b.rid});
    REQUIRE(ma.meta.status == Status::Ok);
    REQUIRE(mb.meta.status == Status::Ok);
    CHECK(ma.manifest == w.a);
    CHECK(mb.manifest == w.b);
    auto live = s.manifest().manifest.live_releases;
    CHECK(live.size() == 2);
    CHECK(std::find(live.begin(), live.end(), w.a.rid) != live.end());
    CHECK(std::find(live.begin(), live.end(), w.b.rid) != live.end());

    // The shared layer's tiles carry their own release id (same body, different header), and the rows read back stay separate.
    const auto ta = parse_container(get_tile(s, w.a.rid, kSum, home_tile(0, 0)).container);
    const auto tb = parse_container(get_tile(s, w.b.rid, kSum, home_tile(0, 0)).container);
    REQUIRE(ta);
    REQUIRE(tb);
    CHECK(ta->header.rid == w.a.rid);
    CHECK(tb->header.rid == w.b.rid);
    CHECK(ta->header.body_hash == tb->header.body_hash);

    // A cache-only server for release A over the same store: A's rows answer, B's layer does not exist for it.
    ServerConfig c2;
    c2.derived_store = w.derived.get();
    c2.policies = {LayerPolicy{kSum, {ResolveStep::Cache}}, LayerPolicy{kDiff, {ResolveStep::Cache}}};
    Server only_a(c2);
    REQUIRE(only_a.add_release(w.a, "snap1"));
    CHECK(get_tile(only_a, w.a.rid, kSum, home_tile(1, 0)).meta.status == Status::Ok);
    CHECK(get_tile(only_a, w.a.rid, kDiff, home_tile(0, 0)).meta.status == Status::NotFound);
    CHECK(only_a.release_manifest(ReleaseManifestRequest{w.b.rid}).meta.status != Status::Ok);   // B is not live there
}

TEST_CASE("two servers, one release each, share one TileStore and read concurrently", "[server][release]") {
    World w;
    LocalSourceUpstream local(*w.sources);
    ServerConfig ca;
    ca.derived_store = w.derived.get();
    ca.upstreams = {&local};
    ca.derivers = {&w.sum};
    ServerConfig cb = ca;
    cb.derivers = {&w.sum, &w.diff};
    Server sa(ca), sb(cb);
    REQUIRE(sa.add_release(w.a, "snap1"));
    REQUIRE(sb.add_release(w.b, "snap1"));
    std::atomic<int> bad{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < 6; ++t) {
        threads.emplace_back([&, t] {
            Server& srv = (t % 2 == 0) ? sa : sb;
            const ReleaseManifest& mine = (t % 2 == 0) ? w.a : w.b;
            for (int i = 0; i < 40; ++i) {
                const TileResponse r = get_tile(srv, mine.rid, kSum, home_tile((i + t) % 3, 0));
                auto v = parse_container(r.container);
                if (r.meta.status != Status::Ok || !v || v->header.rid != mine.rid) bad++;
            }
            if (get_tile(srv, mine.rid, kDiff, home_tile(0, 0)).meta.status != (mine.rid == w.b.rid ? Status::Ok : Status::NotFound)) bad++;
        });
    }
    for (auto& th : threads) th.join();
    CHECK(bad == 0);
    CHECK(sa.release_manifest(ReleaseManifestRequest{w.a.rid}).manifest == w.a);
    CHECK(sb.release_manifest(ReleaseManifestRequest{w.b.rid}).manifest == w.b);
    CHECK(sa.release_manifest(ReleaseManifestRequest{w.b.rid}).meta.status != Status::Ok);
    CHECK(sb.release_manifest(ReleaseManifestRequest{w.a.rid}).meta.status != Status::Ok);
}
