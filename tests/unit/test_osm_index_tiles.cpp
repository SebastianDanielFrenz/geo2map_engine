// tests/unit/test_osm_index_tiles.cpp - stage 2 of the OSM index (g2m/import/osm_index_tiles.h): a tile cut from the
// index is byte-identical to clip_osm of the whole extract. Gates (a), (c), (d), (e) of the item 8 ruling on the fixture
// PBFs (the Bremen / Hessen runs are opt-in smokes, tools/acquire_smoke).
//
// Recorded sabotages (verified by hand, each fails the named case):
//   - cell margin 0 instead of 2 (kCellMargin)                             -> "(a) every tile ..." (a way clipping a corner cell is lost)
//   - relation closure upwards skipped (no parents of relations)           -> "(a) every tile ..."
//   - the shadowing check of later extracts removed                        -> "(e) two extracts ..."
//   - relation choice "longer wins" turned into "first wins"               -> "(e) two extracts ..." (when the fixtures differ in a relation)

#include "test_tmp.h"
#include "g2m/core/geo/utm.h"
#include "g2m/core/geom/project.h"
#include "g2m/decode/osm/pbf_reader.h"
#include "g2m/import/osm.h"
#include "g2m/import/osm_index.h"
#include "g2m/import/osm_index_tiles.h"
#include "g2m/layer/osm_clip.h"
#include "g2m/layer/src_osm.h"
#include "g2m/layer/tile_container.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <map>
#include <random>
#include <set>

using namespace g2m;
using namespace g2m::import;
namespace fs = std::filesystem;

namespace {

std::string fixture(const char* name) { return std::string(G2M_SOURCE_DIR) + "/testdata/fixtures/osm/" + name; }

fs::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_osmtile_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    fs::remove_all(p);
    return p;
}

// The whole PBF as one canonical OsmData (complete ways only), the S_full oracle.
class Full final : public decode::osm::PbfHandler {
public:
    void on_node(const decode::osm::OsmNode& n) override {
        nodes.insert(n.id);
        b.add_node(n.id, n.lat_1e7, n.lon_1e7, tags(n.tags));
    }
    void on_way(const decode::osm::OsmWay& w) override {
        if (w.node_refs.empty()) return;
        for (const auto r : w.node_refs)
            if (!nodes.count(r)) return;
        b.add_way(w.id, w.node_refs, tags(w.tags));
    }
    void on_relation(const decode::osm::OsmRelation& r) override {
        std::vector<osm::OsmBuilder::MemberIn> ms;
        for (const auto& m : r.members) ms.push_back({static_cast<osm::MemberType>(static_cast<int>(m.type)), m.ref, m.role});
        b.add_relation(r.id, std::move(ms), tags(r.tags));
    }
    osm::OsmBuilder b;
    std::set<std::int64_t> nodes;

private:
    static osm::OsmBuilder::TagList tags(const std::vector<decode::osm::Tag>& t) {
        osm::OsmBuilder::TagList l;
        for (const auto& x : t) l.emplace_back(x.key, x.value);
        return l;
    }
};

osm::OsmData whole(const std::string& pbf) {
    Full f;
    decode::osm::read_pbf(pbf, f);
    auto d = f.b.build();
    REQUIRE(d.ok());
    return std::move(*d);
}

// Level-2 keys of zone 32N covering `d` plus a ring of `ring` tiles.
std::vector<TileKey> keys_covering(const osm::OsmData& d, int ring) {
    const geo::UtmZone zone{32, geo::Hemisphere::North};
    const geo::Utm utm(geo::kGRS80);
    std::set<std::pair<std::int32_t, std::int32_t>> xy;
    for (const auto& n : d.nodes) {
        const auto p = geom::project_e7_to_mm(utm, zone, n.lat, n.lon);
        if (!p) continue;
        const auto k = tile_key_at(zone, 2, static_cast<double>(p->x) / 1000.0, static_cast<double>(p->y) / 1000.0);
        if (k) xy.insert({k->x, k->y});
    }
    std::set<std::pair<std::int32_t, std::int32_t>> all;
    for (const auto& [x, y] : xy)
        for (int dx = -ring; dx <= ring; ++dx)
            for (int dy = -ring; dy <= ring; ++dy) all.insert({x + dx, y + dy});
    // Every tile of a small fixture would cost minutes of oracle clips: keep a deterministic sample of at most ~24.
    std::vector<TileKey> keys;
    const std::size_t stride = std::max<std::size_t>(1, all.size() / 24);
    std::size_t i = 0;
    for (const auto& [x, y] : all)
        if (i++ % stride == 0) keys.push_back(TileKey{zone, 2, x, y});
    return keys;
}

std::vector<std::uint8_t> encoded(const OsmTile& t) {
    auto body = encode_src_osm(t);
    REQUIRE(body.ok());
    auto enc = encode_body(*body);
    REQUIRE(enc.ok());
    return *enc;
}

struct Built {
    std::shared_ptr<const OsmIndex> index;
    fs::path dir;
};
Built build(const std::string& pbf, const char* name, const OsmIndexOptions& opt = {}) {
    Built b;
    b.dir = fresh_dir(name);
    const auto r = build_osm_index(pbf, b.dir, opt);
    INFO((r.ok() ? std::string() : r.error().message));
    REQUIRE(r.ok());
    auto o = OsmIndex::open(b.dir, true);
    REQUIRE(o.ok());
    b.index = *o;
    return b;
}

} // namespace

TEST_CASE("osm index tiles: (a) every tile equals clip_osm of the whole extract, byte for byte", "[import][osm][index][tiles]") {
    for (const char* name : {"frankfurt_hoechst.osm.pbf", "hoechst_a66.osm.pbf"}) {
        const std::string pbf = fixture(name);
        const osm::OsmData full = whole(pbf);
        const auto keys = keys_covering(full, 0);
        REQUIRE(keys.size() > 4);
        const Built b = build(pbf, "a");
        auto reader = std::make_unique<OsmIndexReader>(b.index, 1 << 20);
        OsmIndexReader* rp = reader.get();
        std::size_t nonempty = 0;
        for (const TileKey& key : keys) {
            const auto want = clip_osm(full, key);
            REQUIRE(want.ok());
            const auto got = osm_index_clip(std::span<OsmIndexReader* const>(&rp, 1), key);
            INFO((got.ok() ? std::string() : got.error().message));
            REQUIRE(got.ok());
            const bool empty = want->data.nodes.empty() && want->data.ways.empty() && want->data.relations.empty();
            CHECK(got->data.nodes.empty() == want->data.nodes.empty());
            if (!empty) {
                ++nonempty;
                CHECK(encoded(*got) == encoded(*want));
            }
        }
        CHECK(nonempty > 3);
        reader.reset();
        fs::remove_all(b.dir);
    }
}

TEST_CASE("osm index tiles: (c) any worker count and any build order give the same tiles", "[import][osm][index][tiles]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const osm::OsmData full = whole(pbf);
    std::vector<TileKey> keys = keys_covering(full, 0);
    const Built small = build(pbf, "c1");
    OsmIndexOptions tiny;
    tiny.sort_chunk_bytes = 300 * 1024;
    tiny.spill_buffer_bytes = 4096;
    const Built other = build(pbf, "c2", tiny);
    const std::shared_ptr<const OsmIndex> idx1[] = {small.index};
    const std::shared_ptr<const OsmIndex> idx2[] = {other.index};

    const auto run = [&](std::span<const std::shared_ptr<const OsmIndex>> ix, std::vector<TileKey> order, unsigned jobs) {
        MemorySink sink;
        OsmIndexImportOptions o;
        o.jobs = jobs;
        o.node_cache_bytes = 1 << 20;
        const auto r = import_osm_from_index(ix, order, sink, o);
        INFO((r.ok() ? std::string() : r.error().message));
        REQUIRE(r.ok());
        std::map<std::uint64_t, std::string> ledger;   // key -> body hash
        for (const auto& [k, e] : sink.entries()) ledger[k.second.packed()] = std::string(e.body.begin(), e.body.end());
        return ledger;
    };
    const auto base = run(idx1, keys, 1);
    REQUIRE(base.size() > 3);
    CHECK(run(idx1, keys, 6) == base);
    std::mt19937 rng(7);
    for (int i = 0; i < 3; ++i) {
        std::shuffle(keys.begin(), keys.end(), rng);
        CHECK(run(idx1, keys, 1 + i * 2) == base);
    }
    // an index built with other chunk sizes holds the same bytes, hence the same tiles
    CHECK(run(idx2, keys, 3) == base);
    // (d) delete and rebuild the index: identical tiles
    fs::remove_all(small.dir);
    const Built rebuilt = build(pbf, "c3");
    const std::shared_ptr<const OsmIndex> idx3[] = {rebuilt.index};
    CHECK(run(idx3, keys, 2) == base);
    for (const auto& d : {other.dir, rebuilt.dir}) fs::remove_all(d);
}

TEST_CASE("osm index tiles: (e) two extracts equal merge-then-clip", "[import][osm][index][tiles]") {
    const std::string pa = fixture("frankfurt_hoechst.osm.pbf"), pb = fixture("hoechst_a66.osm.pbf");
    const osm::OsmData fa = whole(pa), fb = whole(pb);
    OsmMergeReport mr;
    for (const bool a_first : {true, false}) {
        auto merged = a_first ? merge_osm_data(fa, fb, &mr) : merge_osm_data(fb, fa, &mr);
        REQUIRE(merged.ok());
        CHECK(mr.nodes_both > 0);   // the two fixtures overlap: the merge is exercised
        const Built ba = build(a_first ? pa : pb, "e1"), bb = build(a_first ? pb : pa, "e2");
        auto r1 = std::make_unique<OsmIndexReader>(ba.index, 1 << 20);
        auto r2 = std::make_unique<OsmIndexReader>(bb.index, 1 << 20);
        OsmIndexReader* both[] = {r1.get(), r2.get()};
        const auto keys = keys_covering(*merged, 0);
        std::size_t nonempty = 0;
        for (const TileKey& key : keys) {
            const auto want = clip_osm(*merged, key);
            REQUIRE(want.ok());
            const auto got = osm_index_clip(both, key);
            INFO((got.ok() ? std::string() : got.error().message));
            REQUIRE(got.ok());
            const bool empty = want->data.nodes.empty() && want->data.ways.empty() && want->data.relations.empty();
            CHECK(got->data.nodes.empty() == want->data.nodes.empty());
            if (!empty) {
                ++nonempty;
                CHECK(encoded(*got) == encoded(*want));
            }
        }
        CHECK(nonempty > 3);
        r1.reset();
        r2.reset();
        for (const auto& d : {ba.dir, bb.dir}) fs::remove_all(d);
    }
}

TEST_CASE("osm index tiles: (e) the synthetic conflicting pair follows the merge rules in both priority orders", "[import][osm][index][tiles]") {
    const std::string pa = fixture("merge_a.osm.pbf"), pb = fixture("merge_b.osm.pbf");
    const osm::OsmData fa = whole(pa), fb = whole(pb);
    for (const bool a_first : {true, false}) {
        OsmMergeReport mr;
        auto merged = a_first ? merge_osm_data(fa, fb, &mr) : merge_osm_data(fb, fa, &mr);
        REQUIRE(merged.ok());
        CHECK(mr.nodes_conflicting == 2);       // node 100 (position, tags) and 101 (tags) differ
        CHECK(mr.relations_conflicting >= 1);
        const Built b1 = build(a_first ? pa : pb, "s1"), b2 = build(a_first ? pb : pa, "s2");
        auto r1 = std::make_unique<OsmIndexReader>(b1.index, 1 << 20);
        auto r2 = std::make_unique<OsmIndexReader>(b2.index, 1 << 20);
        OsmIndexReader* both[] = {r1.get(), r2.get()};
        const auto keys = keys_covering(*merged, 2);
        std::size_t nonempty = 0;
        for (const TileKey& key : keys) {
            const auto want = clip_osm(*merged, key);
            REQUIRE(want.ok());
            const auto got = osm_index_clip(both, key);
            REQUIRE(got.ok());
            const bool empty = want->data.nodes.empty() && want->data.ways.empty() && want->data.relations.empty();
            CHECK(got->data.nodes.empty() == want->data.nodes.empty());
            if (!empty) {
                ++nonempty;
                CHECK(encoded(*got) == encoded(*want));
            }
        }
        CHECK(nonempty >= 2);
        r1.reset();
        r2.reset();
        for (const auto& d : {b1.dir, b2.dir}) fs::remove_all(d);
    }
}
