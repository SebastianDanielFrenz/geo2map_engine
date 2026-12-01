// tests/unit/test_carry.cpp - g2m::import::carry_layers / check_store (docs/pipeline/terrain.md "Carrying rows
// across a release id change"). The proof: bake terrain.height under release R1, switch the opt-in roads graph layer
// on (a release id change that leaves the elevation layers' version and config alone), carry R1 -> R2 into a copy
// of the store, bake R2 fresh into an empty store, and require the carried rows' containers to equal the fresh ones
// byte for byte. Sabotage tests: a changed raw input body or a changed config hash must make the carry skip.

#include "g2m/core/hash.h"
#include "g2m/core/tile_key.h"
#include "g2m/decode/dgm1.h"
#include "g2m/import/bake.h"
#include "g2m/import/carry.h"
#include "g2m/import/dem.h"
#include "g2m/import/region_resolve.h"
#include "g2m/import/sink.h"
#include "g2m/server/tile_store.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

using namespace g2m;
using namespace g2m::import;
namespace dgm1 = g2m::decode::dgm1;

namespace {

std::string fixtures_dir() { return std::string(G2M_SOURCE_DIR) + "/testdata/fixtures"; }

// Same collision-avoidance TempDir shape as test_import_e2e.cpp/
// test_derive_terrain.cpp's own (each duplicated privately - see those
// files' own comments for why this isn't a shared header).
class TempDir {
public:
    explicit TempDir(const std::string& tag) {
        static std::atomic<std::uint64_t> counter{0};
        const auto now = static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
        path_ = std::filesystem::temp_directory_path() /
                ("g2m_test_" + tag + "_" + std::to_string(now) + "_" + std::to_string(counter.fetch_add(1)));
        std::filesystem::create_directories(path_);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

Result<ResolvedRegion> resolve_fixture_region() {
    const std::string pbf_path = fixtures_dir() + "/osm/frankfurt_hoechst.osm.pbf";
    RegionSpec spec;
    spec.name = "g22_bake";
    spec.scheme = "utm32n";
    spec.halo_m = 0;
    UtmBboxPart bbox;
    bbox.west = 474000;
    bbox.south = 5560000;
    bbox.east = 476000;
    bbox.north = 5561000;
    spec.parts.push_back(bbox);
    return resolve_region(spec, pbf_path);
}


std::unique_ptr<TileStore> open_store_in(const std::filesystem::path& dir, const std::string& name = "tiles") {
    std::filesystem::create_directories(dir);
    TileStoreConfig c;
    c.dir = dir;
    c.name = name;
    Result<std::unique_ptr<TileStore>> s = TileStore::open(c);
    REQUIRE(s.ok());
    return std::move(*s);
}

const std::vector<std::string> kR1Layers = {"g2m.terrain.height"};
const std::vector<std::string> kR2Layers = {"g2m.terrain.height", "g2m.roads.graph"};
const std::vector<std::string> kCarried = {"g2m.elev.base", "g2m.terrain.height"};

struct World {
    TempDir dir{"carry"};
    std::unique_ptr<TileStore> sources;
    std::filesystem::path old_dir, carry_dir, fresh_dir;
    std::unique_ptr<TileStore> old_store;
    std::string scope = "g22_carry_fixture";
    std::string r1, r2;

    World() {
        sources = open_store_in(dir.path() / "sources");
        Result<ResolvedRegion> region = resolve_fixture_region();
        REQUIRE(region.ok());
        Result<dgm1::Catalog> catalog = dgm1::Catalog::open({fixtures_dir() + "/dgm1/PKT_fixture.zip"});
        REQUIRE(catalog.ok());
        StoreSink sink(*sources, scope, /*pin=*/true);
        REQUIRE(import_dem(*region, *catalog, sink, scope, DemImportOptions{}).ok());
        old_dir = dir.path() / "old";
        old_store = open_store_in(old_dir);
        BakeOptions o;
        o.layers = kR1Layers;
        o.min_level = 0;
        o.max_level = 6;
        Result<BakeReport> rep = bake(*sources, *old_store, scope, o);
        REQUIRE(rep.ok());
        r1 = rep->release_id_hex;
        Result<ReleaseManifest> m2 = detail::target_manifest(*sources, scope, kR2Layers, true);
        REQUIRE(m2.ok());
        r2 = to_hex(m2->rid);
        REQUIRE(r1 != r2);
        old_store.reset(); // closed: the carry copy below is a plain file copy
        carry_dir = dir.path() / "carry";
        std::filesystem::copy(old_dir, carry_dir, std::filesystem::copy_options::recursive);
    }

    CarryOptions options(bool dry_run) const {
        CarryOptions c;
        c.release_layers = kR2Layers;
        c.dry_run = dry_run;
        return c;
    }
};

std::uint64_t rows_of(TileStore& s, const std::string& scope) {
    auto idx = s.index(scope);
    REQUIRE(idx.ok());
    return idx->size();
}

} // namespace

TEST_CASE("carry: bake writes the release manifest next to the derived store", "[import][carry]") {
    World w;
    auto m = read_release_manifest_file(w.old_dir, w.r1);
    REQUIRE(m.ok());
    CHECK(to_hex(m->rid) == w.r1);
    CHECK(m->find_layer("g2m.terrain.height") != nullptr);
    CHECK_FALSE(read_release_manifest_file(w.old_dir, w.r2).ok());
}

TEST_CASE("carry: a dry run reports and writes nothing", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    const std::uint64_t before = rows_of(*carry, w.r1);
    REQUIRE(before > 0);
    auto rep = carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(true));
    REQUIRE(rep.ok());
    CHECK(rep->dry_run);
    CHECK(rep->old_rid_hex == w.r1);
    CHECK(rep->new_rid_hex == w.r2);
    REQUIRE(rep->layers.size() == 2);
    for (const auto& l : rep->layers) {
        CAPTURE(l.layer);
        CHECK(l.layer_skipped.empty());
        CHECK(l.carried == l.rows_old);
        CHECK(l.skipped.empty());
    }
    CHECK(rows_of(*carry, w.r2) == 0);
    CHECK(rows_of(*carry, w.r1) == before);
    CHECK_FALSE(read_release_manifest_file(w.carry_dir, w.r2).ok());
}

TEST_CASE("carry: carried rows equal a fresh derivation byte for byte", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    auto rep = carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(false));
    REQUIRE(rep.ok());
    CHECK(rep->applied > 0);
    CHECK(rep->apply_skipped == 0);
    for (const auto& l : rep->layers) CHECK(l.carried == l.rows_old);
    REQUIRE(carry->check_consistency().ok());

    // The old scope is untouched, the new scope holds the carried rows, and the manifest of R2 was stored.
    CHECK(rows_of(*carry, w.r1) > 0);
    CHECK(read_release_manifest_file(w.carry_dir, w.r2).ok());

    auto fresh = open_store_in(w.dir.path() / "fresh");
    BakeOptions o;
    o.layers = kR2Layers;
    o.keep_going = true; // roads.graph has no OSM source in this fixture; only the elevation layers are compared
    Result<BakeReport> frep = bake(*w.sources, *fresh, w.scope, o);
    REQUIRE(frep.ok());
    REQUIRE(frep->release_id_hex == w.r2);

    std::uint64_t compared = 0;
    for (const std::string& layer : kCarried) {
        auto idx = fresh->index(w.r2);
        REQUIRE(idx.ok());
        for (const TileIndexEntry& e : *idx) {
            if (e.layer != layer) continue;
            auto a = carry->get(TileAddress{w.r2, layer, e.key});
            auto b = fresh->get(TileAddress{w.r2, layer, e.key});
            REQUIRE(a.ok());
            REQUIRE(b.ok());
            REQUIRE(a->has_value());
            REQUIRE(b->has_value());
            CHECK((*a)->container() == (*b)->container());
            ++compared;
        }
    }
    CHECK(compared > 0);
    // And no extra rows of the carried layers either.
    for (const std::string& layer : kCarried) {
        std::uint64_t n_carry = 0, n_fresh = 0;
        auto ci = carry->index(w.r2);
        auto fi = fresh->index(w.r2);
        REQUIRE(ci.ok());
        REQUIRE(fi.ok());
        for (const auto& e : *ci) n_carry += e.layer == layer;
        for (const auto& e : *fi) n_fresh += e.layer == layer;
        CHECK(n_carry == n_fresh);
    }
}

TEST_CASE("carry: a changed raw input body is skipped, never carried", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());

    // Tamper with one raw elevation tile of the source snapshot (a different body hash).
    auto idx = w.sources->index(w.scope);
    REQUIRE(idx.ok());
    const TileIndexEntry* victim = nullptr;
    for (const TileIndexEntry& e : *idx)
        if (e.layer == "g2m.src.elev.dgm1") { victim = &e; break; }
    REQUIRE(victim != nullptr);
    auto stored = w.sources->get(TileAddress{w.scope, victim->layer, victim->key});
    REQUIRE(stored.ok());
    REQUIRE(stored->has_value());
    std::vector<std::uint8_t> body = (*stored)->body;
    body.push_back(0);
    REQUIRE(w.sources->put(TileAddress{w.scope, victim->layer, victim->key}, (*stored)->header, body, true).ok());

    auto rep = carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(false));
    REQUIRE(rep.ok());
    std::uint64_t skipped_total = 0;
    for (const auto& l : rep->layers) {
        for (const auto& [reason, n] : l.skipped) skipped_total += n;
        CHECK(l.carried + l.already_there + [&] { std::uint64_t n = 0; for (auto& [r, c] : l.skipped) n += c; return n; }() == l.rows_old);
    }
    CHECK(skipped_total > 0);
    const auto& elev = rep->layers[0];
    CHECK(elev.layer == "g2m.elev.base");
    CHECK(elev.skipped.count("input body hashes differ") == 1);
    // The tampered source also moves the release id (the snapshot is part of it): the report names the new scope.
    // The tampered tile's elev.base rows are not in it; every other row was carried.
    std::uint64_t absent = 0;
    auto old_index = carry->index(w.r1);
    REQUIRE(old_index.ok());
    for (const TileIndexEntry& e : *old_index) {
        if (e.layer != "g2m.elev.base") continue;
        auto h = carry->peek_hash(TileAddress{rep->new_rid_hex, e.layer, e.key});
        REQUIRE(h.ok());
        const std::optional<ContentHash>& hv = *h;
        if (!hv.has_value()) ++absent;
    }
    CAPTURE(rep->applied, rep->apply_skipped, elev.rows_old, elev.carried, elev.already_there, elev.skipped.at("input body hashes differ"));
    CHECK(absent == elev.skipped.at("input body hashes differ"));
    CHECK(elev.carried > 0);
    // A skipped L0 leaves its pyramid ancestors unverifiable: they are skipped too (input unknown), not guessed.
    CHECK(rep->layers[1].skipped.size() >= 1);
}

TEST_CASE("carry: a changed config hash skips the whole layer", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    ReleaseManifest altered = *old_manifest;
    for (ReleaseLayer& l : altered.layers)
        if (l.desc.id.name == "g2m.terrain.height") l.config_hash[0] ^= 0xff;
    auto rep = carry_layers(*w.sources, *carry, w.scope, altered, w.options(false));
    REQUIRE(rep.ok());
    REQUIRE(rep->layers.size() == 2);
    CHECK(rep->layers[0].layer_skipped.empty());
    CHECK(rep->layers[1].layer == "g2m.terrain.height");
    CHECK(rep->layers[1].layer_skipped == "config hash differs");
    auto new_index = carry->index(w.r2);
    REQUIRE(new_index.ok());
    for (const TileIndexEntry& e : *new_index) CHECK(e.layer == "g2m.elev.base");
}

TEST_CASE("carry: a layer that is not carry-eligible is reported skipped", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    CarryOptions o = w.options(true);
    o.carry_layers = {"g2m.roads.geom"};
    auto rep = carry_layers(*w.sources, *carry, w.scope, *old_manifest, o);
    REQUIRE(rep.ok());
    REQUIRE(rep->layers.size() == 1);
    CHECK_FALSE(rep->layers[0].layer_skipped.empty());
}

TEST_CASE("carry: a second carry finds everything already there", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    REQUIRE(carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(false)).ok());
    auto again = carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(false));
    REQUIRE(again.ok());
    for (const auto& l : again->layers) {
        CHECK(l.carried == 0);
        CHECK(l.already_there == l.rows_old);
    }
    CHECK(again->applied == 0);
    REQUIRE(carry->check_consistency().ok());
}

TEST_CASE("check_store: reports rows missing per layer and level", "[import][carry]") {
    World w;
    auto carry = open_store_in(w.carry_dir);
    auto old_manifest = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(old_manifest.ok());
    auto manifest1 = read_release_manifest_file(w.carry_dir, w.r1);
    REQUIRE(manifest1.ok());
    auto whole = check_store(*carry, *manifest1, kR1Layers, 0, 6);
    REQUIRE(whole.ok());
    CHECK(whole->complete());
    CHECK(whole->levels.size() == 7);
    for (const auto& l : whole->levels) CHECK(l.expected > 0);

    // R2 has nothing yet: every level is missing everything.
    auto m2 = detail::target_manifest(*w.sources, w.scope, kR2Layers, true);
    REQUIRE(m2.ok());
    auto before = check_store(*carry, *m2, kR1Layers, 0, 6);
    REQUIRE(before.ok());
    CHECK_FALSE(before->complete());
    for (const auto& l : before->levels) CHECK(l.present == 0);

    // After the carry the elevation layers are complete; removing one row makes exactly that row missing.
    REQUIRE(carry_layers(*w.sources, *carry, w.scope, *old_manifest, w.options(false)).ok());
    auto after = check_store(*carry, *m2, kCarried, 0, 6);
    REQUIRE(after.ok());
    CHECK(after->complete());
    auto idx = carry->index(w.r2);
    REQUIRE(idx.ok());
    const TileIndexEntry* gone = nullptr;
    for (const auto& e : *idx)
        if (e.layer == "g2m.terrain.height" && e.key.level == 3) { gone = &e; break; }
    REQUIRE(gone != nullptr);
    REQUIRE(carry->remove(TileAddress{w.r2, gone->layer, gone->key}).ok());
    auto holed = check_store(*carry, *m2, kCarried, 0, 6);
    REQUIRE(holed.ok());
    CHECK_FALSE(holed->complete());
    std::uint64_t missing = 0;
    for (const auto& l : holed->levels) {
        missing += l.missing();
        if (l.missing()) { CHECK(l.layer == "g2m.terrain.height"); CHECK(l.level == 3); }
    }
    CHECK(missing == 1);
    // A row outside the coverage (same layer and level, a key the release does not name) is counted as extra and does
    // not fill the hole: the row count is back at what it was, but the tile is still missing.
    {
        TileKey stray = gone->key;
        stray.x += 100000;
        TileHeader sh;
        sh.layer = gone->layer;
        sh.layer_version = 1;
        sh.rid = m2->rid;
        sh.key = stray;
        REQUIRE(carry->put(TileAddress{w.r2, gone->layer, stray}, sh, std::vector<std::uint8_t>{1, 2, 3}).ok());
        auto stray_check = check_store(*carry, *m2, kCarried, 0, 6);
        REQUIRE(stray_check.ok());
        CHECK_FALSE(stray_check->complete());
        std::uint64_t extra = 0;
        for (const auto& l : stray_check->levels) extra += l.extra;
        CHECK(extra == 1);
    }
}
