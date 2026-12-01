// tests/unit/test_store_import.cpp - g2m::import::import_store (docs/pipeline/terrain.md "Importing a finished bake
// from another store"): same-rid merge of one derived store into another, in-sqlite and blob-file bodies.

#include "g2m/core/tile_key.h"
#include "g2m/import/store_import.h"
#include "g2m/layer/release.h"
#include "g2m/server/tile_store.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

using namespace g2m;
using namespace g2m::import;

namespace {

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

ReleaseId make_rid(std::uint8_t v) {
    ReleaseId r{};
    r.fill(v);
    return r;
}

const geo::UtmZone kZone{32, geo::Hemisphere::North};

std::unique_ptr<TileStore> open_store(const std::filesystem::path& dir, bool read_only = false) {
    TileStoreConfig c;
    c.dir = dir;
    c.inline_limit = 64; // bodies above 64 bytes become blob files
    c.read_only = read_only;
    auto s = TileStore::open(c);
    REQUIRE(s);
    return std::move(*s);
}

std::vector<std::uint8_t> body_of(int seed, std::size_t n) {
    std::vector<std::uint8_t> b(n);
    for (std::size_t i = 0; i < n; ++i) b[i] = static_cast<std::uint8_t>(seed * 31 + i * 7);
    return b;
}

struct Row {
    std::string layer;
    int x = 0, y = 0;
    std::size_t n = 0;
    int seed = 0;
};

void put_row(TileStore& s, const ReleaseId& rid, const Row& r, bool pin = false) {
    TileHeader h;
    h.layer = r.layer;
    h.layer_version = 1;
    h.rid = rid;
    h.key = TileKey{kZone, 2, r.x, r.y};
    const auto body = body_of(r.seed, r.n);
    REQUIRE(s.put(TileAddress{to_hex(rid), r.layer, h.key}, h, body, pin));
}

const std::vector<Row> kRows = {
    {"g2m.roads.graph", 1, 1, 40, 1},   // inline
    {"g2m.roads.graph", 2, 1, 5000, 2}, // blob file
    {"g2m.roads.geom", 1, 1, 9000, 3},  // blob file
    {"g2m.roads.geom", 2, 1, 30, 4},    // inline
    {"g2m.roads.geom", 3, 1, 9000, 3},  // same body as (1,1): one shared body, two rows
};

} // namespace

TEST_CASE("import-store: the target equals the source byte for byte, and a re-run changes nothing", "[import][store_import]") {
    TempDir src_dir("simp_src"), dst_dir("simp_dst");
    const ReleaseId rid = make_rid(0x42);
    {
        auto src = open_store(src_dir.path());
        for (const Row& r : kRows) put_row(*src, rid, r, r.x == 2);
    }
    auto src = open_store(src_dir.path(), true);
    auto dst = open_store(dst_dir.path());
    put_row(*dst, rid, {"g2m.roads.graph", 1, 1, 40, 1}); // already there with the same body

    StoreImportOptions opt;
    opt.rid = rid;
    auto rep = import_store(*src, *dst, opt);
    REQUIRE(rep);
    CHECK(rep->rows_seen == kRows.size());
    CHECK(rep->imported == kRows.size() - 1);
    CHECK(rep->already_equal == 1);
    CHECK(rep->conflicts.empty());
    for (const Row& r : kRows) {
        const TileAddress a{to_hex(rid), r.layer, TileKey{kZone, 2, r.x, r.y}};
        auto s = src->get(a);
        auto d = dst->get(a);
        REQUIRE((s && *s && d && *d));
        CHECK((*s)->container() == (*d)->container());
        CHECK(((*s)->pinned == (*d)->pinned || !(*s)->pinned));
    }
    CHECK(dst->check_consistency());
    auto st = dst->stats();
    REQUIRE(st);
    CHECK(st->tiles == kRows.size());
    CHECK(st->bodies == 4); // the two identical 9000-byte bodies are stored once

    auto again = import_store(*src, *dst, opt);
    REQUIRE(again);
    CHECK(again->imported == 0);
    CHECK(again->already_equal == kRows.size());
    CHECK(dst->check_consistency());
}

TEST_CASE("import-store: dry run checks everything and writes nothing", "[import][store_import]") {
    TempDir src_dir("simp_dsrc"), dst_dir("simp_ddst");
    const ReleaseId rid = make_rid(0x43);
    {
        auto src = open_store(src_dir.path());
        for (const Row& r : kRows) put_row(*src, rid, r);
    }
    auto src = open_store(src_dir.path(), true);
    auto dst = open_store(dst_dir.path());
    StoreImportOptions opt;
    opt.rid = rid;
    opt.dry_run = true;
    auto rep = import_store(*src, *dst, opt);
    REQUIRE(rep);
    CHECK(rep->imported == kRows.size());
    auto st = dst->stats();
    REQUIRE(st);
    CHECK(st->tiles == 0);
    CHECK(st->bodies == 0);
}

TEST_CASE("import-store: a tampered body is refused and the target is left as it was", "[import][store_import]") {
    TempDir src_dir("simp_tsrc"), dst_dir("simp_tdst");
    const ReleaseId rid = make_rid(0x44);
    {
        auto src = open_store(src_dir.path());
        for (const Row& r : kRows) put_row(*src, rid, r);
    }
    // Flip one byte of a blob file in the source (same size).
    std::filesystem::path victim;
    for (const auto& e : std::filesystem::recursive_directory_iterator(src_dir.path() / "tiles_blobs"))
        if (e.is_regular_file() && e.file_size() == 5000) victim = e.path();
    REQUIRE(!victim.empty());
    {
        std::fstream f(victim, std::ios::in | std::ios::out | std::ios::binary);
        char c = 0;
        f.seekg(100);
        f.get(c);
        f.seekp(100);
        f.put(static_cast<char>(c ^ 0x5a));
    }
    auto src = open_store(src_dir.path(), true);
    auto dst = open_store(dst_dir.path());
    StoreImportOptions opt;
    opt.rid = rid;
    auto rep = import_store(*src, *dst, opt);
    CHECK(!rep);
    auto st = dst->stats();
    REQUIRE(st);
    CHECK(st->tiles == 0);
    CHECK(st->bodies == 0);
}

TEST_CASE("import-store: a row of another release id is refused", "[import][store_import]") {
    TempDir src_dir("simp_rsrc"), dst_dir("simp_rdst");
    const ReleaseId rid = make_rid(0x45);
    {
        auto src = open_store(src_dir.path());
        for (const Row& r : kRows) put_row(*src, rid, r);
        // A row stored under the scope of `rid` whose header says another release.
        TileHeader h;
        h.layer = "g2m.roads.graph";
        h.layer_version = 1;
        h.rid = make_rid(0x46);
        h.key = TileKey{kZone, 2, 9, 9};
        REQUIRE(src->put(TileAddress{to_hex(rid), h.layer, h.key}, h, body_of(9, 20)));
    }
    auto src = open_store(src_dir.path(), true);
    auto dst = open_store(dst_dir.path());
    StoreImportOptions opt;
    opt.rid = rid;
    auto rep = import_store(*src, *dst, opt);
    REQUIRE(!rep);
    CHECK(rep.error().message.find("release id") != std::string::npos);
    auto st = dst->stats();
    REQUIRE(st);
    CHECK(st->tiles == 0);
}

TEST_CASE("import-store: an address holding another body is a conflict, never overwritten", "[import][store_import]") {
    TempDir src_dir("simp_csrc"), dst_dir("simp_cdst");
    const ReleaseId rid = make_rid(0x47);
    {
        auto src = open_store(src_dir.path());
        for (const Row& r : kRows) put_row(*src, rid, r);
    }
    auto src = open_store(src_dir.path(), true);
    auto dst = open_store(dst_dir.path());
    put_row(*dst, rid, {"g2m.roads.geom", 1, 1, 9000, 77}); // other body at an address of the source
    const TileAddress a{to_hex(rid), "g2m.roads.geom", TileKey{kZone, 2, 1, 1}};
    const auto before = dst->peek_hash(a);
    StoreImportOptions opt;
    opt.rid = rid;
    auto rep = import_store(*src, *dst, opt);
    REQUIRE(rep);
    CHECK(rep->conflicts.size() == 1);
    CHECK(rep->imported == kRows.size() - 1);
    const auto after = dst->peek_hash(a);
    REQUIRE((before && after));
    CHECK(*before == *after);
    CHECK(dst->check_consistency());
}
