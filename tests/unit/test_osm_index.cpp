// tests/unit/test_osm_index.cpp - the on-disk OSM index (g2m/import/osm_index.h, docs/formats/osm_index.md),
// increments 8.2/8.3: stage 1 nodes, ways, relations and their readers, against the committed fixture PBFs.
//
// Recorded sabotages (verified by hand, each fails the named case):
//   - external_sort without the id tie-break (`less` returning false)       -> "osm index: nodes_by_cell is (cell, id) sorted"
//   - find_node searching the page before the right one                      -> "osm index: find_node finds every node and nothing else"
//     (the tie-break sabotage also fails "the files are the same bytes for any chunk sizes")
//   8.3:
//   - way_cells sampling steps = m instead of 4*m                        -> "way cells: a diagonal segment lists every cell it crosses"
//   - way refs delta not accumulated                                       -> "ways round trip ..."
//   - rel_members duplicate removal dropped                               -> "relations round trip and the reverse member index ..."

#include "test_tmp.h"
#include "g2m/decode/osm/pbf_reader.h"
#include "g2m/import/osm_index.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>

using namespace g2m;
using namespace g2m::import;
namespace fs = std::filesystem;

namespace {

std::string fixture(const char* name) { return std::string(G2M_SOURCE_DIR) + "/testdata/fixtures/osm/" + name; }

fs::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_osmidx_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    fs::remove_all(p);
    return p;
}

std::string slurp(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

struct Truth {
    std::vector<decode::osm::OsmNode> nodes;
};
class Collect final : public decode::osm::PbfHandler {
public:
    explicit Collect(Truth& t) : t_(t) {}
    void on_node(const decode::osm::OsmNode& n) override { t_.nodes.push_back(n); }

private:
    Truth& t_;
};

Truth truth(const std::string& pbf) {
    Truth t;
    Collect c(t);
    decode::osm::read_pbf(pbf, c, nullptr, decode::osm::PbfEntities::Nodes);
    return t;
}

std::shared_ptr<const OsmIndex> build_and_open(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& opt = {}) {
    auto b = build_osm_index(pbf, dir, opt);
    INFO((b.ok() ? std::string() : b.error().message));
    REQUIRE(b.ok());
    auto o = OsmIndex::open(dir, true);
    REQUIRE(o.ok());
    return *o;
}

} // namespace

TEST_CASE("osm index: the cell of a position floors toward minus infinity", "[import][osm][index]") {
    CHECK(osm_index_cell(0, 0) == ((9000u << 16) | 18000u));
    CHECK(osm_index_cell(99999, 99999) == ((9000u << 16) | 18000u));
    CHECK(osm_index_cell(100000, 100000) == ((9001u << 16) | 18001u));
    CHECK(osm_index_cell(-1, -1) == ((8999u << 16) | 17999u));
    CHECK(osm_index_cell(-100000, -100001) == ((8999u << 16) | 17998u));
    CHECK(osm_index_cell(900000000, 1800000000) == ((18000u << 16) | 36000u));
    CHECK(osm_index_cell(-900000000, -1800000000) == 0u);
}

TEST_CASE("osm index: find_node finds every node and nothing else", "[import][osm][index]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const Truth t = truth(pbf);
    REQUIRE(t.nodes.size() > 1000);
    const fs::path dir = fresh_dir("find");
    const auto idx = build_and_open(pbf, dir);
    CHECK(idx->counts().nodes == t.nodes.size());
    auto rdp = std::make_unique<OsmIndexReader>(idx, 64 * 1024);
    auto& rd = *rdp;   // 4 pages: the cache evicts
    for (const auto& n : t.nodes) {
        const auto f = rd.find_node(n.id);
        REQUIRE(f.ok());
        REQUIRE(f->has_value());
        CHECK(**f == OsmIndexNode{n.id, n.lat_1e7, n.lon_1e7});
    }
    for (const std::int64_t id : {std::int64_t{-5}, std::int64_t{0}, t.nodes.front().id - 1, t.nodes.back().id + 1, std::int64_t{1} << 60}) {
        const auto f = rd.find_node(id);
        REQUIRE(f.ok());
        CHECK_FALSE(f->has_value());
    }
    // ids in a gap between two neighbours
    for (std::size_t i = 0; i + 1 < t.nodes.size(); i += 97)
        if (t.nodes[i + 1].id - t.nodes[i].id > 1) {
            const auto f = rd.find_node(t.nodes[i].id + 1);
            REQUIRE(f.ok());
            CHECK_FALSE(f->has_value());
        }
    CHECK(rd.cache_misses() > 0);
    CHECK(rd.cache_hits() > 0);
    rdp.reset();
    fs::remove_all(dir);
}

TEST_CASE("osm index: tags of tagged nodes round trip, untagged nodes have none", "[import][osm][index]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const Truth t = truth(pbf);
    const fs::path dir = fresh_dir("tags");
    const auto idx = build_and_open(pbf, dir);
    std::size_t tagged = 0;
    auto rdp = std::make_unique<OsmIndexReader>(idx, 1 << 20);
    auto& rd = *rdp;
    for (const auto& n : t.nodes) {
        const auto tags = rd.node_tags(n.id);
        REQUIRE(tags.ok());
        REQUIRE(tags->size() == n.tags.size());
        for (std::size_t i = 0; i < n.tags.size(); ++i) {
            CHECK((*tags)[i].first == n.tags[i].key);
            CHECK((*tags)[i].second == n.tags[i].value);
        }
        if (!n.tags.empty()) ++tagged;
    }
    CHECK(tagged > 0);
    CHECK(idx->counts().tagged_nodes == tagged);
    rdp.reset();
    fs::remove_all(dir);
}

TEST_CASE("osm index: nodes_by_cell is (cell, id) sorted and cells.dir lists every cell", "[import][osm][index]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const Truth t = truth(pbf);
    const fs::path dir = fresh_dir("cells");
    OsmIndexOptions opt;
    opt.sort_chunk_bytes = 300 * 1024;   // a few partitions (the densest latitude band holds ~16.7 k records = 268 KB)
    opt.spill_buffer_bytes = 8 * 1024;
    const auto idx = build_and_open(pbf, dir, opt);
    std::map<std::uint32_t, std::vector<std::int64_t>> expect;
    for (const auto& n : t.nodes) expect[osm_index_cell(n.lat_1e7, n.lon_1e7)].push_back(n.id);
    REQUIRE(idx->cells().size() == expect.size());
    auto rdp = std::make_unique<OsmIndexReader>(idx, 1 << 20);
    auto& rd = *rdp;
    std::uint64_t total = 0;
    std::uint64_t first = 0;
    for (const auto& e : idx->cells()) {
        CHECK(e.first == first);   // cells are stored back to back in cell order
        first += e.count;
        std::vector<OsmIndexNode> got;
        REQUIRE(rd.nodes_in_cell(e.cell, got).ok());
        REQUIRE(got.size() == e.count);
        const auto& want = expect[e.cell];
        REQUIRE(got.size() == want.size());
        for (std::size_t i = 0; i < got.size(); ++i) {
            CHECK(got[i].id == want[i]);   // ascending id inside a cell
            CHECK(osm_index_cell(got[i].lat_e7, got[i].lon_e7) == e.cell);
        }
        total += got.size();
    }
    CHECK(total == t.nodes.size());
    std::vector<OsmIndexNode> none;
    REQUIRE(rd.nodes_in_cell(0, none).ok());
    CHECK(none.empty());
    rdp.reset();
    fs::remove_all(dir);
}

TEST_CASE("osm index: the files are the same bytes for any chunk sizes", "[import][osm][index]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const fs::path a = fresh_dir("det_a"), b = fresh_dir("det_b"), c = fresh_dir("det_c");
    OsmIndexOptions small;
    small.sort_chunk_bytes = 300 * 1024;
    small.spill_buffer_bytes = 4 * 1024;
    OsmIndexOptions mid;
    mid.sort_chunk_bytes = 600 * 1024;
    mid.spill_buffer_bytes = 32 * 1024;
    REQUIRE(build_osm_index(pbf, a).ok());
    { const auto r = build_osm_index(pbf, b, small); INFO((r.ok() ? std::string() : r.error().message)); REQUIRE(r.ok()); }
    REQUIRE(build_osm_index(pbf, c, mid).ok());
    for (const char* f : {"index.json", "nodes_by_id.tbl", "nodes_by_cell.tbl", "cells.dir", "tagged_nodes.dir", "tagged_nodes.dat", "ways.dat", "ways.dir", "way_by_cell.tbl", "way_cells.dir", "long_ways.tbl", "rels.dat", "rels.dir", "rel_members.tbl"}) {
        CHECK(slurp(a / f) == slurp(b / f));
        CHECK(slurp(a / f) == slurp(c / f));
    }
    CHECK_FALSE(fs::exists(fs::path(a.string() + ".building")));
    const std::string j = slurp(a / "index.json");
    CHECK(j.find("\"format\": \"g2m.osm_index/1\"") != std::string::npos);
    CHECK(j.find("\"pbf_sha256\": \"") != std::string::npos);
    CHECK(j.find("\"nodes_by_cell.tbl\"") != std::string::npos);
    for (const auto& d : {a, b, c}) fs::remove_all(d);
}

TEST_CASE("osm index: an unsorted PBF is Malformed and leaves nothing behind", "[import][osm][index]") {
    const fs::path dir = fresh_dir("unsorted");
    const auto r = build_osm_index(fixture("unsorted_nodes.osm.pbf"), dir);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::Malformed);
    CHECK_FALSE(fs::exists(dir));
    CHECK_FALSE(fs::exists(fs::path(dir.string() + ".building")));
    const auto missing = build_osm_index(fixture("does_not_exist.osm.pbf"), dir);
    CHECK_FALSE(missing.ok());
    CHECK_FALSE(fs::exists(fs::path(dir.string() + ".building")));
}

TEST_CASE("osm index: a damaged index is rejected, never read partially", "[import][osm][index]") {
    const std::string pbf = fixture("hoechst_a66.osm.pbf");
    const fs::path dir = fresh_dir("damage");
    build_and_open(pbf, dir);
    const auto copy_to = [&](const char* tag) {
        const fs::path d = fresh_dir(tag);
        fs::copy(dir, d, fs::copy_options::recursive);
        return d;
    };
    {   // truncated file
        const fs::path d = copy_to("trunc");
        fs::resize_file(d / "nodes_by_cell.tbl", fs::file_size(d / "nodes_by_cell.tbl") - 16);
        CHECK_FALSE(OsmIndex::open(d).ok());
        fs::remove_all(d);
    }
    {   // missing file
        const fs::path d = copy_to("missing");
        fs::remove(d / "cells.dir");
        CHECK_FALSE(OsmIndex::open(d).ok());
        fs::remove_all(d);
    }
    {   // flipped byte: sizes agree, only the hash notices
        const fs::path d = copy_to("flip");
        std::string s = slurp(d / "nodes_by_id.tbl");
        s[100] = static_cast<char>(s[100] ^ 0x5a);
        std::ofstream(d / "nodes_by_id.tbl", std::ios::binary | std::ios::trunc).write(s.data(), static_cast<std::streamsize>(s.size()));
        CHECK(OsmIndex::open(d, false).ok());
        const auto r = OsmIndex::open(d, true);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::HashMismatch);
        fs::remove_all(d);
    }
    {   // wrong magic
        const fs::path d = copy_to("magic");
        std::string s = slurp(d / "tagged_nodes.dir");
        s[0] = 'X';
        std::ofstream(d / "tagged_nodes.dir", std::ios::binary | std::ios::trunc).write(s.data(), static_cast<std::streamsize>(s.size()));
        const auto r = OsmIndex::open(d, false);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::BadMagic);
        fs::remove_all(d);
    }
    {   // no manifest = an unfinished build
        const fs::path d = copy_to("nomanifest");
        fs::remove(d / "index.json");
        CHECK_FALSE(OsmIndex::open(d).ok());
        fs::remove_all(d);
    }
    fs::remove_all(dir);
}

TEST_CASE("osm index: one latitude band larger than the sort chunk is refused", "[import][osm][index]") {
    OsmIndexOptions opt;
    opt.sort_chunk_bytes = 16;    // one record
    const fs::path dir = fresh_dir("band");
    const auto r = build_osm_index(fixture("hoechst_a66.osm.pbf"), dir, opt);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::LimitExceeded);
    CHECK_FALSE(fs::exists(dir));
}

// ---- 8.3: ways and relations ------------------------------------------------------------------------------------

namespace {

struct FullTruth {
    std::map<std::int64_t, decode::osm::OsmNode> nodes;
    std::vector<decode::osm::OsmWay> ways;
    std::vector<decode::osm::OsmRelation> rels;
};
class CollectAll final : public decode::osm::PbfHandler {
public:
    explicit CollectAll(FullTruth& t) : t_(t) {}
    void on_node(const decode::osm::OsmNode& n) override { t_.nodes[n.id] = n; }
    void on_way(const decode::osm::OsmWay& w) override { t_.ways.push_back(w); }
    void on_relation(const decode::osm::OsmRelation& r) override { t_.rels.push_back(r); }

private:
    FullTruth& t_;
};
FullTruth full_truth(const std::string& pbf) {
    FullTruth t;
    CollectAll c(t);
    decode::osm::read_pbf(pbf, c, nullptr, decode::osm::PbfEntities::All);
    return t;
}
std::vector<OsmIndexNode> points_of(const FullTruth& t, const decode::osm::OsmWay& w) {
    std::vector<OsmIndexNode> pts;
    for (const auto ref : w.node_refs) {
        const auto& n = t.nodes.at(ref);
        pts.push_back({n.id, n.lat_1e7, n.lon_1e7});
    }
    return pts;
}
bool complete(const FullTruth& t, const decode::osm::OsmWay& w) {
    if (w.node_refs.empty()) return false;
    for (const auto ref : w.node_refs)
        if (!t.nodes.count(ref)) return false;
    return true;
}

} // namespace

TEST_CASE("osm index: way cells: a diagonal segment lists every cell it crosses", "[import][osm][index]") {
    std::vector<std::uint32_t> cells;
    bool long_way = true;
    const OsmIndexNode a{1, 50'123'456, 8'765'432};
    osm_index_way_cells(std::span<const OsmIndexNode>(&a, 1), cells, long_way);
    CHECK(cells == std::vector<std::uint32_t>{osm_index_cell(a.lat_e7, a.lon_e7)});
    CHECK_FALSE(long_way);
    const OsmIndexNode p[] = {{1, 0, 0}, {2, 10 * kOsmCellE7 - 1, 7 * kOsmCellE7 + 54321}};
    osm_index_way_cells(p, cells, long_way);
    CHECK_FALSE(long_way);
    CHECK(std::is_sorted(cells.begin(), cells.end()));
    CHECK(std::adjacent_find(cells.begin(), cells.end()) == cells.end());
    CHECK(cells.size() >= 14);
    int unlisted = 0;
    for (int i = 0; i <= 4000; ++i) {
        const std::int32_t lat = static_cast<std::int32_t>((static_cast<std::int64_t>(p[1].lat_e7) * i) / 4000);
        const std::int32_t lon = static_cast<std::int32_t>((static_cast<std::int64_t>(p[1].lon_e7) * i) / 4000);
        // Sampling is every quarter cell, so a corner a segment merely clips may be unlisted - the way is then within one
        // sample step of a listed cell (stage 2 reads a margin of cells around a tile for exactly this).
        if (!std::binary_search(cells.begin(), cells.end(), osm_index_cell(lat, lon))) {
            ++unlisted;
            bool near_listed = false;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    near_listed = near_listed || std::binary_search(cells.begin(), cells.end(), osm_index_cell(lat + dy * kOsmCellE7, lon + dx * kOsmCellE7));
            CHECK(near_listed);
        }
    }
    CHECK(unlisted <= 60);   // a sampler with one sample per cell leaves ~900 unlisted
    const OsmIndexNode q[] = {{1, 0, 0}, {2, 0, 70 * kOsmCellE7}};
    osm_index_way_cells(q, cells, long_way);
    CHECK(long_way);
    CHECK(std::binary_search(cells.begin(), cells.end(), osm_index_cell(0, 0)));
    CHECK(std::binary_search(cells.begin(), cells.end(), osm_index_cell(0, 70 * kOsmCellE7)));
    const OsmIndexNode r[] = {{1, -1, -1}, {2, -250'000, -1}};
    osm_index_way_cells(r, cells, long_way);
    CHECK(std::binary_search(cells.begin(), cells.end(), osm_index_cell(-1, -1)));
    CHECK(std::binary_search(cells.begin(), cells.end(), osm_index_cell(-100'001, -1)));
    CHECK(std::binary_search(cells.begin(), cells.end(), osm_index_cell(-250'000, -1)));
}

TEST_CASE("osm index: ways round trip and every way is listed in every cell its nodes lie in", "[import][osm][index]") {
    for (const char* name : {"frankfurt_hoechst.osm.pbf", "hoechst_a66.osm.pbf"}) {
        const std::string pbf = fixture(name);
        const FullTruth t = full_truth(pbf);
        const fs::path dir = fresh_dir("ways");
        const auto idx = build_and_open(pbf, dir);
        std::uint64_t want = 0, want_incomplete = 0;
        for (const auto& w : t.ways) {
            if (w.node_refs.empty()) continue;
            complete(t, w) ? ++want : ++want_incomplete;
        }
        CHECK(idx->counts().ways == want);
        CHECK(idx->counts().ways_incomplete == want_incomplete);
        auto rdp = std::make_unique<OsmIndexReader>(idx, 1 << 20);
        auto& rd = *rdp;
        std::uint64_t seen_long = 0;
        for (const auto& w : t.ways) {
            auto off = rd.way_offset(w.id);
            REQUIRE(off.ok());
            if (!complete(t, w)) {
                CHECK_FALSE(off->has_value());
                continue;
            }
            REQUIRE(off->has_value());
            auto got = rd.way_at(**off);
            REQUIRE(got.ok());
            CHECK(got->id == w.id);
            CHECK(got->refs == w.node_refs);
            REQUIRE(got->tags.size() == w.tags.size());
            for (std::size_t i = 0; i < w.tags.size(); ++i) {
                CHECK(got->tags[i].first == w.tags[i].key);
                CHECK(got->tags[i].second == w.tags[i].value);
            }
            std::vector<std::uint32_t> cells;
            bool lw = false;
            osm_index_way_cells(points_of(t, w), cells, lw);
            if (lw) ++seen_long;
            for (const auto n : points_of(t, w)) {
                std::vector<std::uint64_t> offs;
                REQUIRE(rd.way_offsets_in_cell(osm_index_cell(n.lat_e7, n.lon_e7), offs).ok());
                CHECK(std::binary_search(offs.begin(), offs.end(), **off));
            }
        }
        CHECK(idx->counts().long_ways == seen_long);
        std::vector<std::uint64_t> lw;
        REQUIRE(rd.long_way_offsets(lw).ok());
        CHECK(lw.size() == seen_long);
        auto none = rd.way_offset(-12345);
        REQUIRE(none.ok());
        CHECK_FALSE(none->has_value());
        rdp.reset();
        fs::remove_all(dir);
    }
}

TEST_CASE("osm index: relations round trip and the reverse member index equals brute force", "[import][osm][index]") {
    const std::string pbf = fixture("frankfurt_hoechst.osm.pbf");
    const FullTruth t = full_truth(pbf);
    const fs::path dir = fresh_dir("rels");
    const auto idx = build_and_open(pbf, dir);
    CHECK(idx->counts().relations == t.rels.size());
    auto rdp = std::make_unique<OsmIndexReader>(idx, 1 << 20);
        auto& rd = *rdp;
    std::map<std::pair<int, std::int64_t>, std::vector<std::int64_t>> brute;
    for (const auto& r : t.rels) {
        auto got = rd.find_relation(r.id);
        REQUIRE(got.ok());
        REQUIRE(got->has_value());
        CHECK((*got)->id == r.id);
        REQUIRE((*got)->members.size() == r.members.size());
        for (std::size_t i = 0; i < r.members.size(); ++i) {
            CHECK(static_cast<int>((*got)->members[i].type) == static_cast<int>(r.members[i].type));
            CHECK((*got)->members[i].ref == r.members[i].ref);
            CHECK((*got)->members[i].role == r.members[i].role);
            auto& v = brute[{static_cast<int>(r.members[i].type), r.members[i].ref}];
            if (v.empty() || v.back() != r.id) v.push_back(r.id);
        }
        REQUIRE((*got)->tags.size() == r.tags.size());
    }
    for (const auto& [key, ids] : brute) {
        std::vector<std::int64_t> out;
        REQUIRE(rd.relations_with_member(static_cast<OsmIndexMemberType>(key.first), key.second, out).ok());
        CHECK(out == ids);
    }
    std::vector<std::int64_t> none;
    REQUIRE(rd.relations_with_member(OsmIndexMemberType::Node, 999'999'999'999ll, none).ok());
    CHECK(none.empty());
    auto missing = rd.find_relation(-7);
    REQUIRE(missing.ok());
    CHECK_FALSE(missing->has_value());
    rdp.reset();
    fs::remove_all(dir);
}
