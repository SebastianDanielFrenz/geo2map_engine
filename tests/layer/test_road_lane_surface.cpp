// Street fidelity P3 phase R5: roads.geom section 9 / encoding 11 (road_lane_surface.h, design
// docs/street_fidelity/p3_lane_surface_design.md 2.7, vault G2M-037). The writer / reader round trip, the quantisation of a solved
// part, the validation rules, and that encodings 10 and below are untouched. The deriver does not write encoding 11 yet.
//
// Recorded sabotages (2026-11-24, SL5-SL6 with the limits from data; each makes the named tests fail, then reverted):
//   SL1 write_parts stores no Hermite slope                         -> LS1 fails (the decoder reads the wrong bytes)
//   SL2 the "runs do not tile the entry" check removed               -> LS3 "runs short" fails
//   SL3 encode_road_geom accepts lane surfaces in encoding 10        -> LS4 fails
//   SL4 lane_part_record rounds the Hermite slope to um/m            -> LS2 fails (slopes differ)
//   SL5 the decoder ignores the passed limits (no run-count limit, final check on the built-in set) -> LS6 fails
//   SL6 check_part drops the knot quantisation-grid check            -> LS6 fails
#include "road_fixture.h"
#include "g2m/core/bytes.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_lane_surface.h"
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <functional>
#include <string>

using namespace g2m;
namespace {
const geo::UtmZone zone{32, geo::Hemisphere::North};
RoadGraphTile source() {
    RoadGraph graph;
    graph.nodes = {{1, {10000, 10000}}, {2, {110000, 10000}}, {3, {10000, 100000}}, {4, {110000, 100000}}};
    graph.ways = {{10, 1, {1, 2}, {{"highway", "primary"}, {"lanes", "2"}}},
        {20, 1, {3, 4}, {{"highway", "service"}, {"tunnel", "yes"}}}};
    graph.edges = {{10, 0, 1, 2}, {20, 0, 3, 4}};
    return *select_road_graph_tile(graph, {zone, 2, 0, 0});
}
// Entry 0: a profile and a cross-section, 100 m; entry 1: a declined tunnel.
RoadGeomTile base_tile() {
    const auto graph = source(); HeightTile heights; heights.key = {zone, 0, 0, 0}; heights.h.fill(25600);
    const HeightTile* views[] = {&heights}; const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
    auto tile = build_road_geom_tile(graph, *dem); REQUIRE(tile);
    REQUIRE(tile->entries.size() == 2); REQUIRE(tile->entries[0].cross_section); REQUIRE(tile->entries[1].decline);
    return std::move(*tile);
}
LanePartRecord step_part(std::int64_t node, std::vector<std::pair<std::int64_t, std::int64_t>> knots, bool taper = false) {
    LanePartRecord p; p.kind = KnotKind::Step; p.rule = ProfileRule::Relax; p.taper = taper; p.node_id = node;
    for (const auto& [s, v] : knots) p.knots.push_back({s, v, 0});
    return p;
}
LanePartRecord hermite_part(std::int64_t node) {
    LanePartRecord p; p.kind = KnotKind::Hermite; p.rule = ProfileRule::Secondary; p.node_id = node;
    p.knots = {{0, 1750, 0}, {12500, 900, -101523117}, {30000, 0, 0}};
    return p;
}
// A section-9 record on entry 0 using every field.
LaneSurfaceSection section_for(const RoadGeomTile& tile) {
    const auto shapes = lane_surface_shapes(tile);
    REQUIRE(shapes[0].bands >= 3); REQUIRE(shapes[1].bands == 0);
    const auto len = shapes[0].length_mm;
    LaneSurfaceRecord r; r.components = {7};
    r.offset = {hermite_part(1), step_part(2, {{len - 20000, 0}, {len + 4000, -350}})};   // the last knot brackets the entry end
    r.width.resize(shapes[0].bands);
    r.width[1] = {step_part(1, {{-2000, -3500}, {60000, 0}}, true)};   // the first knot brackets the entry start
    r.open = {{false, 0, 30000, {1}}, {true, 0, 12000, {1}}, {true, len - 8000, len, {2, 99}}};
    LaneBoundaryRecord b; b.boundary = 1;
    b.runs = {{30000, MarkingKind::Block}, {len - 30000, MarkingKind::Broken}};
    LaneBoundaryRecord c; c.boundary = static_cast<std::uint16_t>(shapes[0].bands - 1);
    c.runs = {{12000, MarkingKind::None}, {len - 20000, MarkingKind::Solid}, {8000, MarkingKind::None}};
    r.boundaries = {b, c};
    LaneSurfaceSection s;
    s.entries = {r, std::nullopt};
    s.components = {{3, ProfileFallback::I5}, {7, ProfileFallback::None}};
    s.gores = {{1, 11, true, 3007, {{10000, 10000}, {40000, 12000}, {40000, 15000}}},
               {1, 12, false, 1476, {{10000, 10000}, {30000, 8000}, {30000, 7000}, {20000, 9500}}}};
    return s;
}
void rejects(const char* name, const std::function<void(LaneSurfaceSection&, std::int64_t)>& mutate) {
    INFO(name);
    auto tile = base_tile(); tile.encoding = kRoadGeomEncodingLaneSurfaces;
    auto s = section_for(tile); mutate(s, lane_surface_shapes(tile)[0].length_mm);
    CHECK_FALSE(validate_lane_surface_section(s, lane_surface_shapes(tile)));
    CHECK_FALSE(encode_lane_surface_section(s, lane_surface_shapes(tile)));
    tile.lane_surfaces = s;
    CHECK_FALSE(validate_road_geom_tile(tile));
    CHECK_FALSE(encode_road_geom(tile));
}
}

TEST_CASE("LS1 encoding 11 round trips section 9; sections 1-8 are encoding 10's bytes", "[layer][roads][lane_surface]") {
    auto tile = base_tile();
    tile.encoding = kRoadGeomEncoding;
    const auto ten = encode_road_geom(tile); REQUIRE(ten); REQUIRE(ten->sections.size() == 8);
    tile.encoding = kRoadGeomEncodingLaneSurfaces; tile.lane_surfaces = section_for(tile);
    const auto body = encode_road_geom(tile); REQUIRE(body);
    CHECK(body->encoding == 11); CHECK(body->encoding_version == 1);
    REQUIRE(body->sections.size() == 9);
    for (std::size_t i = 0; i < 9; ++i) CHECK(body->sections[i].type == i + 1);
    for (std::size_t i = 0; i < 8; ++i) CHECK(body->sections[i].data == ten->sections[i].data);
    const auto back = decode_road_geom(*body); REQUIRE(back);
    CHECK(back->encoding == 11);
    CHECK(back->lane_surfaces == tile.lane_surfaces);
    CHECK(back->entries[0].cross_section == tile.entries[0].cross_section);
    const auto again = encode_road_geom(*back); REQUIRE(again);
    CHECK(*encode_body(*again) == *encode_body(*body));
    // The section codec alone, without the tile.
    const auto shapes = lane_surface_shapes(tile);
    const auto raw = encode_lane_surface_section(tile.lane_surfaces, shapes); REQUIRE(raw);
    const auto dec = decode_lane_surface_section(*raw, shapes); REQUIRE(dec);
    CHECK(*dec == tile.lane_surfaces);
    // Every proper prefix and one trailing byte are rejected.
    for (std::size_t n = 0; n < raw->size(); ++n) {
        const std::vector<std::uint8_t> cut(raw->begin(), raw->begin() + static_cast<std::ptrdiff_t>(n));
        CHECK_FALSE(decode_lane_surface_section(cut, shapes));
    }
    auto longer = *raw; longer.push_back(0); CHECK_FALSE(decode_lane_surface_section(longer, shapes));
    // An empty section (no record, gore or component) round trips too.
    auto plain = tile; plain.lane_surfaces = {}; plain.lane_surfaces.entries.resize(plain.entries.size());
    const auto pb = encode_road_geom(plain); REQUIRE(pb);
    const auto pback = decode_road_geom(*pb); REQUIRE(pback); CHECK(pback->lane_surfaces == plain.lane_surfaces);
}

TEST_CASE("LS2 a solved part stored and read back: exact on the mm / nm grid, within the rounding off it", "[layer][roads][lane_surface]") {
    ProfilePart p; p.rule = ProfileRule::Secondary; p.node_id = 5; p.taper = true;
    p.f.kind = KnotKind::Hermite;
    p.f.knots = {{0.0, 1.75, 0.0}, {12.5, 0.9, -0.101523117}, {30.0, 0.0, 0.0}};
    const auto rec = lane_part_record(p);
    CHECK(rec.kind == KnotKind::Hermite); CHECK(rec.rule == ProfileRule::Secondary); CHECK(rec.taper); CHECK(rec.node_id == 5);
    REQUIRE(rec.knots.size() == 3);
    CHECK(rec.knots[1].s_mm == 12500); CHECK(rec.knots[1].v_mm == 900); CHECK(rec.knots[1].d_nm_per_m == -101523117);
    const auto f = lane_part_function(rec);
    REQUIRE(f.knots.size() == 3);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(f.knots[i].s_m == p.f.knots[i].s_m); CHECK(f.knots[i].v_m == p.f.knots[i].v_m); CHECK(f.knots[i].d_m == p.f.knots[i].d_m);
    }
    for (int k = 0; k <= 400; ++k) { const double s = -5.0 + 0.1 * k; CHECK(f.at(s) == p.f.at(s)); }
    // Off the grid: values and stations round to mm. The served value differs by at most 0.5 mm plus 0.5 mm x the largest slope.
    ProfilePart q; q.f.kind = KnotKind::Step; q.f.knots = {{3.14159, -0.33337, 0.0}, {27.18282, 1.41421, 0.0}};
    const auto fq = lane_part_function(lane_part_record(q));
    const double bound = 0.0005 + 0.0005 * q.f.max_slope() + 1e-12;
    double worst = 0;
    for (int k = 0; k <= 4000; ++k) { const double s = 0.01 * k; worst = std::max(worst, std::fabs(fq.at(s) - q.f.at(s))); }
    CHECK(worst <= bound);
    CHECK(lane_part_record(q).knots[0].d_nm_per_m == 0);   // a step part stores no slope
}

TEST_CASE("LS3 section 9 rejects every malformed record", "[layer][roads][lane_surface]") {
    rejects("unsorted knots", [](LaneSurfaceSection& s, std::int64_t) { std::swap(s.entries[0]->offset[0].knots[0], s.entries[0]->offset[0].knots[1]); });
    rejects("duplicate knot station", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->offset[0].knots[1].s_mm = 0; });
    rejects("inner knot beyond the entry", [](LaneSurfaceSection& s, std::int64_t len) {
        s.entries[0]->offset[1].knots = {{len - 20000, 0, 0}, {len + 1, -100, 0}, {len + 2, -350, 0}}; });
    rejects("inner knot before the entry", [](LaneSurfaceSection& s, std::int64_t) {
        s.entries[0]->width[1][0].knots = {{-2000, -3500, 0}, {-1000, -3000, 0}, {60000, 0, 0}}; });
    rejects("bracketing knot too far out", [](LaneSurfaceSection& s, std::int64_t) {
        s.entries[0]->width[1][0].knots[0].s_mm = -builtin_lane_surface_limits_de().max_length_mm - 1; });
    rejects("too many knots", [](LaneSurfaceSection& s, std::int64_t) {
        auto& k = s.entries[0]->width[1][0].knots; k.clear();
        for (std::size_t i = 0; i <= static_cast<std::size_t>(builtin_lane_surface_limits_de().max_knots); ++i) k.push_back({static_cast<std::int64_t>(i), 0, 0}); });
    rejects("no knot", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->width[1][0].knots.clear(); });
    rejects("slope on a step part", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->offset[1].knots[0].d_nm_per_m = 5; });
    rejects("value out of range", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->offset[1].knots[1].v_mm = builtin_lane_surface_limits_de().max_value_mm + 1; });
    rejects("width band count", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->width.pop_back(); });
    rejects("runs short", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->boundaries[0].runs.back().length_mm -= 1; });
    rejects("runs repeat a kind", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->boundaries[0].runs[0].kind = MarkingKind::Broken; });
    rejects("empty run", [](LaneSurfaceSection& s, std::int64_t) {
        auto& r = s.entries[0]->boundaries[0].runs; r.insert(r.begin() + 1, LaneRunRecord{0, MarkingKind::Solid}); });
    rejects("outer boundary", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->boundaries[0].boundary = 0; });
    rejects("boundary order", [](LaneSurfaceSection& s, std::int64_t) { std::swap(s.entries[0]->boundaries[0], s.entries[0]->boundaries[1]); });
    rejects("open interval empty", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->open[0].to_mm = s.entries[0]->open[0].from_mm; });
    rejects("open intervals overlap", [](LaneSurfaceSection& s, std::int64_t len) { s.entries[0]->open[2].from_mm = 11000; (void)len; });
    rejects("open side order", [](LaneSurfaceSection& s, std::int64_t) { std::swap(s.entries[0]->open[0], s.entries[0]->open[1]); });
    rejects("open interval before the entry without an edge band", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->open[0].from_mm = -1000; });
    rejects("open interval beyond the entry without an edge band", [](LaneSurfaceSection& s, std::int64_t len) { s.entries[0]->open[2].to_mm = len + 1000; });
    rejects("open interval beyond the edge band", [](LaneSurfaceSection& s, std::int64_t) {
        s.entries[0]->edge_band_mm = 2000; s.entries[0]->open[0].from_mm = -3000; });
    rejects("edge band without an open interval", [](LaneSurfaceSection& s, std::int64_t) {
        s.entries[0]->open.clear(); s.entries[0]->edge_band_mm = 2000; });
    rejects("negative edge band", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->edge_band_mm = -2000; });
    rejects("edge band too long", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->edge_band_mm = builtin_lane_surface_limits_de().max_length_mm + 1000; });
    rejects("open without node", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->open[0].nodes.clear(); });
    rejects("record of a fallback component", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->components = {3}; });
    rejects("component not listed", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->components = {8}; });
    rejects("no record component", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->components.clear(); });
    rejects("record component repeated", [](LaneSurfaceSection& s, std::int64_t) { s.entries[0]->components = {7, 7}; });
    rejects("three record components", [](LaneSurfaceSection& s, std::int64_t) {
        s.components.push_back({9, ProfileFallback::None}); s.components.push_back({11, ProfileFallback::None}); s.entries[0]->components = {7, 9, 11}; });
    rejects("component order", [](LaneSurfaceSection& s, std::int64_t) { std::swap(s.components[0], s.components[1]); });
    rejects("record on a declined entry", [](LaneSurfaceSection& s, std::int64_t) { s.entries[1] = s.entries[0]; });
    rejects("entry count", [](LaneSurfaceSection& s, std::int64_t) { s.entries.pop_back(); });
    rejects("gore polygon", [](LaneSurfaceSection& s, std::int64_t) { s.gores[0].polygon.pop_back(); });
    rejects("gore order", [](LaneSurfaceSection& s, std::int64_t) { std::swap(s.gores[0], s.gores[1]); });
}

TEST_CASE("LS3b an open interval up to one edge band beyond the entry round trips", "[layer][roads][lane_surface]") {
    auto tile = base_tile(); tile.encoding = kRoadGeomEncodingLaneSurfaces;
    auto s = section_for(tile);
    const auto len = lane_surface_shapes(tile)[0].length_mm;
    s.entries[0]->edge_band_mm = 2000;
    s.entries[0]->open[0].from_mm = -2000;          // a neighbouring entry's interval ramping into this one
    s.entries[0]->open[2].to_mm = len + 1000;
    tile.lane_surfaces = s;
    const auto body = encode_road_geom(tile); REQUIRE(body);
    const auto back = decode_road_geom(*body); REQUIRE(back);
    CHECK(back->lane_surfaces == s);
    // the allocation-free reader equals the stored part's function bit for bit, inside and beyond the knots
    const auto& rec = *back->lane_surfaces.entries[0];
    std::size_t differ = 0, n = 0;
    std::vector<const LanePartRecord*> parts;
    for (const auto& p : rec.offset) parts.push_back(&p);
    for (const auto& band : rec.width) for (const auto& p : band) parts.push_back(&p);
    for (const auto* p : parts) {
        const auto f = lane_part_function(*p);
        for (double st = -6.0; st <= static_cast<double>(len) / 1000.0 + 6.0; st += 0.0625) { ++n; if (lane_part_value(*p, st) != f.at(st)) ++differ; }
    }
    CHECK(n > 1000);
    CHECK(differ == 0);
}

TEST_CASE("LS4 encodings 10 and below carry no lane surfaces and are written as before", "[layer][roads][lane_surface]") {
    auto tile = base_tile();
    for (const auto e : {kRoadGeomEncoding, kRoadGeomEncodingUnderpass, kRoadGeomEncodingTunnels}) {
        INFO(e);
        auto t = tile; t.encoding = e;
        const auto plain = encode_road_geom(t); REQUIRE(plain);
        CHECK(plain->sections.size() == (has_underpass_section(e) ? 8u : 7u));
        t.lane_surfaces = section_for(base_tile());
        CHECK_FALSE(validate_road_geom_tile(t));
        CHECK_FALSE(encode_road_geom(t));
    }
    CHECK(tile.lane_surfaces == LaneSurfaceSection{});   // build_road_geom_tile writes none
}

TEST_CASE("LS5 the decoder checks the encoding's section count both ways", "[layer][roads][lane_surface]") {
    auto tile = base_tile(); tile.encoding = kRoadGeomEncodingLaneSurfaces; tile.lane_surfaces = section_for(tile);
    const auto body = encode_road_geom(tile); REQUIRE(body);
    auto as_ten = *body; as_ten.encoding = kRoadGeomEncoding;
    CHECK_FALSE(decode_road_geom(as_ten));            // a 10 reader does not take 9 sections
    tile.encoding = kRoadGeomEncoding; tile.lane_surfaces = {};
    const auto ten = encode_road_geom(tile); REQUIRE(ten);
    auto as_eleven = *ten; as_eleven.encoding = kRoadGeomEncodingLaneSurfaces;
    CHECK_FALSE(decode_road_geom(as_eleven));         // 11 needs section 9
    CHECK(decode_road_geom(*ten));                    // and 10 still reads
}

TEST_CASE("LS6 every format bound and quantisation step comes from the limits data", "[layer][roads][lane_surface]") {
    const auto& L = builtin_lane_surface_limits_de();
    CHECK(L.max_knots == 128);
    CHECK(L.max_parts == 64); CHECK(L.max_open == 64); CHECK(L.max_open_nodes == 16); CHECK(L.max_boundaries == 64);
    CHECK(L.max_runs == 1024); CHECK(L.max_gore_points == 2048); CHECK(L.max_record_components == 2);
    CHECK(L.max_value_mm == 100000); CHECK(L.max_length_mm == 100000000);
    CHECK(L.station_step_mm == 1); CHECK(L.value_step_mm == 1); CHECK(L.slope_step_nm_per_m == 1);

    auto tile = base_tile(); tile.encoding = kRoadGeomEncodingLaneSurfaces;
    const auto shapes = lane_surface_shapes(tile);
    const auto s = section_for(tile);
    const auto bytes = encode_lane_surface_section(s, shapes); REQUIRE(bytes);
    std::size_t most_runs = 0;
    for (const auto& b : s.entries[0]->boundaries) most_runs = std::max(most_runs, b.runs.size());
    REQUIRE(most_runs >= 2);

    SECTION("decoder") {   // a tighter limit set rejects what the data limits accept: validate, encode and the decoder
        auto tight = L; tight.max_runs = static_cast<std::int32_t>(most_runs - 1);
        CHECK_FALSE(validate_lane_surface_section(s, shapes, tight));
        CHECK_FALSE(encode_lane_surface_section(s, shapes, tight));
        CHECK_FALSE(decode_lane_surface_section(*bytes, shapes, tight));
        CHECK(decode_lane_surface_section(*bytes, shapes, L));
        auto few_knots = L; few_knots.max_knots = 1;
        CHECK_FALSE(decode_lane_surface_section(*bytes, shapes, few_knots));
        auto few_points = L; few_points.max_gore_points = 3;
        CHECK_FALSE(decode_lane_surface_section(*bytes, shapes, few_points));
        auto short_len = L; short_len.max_length_mm = shapes[0].length_mm - 1;
        CHECK_FALSE(decode_lane_surface_section(*bytes, shapes, short_len));
    }
    SECTION("grid") {   // a coarser step makes a stored value off the grid malformed
        auto coarse = L; coarse.value_step_mm = 1000;
        auto t = s; t.entries[0]->offset[1].knots[1].v_mm = 1500;
        CHECK_FALSE(validate_lane_surface_section(t, shapes, coarse));
        auto st = L; st.station_step_mm = 7;
        CHECK_FALSE(validate_lane_surface_section(s, shapes, st));
    }
    SECTION("quantisation of a solved part") {
        ProfilePart p; p.f.kind = KnotKind::Hermite;
        p.f.knots = {{0.0, 0.1234, 0.0000012345}, {10.0, -0.5006, 0.0}};
        auto coarse = L; coarse.value_step_mm = 10; coarse.slope_step_nm_per_m = 1000;
        const auto r = lane_part_record(p, coarse);
        CHECK(r.knots[0].v_mm == 120); CHECK(r.knots[1].v_mm == -500); CHECK(r.knots[0].d_nm_per_m == 1000);
        CHECK(r.knots[1].s_mm == 10000);
    }
}

TEST_CASE("LS7 the limits loader is strict", "[layer][roads][lane_surface]") {
    const auto raw = builtin_lane_graph_rules_de_bytes();
    const std::string base(reinterpret_cast<const char*>(raw.data()), raw.size());
    const auto load = [](const std::string& t) {
        return load_lane_surface_limits(std::span<const std::byte>(reinterpret_cast<const std::byte*>(t.data()), t.size()));
    };
    REQUIRE(load(base));
    CHECK(load(base)->max_runs == builtin_lane_surface_limits_de().max_runs);
    const auto bad = [&](const char* name, const std::string& from, const std::string& to) {
        INFO(name);
        auto t = base; const auto at = t.find(from); REQUIRE(at != std::string::npos); t.replace(at, from.size(), to);
        CHECK_FALSE(load(t));
    };
    bad("block renamed", "\"lane_surface\":", "\"lane_surfaces\":");
    bad("key renamed", "\"max_runs\":", "\"max_run\":");
    bad("zero step", "\"station_step_mm\":  { \"value\": 1,", "\"station_step_mm\":  { \"value\": 0,");
    bad("not an integer", "\"max_runs\":         { \"value\": 1024,", "\"max_runs\":         { \"value\": 1024.5,");
    bad("unsourced", "\"source\": \"[assumed] ROADS R5 addition a: marking runs", "\"source\": \"1024 marking runs");
}


