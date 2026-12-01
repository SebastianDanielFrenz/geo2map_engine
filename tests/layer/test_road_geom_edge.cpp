// Stage 12 (G2M-7): no roads.geom tile is lost whole at the DEM edge, on a loop way or on an over-wide band.
// Recorded sabotages (each makes its case fail, checked 2026-11-18):
//  12-1  derive_road_geom.cpp: drop the outside-coverage `continue` -> "required dependency absent", the gap bake and the
//        outside-coverage derive fail.
//  12-2  road_reference.cpp: round the closure knot of a closed loop again -> "reference endpoints", the loop tile fails.
//  12-3  road_geom_tile.cpp: drop the max_band_mm decline -> "band width", the wide-band tile fails.
#include "test_tmp.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/core/hash.h"
#include "g2m/server/builtin_release.h"
#include "g2m/layer/src_osm.h"
#include "g2m/layer/src_elev.h"
#include "g2m/import/bake.h"
#include "g2m/server/upstream.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
using namespace g2m;
namespace {
const geo::UtmZone zone{32, geo::Hemisphere::North};
InputTile input(std::string layer, TileKey key, const TileBody& body, VerticalDatum datum = VerticalDatum::None) {
    InputTile out; out.ref = {std::move(layer), key}; out.body = *encode_body(body);
    TileHeader h; h.layer = out.ref.layer; h.layer_version = 1; h.key = key; h.datum = datum;
    h.body_size = out.body.size(); h.body_hash = content_hash(out.body); out.header = h; return out;
}
RoadGraphTile one_way(std::vector<std::pair<std::int64_t, geom::PointMm>> nodes, std::vector<std::int64_t> refs,
    std::vector<std::pair<std::string, std::string>> tags) {
    RoadGraph graph;
    for (const auto& [id, p] : nodes) graph.nodes.push_back({id, p});
    std::sort(graph.nodes.begin(), graph.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    graph.ways = {{10, 1, refs, std::move(tags)}};
    for (std::size_t i = 0; i + 1 < refs.size(); ++i) graph.edges.push_back({10, static_cast<std::uint32_t>(i), refs[i], refs[i + 1]});
    return *select_road_graph_tile(graph, {zone, 2, 0, 0});
}
Result<RoadGeomTile> build_flat(const RoadGraphTile& graph) {
    static HeightTile heights = [] { HeightTile t; t.key = {zone, 0, 0, 0}; t.h.fill(25600); return t; }();
    const HeightTile* views[] = {&heights}; const auto dem = RoadDemSampler::make(views); if (!dem) return dem.error();
    return build_road_geom_tile(graph, *dem);
}
}

TEST_CASE("roads.geom: a DEM tile outside coverage declines the stretch, one inside coverage stays an error", "[layer][road_geom]") {
    RoadGraph g;
    g.nodes = {{1, {10000, 10000}}, {2, {110000, 10000}}};
    g.ways = {{10, 1, {1, 2}, {{"highway", "service"}}}};
    g.edges = {{10, 0, 1, 2}};
    const auto graph = *select_road_graph_tile(g, {zone, 2, 0, 0});
    RoadGeomDeriver deriver;
    std::vector<InputTile> inputs{input(std::string(kRoadGraphLayer), graph.key, *encode_road_graph(graph))};
    const auto deps = deriver.additional_inputs_for({graph.key, 0, inputs}); REQUIRE(deps);
    for (const auto& dep : *deps) {
        if (dep.layer == kRoadGraphLayer) { inputs.push_back(input(dep.layer, dep.key, *encode_road_graph(*select_road_graph_tile(RoadGraph{}, dep.key)))); continue; }
        HeightTile t; t.key = dep.key; t.h.fill(25600);
        inputs.push_back(input(dep.layer, dep.key, *encode_height_tile(t), VerticalDatum::DHHN2016));
    }
    std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; });
    const auto full = deriver.derive({graph.key, 0, inputs}); REQUIRE(full);
    // The L0 tile under the way: absent and outside coverage = the stretch declines; absent inside coverage = error.
    auto gap = inputs; bool found = false;
    for (auto& in : gap) if (in.ref.layer == kElevBaseLayer && in.ref.key == TileKey{zone, 0, 0, 0}) { in.header.reset(); in.body.clear(); found = true; }
    REQUIRE(found);
    const auto missing = deriver.derive({graph.key, 0, gap});
    REQUIRE_FALSE(missing); CHECK(missing.error().message == "roads.geom: required dependency absent");
    for (auto& in : gap) if (in.ref.layer == kElevBaseLayer && !in.header) in.outside_coverage = true;
    const auto clipped = deriver.derive({graph.key, 0, gap}); REQUIRE(clipped);
    const auto tile = decode_road_geom(*decode_body(clipped->body)); REQUIRE(tile);
    REQUIRE(tile->entries.size() == 1); REQUIRE(tile->entries[0].decline);
    CHECK(tile->entries[0].decline->code == ErrorCode::NotFound);
    CHECK(tile->entries[0].decline->message.find("missing elevation") != std::string::npos);
    // The flag only matters for an absent tile: a present one is used whatever it says.
    auto flagged = inputs; for (auto& in : flagged) if (in.ref.layer == kElevBaseLayer) in.outside_coverage = true;
    const auto same = deriver.derive({graph.key, 0, flagged}); REQUIRE(same); CHECK(same->body == full->body);
}

TEST_CASE("roads.geom: a bake over a DEM gap builds the tile and declines only the stretch off the DEM", "[layer][road_geom]") {
    struct Temp {
        std::filesystem::path path = g2m_test::temp_root() /
            ("g2m_geom_edge_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        ~Temp() { std::error_code ec; std::filesystem::remove_all(path, ec); }
    } temp;
    auto sources = TileStore::open({temp.path, "sources"}); REQUIRE(sources);
    const TileKey key{zone, 2, 0, 0}; const geo::Utm utm(geo::kGRS80);
    osm::OsmBuilder builder;
    // Way 10 lies well inside the DEM; way 30 runs east into the L2 column x = 1, which has no DGM1 (outside coverage).
    for (const auto& [id, east, north] : {std::tuple<std::int64_t, double, double>{1, 10, 10}, {2, 110, 10}, {3, 700, 500}, {4, 1300, 500}}) {
        const auto point = utm.reverse(zone, east, north);
        builder.add_node(id, static_cast<std::int32_t>(std::llround(point.lat * 1e7)), static_cast<std::int32_t>(std::llround(point.lon * 1e7)));
    }
    builder.add_way(10, {1, 2}, {{"highway", "service"}});
    builder.add_way(30, {3, 4}, {{"highway", "service"}});
    const auto osm = builder.build(); REQUIRE(osm);
    auto raw = input(std::string(kSrcOsmLayer), key, *encode_src_osm(OsmTile{64, *osm}));
    REQUIRE((*sources)->put({"geom_edge", raw.ref.layer, key}, *raw.header, raw.body, true));
    for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 0; ++x) {
        const TileKey k{zone, 2, x, y}; ElevTile elev; elev.georef = *tile_georef(k, 1024, SampleRegistration::Cell);
        elev.georef.row_order = RowOrder::NorthToSouth; elev.heights = HeightRaster(1024, 1024); std::fill(elev.heights.data().begin(), elev.heights.data().end(), 25600);
        auto data = input(std::string(kSrcElevDgm1Layer), k, *encode_src_elev(elev), VerticalDatum::DHHN2016);
        REQUIRE((*sources)->put({"geom_edge", data.ref.layer, k}, *data.header, data.body, true));
    }
    BuiltinTerrainDerivers derivers;
    const auto bake_with = [&](unsigned jobs) -> std::vector<std::uint8_t> {
        auto baked = TileStore::open({temp.path, "baked" + std::to_string(jobs)}); REQUIRE(baked);
        import::BakeOptions options; options.layers = {std::string(kRoadGeomLayer)}; options.min_level = options.max_level = 2;
        options.jobs = jobs; options.pin = true;
        const auto report = import::bake(**sources, **baked, "geom_edge", options);
        INFO((report ? "ok" : report.error().message)); REQUIRE(report);
        const auto stored = (*baked)->get({report->release_id_hex, std::string(kRoadGeomLayer), key}); REQUIRE(stored); REQUIRE(*stored);
        return (*stored)->body;
    };
    const auto one = bake_with(1), eight = bake_with(8);
    CHECK(one == eight);
    const auto tile = decode_road_geom(*decode_body(one)); REQUIRE(tile);
    REQUIRE(tile->entries.size() == 2);
    CHECK(tile->entries[0].way_id == 10); REQUIRE(tile->entries[0].profile); CHECK(tile->entries[0].profile->at(50)->height_m == 100);
    CHECK(tile->entries[1].way_id == 30); REQUIRE(tile->entries[1].decline);
    CHECK(tile->entries[1].decline->code == ErrorCode::NotFound);
    CHECK(tile->entries[1].decline->message.find("missing elevation") != std::string::npos);
}

TEST_CASE("roads.geom: a closed loop way keeps both anchors on its shared node", "[layer][road_geom]") {
    // A 40 m x 20 m track loop: a clothoid would bow 8 m off the long chords, past de.json's chord bound (4.5 m for a
    // track), so the rounded fallback fits it with 6 m corner arcs - the path of the real failing loops.
    const auto graph = one_way({{1, {20000, 20000}}, {2, {60000, 20000}}, {3, {60000, 40000}}, {4, {20000, 40000}}}, {1, 2, 3, 4, 1},
        {{"highway", "track"}});
    const auto geometry = build_flat(graph);
    INFO((geometry ? "ok" : geometry.error().message)); REQUIRE(geometry);
    REQUIRE(geometry->entries.size() == 1); REQUIRE(geometry->entries[0].profile);
    const auto& ref = geometry->entries[0].profile->reference;
    const auto start = ref.at(0), end = ref.at(ref.length_m); REQUIRE(start); REQUIRE(end);
    CHECK(std::fabs(start->x - 20.0) < 1e-9); CHECK(std::fabs(start->y - 20.0) < 1e-9);
    CHECK(std::fabs(end->x - 20.0) < 1e-6); CHECK(std::fabs(end->y - 20.0) < 1e-6);
    // The rounded fallback: straights and 6 m arcs, the closure node left sharp (3 rounded corners, not 4).
    CHECK_FALSE(ref.chord_bound_relaxed);
    CHECK(std::all_of(ref.segments.begin(), ref.segments.end(), [](const auto& seg) { return seg.curve.curvature_rate == 0; }));
    CHECK(std::count_if(ref.segments.begin(), ref.segments.end(), [](const auto& seg) { return seg.curve.curvature0 != 0; }) == 3);
    CHECK(encode_road_geom(*geometry));
}

TEST_CASE("roads.geom: a band over max_band_mm declines the stretch, not the tile", "[layer][road_geom]") {
    // A 45 m width tag on a two-lane road without markings: two 22.5 m lanes.
    const auto graph = one_way({{1, {20000, 20000}}, {2, {60000, 20000}}}, {1, 2},
        {{"highway", "unclassified"}, {"lane_markings", "no"}, {"width", "45"}});
    const auto geometry = build_flat(graph);
    INFO((geometry ? "ok" : geometry.error().message)); REQUIRE(geometry);
    REQUIRE(geometry->entries.size() == 1); REQUIRE(geometry->entries[0].decline);
    CHECK(geometry->entries[0].decline->code == ErrorCode::LimitExceeded);
    CHECK(geometry->entries[0].decline->message == "roads.geom: cross-section band width 22500 mm over max_band_mm 20000");
    CHECK_FALSE(geometry->entries[0].cross_section);
    CHECK(encode_road_geom(*geometry));
    // The limit is data (de.json max_band_mm), shipped at the format cap kMaxBandWidthMm.
    CHECK(builtin_road_rules_de().max_band_mm == 20000);
}
