// A lane-count change along a continuing road is a taper in the ribbons, not a step (ROADS, test-drive spot 1: B 519 near
// E 461403.7 N 5555361.2, ways 252207186 with lanes=2 and 276880528 with lanes=3, lanes:forward=2, lanes:backward=1).
// With lane surfaces on (encoding 11) the solved way's join ramp lives in its section-9 record, not in the base bands, so the
// ribbon builder must read the record like the carve, the junctions and the envelope do (road_ribbons.cpp span_at).
//
// LC3 (paint): the edge lines are cut from the ribbon rows (width, u), so they follow the tapered bed; the interior lane dividers stay
// at equal fractions of the counted span (a pre-existing rule): up to about 0.6 m off the solved lane boundaries at the node, 0 once the lanes are equal.
//
// Recorded sabotage (2026-12-07): span_at passes no record (carve_footprint(xs, s) and xs.boundaries_at, as before) -> LC1 fails
// (the bed is 7.0 m up to the node and 10.5 m from it, a 3.5 m step).
#include "road_fixture.h"

#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_rules.h"
#include "g2m/world/road_paint.h"
#include "g2m/world/road_ribbons.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {
using namespace g2m;
using Tags = std::vector<std::pair<std::string, std::string>>;
const geo::UtmZone zone{32, geo::Hemisphere::North};
constexpr std::int64_t m = 1000;
const TileKey kKey{zone, 2, 0, 0};

RoadGraphWay way(std::int64_t id, std::vector<std::int64_t> nodes, Tags tags) {
    std::sort(tags.begin(), tags.end());
    return RoadGraphWay{id, 3, std::move(nodes), std::move(tags)};
}
// Way 10 (2 lanes, both directions) meets way 11 (3 lanes: 2 forward, 1 backward) at node 2 (x = 500 m of the tile, y = 500 m).
RoadGraph scene(bool three_lanes) {
    RoadGraph g;
    g.nodes = {{1, {420 * m, 500 * m}}, {2, {500 * m, 500 * m}}, {3, {600 * m, 500 * m}}};
    const Tags a{{"highway", "primary"}, {"lanes", "2"}, {"oneway", "no"}};
    Tags b{{"highway", "primary"}, {"lanes", three_lanes ? "3" : "2"}, {"oneway", "no"}};
    if (three_lanes) { b.emplace_back("lanes:forward", "2"); b.emplace_back("lanes:backward", "1"); }
    g.ways = {way(10, {1, 2}, a), way(11, {2, 3}, b)};
    for (const auto& w : g.ways) for (std::size_t i = 1; i < w.node_ids.size(); ++i)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i - 1), w.node_ids[i - 1], w.node_ids[i]});
    return g;
}
Result<RoadGeomTile> build(const RoadGraph& world) {
    auto in = g2m_test::road_geom_inputs(world, kKey, true); REQUIRE(in);
    std::vector<HeightTile> heights(in->dem_keys.size());
    std::vector<const HeightTile*> views;
    for (std::size_t i = 0; i < heights.size(); ++i) { heights[i].key = in->dem_keys[i]; g2m_test::fill_dem(heights[i], {}); views.push_back(&heights[i]); }
    const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
    RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
    RoadLaneSurfaceOptions options; options.enabled = true;
    return build_road_geom_tile(in->tile, *dem, limits, &in->context, builtin_road_rules_de(), {}, nullptr, {}, options);
}
// The road bed's lateral width at the tile easting x: the extent of the asphalt vertices (no verge, no overlay) within 0.4 m of it.
double bed_width_at(const world::RoadRibbonTile& ribbon, double x) {
    double lo = 1e9, hi = -1e9;
    for (const auto& v : ribbon.vertices) {
        if (v.verge != 0 || std::abs(static_cast<double>(v.x) - x) > 0.4) continue;
        lo = std::min(lo, static_cast<double>(v.y)); hi = std::max(hi, static_cast<double>(v.y));
    }
    return hi - lo;
}
world::RoadRibbonTile ribbons(const RoadGeomTile& tile) {
    world::RoadRibbonOptions options;
    options.drape = world::RibbonDrape::PointSampled;
    return world::build_road_ribbons(tile, kKey, [](double, double) -> std::optional<double> { return 100.0; }, 0.018, {}, options);
}
} // namespace

TEST_CASE("LC1 a 2 -> 3 lane change tapers in the ribbons: no step at the node, 7.0 m far before and 10.5 m far after", "[world][road_ribbons][lane_count]") {
    const auto tile = build(scene(true)); REQUIRE(tile);
    REQUIRE(tile->encoding == kRoadGeomEncodingLaneSurfaces);
    bool solved = false;
    for (std::size_t i = 0; i < tile->entries.size(); ++i) solved = solved || lane_record_of(*tile, i);
    REQUIRE(solved);   // the lane-surface pass governs the node; without a record the test would not tell the two builders apart
    const auto ribbon = ribbons(*tile);
    const double x = 500.0;
    const double far_before = bed_width_at(ribbon, x - 70), far_after = bed_width_at(ribbon, x + 70);
    CHECK(std::abs(far_before - 7.0) < 0.05);
    CHECK(std::abs(far_after - 10.5) < 0.05);
    const double near_before = bed_width_at(ribbon, x - 1.0), near_after = bed_width_at(ribbon, x + 1.0);
    CHECK(std::abs(near_after - near_before) < 0.1);                         // no step at the node
    CHECK(bed_width_at(ribbon, x - 15) > far_before + 0.05);                 // the widening starts before the node ...
    CHECK(bed_width_at(ribbon, x + 10) < far_after - 0.05);                  // ... and ends after it
    double prev = bed_width_at(ribbon, x - 40);
    for (double dx = -39; dx <= 40; dx += 1.0) {                             // monotone, no jump above 0.3 m per metre anywhere
        const double w = bed_width_at(ribbon, x + dx);
        CHECK(w >= prev - 0.05); CHECK(w - prev < 0.3);
        prev = w;
    }
}

TEST_CASE("LC2 no lane-count change: a constant bed", "[world][road_ribbons][lane_count]") {
    const auto tile = build(scene(false)); REQUIRE(tile);
    const auto ribbon = ribbons(*tile);
    for (const double dx : {-60.0, -20.0, -1.0, 1.0, 20.0, 60.0}) CHECK(std::abs(bed_width_at(ribbon, 500.0 + dx) - 7.0) < 0.05);
}

TEST_CASE("LC3 the paint edge lines follow the tapered bed: a constant 0.175 m inside its edge at -30 m, the node and +20 m", "[world][road_paint][lane_count]") {
    const auto tile = build(scene(true)); REQUIRE(tile);
    const auto ribbon = ribbons(*tile);
    const auto paint = world::build_road_paint(ribbon);
    CHECK(paint.complete);
    for (const double x : {470.0, 480.0, 499.0, 501.0, 510.0, 520.0, 530.0}) {
        std::vector<double> ys;
        double lo = 1e9, hi = -1e9;
        for (std::size_t i = 0; i < ribbon.vertices.size(); ++i) {
            const auto& v = ribbon.vertices[i];
            if (v.verge != 0 || std::abs(static_cast<double>(v.x) - x) > 0.4) continue;
            lo = std::min(lo, static_cast<double>(v.y)); hi = std::max(hi, static_cast<double>(v.y));
        }
        for (std::size_t i = ribbon.vertices.size(); i < paint.mesh.vertices.size(); ++i) {
            const auto& v = paint.mesh.vertices[i];
            if (std::abs(static_cast<double>(v.x) - x) > 0.4) continue;
            ys.push_back(static_cast<double>(v.y));
        }
        std::sort(ys.begin(), ys.end());
        REQUIRE_FALSE(ys.empty());
        CHECK(std::abs((ys.front() - lo) - 0.175) < 0.02);   // the edge line sits 0.175 m inside the bed edge, left and right
        CHECK(std::abs((hi - ys.back()) - 0.175) < 0.02);
    }
}
