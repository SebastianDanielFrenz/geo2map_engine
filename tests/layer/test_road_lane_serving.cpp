// Street fidelity P3 phase R5, deriver core (D1): build_road_geom_tile with the lane-surface pass (road_lane_serving.h, design
// docs/street_fidelity/p3_lane_surface_design.md 2.7, plan roads1_r5_plan.md E4 / E8 part). The pass off leaves every tile as before;
// on, a solved way's entries are its whole-way solve cut at the stretch stations (frame (a)), stored exactly up to the mm grid.
#include "road_fixture.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_lane_serving.h"
#include "g2m/layer/road_lane_surface.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <string>

using namespace g2m;
namespace {
const geo::UtmZone zone{32, geo::Hemisphere::North};
constexpr std::int64_t m = 1000;
using Tags = std::vector<std::pair<std::string, std::string>>;
RoadGraphWay way(std::int64_t id, std::vector<std::int64_t> nodes, Tags tags) {
    std::sort(tags.begin(), tags.end());
    return RoadGraphWay{id, 3, std::move(nodes), std::move(tags)};
}
Tags oneway(int lanes, const char* hw = "trunk") { return {{"highway", hw}, {"oneway", "yes"}, {"lanes", std::to_string(lanes)}}; }
RoadGraph graph_of(std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts, std::vector<RoadGraphWay> ways) {
    RoadGraph g;
    for (const auto& [id, p] : pts) g.nodes.push_back({id, {(p.first + 500) * m, (p.second + 500) * m}});
    std::sort(g.nodes.begin(), g.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    std::sort(ways.begin(), ways.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    g.ways = std::move(ways);
    for (const auto& w : g.ways) for (std::size_t i = 1; i < w.node_ids.size(); ++i)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i - 1), w.node_ids[i - 1], w.node_ids[i]});
    return g;
}
// A trunk forking into a 2-lane trunk and a 1-lane link (the AA1 fixture of test_road_lane_profile.cpp, shifted into tile (0, 0)); a
// second link leaves the first at node 5, so way 12 has an interior junction and two entries.
RoadGraph fork_graph() {
    return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {5, {10, -3}}, {4, {240, -100}}, {9, {80, -120}}},
                    {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link")),
                     way(14, {5, 9}, oneway(1, "trunk_link"))});
}
// roads.geom of tile (0, 0) the way the deriver builds it (geometry_in_tile), the lane-surface pass on or off; `plain` calls
// build_road_geom_tile without the option argument at all.
Result<RoadGeomTile> build(const RoadGraph& world, bool lanes, bool plain = false) {
    const TileKey key{zone, 2, 0, 0};
    auto in = g2m_test::road_geom_inputs(world, key, true); REQUIRE(in);
    std::vector<HeightTile> heights(in->dem_keys.size());
    std::vector<const HeightTile*> views;
    for (std::size_t i = 0; i < heights.size(); ++i) { heights[i].key = in->dem_keys[i]; g2m_test::fill_dem(heights[i], {}); views.push_back(&heights[i]); }
    const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
    RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
    if (plain) return build_road_geom_tile(in->tile, *dem, limits, &in->context);
    RoadLaneSurfaceOptions options; options.enabled = lanes;
    return build_road_geom_tile(in->tile, *dem, limits, &in->context, builtin_road_rules_de(), {}, nullptr, {}, options);
}
} // namespace

TEST_CASE("SV1 the lane-surface pass off builds the tile as before; on, a tile without linked ends differs only in its encoding", "[layer][roads][lane_surface]") {
    // a single way: no node shared by two ways, so no component and every entry kind 0
    const auto g = graph_of({{1, {-400, 0}}, {2, {400, 0}}}, {way(10, {1, 2}, oneway(2))});
    const auto off = build(g, false); REQUIRE(off);
    const auto plain = build(g, false, true); REQUIRE(plain);
    const auto a = encode_road_geom(*off), b = encode_road_geom(*plain); REQUIRE(a); REQUIRE(b);
    CHECK(*a == *b);
    CHECK(off->encoding == kRoadGeomEncodingTunnels);
    const auto on = build(g, true); REQUIRE(on);
    CHECK(on->encoding == kRoadGeomEncodingLaneSurfaces);
    REQUIRE(on->lane_surfaces.entries.size() == on->entries.size());
    for (const auto& e : on->lane_surfaces.entries) CHECK_FALSE(e);
    CHECK(on->lane_surfaces.components.empty());
    const auto c = encode_road_geom(*on); REQUIRE(c);
    REQUIRE(c->sections.size() == a->sections.size() + 2);   // sections 8 (empty decks) and 9
    for (std::size_t i = 0; i < a->sections.size(); ++i) CHECK(c->sections[i].data == a->sections[i].data);
    const auto back = decode_road_geom(*c); REQUIRE(back);
    CHECK(back->lane_surfaces == on->lane_surfaces);
}

TEST_CASE("SV2 a solved way's entries are its whole-way solve cut at the stretch stations, exact up to the mm grid", "[layer][roads][lane_surface]") {
    const auto g = fork_graph();
    const auto tile = build(g, true); REQUIRE(tile);
    REQUIRE(tile->encoding == kRoadGeomEncodingLaneSurfaces);
    // the reference: the same solve over the same graph
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto served = solve_lane_surfaces(*b, builtin_road_rules_de()); REQUIRE(served);
    REQUIRE_FALSE(served->ways.empty());
    const auto limits = lane_profile_fit_limits(builtin_road_rules_de(), builtin_lane_profile_rules_de());
    std::size_t kind1 = 0, cut_entries = 0;
    for (std::size_t i = 0; i < tile->entries.size(); ++i) {
        const auto& e = tile->entries[i];
        const auto* sw = served->find(e.way_id);
        const auto& rec = tile->lane_surfaces.entries[i];
        if (!sw) { CHECK_FALSE(rec); continue; }
        CAPTURE(e.way_id, e.decline ? e.decline->message : std::string());
        REQUIRE(e.profile); REQUIRE(e.cross_section); REQUIRE(rec);
        ++kind1;
        // the entry's reference is the solver frame's stretch fit
        const auto ref = b->fit_stretch(e.way_id, e.stretch, limits); REQUIRE(ref);
        CHECK(ref->length_m == e.profile->reference.length_m);
        // the cut: the way's earlier stretches summed in order, as RoadReferenceBuilder::fit does
        double cut = 0;
        for (std::size_t j = 0; j < i; ++j) if (tile->entries[j].way_id == e.way_id) cut += tile->entries[j].profile->reference.length_m;
        if (cut > 0) ++cut_entries;
        CAPTURE(e.way_id, cut);
        // section 3 holds the free cross-section
        CHECK(e.cross_section->bands == sw->profile.free.bands);
        REQUIRE(rec->width.size() == sw->profile.width.size());
        double worst = 0;
        for (double s = 0; s <= ref->length_m; s += 1.0) {
            double off = 0;
            for (const auto& p : rec->offset) off += lane_part_function(p).at(s);
            worst = std::max(worst, std::abs(off - sw->profile.offset_m(s + cut)));
            for (std::size_t band = 0; band < rec->width.size(); ++band) {
                double w = 0;
                for (const auto& p : rec->width[band]) w += lane_part_function(p).at(s);
                double want = 0;
                for (const auto& p : sw->profile.width[band]) want += p.f.at(s + cut);
                worst = std::max(worst, std::abs(w - want));
            }
        }
        CAPTURE(worst);
        CHECK(worst <= 0.0015);   // mm rounding of the stations and values
    }
    CHECK(kind1 >= 4);
    CHECK(cut_entries >= 1);
    // the tile round trips
    const auto body = encode_road_geom(*tile); REQUIRE(body);
    const auto back = decode_road_geom(*body); REQUIRE(back);
    CHECK(back->lane_surfaces == tile->lane_surfaces);
    const auto again = encode_road_geom(*back); REQUIRE(again);
    CHECK(*again == *body);
}
