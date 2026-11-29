// Street fidelity P3 phase R5, deriver core (D1): build_road_geom_tile with the lane-surface pass (road_lane_serving.h, design
// docs/street_fidelity/p3_lane_surface_design.md 2.7, plan roads1_r5_plan.md E4 / E8 part). The pass off leaves every tile as before;
// on, a solved way's entries are its whole-way solve cut at the stretch stations (frame (a)), stored exactly up to the mm grid.
#include "road_fixture.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_lane_serving.h"
#include "g2m/layer/road_lane_surface.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/layer/terrain_carve.h"
#include "g2m/core/hash.h"
#include <set>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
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
// ---- D2: the deriver and its lane-surface ring walk ----
InputTile input_tile(std::string layer, TileKey key, const TileBody& body, VerticalDatum datum = VerticalDatum::None) {
    InputTile out; out.ref = {std::move(layer), key}; out.body = *encode_body(body);
    TileHeader h; h.layer = out.ref.layer; h.layer_version = 1; h.key = key; h.datum = datum;
    h.body_size = out.body.size(); h.body_hash = content_hash(out.body); out.header = h; return out;
}
// The server protocol (inputs_for, then additional_inputs_for until nothing new, then derive) over `world` with a flat DEM;
// `graph_tiles` receives the roads.graph tiles the deriver asked for.
// `drop` (sabotage): that tile's roads.graph is served without its ways. `absent`: those roads.graph tiles are outside the
// release's coverage (no header, the server's outside_coverage flag set).
RoadGeomTile derive_tile(const RoadGraph& world, const TileKey& target, bool lanes, std::vector<TileKey>* graph_tiles = nullptr,
                         const TileKey* drop = nullptr, const std::vector<TileKey>* absent = nullptr) {
    RoadGeomDeriver deriver(RoadGeomDeriverOptions{lanes});
    std::vector<InputTile> inputs;
    const auto resolve = [&](const InputTileRef& ref) {
        if (ref.layer == kRoadGraphLayer) {
            if (absent && std::find(absent->begin(), absent->end(), ref.key) != absent->end()) {
                InputTile out; out.ref = ref; out.outside_coverage = true; return out;
            }
            auto g = select_road_graph_tile(world, ref.key); REQUIRE(g);
            if (drop && ref.key == *drop) { g->graph.nodes.clear(); g->graph.ways.clear(); g->graph.edges.clear(); g->owned_edges.clear(); g->restrictions.clear(); }
            return input_tile(ref.layer, ref.key, *encode_road_graph(*g));
        }
        HeightTile t; t.key = ref.key; t.h.fill(25600);
        return input_tile(ref.layer, ref.key, *encode_height_tile(t), VerticalDatum::DHHN2016);
    };
    for (const auto& ref : deriver.inputs_for(target)) inputs.push_back(resolve(ref));
    const auto sort_inputs = [&] { std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; }); };
    sort_inputs();
    for (std::size_t stage = 0; stage < deriver.discovery_stages(); ++stage) {
        const auto more = deriver.additional_inputs_for({target, 0, inputs}); REQUIRE(more);
        std::size_t added = 0;
        for (const auto& ref : *more) {
            if (std::any_of(inputs.begin(), inputs.end(), [&](const auto& in) { return in.ref == ref; })) continue;
            inputs.push_back(resolve(ref)); ++added;
        }
        sort_inputs();
        if (added == 0) break;
    }
    if (graph_tiles) for (const auto& in : inputs) if (in.ref.layer == kRoadGraphLayer) graph_tiles->push_back(in.ref.key);
    const auto result = deriver.derive({target, 0, inputs});
    if (!result) FAIL(result.error().message);
    const auto body = decode_body(result->body); REQUIRE(body);
    auto tile = decode_road_geom(*body); REQUIRE(tile);
    return *tile;
}
geom::PointMm at(double x, double y) { return geom::PointMm{std::llround(x * m), std::llround(y * m)}; }
RoadGraph with_edges(RoadGraph g, std::vector<RoadGraphWay> ways) {
    std::sort(g.nodes.begin(), g.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    std::sort(ways.begin(), ways.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    g.ways = std::move(ways);
    for (const auto& w : g.ways) for (std::size_t i = 1; i < w.node_ids.size(); ++i)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i - 1), w.node_ids[i - 1], w.node_ids[i]});
    return g;
}
// Tiles are 1024 m (level 2), y at 500 m. A 3-lane trunk forks at x = 1000 m (tile 0) into a 2-lane trunk (ways 10, 15) and a
// 1-lane link (ways 12, 13, 10 m to the side) that merges back at x = 2300 m (tile 2), leaving with 3 lanes (way 21). The link
// reaches its nose, so fork and merge are separate components and the link's way 12 is anchored between them. Tile 0's stage-1
// context (the tiles of its ways' nodes) stops at tile 1, whose graph (128 m halo, to x = 2176 m) does not hold way 21: only the
// ring walk (2 * component_max_extent_m + shared_max_m) brings tile 2.
RoadGraph rejoin_graph() {
    RoadGraph g;
    g.nodes = {{1, at(900, 500)}, {2, at(1000, 500)}, {3, at(1600, 500)}, {5, at(1200, 490)}, {9, at(2100, 490)}, {6, at(2300, 500)},
               {8, at(2450, 500)}};
    return with_edges(std::move(g), {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(15, {3, 6}, oneway(2)),
        way(12, {2, 5}, oneway(1, "trunk_link")), way(13, {5, 9, 6}, oneway(1, "trunk_link")), way(21, {6, 8}, oneway(3))});
}
// A 2-lane trunk (way 11) takes a 1-lane link (31) at x = 1000 m and runs on as the 3-lane trunk way 10 to x = 2100 m, where a
// 1-lane link (32) leaves and the trunk goes on with 2 lanes (15). Way 10 is anchored: its start lies in the merge's component,
// its end in the diverge's. `slow_diverge` (E7c): link 32 drifts off over 400 m, so the diverge's claim (and component extent)
// is larger than the merge's.
RoadGraph chain_graph(bool slow_diverge = false) {
    RoadGraph g;
    g.nodes = {{1, at(800, 500)}, {4, at(800, 488)}, {2, at(1000, 500)}, {3, at(2100, 500)},
               {6, slow_diverge ? at(2500, 500) : at(2300, 500)}, {7, slow_diverge ? at(2500, 488) : at(2300, 488)}};
    return with_edges(std::move(g), {way(11, {1, 2}, oneway(2)), way(31, {4, 2}, oneway(1, "trunk_link")), way(10, {2, 3}, oneway(3)),
        way(15, {3, 6}, oneway(2)), way(32, {3, 7}, oneway(1, "trunk_link"))});
}
// Coverage edge (ROADS ruling 2026-11-25, 2b). Tiles 1024 m, y at 1500 m, traffic westward. A 2-lane trunk (11) and a 1-lane link
// (31) come from tile 4 and merge at node 2 (x = 3950 m, tile 3) into the 3-lane trunk way 10, which runs through tiles 2 and 1 to
// node 6 (x = 1324 m, tile 1), where it diverges into a 2-lane trunk (15) and a 1-lane link (32). Tile 3 is outside coverage, so
// ways 11 and 31 are known only from tile 4's copy. Way 40, an unrelated road from tile 2 to tile 4, makes tile 2's stage-1 context
// pull tile 4; tile 1's never does. Way 10 is anchored between the merge (at the absent node 2) and the diverge (covered).
RoadGraph coverage_edge_graph() {
    RoadGraph g;
    g.nodes = {{1, at(4150, 1500)}, {4, at(4150, 1488)}, {2, at(3950, 1500)}, {5, at(2100, 1500)}, {6, at(1324, 1500)},
               {7, at(1124, 1500)}, {8, at(1124, 1488)}, {20, at(2900, 1800)}, {21, at(4400, 1800)}};
    return with_edges(std::move(g), {way(11, {1, 2}, oneway(2)), way(31, {4, 2}, oneway(1, "trunk_link")), way(10, {2, 5, 6}, oneway(3)),
        way(15, {6, 7}, oneway(2)), way(32, {6, 8}, oneway(1, "trunk_link")), way(40, {20, 21}, oneway(1, "secondary"))});
}
// A way's entries with their section-9 records, in tile order.
std::vector<std::pair<RoadGeomEntry, std::optional<LaneSurfaceRecord>>> records_of(const RoadGeomTile& tile, std::int64_t way_id) {
    std::vector<std::pair<RoadGeomEntry, std::optional<LaneSurfaceRecord>>> out;
    for (std::size_t i = 0; i < tile.entries.size(); ++i)
        if (tile.entries[i].way_id == way_id) out.emplace_back(tile.entries[i], tile.lane_surfaces.entries[i]);
    return out;
}
// Two entries carry the same geometry: profile reference length, cross-section and decline state.
bool same_entry(const RoadGeomEntry& x, const RoadGeomEntry& y) {
    if (x.profile.has_value() != y.profile.has_value() || x.decline.has_value() != y.decline.has_value()) return false;
    if (x.profile && x.profile->reference.length_m != y.profile->reference.length_m) return false;
    return x.cross_section == y.cross_section;
}
// The reference line as roads.geom stores it (join_end is construction data and not encoded): bit-equal or not.
bool same_reference(const RoadReferenceLine& a, const RoadReferenceLine& b) {
    if (a.length_m != b.length_m || a.anchors.size() != b.anchors.size() || a.segments.size() != b.segments.size()) return false;
    for (std::size_t i = 0; i < a.anchors.size(); ++i)
        if (a.anchors[i].node_id != b.anchors[i].node_id || a.anchors[i].station_m != b.anchors[i].station_m) return false;
    for (std::size_t i = 0; i < a.segments.size(); ++i) {
        const auto &x = a.segments[i], &y = b.segments[i];
        const auto &c = x.curve, &d = y.curve;
        if (x.original_pair_index != y.original_pair_index || x.station_m != y.station_m || x.piece_index != y.piece_index ||
            x.break_before != y.break_before || c.x0 != d.x0 || c.y0 != d.y0 || c.heading0 != d.heading0 || c.length != d.length ||
            c.curvature0 != d.curvature0 || c.curvature_rate != d.curvature_rate) return false;
    }
    return a.fitted_min_radius_m == b.fitted_min_radius_m && a.requested_min_radius_m == b.requested_min_radius_m &&
           a.curvature_exception == b.curvature_exception;
}
// For every way two tiles both serve: entries whose reference lines differ (stretch by stretch), and the number compared.
std::pair<std::size_t, std::size_t> reference_differences(const RoadGeomTile& a, const RoadGeomTile& b) {
    std::size_t compared = 0, differ = 0;
    for (const auto& x : a.entries)
        for (const auto& y : b.entries) {
            if (x.way_id != y.way_id || x.stretch.start_ref != y.stretch.start_ref || x.stretch.end_ref != y.stretch.end_ref) continue;
            if (!x.profile || !y.profile) { differ += x.profile.has_value() != y.profile.has_value(); ++compared; continue; }
            ++compared;
            if (!same_reference(x.profile->reference, y.profile->reference)) ++differ;
        }
    return {compared, differ};
}
const LaneComponentRecord* component_in(const RoadGeomTile& tile, std::int64_t id) {
    for (const auto& c : tile.lane_surfaces.components) if (c.id == id) return &c;
    return nullptr;
}
} // namespace

// The solver's own parts of a kind-1 record: the join ramps kept at a free end (ROADS ruling 1 and its R6 item 9 amendment, an
// aux lane ramping back to encoding 10's width) are added at storage only, so they are removed before comparing with the solve.
LaneSurfaceRecord solver_parts(LaneSurfaceRecord r, const ServedLaneWay& sw) {
    const auto kept = [&](const LanePartRecord& p) {
        return (sw.start_free && p.node_id == sw.start_node) || (sw.end_free && p.node_id == sw.end_node);
    };
    const auto strip = [&](std::vector<LanePartRecord>& v) { v.erase(std::remove_if(v.begin(), v.end(), kept), v.end()); };
    strip(r.offset);
    for (auto& band : r.width) strip(band);
    return r;
}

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
        const auto own = solver_parts(*rec, *sw);
        REQUIRE(own.width.size() == sw->profile.width.size());
        double worst = 0;
        for (double s = 0; s <= ref->length_m; s += 1.0) {
            double off = 0;
            for (const auto& p : own.offset) off += lane_part_function(p).at(s);
            worst = std::max(worst, std::abs(off - sw->profile.offset_m(s + cut)));
            for (std::size_t band = 0; band < own.width.size(); ++band) {
                double w = 0;
                for (const auto& p : own.width[band]) w += lane_part_function(p).at(s);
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

TEST_CASE("E8 the consumer API on a kind-1 entry is the solver's served_boundaries, read from the record alone", "[layer][roads][lane_surface]") {
    const auto g = fork_graph();
    const auto tile = build(g, true); REQUIRE(tile);
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto served = solve_lane_surfaces(*b, builtin_road_rules_de()); REQUIRE(served);
    // the reference: the solver's own served_boundaries over the same plan
    const auto& rr = builtin_road_rules_de();
    const auto plan = plan_road_surfaces(*b, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), builtin_lane_profile_rules_de(), plan);
    std::size_t kind1 = 0, opened = 0;
    double worst = 0, worst_api = 0, blind = 0;
    for (std::size_t i = 0; i < tile->entries.size(); ++i) {
        const auto& e = tile->entries[i];
        const auto& rec = tile->lane_surfaces.entries[i];
        if (!rec) continue;
        const auto* sw = served->find(e.way_id); REQUIRE(sw);
        REQUIRE(e.cross_section); REQUIRE(e.profile);
        ++kind1;
        if (!rec->open.empty()) ++opened;
        double cut = 0;
        for (std::size_t j = 0; j < i; ++j) if (tile->entries[j].way_id == e.way_id) cut += tile->entries[j].profile->reference.length_m;
        const auto& xs = *e.cross_section;
        const std::size_t n = xs.bands.size();
        const auto ev = solver_parts(*rec, *sw);
        auto shut = ev; shut.open.clear();   // the recorded sabotage: open sides ignored
        std::vector<double> got(n + 1), want(n + 1), closed(n + 1);
        CAPTURE(e.way_id, cut);
        for (double s = 0; s <= e.profile->reference.length_m; s += 0.25) {
            REQUIRE(lane_surface_boundaries(xs, ev, s, got));
            REQUIRE(solver.served_boundaries(e.way_id, &sw->profile, sw->closed, s + cut, want, cut, builtin_lane_surface_limits_de().station_step_mm));
            REQUIRE(lane_surface_boundaries(xs, shut, s, closed));
            for (std::size_t k = 0; k <= n; ++k) {
                worst = std::max(worst, std::abs(got[k] - want[k]));
                blind = std::max(blind, std::abs(closed[k] - want[k]));
            }
            // the consumer API reads the same boundaries
            const auto f = carve_footprint(xs, s, &ev);
            worst_api = std::max({worst_api, std::abs(f.outer_left - got[0]), std::abs(f.outer_right - got[n])});
        }
    }
    CAPTURE(worst, worst_api, blind);
    CHECK(kind1 >= 4);
    CHECK(opened >= 1);
    CHECK(worst <= 0.0015);      // the mm grid of the record (stations, values, open ends)
    CHECK(worst_api == 0.0);
    CHECK(blind > 0.5);          // without the open sides the facing bands stand: the test sees them
}

TEST_CASE("E8b served_boundaries takes the record's open-interval ends: an end between stations", "[layer][roads][lane_surface]") {
    // ROADS ruling 3: the record rounds each open-interval end to the station grid relative to the entry's cut; the solver's
    // served_boundaries, given the same cut and step, must use the same ends (lane_station_round_mm, shared). A coarse station step
    // and a cut off the grid put the ends between stations, so an unrounded end (the recorded sabotage) shows in the edge-band ramp.
    const auto g = fork_graph();
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto& rr = builtin_road_rules_de();
    const auto served = solve_lane_surfaces(*b, rr); REQUIRE(served);
    const auto plan = plan_road_surfaces(*b, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), builtin_lane_profile_rules_de(), plan);
    auto coarse = builtin_lane_surface_limits_de();
    coarse.station_step_mm = 1000;   // test-only: a coarse grid makes the half-step end shift visible
    std::size_t opened = 0;
    double worst = 0, raw_worst = 0, moved = 0;
    std::size_t samples = 0;
    for (const auto& sw : served->ways) {
        if (sw.open.empty()) continue;
        const double cut = 0.3217, len = sw.profile.length_m - cut;
        const auto rec = lane_surface_record(sw, cut, len, coarse); REQUIRE(rec);
        if (rec->open.empty()) continue;
        ++opened;
        const auto& xs = sw.profile.free;
        const std::size_t n = xs.bands.size();
        std::vector<double> got(n + 1), want(n + 1), raw(n + 1);
        CAPTURE(sw.way_id);
        std::vector<double> c0(n + 1), c1(n + 1), c2(n + 1);
        const double h = static_cast<double>(coarse.station_step_mm) / 1000.0;
        for (double s = 0; s <= len; s += 0.01) {
            // only where the parts are flat over a station step either side: there the knot rounding adds nothing
            REQUIRE(sw.profile.boundaries_at(s + cut, c0));
            REQUIRE(sw.profile.boundaries_at(std::max(0.0, s + cut - h), c1));
            REQUIRE(sw.profile.boundaries_at(std::min(sw.profile.length_m, s + cut + h), c2));
            bool flat = true;
            for (std::size_t k = 0; k <= n; ++k) flat = flat && c1[k] == c0[k] && c2[k] == c0[k];
            if (!flat) continue;
            ++samples;
            REQUIRE(lane_surface_boundaries(xs, *rec, s, got));
            REQUIRE(solver.served_boundaries(sw.way_id, &sw.profile, sw.closed, s + cut, want, cut, coarse.station_step_mm));
            REQUIRE(solver.served_boundaries(sw.way_id, &sw.profile, sw.closed, s + cut, raw));
            for (std::size_t k = 0; k <= n; ++k) {
                worst = std::max(worst, std::abs(got[k] - want[k]));
                raw_worst = std::max(raw_worst, std::abs(got[k] - raw[k]));
                moved = std::max(moved, std::abs(want[k] - raw[k]));
            }
        }
    }
    CAPTURE(opened, samples, worst, raw_worst, moved);
    CHECK(opened >= 1);
    CHECK(samples > 1000);
    CHECK(worst <= 0.0015);      // the mm grid of the values; the open ends are the record's own
    CHECK(raw_worst > 0.01);     // the sabotage: the solver's unrounded ends miss the record's by up to half a station step
}

TEST_CASE("E6 a mixed tile: a solved way's free end keeps encoding 10's join ramp, so its edges meet the fallback ways as before", "[layer][roads][lane_surface]") {
    // chain_graph(true) with a 250 m extent bound (E7c): the merge's component is solved, the slow diverge's falls back, so way 10
    // is kind 1 with its end node 3 free and ways 15 and 32 leave node 3 as kind 0. Tile (2, 0) holds node 3.
    const auto world = chain_graph(true);
    auto sr = builtin_surface_plan_rules_de();
    sr.component_max_extent_m = 250;
    LaneSurfaceRules rules; rules.surface = &sr;
    const TileKey key{zone, 2, 2, 0};
    const auto make = [&](bool lanes) {
        auto in = g2m_test::road_geom_inputs(world, key, true); REQUIRE(in);
        std::vector<HeightTile> heights(in->dem_keys.size());
        std::vector<const HeightTile*> views;
        for (std::size_t i = 0; i < heights.size(); ++i) { heights[i].key = in->dem_keys[i]; g2m_test::fill_dem(heights[i], {}); views.push_back(&heights[i]); }
        const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
        RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
        RoadLaneSurfaceOptions options; options.enabled = lanes; options.rules = &rules;
        auto tile = build_road_geom_tile(in->tile, *dem, limits, &in->context, builtin_road_rules_de(), {}, nullptr, {}, options);
        REQUIRE(tile);
        return std::move(*tile);
    };
    const auto ten = make(false), eleven = make(true);
    REQUIRE(eleven.encoding == 11);
    // the last entry of a way and its record (if any)
    const auto last_of = [](const RoadGeomTile& tile, std::int64_t way_id) {
        std::size_t found = tile.entries.size();
        for (std::size_t i = 0; i < tile.entries.size(); ++i) if (tile.entries[i].way_id == way_id) found = i;
        REQUIRE(found < tile.entries.size());
        REQUIRE(tile.entries[found].profile); REQUIRE(tile.entries[found].cross_section);
        return found;
    };
    const std::size_t i10 = last_of(ten, 10), j10 = last_of(eleven, 10);
    REQUIRE(lane_record_of(eleven, j10));
    for (const std::int64_t w : {15, 32}) {
        const std::size_t i = last_of(eleven, w);
        CHECK_FALSE(lane_record_of(eleven, i));
        CHECK(eleven.entries[i].cross_section == ten.entries[last_of(ten, w)].cross_section);   // kind 0: served as encoding 10
    }
    // way 10's boundaries at its end (node 3) as world points: encoding 10 vs the kind-1 record, and the record without the kept
    // ramps (the recorded sabotage: no ruling-1 translation)
    const auto points = [](const RoadGeomEntry& e, const LaneSurfaceRecord* rec) {
        const auto& xs = *e.cross_section; const double s = e.profile->reference.length_m;
        std::vector<double> b(xs.bands.size() + 1);
        if (rec) REQUIRE(lane_surface_boundaries(xs, *rec, s, b)); else REQUIRE(xs.boundaries_at(s, b));
        std::vector<LateralPoint> out;
        for (const double tt : b) { const auto pt = lateral_point(e.profile->reference, s, tt); REQUIRE(pt); out.push_back(*pt); }
        return out;
    };
    const auto& rec = *lane_record_of(eleven, j10);
    auto bare = rec;
    std::int64_t end_node = 0;
    {
        const auto builder = RoadReferenceBuilder::make(world); REQUIRE(builder);
        const auto served = solve_lane_surfaces(*builder, builtin_road_rules_de(), rules); REQUIRE(served);   // held: find() points into it
        const auto* sw = served->find(10);
        REQUIRE(sw); CHECK_FALSE(sw->start_free); CHECK(sw->end_free); end_node = sw->end_node;
    }
    std::size_t kept = 0;
    const auto strip = [&](std::vector<LanePartRecord>& parts) {
        const auto n = parts.size();
        parts.erase(std::remove_if(parts.begin(), parts.end(), [&](const LanePartRecord& p) { return p.node_id == end_node; }), parts.end());
        kept += n - parts.size();
    };
    strip(bare.offset); for (auto& band : bare.width) strip(band);
    const auto want = points(ten.entries[i10], nullptr), got = points(eleven.entries[j10], &rec), blind = points(eleven.entries[j10], &bare);
    REQUIRE(want.size() == got.size());
    double worst = 0, worst_blind = 0;
    for (std::size_t k = 0; k < want.size(); ++k) {
        worst = std::max(worst, std::hypot(got[k].x - want[k].x, got[k].y - want[k].y));
        worst_blind = std::max(worst_blind, std::hypot(blind[k].x - want[k].x, blind[k].y - want[k].y));
    }
    CAPTURE(worst, worst_blind, kept);
    CHECK(kept >= 1);
    CHECK(worst <= 0.001);
    CHECK(worst_blind > 0.01);
}

TEST_CASE("E6c an aux lane at a free end without an encoding-10 ramp ramps back to encoding 10's width over the relax length, outer edge only", "[layer][roads][lane_surface]") {
    // fork_graph: way 11 (3 trunk lanes) is the single arm of the fork at node 2, its right lane continues into the link (fork.drop),
    // so that lane takes the aux width (surface.aux_lane); its start node 1 is a dead end: free, and encoding 10 has no ramp there
    const auto g = fork_graph();
    const auto ten = build(g, false), eleven = build(g, true); REQUIRE(ten); REQUIRE(eleven);
    const auto first_of = [](const RoadGeomTile& t, std::int64_t id) {
        for (std::size_t i = 0; i < t.entries.size(); ++i) if (t.entries[i].way_id == id) return i;
        return t.entries.size();
    };
    const std::size_t i = first_of(*ten, 11), j = first_of(*eleven, 11);
    REQUIRE(i < ten->entries.size()); REQUIRE(j < eleven->entries.size());
    const auto& e10 = ten->entries[i]; const auto& e11 = eleven->entries[j];
    REQUIRE(e10.cross_section); REQUIRE(e11.cross_section); REQUIRE(e11.profile);
    REQUIRE(eleven->lane_surfaces.entries[j]);
    const auto& rec = *eleven->lane_surfaces.entries[j];
    const auto& x10 = *e10.cross_section; const auto& x11 = *e11.cross_section;
    REQUIRE(x10.bands.size() == x11.bands.size());
    // the aux lane: the one counted band whose served width differs (3.75 m encoding 10, 3.25 m aux); no ramp at node 1 in encoding 10
    std::size_t aux = x10.bands.size();
    for (std::size_t k = 0; k < x10.bands.size(); ++k)
        if (x10.bands[k].counted && x10.bands[k].width_mm != x11.bands[k].width_mm) { CHECK(aux == x10.bands.size()); aux = k; }
    REQUIRE(aux < x10.bands.size());
    const auto& sr = builtin_surface_plan_rules_de();
    const auto* grp = sr.aux_lane_group("trunk"); REQUIRE(grp);
    CHECK(x11.bands[aux].width_mm == grp->lane_mm);
    CHECK(x10.bands[aux].start.length_mm == 0);
    {
        const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
        const auto served = solve_lane_surfaces(*b, builtin_road_rules_de()); REQUIRE(served);
        const auto* sw = served->find(11); REQUIRE(sw); CHECK(sw->start_free);
    }
    // the record without its node-1 parts: the recorded sabotage (no amendment: the aux width stands at the free end)
    auto bare = rec;
    std::size_t stripped = 0;
    const auto strip = [&](std::vector<LanePartRecord>& v) {
        const auto n = v.size();
        v.erase(std::remove_if(v.begin(), v.end(), [](const LanePartRecord& p) { return p.node_id == 1; }), v.end());
        stripped += n - v.size();
    };
    strip(bare.offset); for (auto& band : bare.width) strip(band);
    CHECK(stripped >= 1);
    const std::size_t n = x11.bands.size();
    std::vector<double> want(n + 1), got(n + 1), blind(n + 1);
    REQUIRE(x10.boundaries_at(0.0, want));
    REQUIRE(lane_surface_boundaries(x11, rec, 0.0, got));
    REQUIRE(lane_surface_boundaries(x11, bare, 0.0, blind));
    double worst = 0, worst_blind = 0;
    // every band width at the free end is encoding 10's (the centre there is the solve's offset, so widths, not positions, are compared)
    for (std::size_t k = 0; k < n; ++k) {
        const double w10 = want[k] - want[k + 1];
        worst = std::max(worst, std::abs((got[k] - got[k + 1]) - w10));
        worst_blind = std::max(worst_blind, std::abs((blind[k] - blind[k + 1]) - w10));
    }
    // along the entry: the kept ramp moves only the boundaries outward of the aux lane (its inner boundary and every boundary on the
    // through side stay where the solve put them), and it is spent at the relax length: relax_m_per_m |d| clamped, 0.5 m -> relax_min_m
    const bool right = aux + 1 < n && x11.anchor.band < aux;
    double inner_moved = 0, beyond = 0;
    const double a = std::clamp(static_cast<double>(sr.relax_m_per_m) * 0.5, static_cast<double>(sr.relax_min_m), static_cast<double>(sr.relax_max_m));
    for (double s = 0; s <= e11.profile->reference.length_m; s += 1.0) {
        REQUIRE(lane_surface_boundaries(x11, rec, s, got));
        REQUIRE(lane_surface_boundaries(x11, bare, s, blind));
        for (std::size_t k = 0; k <= n; ++k) {
            const bool outward = right ? k > aux : k <= aux;
            if (!outward) inner_moved = std::max(inner_moved, std::abs(got[k] - blind[k]));
            if (s >= a) beyond = std::max(beyond, std::abs(got[k] - blind[k]));
        }
    }
    CAPTURE(aux, worst, worst_blind, inner_moved, beyond, a);
    CHECK(worst <= 0.001);
    CHECK(worst_blind > 0.4);
    CHECK(inner_moved <= 1e-9);
    CHECK(beyond <= 1e-9);
}

TEST_CASE("E6b the terrain carve merges each entry's record with it and reads kind-1 entries with their solved edges", "[layer][roads][lane_surface]") {
    // E6's mixed graph; the carve model of the level-0 tile holding node 3 loads every level-2 tile it needs, lane pass on.
    const auto world = chain_graph(true);
    auto sr = builtin_surface_plan_rules_de();
    sr.component_max_extent_m = 250;
    LaneSurfaceRules rules; rules.surface = &sr;
    const auto key0 = tile_key_at(zone, 0, 2090.0, 500.0); REQUIRE(key0);
    std::vector<RoadGeomTile> tiles;
    const auto keys = carve_road_geom_keys(*key0);
    tiles.reserve(keys.size());
    std::vector<CarveGeomInput> inputs;
    for (const auto& key : keys) {
        auto in = g2m_test::road_geom_inputs(world, key, true); REQUIRE(in);
        std::vector<HeightTile> heights(in->dem_keys.size());
        std::vector<const HeightTile*> views;
        for (std::size_t i = 0; i < heights.size(); ++i) { heights[i].key = in->dem_keys[i]; g2m_test::fill_dem(heights[i], {}); views.push_back(&heights[i]); }
        const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
        RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
        RoadLaneSurfaceOptions options; options.enabled = true; options.rules = &rules;
        auto tile = build_road_geom_tile(in->tile, *dem, limits, &in->context, builtin_road_rules_de(), {}, nullptr, {}, options);
        REQUIRE(tile);
        tiles.push_back(std::move(*tile));
        inputs.push_back({key, &tiles.back()});
    }
    std::vector<HeightTile> dems(9);
    std::array<const HeightTile*, 9> window{};
    for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        const auto i = static_cast<std::size_t>((dy + 1) * 3 + (dx + 1));
        dems[i].key = TileKey{key0->zone, 0, key0->x + dx, key0->y + dy}; g2m_test::fill_dem(dems[i], {}); window[i] = &dems[i];
    }
    const auto terrain = CarveTerrain::make(*key0, window, builtin_carve_default().smoothing); REQUIRE(terrain);
    const auto model = CarveModel::build(inputs, builtin_carve_default(), *terrain); REQUIRE(model);
    const auto& kept = model->kept_tile();
    REQUIRE(kept.lane_surfaces.entries.size() == kept.entries.size());
    // every merged entry carries the record of its source copy (the same in every tile, E7)
    std::size_t kind1 = 0, checked = 0;
    for (std::size_t i = 0; i < kept.entries.size(); ++i) {
        const auto& e = kept.entries[i];
        for (const auto& src : tiles) for (std::size_t j = 0; j < src.entries.size(); ++j) {
            const auto& f = src.entries[j];
            if (f.way_id != e.way_id || f.stretch.start_ref != e.stretch.start_ref || f.stretch.end_ref != e.stretch.end_ref) continue;
            CHECK(kept.lane_surfaces.entries[i] == src.lane_surfaces.entries[j]);
            ++checked;
        }
        if (lane_record_of(kept, i)) ++kind1;
    }
    CHECK(checked >= kept.entries.size());
    CHECK(kind1 >= 1);
    // a kind-1 entry's carve footprint is its solved one: with the record the paved edges differ from the free cross-section's
    // somewhere along way 10 (the merge's added lane), and the merged tile's footprint equals the source tile's
    std::size_t differ = 0;
    for (std::size_t i = 0; i < kept.entries.size(); ++i) {
        const auto* lane = lane_record_of(kept, i);
        if (!lane || kept.entries[i].way_id != 10) continue;
        const auto& xs = *kept.entries[i].cross_section;
        const double len = kept.entries[i].profile->reference.length_m;
        for (double s = 0; s <= len; s += 1.0) {
            const auto a = carve_footprint(xs, s, lane), b = carve_footprint(xs, s);
            if (std::fabs(a.paved_left - b.paved_left) > 0.01 || std::fabs(a.paved_right - b.paved_right) > 0.01) ++differ;
        }
    }
    CAPTURE(kind1, checked, differ);
    CHECK(differ > 0);
}

TEST_CASE("E7 the same way from two tiles gives identical bytes: the ring walk fetches the component's far tile", "[layer][roads][lane_surface]") {
    const auto world = rejoin_graph();
    const TileKey t0{zone, 2, 0, 0}, t1{zone, 2, 1, 0}, t2{zone, 2, 2, 0};
    // off: the deriver is as before (on is the default since ROADS R6)
    CHECK(RoadGeomDeriver(RoadGeomDeriverOptions{false}).discovery_stages() == 24);
    CHECK(RoadGeomDeriver(RoadGeomDeriverOptions{true}).discovery_stages() == 48);
    CHECK(RoadGeomDeriver{}.discovery_stages() == 48);
    CHECK(road_geom_config_text() == road_geom_config_text(RoadGeomDeriverOptions{true}));
    CHECK(road_geom_config_text(RoadGeomDeriverOptions{false}) != road_geom_config_text());
    std::vector<TileKey> read_off, read_on;
    const auto off = derive_tile(world, t0, false, &read_off);
    CHECK(off.encoding < kRoadGeomEncodingLaneSurfaces);
    CHECK(read_off == std::vector<TileKey>{t0, t1});
    // on: ways 10 and 12 lie in tiles 0 and 1; tile 1's stage-1 context already reaches tile 2, tile 0's needs the walk
    const auto a = derive_tile(world, t0, true, &read_on), b = derive_tile(world, t1, true);
    CHECK(read_on == std::vector<TileKey>{t0, t1, t2});
    REQUIRE(a.encoding == kRoadGeomEncodingLaneSurfaces);
    std::size_t solved = 0;
    for (const std::int64_t id : {10, 12}) {
        CAPTURE(id);
        const auto ra = records_of(a, id), rb = records_of(b, id);
        REQUIRE_FALSE(ra.empty());
        REQUIRE(ra.size() == rb.size());
        for (std::size_t i = 0; i < ra.size(); ++i) {
            CAPTURE(i);
            CHECK(same_entry(ra[i].first, rb[i].first));
            CHECK(ra[i].second == rb[i].second);
            if (!ra[i].second) continue;
            ++solved;
            for (const auto c : ra[i].second->components) {
                const auto* ca = component_in(a, c); const auto* cb = component_in(b, c);
                REQUIRE(ca); REQUIRE(cb); CHECK(*ca == *cb);
            }
        }
    }
    CHECK(solved >= 2);
}

TEST_CASE("E7b an anchored way in two solved components: both sides' parts, one marking run across the split", "[layer][roads][lane_surface]") {
    const auto world = chain_graph();
    const auto builder = RoadReferenceBuilder::make(world); REQUIRE(builder);
    const auto served = solve_lane_surfaces(*builder, builtin_road_rules_de()); REQUIRE(served);
    const auto* sw = served->find(10); REQUIRE(sw);
    REQUIRE(sw->components.size() == 2);
    CHECK(served->two_component_ways >= 1);
    CHECK(served->split_disagreements.empty());
    // the components themselves, solved as solve_lane_surfaces does
    const auto& sr = builtin_surface_plan_rules_de(); const auto& pr = builtin_lane_profile_rules_de();
    const auto plan = plan_road_surfaces(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr);
    LaneProfileSolver solver(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr, pr, plan);
    const auto mp = solve_components(solver, plan, sr, pr);
    const auto profile_in = [&](std::int64_t comp) -> const WayProfile* {
        for (std::size_t i = 0; i < mp.components.size(); ++i) if (mp.components[i].id == comp)
            for (const auto& w : mp.profiles[i].ways) if (w.way_id == 10) return &w;
        return nullptr;
    };
    const auto nodes_of = [&](std::int64_t comp) {
        for (const auto& c : mp.components) if (c.id == comp) return c.nodes;
        return std::vector<std::int64_t>{};
    };
    const auto* pa = profile_in(sw->components[0]); const auto* pb = profile_in(sw->components[1]);
    REQUIRE(pa); REQUIRE(pb);
    // in way direction: the start side holds the way's first node (2), the end side its last (3)
    const auto na = nodes_of(sw->components[0]), nb = nodes_of(sw->components[1]);
    CHECK(std::binary_search(na.begin(), na.end(), 2));
    CHECK(std::binary_search(nb.begin(), nb.end(), 3));
    // disjoint ownership: every live part of the start side lies before every live part of the end side, so the start side's
    // support, the anchor gap and the end side's support tile [0, L], no station owned twice
    const double L = sw->profile.length_m;
    double a_hi = 0, b_lo = L, lo = 0, hi = 0;
    std::size_t a_parts = 0, b_parts = 0;
    const auto each = [&](const WayProfile& p, const auto& fn) {
        for (const auto& q : p.offset) if (profile_part_support(q, p.length_m, lo, hi)) fn(lo, hi);
        for (const auto& band : p.width) for (const auto& q : band) if (profile_part_support(q, p.length_m, lo, hi)) fn(lo, hi);
    };
    each(*pa, [&](double, double h) { a_hi = std::max(a_hi, h); ++a_parts; });
    each(*pb, [&](double l, double) { b_lo = std::min(b_lo, l); ++b_parts; });
    CHECK(a_parts + b_parts >= 1);
    CAPTURE(a_hi, b_lo, L);
    CHECK(a_hi <= b_lo);
    CHECK(0.0 <= a_hi); CHECK(b_lo <= L);
    // the served profile is the sum of both sides' parts
    CHECK(sw->profile.offset.size() == pa->offset.size() + pb->offset.size());
    for (double s = 0; s <= L; s += 1.0) CHECK(std::abs(sw->profile.offset_m(s) - (pa->offset_m(s) + pb->offset_m(s))) < 1e-12);
    // open intervals: each belongs to one side, the start side's before the end side's
    double oa_hi = 0, ob_lo = L;
    for (const auto& o : sw->open) {
        bool in_a = true, in_b = true;
        for (const auto n : o.nodes) { in_a = in_a && std::binary_search(na.begin(), na.end(), n); in_b = in_b && std::binary_search(nb.begin(), nb.end(), n); }
        CHECK(in_a != in_b);
        if (in_a) oa_hi = std::max(oa_hi, o.to_m); else ob_lo = std::min(ob_lo, o.from_m);
    }
    CHECK(oa_hi <= ob_lo);
    // markings: one run across the split wherever both sides agree there (no restart, no zero-length piece)
    REQUIRE(sw->split_mm > 0);
    REQUIRE(sw->split_mm < std::llround(L * 1000.0));
    for (const auto& bm : sw->boundaries) {
        CAPTURE(bm.boundary);
        REQUIRE_FALSE(bm.runs.empty());
        CHECK(bm.runs.front().from_mm == 0);
        CHECK(bm.runs.back().to_mm == std::llround(L * 1000.0));
        for (std::size_t i = 0; i < bm.runs.size(); ++i) {
            CHECK(bm.runs[i].to_mm > bm.runs[i].from_mm);
            if (i > 0) { CHECK(bm.runs[i].from_mm == bm.runs[i - 1].to_mm); CHECK(bm.runs[i].kind != bm.runs[i - 1].kind); }
        }
        // the split is interior to a run when both sides classify it alike (the free middle of the anchored way)
        bool across = false;
        for (const auto& r : bm.runs) across = across || (r.from_mm < sw->split_mm && sw->split_mm < r.to_mm);
        CHECK(across);
    }
    // the deriver: tiles 1 and 2 both hold way 10 and serve it identically, listing both components in way direction
    const auto a = derive_tile(world, TileKey{zone, 2, 1, 0}, true), b = derive_tile(world, TileKey{zone, 2, 2, 0}, true);
    const auto ra = records_of(a, 10), rb = records_of(b, 10);
    REQUIRE_FALSE(ra.empty());
    REQUIRE(ra.size() == rb.size());
    for (std::size_t i = 0; i < ra.size(); ++i) {
        CHECK(same_entry(ra[i].first, rb[i].first));
        CHECK(ra[i].second == rb[i].second);
        if (ra[i].second) CHECK(ra[i].second->components == sw->components);
    }
}

TEST_CASE("E7c one solved and one fallback component: the record lists the solved one, the fallback end is served as before", "[layer][roads][lane_surface]") {
    // the slow diverge's component (extent 314 m) exceeds a test bound of 250 m and falls back (OverExtent); the merge's (172 m) is
    // solved. Only the extent bound differs from the shipped rules.
    const auto world = chain_graph(true);
    const auto builder = RoadReferenceBuilder::make(world); REQUIRE(builder);
    auto sr = builtin_surface_plan_rules_de();
    sr.component_max_extent_m = 250;
    LaneSurfaceRules rules; rules.surface = &sr;
    const auto served = solve_lane_surfaces(*builder, builtin_road_rules_de(), rules); REQUIRE(served);
    const auto all = served->components_of(10);
    REQUIRE(all.size() == 2);
    std::size_t fallbacks = 0;
    for (const auto c : all) { const auto* rec = served->component(c); REQUIRE(rec); if (rec->fallback != ProfileFallback::None) ++fallbacks; }
    CHECK(fallbacks == 1);
    CHECK(served->two_component_ways == 0);
    const auto* sw = served->find(10); REQUIRE(sw);
    REQUIRE(sw->components.size() == 1);
    CHECK(served->component(sw->components[0])->fallback == ProfileFallback::None);
    CHECK(sw->split_mm == -1);
    // the fallback side adds nothing: the served way equals the solved component's own profile of it
    const auto& pr = builtin_lane_profile_rules_de();
    const auto plan = plan_road_surfaces(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr);
    LaneProfileSolver solver(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr, pr, plan);
    const auto mp = solve_components(solver, plan, sr, pr);
    std::size_t compared = 0;
    for (std::size_t i = 0; i < mp.components.size(); ++i) if (mp.components[i].id == sw->components[0])
        for (const auto& w : mp.profiles[i].ways) if (w.way_id == 10) { CHECK(w == sw->profile); ++compared; }
    CHECK(compared == 1);
}

TEST_CASE("SV3 an entry no open interval reaches stores no edge band, so its record validates (R5 gate run)", "[layer][roads][lane_surface]") {
    ServedLaneWay sw;
    sw.way_id = 7;
    sw.components = {1};
    sw.profile.way_id = 7;
    sw.profile.length_m = 300;
    sw.profile.width.resize(1);
    sw.edge_band_m = 20;
    sw.open.push_back(OpenInterval{true, 250, 280, {5}});
    const auto& L = builtin_lane_surface_limits_de();
    const auto check = [&](double cut, double len, bool reaches) {
        const auto rec = lane_surface_record(sw, cut, len, L);
        REQUIRE(rec);
        CHECK(rec->open.empty() == !reaches);
        CHECK((rec->edge_band_mm > 0) == reaches);
        LaneSurfaceSection s;
        s.entries.push_back(*rec);
        s.components.push_back(LaneComponentRecord{});
        s.components.back().id = 1;
        const LaneSurfaceEntryShape shape{1, std::llround(len * 1000)};
        const auto v = validate_lane_surface_section(s, std::span(&shape, 1), L);
        CHECK(bool(v));
        if (!v) UNSCOPED_INFO(v.error().message);
    };
    check(0, 100, false);     // [0, 100]: the interval lies more than one edge band beyond the window
    check(100, 140, true);    // [100, 240]: the interval starts 10 m beyond the entry, inside the 20 m edge band
}

TEST_CASE("SV4 a free end's Hold / Transition offset: dropped outside the open intervals, kept as one whole-entry part inside, clipped to them when both", "[layer][roads][lane_surface]") {
    const auto& L = builtin_lane_surface_limits_de();
    const double len = 20.0;
    const std::int64_t len_mm = 20000;
    RoadCrossSection xs;
    CrossSectionBand band; band.counted = true; band.width_mm = 3500;
    xs.bands = {band};
    xs.length_m = len;
    const auto record_with = [&](std::vector<std::pair<std::int64_t, std::int64_t>> open) {
        LaneSurfaceRecord r;
        r.width.resize(1);
        for (const auto& [f, t] : open) { LaneOpenRecord o; o.from_mm = f; o.to_mm = t; o.nodes = {7}; r.open.push_back(o); }
        return r;
    };
    for (const auto mode : {OffsetMode::Hold, OffsetMode::Transition}) {
        xs.offset = {};
        xs.offset.mode = mode;
        xs.offset.start_mm = -1750;
        xs.offset.end_mm = mode == OffsetMode::Transition ? 250 : 0;
        SECTION(mode == OffsetMode::Hold ? "hold" : "transition") {
            // dropped: no open interval reaches the entry, the solved parts alone set the centre
            auto dropped = record_with({});
            const auto before = dropped;
            const auto kd = keep_join_ramps(dropped, xs, true, false, 11, 12, len, L);
            CHECK(kd.untranslated_offsets == 1);
            CHECK(kd.dropped_offsets == 1);
            CHECK(kd.kept_offsets + kd.clipped_offsets == 0);
            CHECK(dropped == before);
            // kept: the entry lies in an open interval, the served surface is encoding 10's to one value step
            auto kept = record_with({{-5000, len_mm + 5000}});
            const auto kk = keep_join_ramps(kept, xs, false, true, 11, 12, len, L);
            CHECK(kk.kept_offsets == 1);
            REQUIRE(kept.offset.size() == 1);
            CHECK(kept.offset[0].node_id == 12);
            for (const auto& k : kept.offset[0].knots) {   // on the record's grid, inside the entry
                CHECK(k.s_mm % L.station_step_mm == 0);
                CHECK(k.v_mm % L.value_step_mm == 0);
                CHECK((k.s_mm >= 0 && k.s_mm <= len_mm));
            }
            double worst = 0;
            std::vector<double> on(2), off(2);
            for (double s = 0; s <= len + 1e-9; s += 0.25) {
                REQUIRE(lane_surface_boundaries(xs, kept, s, on));
                REQUIRE(xs.boundaries_at(s, off));
                for (std::size_t i = 0; i < on.size(); ++i) worst = std::max(worst, std::abs(on[i] - off[i]) * 1000.0);
            }
            CHECK(worst <= static_cast<double>(L.value_step_mm));
            // clipped (ROADS ruling B1): intervals cover part of the entry - the kept part is clipped to them. A solved part lives on
            // the stretch between them; it is untouched, the served centre there is the solver's to the bit, and inside the intervals it
            // is encoding 10's to one value step. The piece [5, 10] m ends inside the entry, the piece [15, 25] m reaches past its end.
            auto mixed = record_with({{5000, 10000}, {15000, 25000}});
            LanePartRecord solved; solved.kind = KnotKind::Step; solved.rule = ProfileRule::Relax; solved.node_id = 7;
            solved.knots = {{10500, 0, 0}, {12000, 800, 0}, {14500, 0, 0}};
            mixed.offset.push_back(solved);
            const auto solver_only = mixed;
            const auto km = keep_join_ramps(mixed, xs, false, true, 11, 12, len, L);
            CHECK(km.clipped_offsets == 1);
            CHECK(km.kept_offsets + km.dropped_offsets == 0);
            REQUIRE(mixed.offset.size() == 3);
            CHECK(mixed.offset[0] == solved);
            for (std::size_t i = 1; i < mixed.offset.size(); ++i) {
                CHECK(mixed.offset[i].node_id == 12);
                CHECK(mixed.offset[i].kind == (mode == OffsetMode::Hold ? KnotKind::Step : KnotKind::Hermite));
            }
            {   // the clipped parts are a valid record
                LaneSurfaceSection sec;
                sec.entries.push_back(mixed);
                sec.entries.back()->edge_band_mm = 5000;
                sec.entries.back()->components = {1};
                sec.components.push_back(LaneComponentRecord{});
                sec.components.back().id = 1;
                const LaneSurfaceEntryShape shape{1, len_mm};
                const auto v = validate_lane_surface_section(sec, std::span(&shape, 1), L);
                if (!v) UNSCOPED_INFO(v.error().message);
                CHECK(bool(v));
            }
            const auto sum = [](const LaneSurfaceRecord& r, double s) { double v = 0; for (const auto& p : r.offset) v += lane_part_value(p, s); return v; };
            const auto in_open = [](double s) { return (s >= 5.0 && s <= 10.0) || s >= 15.0; };
            const auto near_clip = [&](double s) {   // the station step beyond a clip point inside the entry, where the part returns to 0
                const double st = static_cast<double>(L.station_step_mm) / 1000.0;
                return (s > 10.0 && s < 10.0 + st) || (s > 15.0 - st && s < 15.0) || (s > 5.0 - st && s < 5.0);
            };
            const auto gate = [&](const LaneSurfaceRecord& r, double& open_worst, double& solved_worst) {
                open_worst = 0; solved_worst = 0;
                for (double s = 0; s <= len + 1e-9; s += 0.125) {
                    if (near_clip(s)) continue;
                    if (in_open(s)) open_worst = std::max(open_worst, std::abs(sum(r, s) - xs.offset_m(s)) * 1000.0);
                    else solved_worst = std::max(solved_worst, std::abs(sum(r, s) - sum(solver_only, s)) * 1000.0);
                }
            };
            double open_worst = 0, solved_worst = 0;
            gate(mixed, open_worst, solved_worst);
            CHECK(open_worst <= static_cast<double>(L.value_step_mm));
            CHECK(solved_worst == 0.0);
            // the clip boundaries: the step in served centre is the encoding-10 shift there
            CHECK(std::abs(sum(mixed, 10.0) - sum(mixed, 10.0 + static_cast<double>(L.station_step_mm) / 1000.0) - xs.offset_m(10.0)) < 0.002);
            // sabotage: the unclipped whole-entry part over the solved stretch moves its centre by the full shift
            auto unclipped = solver_only;
            unclipped.offset.push_back(mixed.offset[1]);
            unclipped.offset.back().knots = {{0, xs.offset.start_mm, 0}, {len_mm, mode == OffsetMode::Hold ? xs.offset.start_mm : xs.offset.end_mm, 0}};
            unclipped.offset.back().kind = KnotKind::Step;
            gate(unclipped, open_worst, solved_worst);
            CHECK(solved_worst > 200.0);
            // ROADS ruling 2026-11-25 (1, C): a piece where the solver's own offset is not identically zero is the solver's - the shift is
            // dropped there, never added. The solved part below reaches into the piece [5, 10] m; the piece [15, 25] m keeps the shift.
            auto owned = record_with({{5000, 10000}, {15000, 25000}});
            LanePartRecord reach = solved; reach.knots = {{4000, 0, 0}, {7000, 600, 0}, {9000, 0, 0}};
            owned.offset.push_back(reach);
            const auto owned_solver = owned;
            const auto ko = keep_join_ramps(owned, xs, false, true, 11, 12, len, L);
            CHECK(ko.clipped_offsets == 1);
            CHECK(ko.solver_owned_pieces == 1);
            REQUIRE(ko.pieces.size() == 2);
            CHECK_FALSE(ko.pieces[0].kept);
            CHECK(ko.pieces[1].kept);
            REQUIRE(owned.offset.size() == 2);   // the solver's part and the kept piece's
            double owned_worst = 0, kept_worst = 0;
            for (double s = 0; s <= len + 1e-9; s += 0.125) {
                if (s <= 15.0 - static_cast<double>(L.station_step_mm) / 1000.0) owned_worst = std::max(owned_worst, std::abs(sum(owned, s) - sum(owned_solver, s)) * 1000.0);
                if (s >= 15.0) kept_worst = std::max(kept_worst, std::abs(sum(owned, s) - xs.offset_m(s)) * 1000.0);
            }
            CHECK(owned_worst == 0.0);
            CHECK(kept_worst <= static_cast<double>(L.value_step_mm));
            // sabotage: the shift added to the solver's offset in the owned piece
            auto added = owned;
            added.offset.push_back(mixed.offset[1]);
            double added_worst = 0;
            for (double s = 5.0; s <= 10.0; s += 0.125) added_worst = std::max(added_worst, std::abs(sum(added, s) - sum(owned_solver, s)) * 1000.0);
            CHECK(added_worst > 200.0);
            // a whole-entry piece with a nonzero solver offset is dropped too
            auto whole = record_with({{-5000, len_mm + 5000}});
            whole.offset.push_back(reach);
            const auto whole_solver = whole;
            const auto kw = keep_join_ramps(whole, xs, false, true, 11, 12, len, L);
            CHECK(kw.kept_offsets == 1);
            CHECK(kw.solver_owned_pieces == 1);
            CHECK(whole == whole_solver);
        }
    }
}

// Recorded sabotage SA59: the blend branch never taken (its condition false) - the piece keeps today's one-station-step return, the
// first CHECK of "step within the gate" fails with a 1750 mm step at the clip point.
TEST_CASE("SV5 a free end's kept piece whose clip step passes the gate keeps its shift at the node and blends to the solver (ROADS 2026-11-29, CLIP option A)", "[layer][roads][lane_surface]") {
    const auto& L = builtin_lane_surface_limits_de();
    const auto& surface = builtin_surface_plan_rules_de();
    const double len = 20.0;
    const std::int64_t len_mm = 20000;
    RoadCrossSection xs;
    CrossSectionBand band; band.counted = true; band.width_mm = 3500;
    xs.bands = {band};
    xs.length_m = len;
    xs.offset = {};
    xs.offset.mode = OffsetMode::Hold;
    xs.offset.start_mm = -1750;
    const auto record_with = [&](std::int64_t f, std::int64_t t) {
        LaneSurfaceRecord r;
        r.width.resize(1);
        LaneOpenRecord o; o.from_mm = f; o.to_mm = t; o.nodes = {7};
        r.open.push_back(o);
        return r;
    };
    const auto sum = [](const LaneSurfaceRecord& r, double s) { double v = 0; for (const auto& p : r.offset) v += lane_part_value(p, s); return v; };
    const double st = static_cast<double>(L.station_step_mm) / 1000.0;
    // the piece [12, 20] m touches the end node 12 and ends at 12 m inside the entry: today the shift steps to 0 at the clip point
    auto today = record_with(12000, len_mm + 5000);
    const auto k0 = keep_join_ramps(today, xs, false, true, 11, 12, len, L, nullptr, &surface, 0.0);
    CHECK(k0.pieces.size() == 1);
    CHECK(k0.pieces[0].blend_mm == 0);
    CHECK(std::abs(sum(today, 12.0) - sum(today, 12.0 - st)) * 1000.0 > 1700.0);   // the step the blend removes
    // blended: the shift is kept at the node and eased to 0 over the relax length (capped by the 20 m entry), no clip step
    auto blended = record_with(12000, len_mm + 5000);
    const auto kb = keep_join_ramps(blended, xs, false, true, 11, 12, len, L, nullptr, &surface, 1.0);
    REQUIRE(kb.pieces.size() == 1);
    CHECK(kb.pieces[0].blend_mm == len_mm);
    CHECK(kb.pieces[0].blend_d_mm == -1750);
    CHECK(std::abs(kb.pieces[0].blend_slope - 2.0 * 1750.0 / 20000.0) < 1e-12);
    REQUIRE(blended.offset.size() == 1);
    CHECK(blended.offset[0].node_id == 12);
    CHECK(std::abs(sum(blended, len) * 1000.0 - xs.offset.start_mm) <= static_cast<double>(L.value_step_mm));   // the node end meets encoding 10
    CHECK(sum(blended, 0.0) == 0.0);
    double worst_step = 0, worst_slope = 0;
    for (double s = st; s <= len + 1e-9; s += st) {
        worst_step = std::max(worst_step, std::abs(sum(blended, s) - sum(blended, s - st)) * 1000.0);
        worst_slope = std::max(worst_slope, std::abs(sum(blended, s) - sum(blended, s - st)) / st);
    }
    CHECK(worst_step <= static_cast<double>(L.value_step_mm) * 40.0);   // smooth: no step anywhere (peak 0.175 m/m x 0.125 m ~ 22 mm per station)
    CHECK(worst_slope <= kb.pieces[0].blend_slope + 0.01);
    // a blend steeper than the limit is refused: today's clip step stays, listed on the piece
    auto refused = record_with(12000, len_mm + 5000);
    const auto kr = keep_join_ramps(refused, xs, false, true, 11, 12, len, L, nullptr, &surface, 0.1);
    REQUIRE(kr.pieces.size() == 1);
    CHECK(kr.pieces[0].blend_refused);
    CHECK(kr.pieces[0].blend_mm == 0);
    CHECK(refused == today);
    // a clip step within the gate is not blended
    auto small_xs = xs;
    small_xs.offset.start_mm = static_cast<std::int32_t>(L.value_step_mm);
    auto small = record_with(12000, len_mm + 5000);
    const auto ks = keep_join_ramps(small, small_xs, false, true, 11, 12, len, L, nullptr, &surface, 1.0);
    REQUIRE(ks.pieces.size() == 1);
    CHECK(ks.pieces[0].blend_mm == 0);
    CHECK_FALSE(ks.pieces[0].blend_refused);
    // the start end mirrors it: the piece [0, 8] m at start node 11 blends from station 0
    auto at0 = record_with(-5000, 8000);
    const auto k1 = keep_join_ramps(at0, xs, true, false, 11, 12, len, L, nullptr, &surface, 1.0);
    REQUIRE(k1.pieces.size() == 1);
    CHECK(k1.pieces[0].blend_mm == len_mm);
    REQUIRE(at0.offset.size() == 1);
    CHECK(at0.offset[0].node_id == 11);
    CHECK(std::abs(sum(at0, 0.0) * 1000.0 - xs.offset.start_mm) <= static_cast<double>(L.value_step_mm));
    CHECK(sum(at0, len) == 0.0);
}

TEST_CASE("E7d a way's reference line is the same bytes from every tile that serves it; a neighbour missing from the graph breaks it", "[layer][roads][lane_surface]") {
    // ROADS ruling 2026-11-25 (1): tile independence of the reference line, at the input - no tolerance
    const auto world = rejoin_graph();
    const TileKey t0{zone, 2, 0, 0}, t1{zone, 2, 1, 0}, t2{zone, 2, 2, 0};
    for (const bool lanes : {false, true}) {
        CAPTURE(lanes);
        const auto a = derive_tile(world, t0, lanes), b = derive_tile(world, t1, lanes), c = derive_tile(world, t2, lanes);
        std::size_t compared = 0;
        for (const auto& [x, y] : {std::pair{&a, &b}, std::pair{&b, &c}, std::pair{&a, &c}}) {
            const auto [n, differ] = reference_differences(*x, *y);
            compared += n;
            CHECK(differ == 0);
        }
        CHECK(compared >= 3);
    }
    const auto b = derive_tile(world, t1, true);
    {   // sabotage 1: tile 0 derived with tile 1's graph emptied - the ways it shares with tile 1 no longer see their own geometry
        const auto bad = derive_tile(world, t0, true, nullptr, &t1);
        const auto [n, differ] = reference_differences(bad, b);
        CAPTURE(n, differ);
        CHECK(differ > 0);
    }
    {   // sabotage 2: the ring walk truncated at the stage-1 margin (tile 2, which only the walk brings, served empty): the solved
        // diverge component of the anchored way 10 (chain_graph: node 3 in tile 2, its link beyond tile 1's halo) is then cut,
        // and tile 0's record of way 10 stops agreeing with tile 1's
        const auto chain = chain_graph();
        const auto cb = derive_tile(chain, t1, true);
        const auto cut = derive_tile(chain, t0, true, nullptr, &t2), good = derive_tile(chain, t0, true);
        std::size_t record_differ = 0, good_differ = 0;
        for (const std::int64_t id : {10}) {
            const auto rc = records_of(cut, id), rg = records_of(good, id), rb = records_of(cb, id);
            REQUIRE(rg.size() == rb.size());
            for (std::size_t i = 0; i < rg.size(); ++i) good_differ += !(rg[i].second == rb[i].second);
            if (rc.size() != rb.size()) { ++record_differ; continue; }
            for (std::size_t i = 0; i < rc.size(); ++i) record_differ += !(rc[i].second == rb[i].second);
        }
        CAPTURE(record_differ, good_differ);
        CHECK(good_differ == 0);
        CHECK(record_differ > 0);
    }
}

TEST_CASE("E7e coverage edge: a node in an absent graph tile is no junction, whatever a covered neighbour's copy shows there", "[layer][roads][lane_surface]") {
    const auto world = coverage_edge_graph();
    const TileKey t1{zone, 2, 1, 1}, t2{zone, 2, 2, 1}, t3{zone, 2, 3, 1}, t4{zone, 2, 4, 1};
    const std::vector<TileKey> absent{t3};
    std::vector<TileKey> read1, read2;
    const auto a = derive_tile(world, t1, true, &read1, nullptr, &absent), b = derive_tile(world, t2, true, &read2, nullptr, &absent);
    // the premise: only tile 2 pulls the neighbour holding the copy of ways 11 and 31
    CHECK(std::find(read2.begin(), read2.end(), t4) != read2.end());
    CHECK(std::find(read1.begin(), read1.end(), t4) == read1.end());
    // identical records and lengths of way 10 from both tiles; its record lists the diverge's component only (node 6), the merge
    // end at the absent node falls back (two-component rule: the other end stays solved)
    const auto check_same = [&](const RoadGeomTile& x, const RoadGeomTile& y, std::size_t& differ, std::size_t& solved) {
        const auto rx = records_of(x, 10), ry = records_of(y, 10);
        REQUIRE_FALSE(rx.empty());
        if (rx.size() != ry.size()) { ++differ; return; }
        for (std::size_t i = 0; i < rx.size(); ++i) {
            if (!same_entry(rx[i].first, ry[i].first) || !(rx[i].second == ry[i].second)) ++differ;
            if (!rx[i].second) continue;
            ++solved;
            for (const auto c : rx[i].second->components) {
                const auto* cx = component_in(x, c); const auto* cy = component_in(y, c);
                if (!cx || !cy || !(*cx == *cy)) ++differ;
            }
        }
    };
    std::size_t differ = 0, solved = 0;
    check_same(a, b, differ, solved);
    CHECK(differ == 0);
    CHECK(solved >= 1);
    // the free end at the absent node keeps no encoding-10 join ramp: encoding 10 itself reads the neighbour's copy there (lanes
    // off, tile 2 ramps the merge's 1750 mm shift, tile 1 sees a dead end), so its ramp is not the same from every tile
    for (const auto* x : {&a, &b})
        for (const auto& r : records_of(*x, 10))
            if (r.second) for (const auto& part : r.second->offset) CHECK(part.node_id != 2);
    for (const auto& r : records_of(b, 10)) if (r.second) CHECK(r.second->components == std::vector<std::int64_t>{6});
    // the plan over tile 2's context: the absent node is listed, its components are truncated, the diverge's is not
    {
        std::vector<const RoadGraph*> graphs;
        std::vector<RoadGraphTile> tiles;
        for (const auto& k : read2) if (k != t3) { auto g = select_road_graph_tile(world, k); REQUIRE(g); tiles.push_back(std::move(*g)); }
        for (const auto& tile : tiles) graphs.push_back(&tile.graph);
        const auto context = merge_road_graphs(graphs); REQUIRE(context);
        const auto builder = RoadReferenceBuilder::make(*context); REQUIRE(builder);
        const auto plan = plan_road_surfaces(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), absent);
        CHECK(plan.outside_coverage_nodes == std::vector<std::int64_t>{2});
        std::size_t outside = 0;
        for (const auto& c : plan.components) {
            CHECK(std::find(c.nodes.begin(), c.nodes.end(), 2) == c.nodes.end());
            if (c.outside_coverage) { ++outside; CHECK(c.fallback == SurfaceFallback::Truncated); }
            if (std::find(c.nodes.begin(), c.nodes.end(), 6) != c.nodes.end()) CHECK(c.fallback == SurfaceFallback::None);
        }
        CHECK(outside == 3);   // the ends of ways 10, 11 and 31 at node 2, one component each
    }
    {   // sabotage: tile 3 served present but empty, so the plan honours the neighbour's copy and tile 2 solves the merge at node 2
        std::vector<TileKey> r1, r2;
        const auto sa = derive_tile(world, t1, true, &r1, &t3), sb = derive_tile(world, t2, true, &r2, &t3);
        std::size_t bad = 0, bad_solved = 0;
        check_same(sa, sb, bad, bad_solved);
        CAPTURE(bad);
        CHECK(bad > 0);
    }
}

// SV5 (ROADS rule c, 2026-11-25): a oneway residential fork at 15 deg off a two-lane oneway primary, the secondary ending after 5 m at
// a crossing road, so its chain stops with overlap still present (d_last' = the secondary's open end). The secondary's point at d_last'
// then projects onto the primary past the plan's primary open end; rule c extends the primary's facing open interval to cover that
// projection (rounded up to the station step, by at most 0.5 m here) and leaves the secondary side alone. Recorded sabotage
// (2026-11-25): with the assignment `si.primary_open_m = e.new_m` in solve_lane_surfaces removed, the g2-equivalent check fails
// (way 10's facing open interval ends at 5.000 m, the projection lies at 5.186 m).
TEST_CASE("SV5 rule c: the primary's open interval covers the secondary's d_last' projection", "[layer][lane_surface]") {
    const double r = 15 * 3.14159265358979323846 / 180.0;
    const double x5 = 1000 + 5 * std::cos(r), y5 = 500 - 5 * std::sin(r);
    RoadGraph g;
    g.nodes = {{1, at(800, 500)}, {2, at(1000, 500)}, {3, at(1400, 500)}, {5, at(x5, y5)},
               {6, at(x5 + 200 * std::sin(r), y5 + 200 * std::cos(r))}, {7, at(x5 - 200 * std::sin(r), y5 - 200 * std::cos(r))}};
    const Tags t{{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}};
    const Tags tp{{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "2"}};
    g = with_edges(std::move(g), {way(11, {1, 2}, tp), way(10, {2, 3}, tp), way(12, {2, 5}, t), way(14, {6, 5, 7}, Tags{{"highway", "residential"}})});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto& sr = builtin_surface_plan_rules_de();
    const auto& pr = builtin_lane_profile_rules_de();
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr);
    const SharedInterval* si = nullptr;
    for (const auto& x : plan.intervals) if (x.node_id == 2 && x.secondary.way_id == 12) si = &x;
    REQUIRE(si);
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr, pr, plan);
    const auto mp = solve_components(solver, plan, sr, pr);
    double need = -1;
    for (const auto& p : mp.profiles) {
        REQUIRE(p.fallback == ProfileFallback::None);
        for (const auto& n : p.notes) if (n.node_id == 2 && n.secondary_way == 12) need = std::max(need, n.primary_need_m);
    }
    CAPTURE(need, si->primary_open_m, si->secondary_open_m);
    REQUIRE(need > si->primary_open_m);   // the projection lands past the plan's open end
    const auto s = solve_lane_surfaces(*b, builtin_road_rules_de());
    REQUIRE(s);
    // g2-equivalent: the primary's facing open interval reaches the projection
    const auto* w10 = s->find(10);
    REQUIRE(w10);
    double open_to = 0;
    for (const auto& o : w10->open) if (o.from_m <= 0) open_to = std::max(open_to, o.to_m);
    CAPTURE(open_to);
    CHECK(open_to >= need);
    REQUIRE(s->open_extensions.size() == 1);
    const auto& e = s->open_extensions[0];
    CHECK(e.node_id == 2);
    CHECK(e.secondary_way == 12);
    CHECK_FALSE(e.clipped);
    CHECK(e.new_m - e.old_m <= 0.5 + 0.001);
    // the secondary side is unchanged: way 12's open intervals equal the plan's secondary open length
    const auto* w12 = s->find(12);
    REQUIRE(w12);
    for (const auto& o : w12->open) CHECK(o.to_m <= si->secondary_open_m + 1e-9);
}

TEST_CASE("SV6 a component over a section-9 format limit is served as a fallback (over_limit), never a tile error (ROADS R6 bake)", "[layer][roads][lane_surface]") {
    // ROADS R6 bake ruling (2026-11-27): two home tiles failed "roads.geom section 9: gore polygon" (514 and 714 vertices over the 512
    // limit). Every format limit is now checked per component before encoding. Each case shrinks one limit below what the fork fixture
    // needs: the pass still succeeds, the component falls back with reason over_limit, and the tile builds and encodes. Sabotage SB2
    // (lane_surface_over_limit returns "" always) fails every case: no component falls back and the built section breaks the shrunk limit.
    const auto world = fork_graph();
    const auto builder = RoadReferenceBuilder::make(world); REQUIRE(builder);
    const auto base = solve_lane_surfaces(*builder, builtin_road_rules_de()); REQUIRE(base);
    std::size_t solved = 0;
    for (const auto& c : base->components) if (c.fallback == ProfileFallback::None) ++solved;
    REQUIRE(solved > 0);
    REQUIRE_FALSE(base->gores.empty());
    REQUIRE_FALSE(base->ways.empty());
    struct Case { const char* name; void (*shrink)(LaneSurfaceLimits&); };
    const Case cases[] = {
        {"gore points", [](LaneSurfaceLimits& L) { L.max_gore_points = 3; }},
        {"runs", [](LaneSurfaceLimits& L) { L.max_runs = 1; }},
        {"parts", [](LaneSurfaceLimits& L) { L.max_parts = 2; }},
        {"knots", [](LaneSurfaceLimits& L) { L.max_knots = 1; }},
        {"boundaries", [](LaneSurfaceLimits& L) { L.max_boundaries = 0; }},
    };
    for (const auto& cs : cases) {
        INFO(cs.name);
        LaneSurfaceLimits L = builtin_lane_surface_limits_de();
        cs.shrink(L);
        LaneSurfaceRules rules; rules.limits = &L;
        const auto served = solve_lane_surfaces(*builder, builtin_road_rules_de(), rules); REQUIRE(served);
        std::size_t over = 0;
        for (const auto& c : served->components) if (c.fallback == ProfileFallback::OverLimit) ++over;
        CHECK(over > 0);
        for (const auto& w : served->ways)
            for (const auto id : w.components) CHECK(served->component(id)->fallback == ProfileFallback::None);
        // the tile through the deriver's build path
        const TileKey key{zone, 2, 0, 0};
        auto in = g2m_test::road_geom_inputs(world, key, true); REQUIRE(in);
        std::vector<HeightTile> heights(in->dem_keys.size());
        std::vector<const HeightTile*> views;
        for (std::size_t i = 0; i < heights.size(); ++i) { heights[i].key = in->dem_keys[i]; g2m_test::fill_dem(heights[i], {}); views.push_back(&heights[i]); }
        const auto dem = RoadDemSampler::make(views); REQUIRE(dem);
        RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
        RoadLaneSurfaceOptions options; options.enabled = true; options.rules = &rules;
        const auto tile = build_road_geom_tile(in->tile, *dem, limits, &in->context, builtin_road_rules_de(), {}, nullptr, {}, options);
        REQUIRE(tile);
        CHECK(encode_road_geom(*tile));
        // the section as the encoder checks it, against the limits in force (production: the same rule set builds and encodes)
        CHECK(validate_lane_surface_section(tile->lane_surfaces, lane_surface_shapes(*tile), L));
    }
    // the shipped limits: nothing over (the check is an upper bound, not a new fallback of today's data)
    for (const auto& c : base->components) CHECK(c.fallback != ProfileFallback::OverLimit);
}
