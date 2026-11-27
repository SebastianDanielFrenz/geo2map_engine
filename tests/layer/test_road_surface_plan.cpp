// Street fidelity P3 phase R2: shared intervals, claims, anchoring and surface components (road_surface_plan.h, design
// docs/street_fidelity/p3_lane_surface_design.md 2.3/2.5, vault G2M-037). Synthetic graphs on +x, one-way trunks unless a test says
// otherwise.
//
// Recorded sabotages (2026-11-22; each makes the named tests fail, then reverted):
//   SA1 measure(): secondary_left inverted (the facing edges swapped)                     -> P1, P2, P3 fail
//   SA2 plain_join() always false (chains stop at every join)                              -> P3 fails
//   SA3 components: unanchored ways do not join their two ends                            -> P4 fails
//   SA4 components: at-grade nodes and Turn links join their ends too (either guard alone suffices) -> P6 fails
//   SA5 the Begin / End taper is not claimed                                               -> P5 fails
//   SA6 loader: relax_min_m <= relax_max_m not checked                                     -> the loader test fails
// R2b (ROADS rulings Q1-Q3, cycles, component fallback; SA1-SA6 re-run on the R2b code, SA4 rewritten for it):
//   SA1 now also fails P5, P7, Q4; SA4 = the at-grade guard dropped from the union pass and Turn links joining  -> P6 fails
//   SA7 relax_zero checks the boundary offset only, not the widths                         -> Q1 fails
//   SA8 the same-way check removed                                                         -> Q2 fails
//   SA9 rejoin never detected                                                              -> Q3 fails
//   SA10 a no-rejoin interval not sent to the fallback                                     -> Q3 fails
//   SA11 a cycle broken at its lowest way id                                               -> P7 fails
//   SA12 the over-ways / over-extent component flags not set                               -> Q4 fails
// R2c (ROADS N1: chains follow their facing lane through every link kind; SA2 is gone with plain_join):
//   SA13 the split pick takes the target away from the facing side                       -> N1 link kinds (Join/Split) fails
//   SA14 an End does not move the facing lane inward (only the facing lane is tried)     -> N1 link kinds (End/Begin against travel) fails
//   SA15 the Begin rule removed                                                          -> N1 link kinds (Begin) fails
//   SA16 open intervals on one side are not merged                                       -> N1 open intervals fails
//   SA17 the projection guard never fires                                                -> N1 bad projection fails
//   SA18 the walk does not stop on the partner chain                                     -> Q3 fails
//   SA19 the walk does not stop at an at-grade node                                      -> N1 link kinds (rule 2) fails
// R2d (ROADS rulings P1, P2):
//   SA20 the guard threshold back to -(primary width) only                               -> P1 fails (the 2-lane branch)
//   SA21 no to_junction when the secondary stops at an at-grade node                     -> P2 (secondary) fails
//   SA22 no to_junction when the primary stops at an at-grade node first                 -> P2 (primary) fails
//   SA23 to_junction intervals not unioned with their primary end: no test fails; the union is implied (the junction claim
//        makes every chain way unanchored, which unions its ends), kept for symmetry with the rejoin
// R3 (ROADS ruling 1, component ids):
//   SA24 the id back to the smallest way id                                              -> R3 component id fails
// R3 (ROADS ruling I5 (ii), 2026-11-23, the nose station located):
//   SA25 no 1 m refinement (the nose = the first nose_step_m sample at or above nose_gap_m)  -> I5 (ii) fails (nose 110 m vs 106.52, 105 m vs 103.39:
//        overshoots 3.48 m and 1.62 m), P1 and P2 fail at 0.5 m
// R3 (ROADS ruling M1, 2026-11-23, the nose on driving-lane edges):
//   SA26 the plan's facing edge back to carriageway_edges                                 -> M1 fails (nose 129.72 m vs 106.52 m)
// R3 (ROADS ruling P2', 2026-11-23, the node angle in the plan, flag only):
//   SA30 no angle term (angle_junction never set)                                         -> P2' node angle fails (collinear-opposite
//        and 100 deg arms not flagged)
#include "road_fixture.h"
#include "g2m/layer/road_surface_plan.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
using namespace g2m;
namespace {
constexpr std::int64_t m = 1000;
using Tags = std::vector<std::pair<std::string, std::string>>;

RoadGraphWay way(std::int64_t id, std::vector<std::int64_t> nodes, Tags tags) {
    std::sort(tags.begin(), tags.end());
    return RoadGraphWay{id, 3, std::move(nodes), std::move(tags)};
}
RoadGraph graph_of(std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts, std::vector<RoadGraphWay> ways) {
    RoadGraph g;
    for (const auto& [id, p] : pts) g.nodes.push_back({id, {p.first * m, p.second * m}});
    std::sort(g.nodes.begin(), g.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    std::sort(ways.begin(), ways.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    g.ways = std::move(ways);
    for (const auto& w : g.ways) for (std::size_t i = 1; i < w.node_ids.size(); ++i)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i - 1), w.node_ids[i - 1], w.node_ids[i]});
    return g;
}
Tags oneway(int lanes, const char* hw = "trunk") { return {{"highway", hw}, {"oneway", "yes"}, {"lanes", std::to_string(lanes)}}; }
Tags twoway(int lanes, const char* hw = "primary") { return {{"highway", hw}, {"lanes", std::to_string(lanes)}}; }
std::span<const std::byte> bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), s.size()}; }

const SharedInterval* interval_of(const SurfacePlan& p, std::int64_t node, std::int64_t way) {
    for (const auto& i : p.intervals) if (i.node_id == node && i.secondary.way_id == way) return &i;
    return nullptr;
}
// plan.ways lists only the ways of a component; a missing way fails the test case (never a null dereference).
const SurfaceWay* way_of(const SurfacePlan& p, std::int64_t id) {
    const SurfaceWay* found = nullptr;
    for (const auto& w : p.ways) if (w.way_id == id) { found = &w; break; }
    if (!found) FAIL("way " << id << " is in no surface component");
    return found;
}
const SurfaceComponent* comp_with(const std::vector<SurfaceComponent>& cs, std::int64_t way) {
    for (const auto& c : cs) if (std::binary_search(c.ways.begin(), c.ways.end(), way)) return &c;
    return nullptr;
}
CarriagewayEdges edges_of(const RoadGraph& g, std::int64_t id) {
    for (const auto& w : g.ways)
        if (w.osm_id == id) {
            const auto b = resolve_cross_section_base(w, builtin_road_rules_de());
            REQUIRE(b); REQUIRE(b->xs);
            return carriageway_edges(*b->xs, 0.0);
        }
    FAIL("no way"); return {};
}
SurfacePlan plan(const RoadGraph& g) {
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    return plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
}
// The nose of a straight branch leaving a straight carriageway on +x at slope (dx, -dy) on its right (independent closed form): at
// station d of the branch its left edge lies d*dy/len - left*dx/len below the axis; the gap to the carriageway's right edge.
// The straight branch's facing edge crosses nose_gap_m from the primary's facing edge at this chain station (ROADS ruling I5 (ii):
// the plan locates the crossing, it does not quantise it to nose_step_m)
double expected_nose(const CarriagewayEdges& primary, const CarriagewayEdges& branch, double dx, double dy) {
    const auto& r = builtin_surface_plan_rules_de();
    const double len = std::sqrt(dx * dx + dy * dy);
    // gap(d) = primary.right - (-d dy / len + branch.left dx / len), linear in d
    const double d = (r.nose_gap_m - primary.right + branch.left * dx / len) * len / dy;
    return d >= 0 && d <= r.shared_max_m ? d : -1;
}
} // namespace

TEST_CASE("surface plan rules: the builtin loads, strict rejections", "[layer][surface_plan][roads]") {
    const auto& r = builtin_surface_plan_rules_de();
    CHECK(r.nose_gap_m == 3.0);
    CHECK(r.shared_max_m == 400);
    std::string text(reinterpret_cast<const char*>(builtin_lane_graph_rules_de_bytes().data()), builtin_lane_graph_rules_de_bytes().size());
    REQUIRE(load_surface_plan_rules(bytes(text)));
    CHECK(load_lane_graph_rules(bytes(text)));   // the lane graph loader accepts the surface block
    SECTION("unknown key") {
        auto t = text; t.replace(t.find("\"surface\": {"), 12, "\"surface\": { \"bogus\": {\"value\": 1, \"source\": \"[assumed] x reason\"},");
        CHECK_FALSE(load_surface_plan_rules(bytes(t)));
    }
    SECTION("nose_gap_m not a number") {
        auto t = text; const auto p = t.find("\"value\": 3.0,"); REQUIRE(p != std::string::npos);
        t.replace(p, 13, "\"value\": \"3\",");
        CHECK_FALSE(load_surface_plan_rules(bytes(t)));
    }
    SECTION("relax_min_m above relax_max_m") {
        auto t = text; const auto p = t.find("\"value\": 30,", t.find("\"relax_min_m\"")); REQUIRE(p != std::string::npos);
        t.replace(p, 12, "\"value\": 90,");
        CHECK_FALSE(load_surface_plan_rules(bytes(t)));
    }
    SECTION("bad source") {
        auto t = text; const auto p = t.find("[assumed] the gore nose"); REQUIRE(p != std::string::npos);
        t.replace(p, 9, "[guessed]");
        CHECK_FALSE(load_surface_plan_rules(bytes(t)));
    }
}

TEST_CASE("P1 surface plan: a fork's shared interval ends at the nose", "[layer][surface_plan][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto p = plan(g);
    const auto* i = interval_of(p, 2, 12);
    REQUIRE(i);
    CHECK(i->fork);
    CHECK_FALSE(i->secondary_left);
    CHECK(i->primary.way_id == 10);
    CHECK(i->reached);
    const double want = expected_nose(edges_of(g, 10), edges_of(g, 12), 400, 32);
    REQUIRE(want > 0);
    CAPTURE(i->nose_m, want, i->min_gap_m);
    CHECK(std::abs(i->nose_m - want) <= 0.5);   // located (ruling I5 (ii)); the fitted references bend near their ends
    CHECK(i->secondary_ways == std::vector<std::int64_t>{12});
    // both ends of the shared interval claim the nose
    const auto* s = way_of(p, 12);
    REQUIRE(s);
    CHECK(s->start.nose_m == i->nose_m);
    CHECK(way_of(p, 10)->start.nose_m == i->nose_m);
    SECTION("the branch on the left: the secondary lies left of the primary") {
        const auto gl = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, 32}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto pl = plan(gl);
        const auto* il = interval_of(pl, 2, 12);
        REQUIRE(il);
        CHECK(il->secondary_left);
        CHECK(il->reached);
        CHECK(std::abs(il->nose_m - i->nose_m) <= builtin_surface_plan_rules_de().nose_step_m);
    }
}

TEST_CASE("M1 surface plan: the nose is located on driving-lane edges, a facing cycle lane does not move it", "[layer][surface_plan][roads]") {
    // ROADS ruling M1 (2026-11-23): the facing edge is the driving-lane edge (design 2.3 / rule 3). P1's fork with a cycle lane on
    // the primary's facing (right) side: the cycle band is non-counted and dropped on the open side, so the nose is the one of
    // the same fork without it
    const auto make = [](bool cycle) {
        Tags t = oneway(2);
        if (cycle) t.push_back({"cycleway:right", "lane"});
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, t), way(12, {2, 4}, oneway(1, "trunk_link"))});
    };
    const auto gc = make(true), g0 = make(false);
    const auto pc = plan(gc), p0 = plan(g0);
    const auto* ic = interval_of(pc, 2, 12);
    const auto* i0 = interval_of(p0, 2, 12);
    REQUIRE(ic); REQUIRE(i0);
    REQUIRE(ic->reached); REQUIRE(i0->reached);
    // the premise: the cycle lane widens the primary's facing carriageway edge
    const auto ec = edges_of(gc, 10), e0 = edges_of(g0, 10);
    REQUIRE(e0.right - ec.right > 1.0);
    CAPTURE(ic->nose_m, i0->nose_m);
    CHECK(std::abs(ic->nose_m - i0->nose_m) <= 1e-9);
    CHECK(std::abs(ic->primary_open_m - i0->primary_open_m) <= 1e-9);
}

TEST_CASE("P2 surface plan: a merge measures the same interval walked against travel", "[layer][surface_plan][roads]") {
    // P1 reversed: every way runs toward the node.
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {2, 1}, oneway(3)), way(10, {3, 2}, oneway(2)), way(12, {4, 2}, oneway(1, "trunk_link"))});
    const auto p = plan(g);
    const auto* i = interval_of(p, 2, 12);
    REQUIRE(i);
    CHECK_FALSE(i->fork);
    CHECK_FALSE(i->secondary_left);   // walking away from the node the link is still on the right of +x
    CHECK(i->reached);
    // every way runs toward the node: walking away from it, a way's left is its reference right
    const auto mirror = [](CarriagewayEdges e) { return CarriagewayEdges{-e.right, -e.left}; };
    const double want = expected_nose(mirror(edges_of(g, 10)), mirror(edges_of(g, 12)), 400, 32);
    CAPTURE(i->nose_m, want);
    CHECK(std::abs(i->nose_m - want) <= 0.5);   // located (ruling I5 (ii)); the fitted references bend near their ends
}

TEST_CASE("I5 (ii) surface plan: the nose station is located, not quantised", "[layer][surface_plan][roads]") {
    // The free gap of a straight branch is linear in the station, so the true crossing of nose_gap_m is known; the branch angle puts
    // it well inside a nose_step_m segment (a quantised nose would overshoot it by more than 1 m)
    const double step = builtin_surface_plan_rules_de().nose_step_m;
    const auto check = [&](const RoadGraph& g, double want, const char* what) {
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        REQUIRE(i->reached);
        INFO(what << ": nose " << i->nose_m << " m, true crossing " << want << " m");
        REQUIRE(std::ceil(want / step) * step - want > 1.0);   // the premise: quantisation would miss by more than 1 m
        CHECK(std::abs(i->nose_m - want) <= 0.05);
        CHECK(i->secondary_open_m == i->nose_m);           // the open end is the located station, not a sample index
        CHECK(i->primary_open_m > 0.0);
        CHECK(i->primary_open_m != std::floor(i->primary_open_m));
    };
    const auto fork = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    check(fork, expected_nose(edges_of(fork, 10), edges_of(fork, 12), 400, 32), "fork");
    const auto merge = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {2, 1}, oneway(3)), way(10, {3, 2}, oneway(2)), way(12, {4, 2}, oneway(1, "trunk_link"))});
    const auto mirror = [](CarriagewayEdges e) { return CarriagewayEdges{-e.right, -e.left}; };
    check(merge, expected_nose(mirror(edges_of(merge, 10)), mirror(edges_of(merge, 12)), 400, 32), "merge");
}

TEST_CASE("P3 surface plan: the interval follows plain joins and, N1, non-plain nodes", "[layer][surface_plan][roads]") {
    SECTION("a plain join 1->1 inside the branch") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {5, {50, -4}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(13, {5, 4}, oneway(1, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK(i->reached);
        CHECK(i->secondary_ways == std::vector<std::int64_t>{12, 13});
        CHECK(way_of(p, 13)->start.nose_m > 0);   // the rest of the nose claimed on the next way
    }
    SECTION("N1: a lane add at the join is not plain; the chain walks on through it and reaches the nose") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {5, {50, -4}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(13, {5, 4}, oneway(2, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK(i->reached);
        CHECK(i->secondary_ways == std::vector<std::int64_t>{12, 13});
        CHECK(p.fallback_nodes.empty());
    }
}

namespace {
const NodeLaneGraph lane_graph_at(const RoadGraph& g, std::int64_t node) {
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    return match_node_lanes(*b, node, builtin_road_rules_de(), builtin_lane_graph_rules_de());
}
std::string links_text(const NodeLaneGraph& ng) {
    std::string s;
    for (const auto& l : ng.links)
        s += std::to_string(l.from.way_id) + "/" + std::to_string(l.from.counted) + "->" + std::to_string(l.to.way_id) + "/" +
             std::to_string(l.to.counted) + ":" + lane_link_kind_name(l.kind) + " ";
    return s;
}
bool has_kind(const NodeLaneGraph& ng, LaneLinkKind k) {
    for (const auto& l : ng.links) if (l.kind == k) return true;
    return false;
}
std::vector<std::int64_t> leg_ways(const std::vector<ChainLeg>& legs) {
    std::vector<std::int64_t> v;
    for (const auto& l : legs) v.push_back(l.way_id);
    return v;
}
} // namespace

// N1 rule 1 (design 2.3): the chain walks through a node along the links of its facing lane. Trunk 11 -> 10 on +x; the trunk_link 12
// leaves on the right, so the secondary's facing lane is its leftmost (toward the trunk). Node 5 at (50, -4) is the case node.
TEST_CASE("N1 surface plan: the chain follows its facing lane through each link kind", "[layer][surface_plan][roads]") {
    const std::vector<std::pair<std::int64_t, std::pair<int, int>>> base{{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {50, -4}}};
    const auto with = [&](std::vector<std::pair<std::int64_t, std::pair<int, int>>> more) { auto v = base; v.insert(v.end(), more.begin(), more.end()); return v; };
    SECTION("Split: the target on the facing side (the left arm)") {
        const auto g = graph_of(with({{4, {400, -32}}, {6, {200, -150}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(2, "trunk_link")),
             way(13, {5, 4}, oneway(1, "trunk_link")), way(15, {5, 6}, oneway(1, "trunk_link"))});
        const auto ng = lane_graph_at(g, 5);
        CAPTURE(links_text(ng));
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(leg_ways(i->secondary_legs), chain_stop_name(i->secondary_stop));
        REQUIRE(i->secondary_legs.size() >= 2);
        CHECK(i->secondary_legs[1].way_id == 13);
    }
    SECTION("Continue at a merge: the facing lane continues while another arm's lane ends") {
        const auto g = graph_of(with({{4, {400, -32}}, {6, {-100, -60}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(16, {6, 5}, oneway(1, "trunk_link")), way(13, {5, 4}, oneway(1, "trunk_link"))});
        const auto ng = lane_graph_at(g, 5);
        CAPTURE(links_text(ng));
        REQUIRE(has_kind(ng, LaneLinkKind::Continue));
        REQUIRE(has_kind(ng, LaneLinkKind::End));
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(leg_ways(i->secondary_legs), chain_stop_name(i->secondary_stop));
        CHECK(leg_ways(i->secondary_legs) == std::vector<std::int64_t>{12, 13});
        CHECK(i->reached);
    }
    SECTION("Join, and Split within one way: the joined lane; the split target on the facing side") {
        // Join: 12's two lanes join into 13's one. Split: 13's one lane splits into 14's two; at node 7 14's lanes go to 17 (left) and
        // 18 (right): the walk must hold the left (facing) lane.
        const auto g = graph_of(with({{4, {180, -14}}, {7, {280, -22}}, {8, {480, -30}}, {9, {400, -150}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(2, "trunk_link")),
             way(13, {5, 4}, oneway(1, "trunk_link")), way(14, {4, 7}, oneway(2, "trunk_link")),
             way(17, {7, 8}, oneway(1, "trunk_link")), way(18, {7, 9}, oneway(1, "trunk_link"))});
        const auto n5 = lane_graph_at(g, 5), n4 = lane_graph_at(g, 4), n7 = lane_graph_at(g, 7);
        CAPTURE(links_text(n5), links_text(n4), links_text(n7));
        REQUIRE(has_kind(n5, LaneLinkKind::Join));
        REQUIRE(has_kind(n4, LaneLinkKind::Split));
        std::int64_t left_to = 0;
        for (const auto& l : n7.links) if (l.from.way_id == 14 && l.from.counted == 0 && l.to.way_id != 0) left_to = l.to.way_id;
        REQUIRE(left_to != 0);
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(leg_ways(i->secondary_legs), chain_stop_name(i->secondary_stop));
        REQUIRE(i->secondary_legs.size() >= 4);
        CHECK(i->secondary_legs[1].way_id == 13);
        CHECK(i->secondary_legs[2].way_id == 14);
        CHECK(i->secondary_legs[3].way_id == left_to);
    }
    SECTION("End and Begin, read against travel: the facing lane begins upstream (End in walk order), the next lane inward leads on") {
        // Node 5: 12 (two 8 m lanes, the left tagged merge_to_right) and 16 merge into 13 (3 lanes); 13's left lane Begins at 5.
        // Node 4: 13 merges into trunk 20 -> 21 on its left. The merge at 4 walks back along 13: its facing (left) lane has no
        // source at 5, so the next lane inward (fed by the join of 12's lanes) leads on to 12.
        const auto g = graph_of(with({{4, {400, -32}}, {6, {-100, 2}}, {30, {150, -10}}, {31, {700, -60}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)),
             way(12, {2, 5}, {{"highway", "trunk_link"}, {"oneway", "yes"}, {"lanes", "2"}, {"turn:lanes", "merge_to_right|"}, {"width:lanes", "8|8"}}),
             way(16, {6, 5}, oneway(1, "trunk_link")), way(13, {5, 4}, oneway(3, "trunk_link")),
             way(20, {30, 4}, oneway(2)), way(21, {4, 31}, oneway(3))});
        const auto n5 = lane_graph_at(g, 5), n4 = lane_graph_at(g, 4);
        CAPTURE(links_text(n5), links_text(n4));
        bool begins_left = false;
        for (const auto& l : n5.links) if (l.kind == LaneLinkKind::Begin && l.to.way_id == 13 && l.to.counted == 0) begins_left = true;
        REQUIRE(begins_left);
        const auto p = plan(g);
        const auto* i = interval_of(p, 4, 13);
        REQUIRE(i);
        CHECK_FALSE(i->fork);
        CHECK(i->primary.way_id == 20);
        CAPTURE(leg_ways(i->secondary_legs), chain_stop_name(i->secondary_stop));
        REQUIRE(i->secondary_legs.size() >= 2);
        CHECK(i->secondary_legs[1].way_id == 12);
    }
    SECTION("Begin in walk order: a lane that begins on the facing side of the target becomes the facing lane") {
        // As the Join section, but 12 (two 8 m lanes, left tagged merge_to_right) and 16 merge into 13 (3 lanes) whose left lane
        // Begins at 5; at 4 13's lanes split three ways and the walk must take the begun (left) lane's arm.
        const auto g = graph_of(with({{4, {300, -24}}, {6, {-100, 2}}, {7, {600, -20}}, {8, {550, -90}}, {9, {420, -200}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)),
             way(12, {2, 5}, {{"highway", "trunk_link"}, {"oneway", "yes"}, {"lanes", "2"}, {"turn:lanes", "merge_to_right|"}, {"width:lanes", "8|8"}}),
             way(16, {6, 5}, oneway(1, "trunk_link")), way(13, {5, 4}, oneway(3, "trunk_link")),
             way(17, {4, 7}, oneway(1, "trunk_link")), way(18, {4, 8}, oneway(1, "trunk_link")), way(19, {4, 9}, oneway(1, "trunk_link"))});
        const auto n5 = lane_graph_at(g, 5), n4 = lane_graph_at(g, 4);
        CAPTURE(links_text(n5), links_text(n4));
        bool begins_left = false;
        for (const auto& l : n5.links) if (l.kind == LaneLinkKind::Begin && l.to.way_id == 13 && l.to.counted == 0) begins_left = true;
        REQUIRE(begins_left);
        std::int64_t left_to = 0, joined_to = 0;
        for (const auto& l : n4.links) {
            if (l.from.way_id == 13 && l.from.counted == 0 && l.to.way_id != 0) left_to = l.to.way_id;
            if (l.from.way_id == 13 && l.from.counted == 1 && l.to.way_id != 0) joined_to = l.to.way_id;
        }
        REQUIRE(left_to != 0);
        REQUIRE(left_to != joined_to);
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(leg_ways(i->secondary_legs), chain_stop_name(i->secondary_stop));
        REQUIRE(i->secondary_legs.size() >= 3);
        CHECK(i->secondary_legs[2].way_id == left_to);
    }
    SECTION("rule 2: a dead end and an at-grade node stop the chain") {
        const auto gd = graph_of(base,
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link"))});
        const auto pd = plan(gd);
        const auto* id = interval_of(pd, 2, 12);
        REQUIRE(id);
        CHECK(id->secondary_stop == ChainStop::DeadEnd);
        CHECK(id->secondary_stop_node == 5);
        const auto ga = graph_of(with({{7, {50, -200}}, {8, {50, 200}}}),
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(17, {7, 5}, twoway(2)), way(18, {5, 8}, twoway(2))});
        const auto pa = plan(ga);
        const auto* ia = interval_of(pa, 2, 12);
        REQUIRE(ia);
        CHECK(ia->secondary_stop == ChainStop::AtGrade);
        CHECK(ia->secondary_stop_node == 5);
    }
}

// N1 rule 3: overlapping open intervals on one side of a way merge and keep every owning node; a nested node keeps its own interval.
TEST_CASE("N1 surface plan: open intervals of two nodes merge on a way", "[layer][surface_plan][roads]") {
    // Two exits on the right of a two-lane trunk, 30 m apart: 10a (2 -> 6), 10b (6 -> 3). Both noses open the trunk's right side.
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {6, {30, 0}}, {3, {700, 0}}, {4, {400, -32}}, {9, {430, -40}}},
        {way(11, {1, 2}, oneway(2)), way(101, {2, 6}, oneway(2)), way(102, {6, 3}, oneway(2)),
         way(12, {2, 4}, oneway(1, "trunk_link")), way(16, {6, 9}, oneway(1, "trunk_link"))});
    const auto p = plan(g);
    const auto* a = interval_of(p, 2, 12);
    const auto* b = interval_of(p, 6, 16);
    REQUIRE(a); REQUIRE(b);
    CHECK(a->reached);
    CHECK(b->reached);   // nested: the second node keeps its own interval
    CAPTURE(leg_ways(a->primary_legs), a->primary_open_m, b->primary_open_m);
    const auto* t = way_of(p, 102);
    REQUIRE(t);
    REQUIRE_FALSE(t->open.empty());
    std::size_t right = 0;
    for (const auto& o : t->open) {
        CAPTURE(o.left, o.from_m, o.to_m);
        CHECK_FALSE(o.left);   // the trunk's right side, along its refs
        ++right;
        CHECK(o.nodes == std::vector<std::int64_t>{2, 6});
        CHECK(o.from_m == 0);
    }
    CHECK(right == 1);
    // the branch's own facing side: 12 walks along its refs and faces left
    const auto* s = way_of(p, 12);
    REQUIRE(s);
    REQUIRE(s->open.size() == 1);
    CHECK(s->open.front().left);
    CHECK(s->open.front().nodes == std::vector<std::int64_t>{2});
}

// N1 rule 4: a secondary that crosses over to the other side of its primary (a flyover) projects onto the wrong part of the primary:
// gaps below minus the primary's paved width; more than projection_invalid_max_fraction of such samples -> bad_projection.
TEST_CASE("N1 surface plan: a bad projection falls back", "[layer][surface_plan][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {100, -5}}, {5, {160, 40}}, {6, {350, 40}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4, 5, 6}, oneway(1, "trunk_link"))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    auto rules = builtin_surface_plan_rules_de();
    const auto p = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    const auto* i = interval_of(p, 2, 12);
    REQUIRE(i);
    CAPTURE(i->projection_samples, i->projection_invalid, i->min_gap_m);
    CHECK(i->bad_projection);
    REQUIRE(p.fallback_nodes.size() == 1);
    CHECK(p.fallback_nodes.front().reason == SurfaceFallback::BadProjection);
    CHECK(p.fallback_nodes.front().node_id == 2);
    // the share is data: with the whole interval allowed invalid the node is a plain no-rejoin
    rules.projection_invalid_max_fraction = 1.0;
    const auto q = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    REQUIRE(q.fallback_nodes.size() == 1);
    CHECK(q.fallback_nodes.front().reason == SurfaceFallback::NoRejoin);
}

// R2d P1: at the node the two ways overlap, gap -(w_s + w_p) / 2, which is below -w_p as soon as w_s >= w_p (two equal links:
// exactly -w_p, and any dip of the branch below it). The guard counts only gaps below -(w_p + w_s); a real wrong projection (the
// flyover of "N1 bad projection") still falls back.
TEST_CASE("P1 surface plan: a link splitting from a link no wider than itself is no bad projection", "[layer][surface_plan][roads]") {
    for (const int lanes : {1, 2}) {
        CAPTURE(lanes);
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {300, -24}}},
            {way(11, {1, 2}, oneway(1, "trunk_link")), way(10, {2, 3}, oneway(1, "trunk_link")), way(12, {2, 4}, oneway(lanes, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        REQUIRE(i->primary.way_id == 10);
        const double wp = edges_of(g, 10).left - edges_of(g, 10).right, ws = edges_of(g, 12).left - edges_of(g, 12).right;
        CAPTURE(wp, ws, i->projection_samples, i->projection_invalid, i->min_gap_m, i->nose_m);
        CHECK(ws == lanes * wp);
        CHECK(i->reached);
        CHECK(i->min_gap_m < -wp + 0.05);           // at (or, wider, below) the old threshold at the node
        CHECK(i->projection_invalid == 0);
        CHECK_FALSE(i->bad_projection);
        CHECK(p.fallback_nodes.empty());
    }
}

// R2d P2: a chain that stops at an at-grade node before the nose shares one surface with its partner up to that node.
TEST_CASE("P2 surface plan: a chain stopping at an at-grade node is a shared surface to the junction", "[layer][surface_plan][roads]") {
    SECTION("the secondary stops at the junction") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {700, 0}}, {5, {50, -4}}, {7, {50, -200}}, {8, {50, 200}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(17, {7, 5}, twoway(2)), way(18, {5, 8}, twoway(2))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(i->min_gap_m, i->junction_m, chain_stop_name(i->secondary_stop), chain_stop_name(i->primary_stop));
        CHECK_FALSE(i->reached);
        CHECK_FALSE(i->rejoin);
        CHECK(i->to_junction);
        CHECK(i->junction_node == 5);
        CHECK(i->junction_m == i->secondary_open_m);
        CHECK(i->secondary_open_m > 40);
        CHECK(p.fallback_nodes.empty());
        const auto* s = way_of(p, 12);
        REQUIRE(s);
        REQUIRE(s->open.size() == 1);
        CHECK(std::abs(s->open.front().to_m - s->length_m) < 1.5);
        // one component with the primary end, as for a rejoin
        const auto* c = comp_with(p.components, 12);
        REQUIRE(c);
        CHECK(std::binary_search(c->ways.begin(), c->ways.end(), std::int64_t{10}));
    }
    SECTION("the primary stops at a junction first") {
        // The trunk crosses a two-way road at grade 40 m after the exit; the branch diverges slowly and dead-ends far on.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {40, 0}}, {9, {700, 0}}, {4, {500, -40}}, {7, {40, -200}}, {8, {40, 200}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(1)), way(19, {3, 9}, oneway(1)), way(12, {2, 4}, oneway(1, "trunk_link")),
             way(17, {7, 3}, twoway(2)), way(18, {3, 8}, twoway(2))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(i->min_gap_m, i->junction_m, chain_stop_name(i->secondary_stop), chain_stop_name(i->primary_stop), i->primary_chain_m);
        REQUIRE(i->primary_stop == ChainStop::AtGrade);
        CHECK_FALSE(i->reached);
        CHECK(i->to_junction);
        CHECK(i->junction_node == 3);
        CHECK(std::abs(i->junction_m - 40) < 1.5);
        CHECK(i->secondary_open_m == i->junction_m);
        CHECK(i->primary_open_m == i->junction_m);
        CHECK(p.fallback_nodes.empty());
    }
}

// ROADS R6 item 8 (2026-11-27): a primary chain stopped at an at-grade node carries its open interval onto its continuation by at
// most at_grade_carry_max_m (SharedInterval::primary_carry), when the continuation is the walked way or the single arm within
// shared_min_cos and no other arm leaves on the facing side. The layout is P2's "primary stops at a junction first": the branch 12
// diverges to the right (south), the primary 10 ends at the crossing node 3 and continues as way 19. Recorded sabotage (2026-11-27):
// with the facing-side check in at_grade_carry removed, section "an arm on the facing side" fails (a carry leg on way 19).
TEST_CASE("P10 surface plan: an at-grade primary stop carries the open interval onto its continuation", "[layer][surface_plan][roads]") {
    const auto& rules = builtin_surface_plan_rules_de();
    REQUIRE(rules.at_grade_carry_max_m > 0);
    const auto layout = [](bool south_arm, bool north_arm) {
        std::vector<std::pair<std::int64_t, std::pair<int, int>>> nodes = {{1, {-400, 0}}, {2, {0, 0}}, {3, {40, 0}}, {9, {700, 0}},
                                                                                  {4, {500, -40}}};
        if (south_arm) nodes.push_back({7, {40, -200}});   // the builder rejects a node no way uses
        if (north_arm) nodes.push_back({8, {40, 200}});
        std::vector<RoadGraphWay> ways = {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(1)), way(19, {3, 9}, oneway(1)),
                                          way(12, {2, 4}, oneway(1, "trunk_link"))};
        if (south_arm) ways.push_back(way(17, {7, 3}, twoway(2)));
        if (north_arm) ways.push_back(way(18, {3, 8}, twoway(2)));
        return std::make_pair(nodes, ways);
    };
    SECTION("only an arm on the far side: the carry leg runs on way 19") {
        const auto [n, w] = layout(false, true);
        const auto p = plan(graph_of(n, w));
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(chain_stop_name(i->primary_stop), i->primary_chain_m, i->secondary_left);
        REQUIRE(i->primary_stop == ChainStop::AtGrade);
        CHECK_FALSE(i->secondary_left);
        REQUIRE(i->primary_carry.size() == 1);
        const auto& c = i->primary_carry.front();
        CHECK(c.way_id == 19);
        CHECK(c.ref == 0);
        CHECK(c.leaves);
        CHECK(c.from_m == i->primary_chain_m);
        CHECK(std::abs(c.to_m - (i->primary_chain_m + rules.at_grade_carry_max_m)) < 1e-12);
        // the carry never moves the plan's own lengths
        CHECK(i->primary_open_m <= i->primary_chain_m);
    }
    SECTION("an arm on the facing side: no carry") {
        for (const bool north : {false, true}) {
            CAPTURE(north);
            const auto [n, w] = layout(true, north);
            const auto p = plan(graph_of(n, w));
            const auto* i = interval_of(p, 2, 12);
            REQUIRE(i);
            REQUIRE(i->primary_stop == ChainStop::AtGrade);
            CHECK(i->primary_carry.empty());
        }
    }
    SECTION("the limit is data: at_grade_carry_max_m 0 switches the carry off") {
        auto r0 = rules;
        r0.at_grade_carry_max_m = 0;
        const auto [n, w] = layout(false, true);
        const auto g = graph_of(n, w);
        const auto b = RoadReferenceBuilder::make(g);
        REQUIRE(b);
        const auto p = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), r0);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK(i->primary_carry.empty());
    }
}

TEST_CASE("P4 surface plan: a short way between two joins is unanchored and ties its neighbours", "[layer][surface_plan][roads]") {
    const auto g = graph_of({{1, {0, 0}}, {2, {100, 0}}, {3, {130, 0}}, {4, {300, 0}}},
        {way(21, {1, 2}, oneway(2)), way(22, {2, 3}, oneway(2)), way(23, {3, 4}, oneway(2))});
    const auto p = plan(g);
    const auto& r = builtin_surface_plan_rules_de();
    const auto* b = way_of(p, 22);
    REQUIRE(b);
    CHECK(b->start.relax_offset_m == 0);
    // Q1: the plain splits match exactly, so they claim no relax and the 30 m middle way is anchored: two components.
    CHECK(b->start.relax_zero);
    CHECK(b->start.claim_m == 0);
    CHECK(b->anchored);
    const auto* v2 = comp_with(p.components, 21);
    const auto* v3 = comp_with(p.components, 23);
    REQUIRE(v2); REQUIRE(v3);
    CHECK(v2 != v3);
    CHECK(v2->nodes == std::vector<std::int64_t>{2});
    CHECK(v3->nodes == std::vector<std::int64_t>{3});
    SECTION("lanes that change width at the joins claim the clamped relax and tie the short way to its neighbours") {
        const auto gw = graph_of({{1, {0, 0}}, {2, {100, 0}}, {3, {130, 0}}, {4, {300, 0}}},
            {way(21, {1, 2}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.5"}}),
             way(22, {2, 3}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.9"}}),
             way(23, {3, 4}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.5"}})});
        const auto pw = plan(gw);
        const auto* bw = way_of(pw, 22);
        REQUIRE(bw);
        CHECK_FALSE(bw->start.relax_zero);
        CHECK(std::abs(bw->start.width_diff_m - 0.4) < 1e-9);
        CHECK(bw->start.claim_m == r.relax_min_m);
        CHECK_FALSE(bw->anchored);
        const auto* c = comp_with(pw.components, 22);
        REQUIRE(c);
        CHECK(c->ways == std::vector<std::int64_t>{21, 22, 23});
        CHECK(c->nodes == std::vector<std::int64_t>{2, 3});
    }
}

TEST_CASE("R3 surface plan: a component's id is its smallest node id, so an anchored way's two end components differ", "[layer][surface_plan][roads]") {
    // the anchored middle way has the smallest way id: a way-based id gave both end components the same id
    const auto g = graph_of({{1, {0, 0}}, {2, {100, 0}}, {3, {130, 0}}, {4, {300, 0}}},
        {way(31, {1, 2}, oneway(2)), way(20, {2, 3}, oneway(2)), way(33, {3, 4}, oneway(2))});
    const auto p = plan(g);
    REQUIRE(way_of(p, 20));
    REQUIRE(way_of(p, 20)->anchored);
    const auto* a = comp_with(p.components, 31);
    const auto* b = comp_with(p.components, 33);
    REQUIRE(a); REQUIRE(b);
    REQUIRE(a != b);
    CHECK(a->id == 2);
    CHECK(b->id == 3);
    std::vector<std::int64_t> ids;
    for (const auto& c : p.components) ids.push_back(c.id);
    std::sort(ids.begin(), ids.end());
    CHECK(std::adjacent_find(ids.begin(), ids.end()) == ids.end());
}

TEST_CASE("Q1 surface plan: relax_zero needs matching widths, not only matching boundaries", "[layer][surface_plan][roads]") {
    // One lane 3.50 m -> 3.60 m: each boundary moves 50 mm, the width 100 mm. With a 75 mm tolerance the boundaries match and the
    // width does not, so the join still relaxes.
    const auto g = graph_of({{1, {0, 0}}, {2, {200, 0}}, {3, {400, 0}}},
        {way(21, {1, 2}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.5"}}),
         way(22, {2, 3}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.6"}})});
    auto rules = builtin_surface_plan_rules_de();
    rules.relax_zero_offset_mm = 75;
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto p = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    const auto* w = way_of(p, 22);
    REQUIRE(w);
    CAPTURE(w->start.boundary_diff_m, w->start.width_diff_m);
    CHECK(std::abs(w->start.boundary_diff_m - 0.05) < 1e-9);
    CHECK(std::abs(w->start.width_diff_m - 0.1) < 1e-9);
    CHECK_FALSE(w->start.relax_zero);
    CHECK(w->start.relax_m == rules.relax_min_m);
    rules.relax_zero_offset_mm = 150;   // both within: no relax
    const auto p2 = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    CHECK(way_of(p2, 22)->start.relax_zero);
    CHECK(way_of(p2, 22)->start.relax_m == 0);
}

TEST_CASE("Q3 surface plan: a not-reached secondary rejoins (lane group) or falls back", "[layer][surface_plan][roads]") {
    SECTION("a collector lane beside the carriageway that rejoins it: one component, no nose, no fallback") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {300, 0}}, {4, {150, -7}}, {5, {700, 0}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(2)), way(12, {2, 4, 3}, oneway(1, "trunk_link")),
             way(14, {3, 5}, oneway(3))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CAPTURE(i->nose_m, i->min_gap_m);
        CHECK_FALSE(i->reached);
        CHECK(i->rejoin);
        CHECK(i->rejoin_node == 3);
        CHECK(p.fallback_nodes.empty());
        CHECK(way_of(p, 12)->lane_group);
        CHECK_FALSE(way_of(p, 12)->anchored);
        CHECK(way_of(p, 12)->start.nose_m == 0);   // no nose claim on the lane group
        const auto* c = comp_with(p.components, 12);
        REQUIRE(c);
        CHECK(std::binary_search(c->ways.begin(), c->ways.end(), std::int64_t{10}));
        CHECK(c->fallback == SurfaceFallback::None);
    }
    SECTION("a branch whose chain ends before its gore opens (a dead end after 50 m): the node falls back, nothing claimed there") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {50, -4}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK_FALSE(i->reached);
        CHECK_FALSE(i->rejoin);
        REQUIRE(p.fallback_nodes.size() == 1);
        CHECK(p.fallback_nodes.front().node_id == 2);
        CHECK(p.fallback_nodes.front().reason == SurfaceFallback::NoRejoin);
        CHECK(p.fallback_nodes.front().way_id == 12);
        for (const auto& w : p.ways) if (w.way_id == 12) CHECK(w.start.claim_m == 0);
        for (const auto& c : p.components) CHECK_FALSE(std::binary_search(c.nodes.begin(), c.nodes.end(), std::int64_t{2}));
    }
}

TEST_CASE("Q2 surface plan: a secondary whose partner is another end of its own way has no partner", "[layer][surface_plan][roads]") {
    // The census case (MTZ, a 26 m roundabout ring as one closed way): a one-way road merges at a node the ring passes through,
    // and the ring's own arm is paired with itself. Geometry in mm in a local frame, copied from the store.
    RoadGraph g;
    for (const auto& [id, x, y] : std::vector<std::tuple<std::int64_t, std::int64_t, std::int64_t>>{{100, 90530, 70430},{101, 88630, 74030},{102, 85740, 76910},{103, 81510, 79020},{104, 76810, 79570},{105, 72200, 78500},{106, 69200, 76740},{107, 66730, 74290},{108, 64750, 70760},{109, 63890, 66810},{110, 64220, 62770},{111, 65310, 59780},{112, 67050, 57130},{113, 70350, 54280},{114, 74370, 52600},{115, 78720, 52270},{116, 82960, 53310},{117, 86640, 55630},{118, 88980, 58290},{119, 90560, 61450},{120, 91310, 65940},{201, 106590, 35690},{202, 95290, 53790}})
        g.nodes.push_back({id, {x, y}});
    std::sort(g.nodes.begin(), g.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    g.ways = {way(30, {100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,120,100}, {{"highway", "unclassified"}, {"junction", "roundabout"}}),
              way(31, {201, 202, 119}, {{"highway", "unclassified"}, {"oneway", "yes"}})};
    for (const auto& w : g.ways) for (std::size_t k = 1; k < w.node_ids.size(); ++k)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(k - 1), w.node_ids[k - 1], w.node_ids[k]});
    const auto p = plan(g);
    const SharedInterval* i = nullptr;
    for (const auto& x : p.intervals) if (x.node_id == 119) i = &x;
    REQUIRE(i);
    // R3 (ROADS rulings B and A1): the ring passes through the node and continues its own lane (pre-match), the one-way road's lane
    // ends; rule 0 of 2.2 makes the arm that continues a lane primary, so the secondary is now the one-way road and the ring is its
    // partner. Before, the ring's own arm was the secondary paired with the ring itself (same_way, no_partner).
    CHECK(i->secondary.way_id == 31);
    CHECK_FALSE(i->same_way);
    CHECK_FALSE(i->no_partner);
    CHECK(i->primary.way_id == 30);
    CHECK(i->reached);
    CHECK(p.fallback_nodes.empty());   // no fallback
    CHECK(p.cycles.empty());           // and no self-dependency
    CHECK(way_of(p, 30)->start.nose_m == 0);
    CHECK(way_of(p, 30)->end.nose_m == 0);
}

TEST_CASE("Q4 surface plan: an over-bound component falls back as a whole", "[layer][surface_plan][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    auto rules = builtin_surface_plan_rules_de();
    const auto ok = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    REQUIRE(comp_with(ok.components, 12));
    CHECK(comp_with(ok.components, 12)->fallback == SurfaceFallback::None);
    rules.component_max_ways = 2;
    const auto w = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    CHECK(comp_with(w.components, 12)->fallback == SurfaceFallback::OverWays);
    rules = builtin_surface_plan_rules_de();
    rules.component_max_extent_m = 10;
    const auto e = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), rules);
    CHECK(comp_with(e.components, 12)->fallback == SurfaceFallback::OverExtent);
}

TEST_CASE("P5 surface plan: a lane that begins at the node claims its class taper", "[layer][surface_plan][roads]") {
    // 2 -> 2 + link 1 (lane graph L11): the through lanes continue, the link lane begins at the node.
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto p = plan(g);
    const auto* w = way_of(p, 12);
    REQUIRE(w);
    const auto* cls = builtin_road_rules_de().find_class("trunk_link");
    REQUIRE(cls);
    REQUIRE(cls->taper.lane_add_m > 0);
    CHECK(w->start.taper_m == cls->taper.lane_add_m);
    CHECK(w->start.claim_m == std::max(w->start.relax_m, w->start.nose_m) + cls->taper.lane_add_m);
    CHECK(way_of(p, 10)->start.taper_m == 0);
    CHECK(way_of(p, 11)->end.taper_m == 0);
}

TEST_CASE("P6 surface plan: an at-grade crossing joins no components", "[layer][surface_plan][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {0, -200}}, {5, {0, 200}}},
        {way(41, {1, 2}, twoway(2)), way(42, {2, 3}, twoway(2)), way(43, {4, 2}, twoway(2)), way(44, {2, 5}, twoway(2))});
    const auto p = plan(g);
    CHECK(p.components.empty());
    CHECK(p.intervals.empty());
}

TEST_CASE("P7 surface plan: a fork and a merge with swapped roles make a cycle", "[layer][surface_plan][roads]") {
    // S (trunk) forks into A (trunk) and B (trunk_link); A and B merge into T (trunk_link): A is primary at the fork, B at the merge.
    const auto g = graph_of({{1, {-300, 0}}, {2, {0, 0}}, {3, {400, 0}}, {4, {200, -40}}, {5, {700, 0}}},
        {way(51, {1, 2}, oneway(2)), way(52, {2, 3}, oneway(1)), way(53, {2, 4, 3}, oneway(1, "trunk_link")),
         way(54, {3, 5}, oneway(2, "trunk_link"))});
    const auto p = plan(g);
    REQUIRE(p.cycles.size() == 1);
    CHECK(p.cycles.front() == std::vector<std::int64_t>{52, 53});
    // broken at the highest way id: 53's secondary end within the cycle falls back
    std::vector<std::int64_t> cyc;
    for (const auto& f : p.fallback_nodes) if (f.reason == SurfaceFallback::Cycle) { cyc.push_back(f.node_id); CHECK(f.way_id == 53); }
    REQUIRE(cyc.size() == 1);
    const auto* i = interval_of(p, cyc.front(), 53);
    REQUIRE(i);
    CHECK(i->primary.way_id == 52);
}

TEST_CASE("P8 surface plan: deterministic", "[layer][surface_plan][roads][determinism]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {5, {50, -4}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
         way(13, {5, 4}, oneway(1, "trunk_link"))});
    const auto a = plan(g), b = plan(g);
    REQUIRE(a.intervals.size() == b.intervals.size());
    for (std::size_t k = 0; k < a.intervals.size(); ++k) {
        CHECK(a.intervals[k].nose_m == b.intervals[k].nose_m);
        CHECK(a.intervals[k].min_gap_m == b.intervals[k].min_gap_m);
    }
    REQUIRE(a.components.size() == b.components.size());
    for (std::size_t k = 0; k < a.components.size(); ++k) {
        CHECK(a.components[k].ways == b.components[k].ways);
        CHECK(a.components[k].extent_m == b.components[k].extent_m);
    }
}

// ROADS ruling P2' (2026-11-23): a pair whose free tangents at the node meet below shared_min_cos - collinear-opposite (a
// continuation meeting a side arm) or a right-angle / obtuse arm - is FLAGGED a junction (angle_junction); everything else the plan
// gives the end (walk, interval, nose, open side, claim, dependency) stays as without the flag. Measured by node_tangent_cos on the
// node sample, as the lane profile's rule 3 measures cos(theta).
TEST_CASE("P2' surface plan: the node angle - an end meeting its primary below shared_min_cos is flagged, nothing else changes", "[layer][surface_plan][roads]") {
    const double min_cos = builtin_surface_plan_rules_de().shared_min_cos;
    REQUIRE(min_cos == 0.5);
    const auto secondary = [&](std::pair<int, int> far) {
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, far}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    };
    // the same plan with no angle term (shared_min_cos -1: nothing flagged) - the flagged interval must equal it but for the flag
    const auto plan_unflagged = [](const RoadGraph& g) {
        const auto b = RoadReferenceBuilder::make(g);
        REQUIRE(b);
        SurfacePlanRules r = builtin_surface_plan_rules_de();
        r.shared_min_cos = -1.0;
        return plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), r);
    };
    SECTION("a 25 deg fork: not flagged, a shared interval to its nose") {
        const auto p = plan(secondary({400, -187}));
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK(i->cos_node_valid);
        CHECK(i->cos_node >= min_cos);
        CHECK(std::abs(i->cos_node - std::cos(25.0 * 3.14159265358979323846 / 180.0)) < 0.05);
        CHECK_FALSE(i->angle_junction);
        CHECK_FALSE(i->no_partner);
        CHECK(i->reached);
        CHECK(p.fork_merge_nodes == 1);
        CHECK(way_of(p, 12)->start.nose_m == i->nose_m);
    }
    for (const auto far : {std::pair<int, int>{-70, -400}, std::pair<int, int>{-400, -40}}) {
        DYNAMIC_SECTION("an arm towards (" << far.first << ", " << far.second << "): flagged, the interval kept") {
            const auto p = plan(secondary(far));
            const auto* i = interval_of(p, 2, 12);
            REQUIRE(i);
            CAPTURE(i->cos_node);
            CHECK(i->cos_node_valid);
            CHECK(i->cos_node < 0.0);
            if (far.second == -40) CHECK(i->cos_node <= -0.88);
            CHECK(i->angle_junction);
            CHECK(p.fork_merge_nodes == 1);   // the flag is no class change
            const auto q = plan_unflagged(secondary(far));
            const auto* u = interval_of(q, 2, 12);
            REQUIRE(u);
            CHECK_FALSE(u->angle_junction);
            CHECK(i->reached == u->reached);
            CHECK(i->no_partner == u->no_partner);
            CHECK(i->to_junction == u->to_junction);
            CHECK(i->nose_m == u->nose_m);
            CHECK(i->primary_legs.size() == u->primary_legs.size());
            CHECK(i->secondary_legs.size() == u->secondary_legs.size());
            CHECK(p.fork_merge_nodes == q.fork_merge_nodes);
            CHECK(p.fallback_nodes.size() == q.fallback_nodes.size());
            for (const auto& w : p.ways)
                if (w.way_id == 12) for (const auto& v : q.ways) if (v.way_id == 12) CHECK(w.open.size() == v.open.size());
        }
    }
}
