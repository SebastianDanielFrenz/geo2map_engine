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
#include "road_fixture.h"
#include "g2m/layer/road_surface_plan.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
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
    for (const auto& w : p.ways) if (w.way_id == id) return &w;
    FAIL("way " << id << " is in no surface component");
    return nullptr;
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
int expected_nose(const CarriagewayEdges& primary, const CarriagewayEdges& branch, double dx, double dy) {
    const auto& r = builtin_surface_plan_rules_de();
    const double len = std::sqrt(dx * dx + dy * dy);
    for (int d = 0; d <= r.shared_max_m; d += r.nose_step_m) {
        const double ey = -d * dy / len + branch.left * dx / len;
        if (primary.right - ey >= r.nose_gap_m) return d;
    }
    return -1;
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
    const int want = expected_nose(edges_of(g, 10), edges_of(g, 12), 400, 32);
    REQUIRE(want > 0);
    CAPTURE(i->nose_m, want, i->min_gap_m);
    CHECK(std::abs(i->nose_m - want) <= builtin_surface_plan_rules_de().nose_step_m);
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
    const int want = expected_nose(edges_of(g, 10), edges_of(g, 12), 400, 32);
    CAPTURE(i->nose_m, want);
    CHECK(std::abs(i->nose_m - want) <= builtin_surface_plan_rules_de().nose_step_m);
}

TEST_CASE("P3 surface plan: the interval follows plain joins and stops at others", "[layer][surface_plan][roads]") {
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
    SECTION("a lane add at the join: not plain, the chain ends there") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {5, {50, -4}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(13, {5, 4}, oneway(2, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK_FALSE(i->reached);
        CHECK(i->secondary_ways == std::vector<std::int64_t>{12});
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
    SECTION("a branch whose chain ends elsewhere (P3's lane add): the node falls back, nothing claimed there") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {5, {50, -4}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
             way(13, {5, 4}, oneway(2, "trunk_link"))});
        const auto p = plan(g);
        const auto* i = interval_of(p, 2, 12);
        REQUIRE(i);
        CHECK_FALSE(i->reached);
        CHECK_FALSE(i->rejoin);
        REQUIRE(p.fallback_nodes.size() == 1);
        CHECK(p.fallback_nodes.front().node_id == 2);
        CHECK(p.fallback_nodes.front().reason == SurfaceFallback::NoRejoin);
        CHECK(p.fallback_nodes.front().way_id == 12);
        CHECK(way_of(p, 12)->start.claim_m == 0);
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
    CHECK(i->same_way);
    CHECK(i->no_partner);
    CHECK(i->primary.way_id == 30);
    CHECK_FALSE(i->reached);
    CHECK(p.fallback_nodes.empty());   // no interval, no claim, no fallback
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
