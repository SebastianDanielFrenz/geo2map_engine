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
#include "road_fixture.h"
#include "g2m/layer/road_surface_plan.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <string>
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
const SurfaceWay* way_of(const SurfacePlan& p, std::int64_t id) {
    for (const auto& w : p.ways) if (w.way_id == id) return &w;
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
    CHECK(b->start.claim_m == r.relax_min_m);   // the literal clamp: a zero offset still claims relax_min_m
    CHECK_FALSE(b->anchored);
    CHECK(b->anchored_zero_relax);
    const auto* c = comp_with(p.components, 22);
    REQUIRE(c);
    CHECK(c->ways == std::vector<std::int64_t>{21, 22, 23});
    CHECK(c->nodes == std::vector<std::int64_t>{2, 3});
    CHECK(c->id == 21);
    // the variant: the zero-offset joins claim nothing, the middle way is anchored, two components
    const auto* v2 = comp_with(p.components_zero_relax, 21);
    const auto* v3 = comp_with(p.components_zero_relax, 23);
    REQUIRE(v2); REQUIRE(v3);
    CHECK(v2 != v3);
    CHECK(v2->nodes == std::vector<std::int64_t>{2});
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
