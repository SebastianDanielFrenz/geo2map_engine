// Street fidelity P3 phase R3: layer-3 lane profiles (road_lane_profile.h, design docs/street_fidelity/p3_lane_surface_design.md
// 2.4/2.7, vault G2M-037). Synthetic graphs on +x, one-way trunks unless a test says otherwise.
//
// Recorded sabotages (2026-11-22; each makes the named tests fail, then reverted):
//   SA1 monotone_hermite: interior slope = the plain secant mean even on a sign change (Catmull-Rom like)   -> H1 fails
//   SA2 monotone_hermite: the [0, 3] x secant box limit removed                                            -> H2 fails
//   SA3 monotone_hermite: d_first ignored (always 0)                                                       -> H3 fails
//   SA4 rule 3: every end taken as a junction                                                             -> J1, J2 fail
//   SA5 rule 3: build() uses a step function instead of monotone_hermite                                    -> J2 fails
#include "road_fixture.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_surface_plan.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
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

// The profile of the component holding `way_id` (solve = construct + check).
struct Solved {
    ComponentProfile cp;
    std::vector<WayProfile> ways;
};
std::optional<Solved> solve_with(const RoadGraph& g, std::int64_t way_id) {
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), way_id)) {
            Solved s{solver.solve(i), {}};
            s.ways = s.cp.ways;
            return s;
        }
    return std::nullopt;
}
const ComponentProfile::IntervalNote* note_of(const ComponentProfile& cp, std::int64_t node, std::int64_t way) {
    for (const auto& n : cp.notes) if (n.node_id == node && n.secondary_way == way) return &n;
    return nullptr;
}
// no segment leaves the interval of its two knot values
bool no_overshoot(const KnotFunction& f) {
    for (std::size_t k = 0; k + 1 < f.knots.size(); ++k) {
        const auto& a = f.knots[k];
        const auto& b = f.knots[k + 1];
        const double lo = std::min(a.v_m, b.v_m) - 1e-12, hi = std::max(a.v_m, b.v_m) + 1e-12;
        for (int i = 1; i < 64; ++i) {
            const double v = f.at(a.s_m + (b.s_m - a.s_m) * i / 64.0);
            if (v < lo || v > hi) return false;
        }
    }
    return true;
}
} // namespace

TEST_CASE("H1 lane profile: a monotone Hermite is exact at its knots and never overshoots on a sign change", "[layer][lane_profile][roads]") {
    const std::vector<ProfileKnot> kn{{0, 0}, {10, 2.0}, {12, 2.1}, {20, -1.0}, {40, -1.0}, {50, 0.5}};
    const auto f = monotone_hermite(kn, 0.0, 0.0);
    CHECK(f.kind == KnotKind::Hermite);
    for (const auto& k : kn) CHECK(f.at(k.s_m) == k.v_m);
    CHECK(no_overshoot(f));
    // a flat segment stays flat; a local extremum knot has slope 0
    CHECK(f.knots[3].d_m == 0.0);
    CHECK(f.knots[4].d_m == 0.0);
    CHECK(f.at(30.0) == -1.0);
    CHECK(f.knots[2].d_m == 0.0);
    // C1: the slope is continuous at an interior knot
    CHECK(std::abs(f.slope(10.0 - 1e-7) - f.slope(10.0 + 1e-7)) < 1e-5);
}

TEST_CASE("H2 lane profile: the box limit keeps a steep end slope from overshooting", "[layer][lane_profile][roads]") {
    // end slope 5 on a segment whose secant is 0.1: unlimited it would bulge above 1
    const auto f = monotone_hermite({{0, 0}, {10, 1.0}}, 5.0, 0.0);
    CHECK(f.knots[0].d_m <= 3.0 * 0.1 + 1e-12);
    CHECK(no_overshoot(f));
    const auto g = monotone_hermite({{0, 1.0}, {10, 0.0}}, 0.0, -5.0);
    CHECK(g.knots[1].d_m >= -0.3 - 1e-12);
    CHECK(no_overshoot(g));
}

TEST_CASE("H3 lane profile: end slopes are honoured when they agree with the end secant, else 0", "[layer][lane_profile][roads]") {
    const auto f = monotone_hermite({{0, 0}, {10, 1.0}, {20, 1.5}}, 0.05, 0.02);
    CHECK(f.knots.front().d_m == 0.05);
    CHECK(f.knots.back().d_m == 0.02);
    CHECK(std::abs(f.slope(1e-9) - 0.05) < 1e-9);
    CHECK(f.slope_at_or_knot(0.0) == 0.05);
    const auto g = monotone_hermite({{0, 0}, {10, 1.0}}, -0.05, -0.02);   // opposite signs to the secant
    CHECK(g.knots.front().d_m == 0.0);
    CHECK(g.knots.back().d_m == 0.0);
    // slopes truncated toward zero at 1e-9: the same knots give the same bits whatever the arithmetic before
    const auto h = monotone_hermite({{0, 0}, {3, 1.0}, {7, 1.7}}, 0.0, 0.0);
    CHECK(h.knots[1].d_m == std::trunc(h.knots[1].d_m * 1e9) / 1e9);
}

TEST_CASE("J1 lane profile: a shallow lane-linked branch is a fork, not a junction (ruling 4b; the right-angle case waits for ROADS Q1)", "[layer][lane_profile][roads]") {
    SECTION("shallow: a placed interval, a fork/merge") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto s = solve_with(g, 12);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        CHECK_FALSE(n->junction);
        CHECK(s->cp.junctions == 0);
        CHECK(s->cp.intervals == 1);
        CHECK(s->cp.fork_merge);
    }
}

TEST_CASE("J2 lane profile: rule-3 offset parts are monotone Hermite without overshoot", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    std::size_t rule3 = 0;
    for (const auto& w : s->cp.ways)
        for (const auto& p : w.offset) {
            if (p.rule != ProfileRule::Secondary) continue;
            ++rule3;
            CHECK(p.f.kind == KnotKind::Hermite);
            CHECK(no_overshoot(p.f));
        }
    CHECK(rule3 > 0);
}

TEST_CASE("D1 lane profile: the same component gives the same bits from another tile context", "[layer][lane_profile][roads][determinism]") {
    const auto base = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    // the same component plus an unrelated road far away (another tile's context: other ways, other node order)
    const auto wide = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}, {90, {3000, 3000}}, {91, {3400, 3100}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link")),
         way(5, {90, 91}, oneway(2, "primary"))});
    const auto a = solve_with(base, 12);
    const auto b = solve_with(wide, 12);
    REQUIRE(a);
    REQUIRE(b);
    REQUIRE(a->ways.size() == b->ways.size());
    for (std::size_t i = 0; i < a->ways.size(); ++i) {
        CAPTURE(a->ways[i].way_id);
        CHECK(a->ways[i] == b->ways[i]);
    }
    CHECK(a->cp.fallback == b->cp.fallback);
}
