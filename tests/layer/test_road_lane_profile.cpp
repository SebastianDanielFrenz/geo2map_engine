// Street fidelity P3 phase R3: layer-3 lane profiles (road_lane_profile.h, design docs/street_fidelity/p3_lane_surface_design.md
// 2.4/2.7, vault G2M-037). Synthetic graphs on +x, one-way trunks unless a test says otherwise.
//
// Recorded sabotages (2026-11-22; each makes the named tests fail, then reverted):
//   SA1 monotone_hermite: interior slope = the plain secant mean even on a sign change (Catmull-Rom like)   -> H1 fails
//   SA2 monotone_hermite: the [0, 3] x secant box limit removed                                            -> H2 fails
//   SA3 monotone_hermite: d_first ignored (always 0)                                                       -> H3 fails
//   SA4 rule 3: every end taken as a junction                                                             -> J1, J2 fail
//   SA5 rule 3: build() uses a step function instead of monotone_hermite                                    -> J2 fails
// ROADS Q1 (no overlap beyond the node = junction, replaces 4b):
//   SA8 the old 4b condition (free c(0), overlap at the node only, theta(0) failing)  -> J1 right angle fails
// ROADS ruling (c), 2026-11-23 (the free opening rate replaces Q1's sample criterion):
//   SA10 the Q1 criterion back (junction only without a g_free < 0 sample after the node)   -> J3 40 and 47 deg cases fail (shared stubs)
// ROADS ruling Q3b, 2026-11-23 (rule 4 scales only authored ramps):
//   SA11 rule 4 scales the data knots too (no D)                                         -> Q3b fails (the data stretch moves)
//   SA12 the ramp-out clamped at the end of the chain's last way (pre-Q3b distribute)     -> Q3b fails (f stays 1, the ramp is cut off)
// ROADS ruling d_last', 2026-11-23 (the overlap part's data stretch ends at the located 1 m sample, the ramp-out starts there):
//   SA13 d_last on the 5 m sample (d1 = d_last)   -> N1 fails: nose residual 1.227 m at 22 deg, 0.805 m at 16 deg, 0.418 m at 18 deg
// ROADS ruling M2, 2026-11-23 (I5's upper bound at the nose: nose_gap_m + nose_gap_excess_max_m, one nose_step_m before it too):
//   SA27 nose_gap_excess_max_m taken as a symmetric tolerance on every station (both sides)   -> M2 fails (overlap -0.3 m at the nose
//        and +1.0 m 10 m before it pass)
// ROADS ruling P1, 2026-11-23 (a junction interval is no angle fallback):
//   SA28 the angle flag kept on a junction interval (set before the junction return, OR-ed without a junction check)
//        -> P1 fails (the 65 deg arm takes the angle fallback)
// ROADS ruling P4a, 2026-11-23 (I2 joint bound max(ctol, free step)):
//   SA29 the bound back to ctol only   -> P4a fails (a free 0.5 m step with a neutral solve falls back)
// ROADS ruling V2, 2026-11-23 (I1 off shared intervals bounded by max(overlap_tol, free overlap)):
//   SA38 the bound back to overlap_tol for every pair   -> V2 fails (a free 0.95 m overlap with a neutral solve falls back)
// ROADS ruling X2, 2026-11-23 (a shared pair = both stations inside the interval's reach):
//   SA41 i1_station_in_reach always true (shared = chain membership, the V2 rule)   -> X2 fails (the free 0.6 m overlap at 40 m
//        beyond the 30 m reach falls back)
// ROADS ruling Y0', 2026-11-23 (split_sum_exact checks share()'s integer mm, before the Q-b frame scaling):
//   SA42 i2_split_sum_exact sums the realized widths (frame factor ignored)   -> Y0' fails (a 2086 mm share scaled by 1/0.962 sums
//        to 4732 mm against 4650)
// ROADS ruling Y2b, 2026-11-23 (offset ramps continue across plain degree-2 joints):
//   SA43 no continuation (continue_ramps never called)   -> Y2b fails (the ramp is squeezed into the 13 m way)
// ROADS ruling Z2, 2026-11-24 (rule 3's data without the secondary's far compressible parts):
//   SA44 gap_at's data view off (rule 3 reads g_cur with every part)   -> Z2 fails (I1 = I5 -0.529 at the node, I4 -7.57)
// ROADS ruling Z4, 2026-11-24 (rule 3's reference = the primary's frozen edge; the nose located on it; the claim rule; the verifier on
// the same reference):
//   SA45 the raw reference (gap_at reads the primary's surface-plan edge, d_shift carries the shift: the Z2 code)
//                                          -> Z4 switch fails (I4 -2.491, tag 3, the secondary's rule-3 part across the switch; also earlier-secondary -1.714 and claim: no nose located)
//   SA46 the Relax-only reference (Z3 tp2: the primary's edge with its rule-2 parts only)
//                                          -> Z4 earlier-secondary fails (I4 -0.641, tag 3, the secondary across the switch)
//   SA47 a nose located beyond the plan's claim is a fallback whatever way it lies on (the Z4 experiment's nose_outside_claim)
//                                          -> Z4 claim fails (fallback nose_outside_component)
//   SA48 the verifier reads the raw reference (its gap_at calls with raw_ref)   -> Z4 verify fails (node gap != g_free0 -4.491, the 1 m sample past open_m 48.10 still < 0)
//   SA49 I1 only on the nose_step_m samples (the 1 m loop removed)                       -> Y3b fails (worst at the 10 m sample, +0.2123, not 11 m)
//   SA50 lane_profile_fit_limits without smooth_interior_junctions                       -> AA1 fails (the two-leg frame keeps its 0.108 rad corner at node 5)
// ROADS ruling B, 2026-11-26 (node slope = the linked lane's data slope; the d_last' arc):
//   SA51 the arc deviation measured with the opposite sign (arcs toward the primary)    -> B arc fails (arc_status 4, no arc)
//   SA52 rule 4 without the arc_plain restore                                           -> B rule-4 fails (5 knots vs 4, arc_plain kept)
// ROADS ruling W1, 2026-11-23 (rule 2 measures c0 without the other end's compressible parts):
//   SA39 the old c0 (every part of the current profile)   -> W1 fails (I2 -0.536 at the group joint, the far ramp's value)
//   SA40 rule 2's width deltas against every part of the current profile   -> W1 width fails (I2 -0.302 at the group joint)
//   SA31 rule 3 ignores the plan's angle_junction flag (open rate only)   -> P2' lane profile fails (the collinear-opposite end
//        is placed, an angle fallback)
// ROADS ruling S1, 2026-11-23 (the shear on served stations):
//   SA32 the shear sampled at the part-knot midpoints again (analytic Hermite slope)   -> SH1 fails (the 0.95 m secant step with a
//        1.4 midpoint slope falls back)
// ROADS ruling S2, 2026-11-23 (a chain stop ends the data, not the part):
//   SA33 the old overrun condition (ddata < leg.to_m) - no ramp-out when the data reaches a chain stop mid-way along the way
//                                                                                    -> S2 fails (the value is held to the way end)
// ROADS ruling S3, 2026-11-23 (a ramp-out never crosses a node of degree >= 3):
//   SA34 no cap at a chain leg's degree >= 3 start node (crossing allowed)           -> S3 fails (the ramp-out runs on past the fork node)
// ROADS ruling T1, 2026-11-23 (consecutive chain legs on one way make one part):
//   SA35 one part per leg                                                              -> T1 fails (the held end values double-count)
// ROADS ruling T3, 2026-11-23 (pointwise data is never compressed):
//   SA36 rule 4 compresses the data tail beyond D (no ramp-out replacement)           -> T3 fails (data knots beyond D, scaled)
// ROADS ruling U1, 2026-11-23 (facing ramps on one way join into one transition):
//   SA37 the two ramp-outs each to 0, scaled by rule 4 (no transition)                -> U1 fails (c(s) dips toward 0 between the stretches)
// Both band continued in one travel direction only:
//   SA9 a Begin / End on a continued band kept (width 0 at the node)                -> B1 fails
// ROADS stop 3 option a (same-band groups):
//   SA6 Continue links never form a group (the pre-ruling path)                -> G1 fails with margin[1] = -1.6775, the old census value
//   SA7 pair lanes not mirrored into the single lane's travel frame          -> G1 fails (margin[1] = -0.146)
#include "road_fixture.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_surface_plan.h"
#include <sstream>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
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
RoadGraph graph_mm(std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts, std::vector<RoadGraphWay> ways) {   // coordinates in mm
    RoadGraph g;
    for (const auto& [id, p] : pts) g.nodes.push_back({id, {p.first, p.second}});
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
std::optional<Solved> solve_with(const RoadGraph& g, std::int64_t way_id, const LaneProfileRules& rules = builtin_lane_profile_rules_de()) {
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   rules, plan);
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

TEST_CASE("J1 lane profile: a lane-linked branch is a fork when it overlaps beyond the node, a junction when it does not (ROADS Q1)", "[layer][lane_profile][roads]") {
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
    SECTION("right angle: no overlap beyond the node, a junction although c(0) comes from the linked lane") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {0, -400}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto s = solve_with(g, 12);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        CHECK(n->junction);
        CHECK(n->node_target);
        CHECK(n->angle_junction);   // ROADS ruling P2': the plan flags it as well
        CHECK(s->cp.junctions == 1);
        CHECK(s->cp.intervals == 0);
        CHECK_FALSE(s->cp.fork_merge);
        CHECK(s->cp.fallback != ProfileFallback::Angle);
        for (const auto& w : s->cp.ways)   // a plain end: no rule-3 Hermite part on the branch
            if (w.way_id == 12)
                for (const auto& p : w.offset) CHECK(p.f.kind != KnotKind::Hermite);
    }
}

// ROADS ruling (c), 2026-11-23: two straight ways leaving one node always overlap for d < (hw_p + hw_s) / sin(theta), so the free
// opening rate |g_free(0)| / L_ov is about sin(theta). Above junction_open_rate (0.5, about 30 deg) the end is a junction, whether
// the branch lane is lane-linked (c(0) from the link) or a Begin lane (A2's held edge); below it a shared interval. Free geometry
// only: the result does not depend on any placed part.
TEST_CASE("J3 lane profile: an end is a junction when its free overlap opens faster than junction_open_rate (ROADS ruling c)", "[layer][lane_profile][roads]") {
    const double rate = builtin_lane_profile_rules_de().junction_open_rate;
    struct Case { const char* name; std::pair<int, int> end; int trunk_in, trunk_out; bool junction; };
    const Case cases[] = {
        {"40 deg, lane-linked branch", {306, -257}, 3, 2, true},
        {"40 deg, Begin lane (A2 holds the facing edge)", {306, -257}, 2, 2, true},
        {"47 deg, Begin lane (the 471484 shape)", {273, -293}, 2, 2, true},
        {"20 deg, lane-linked branch", {376, -137}, 3, 2, false},
        {"20 deg, Begin lane", {376, -137}, 2, 2, false},
    };
    for (const auto& c : cases) {
        DYNAMIC_SECTION(c.name) {
            const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, c.end}},
                {way(11, {1, 2}, oneway(c.trunk_in)), way(10, {2, 3}, oneway(c.trunk_out)), way(12, {2, 4}, oneway(1, "trunk_link"))});
            const auto s = solve_with(g, 12);
            REQUIRE(s);
            const auto* n = note_of(s->cp, 2, 12);
            REQUIRE(n);
            CHECK(n->g_free0 < 0);
            REQUIRE(n->open_m > 0);
            CHECK(n->open_rate == -n->g_free0 / n->open_m);
            CHECK(n->junction == c.junction);
            CHECK((n->open_rate > rate) == c.junction);
            if (c.junction) {
                // still overlapping at the first nose_step_m sample: the old Q1 sample criterion made this a shared stub
                CHECK(n->open_m > static_cast<double>(builtin_surface_plan_rules_de().nose_step_m));
                CHECK_FALSE(s->cp.fork_merge);
                CHECK(s->cp.intervals == 0);
            } else {
                CHECK(s->cp.intervals == 1);
                CHECK(s->cp.fork_merge);
            }
        }
    }
}

// ROADS ruling Q3b, 2026-11-23: rule 4 scales only authored ramps. The rule-3 data knots (the shared stretch, -g / cos per sample)
// are geometry: a branch way too short for its ramps keeps them at the same stations and values as the same branch on a long way.
// Ruling rule-2 I4 (option a): the protected stretch is the blocking one (block_m: g_free < 0 padded by 1 m), not the zero tail.
TEST_CASE("Q3b lane profile: a short way keeps the rule-3 blocking stretch at the long way's stations", "[layer][lane_profile][roads]") {
    const auto data_knots = [](const Solved& s) {
        std::vector<ProfileKnot> out;
        double data_m = -1;
        double scale = 1;
        for (const auto& w : s.cp.ways) {
            if (w.way_id != 12) continue;
            scale = std::min(w.scale_start, w.scale_end);
            for (const auto& p : w.offset) {
                if (p.rule != ProfileRule::Secondary || p.block_m < 0) continue;
                data_m = std::max(data_m, p.block_m);
                for (const auto& k : p.f.knots) if (k.s_m <= p.block_m + 1e-9) out.push_back(k);
            }
        }
        return std::make_tuple(out, data_m, scale);
    };
    // an 11.3 deg branch; short: the same branch ends 46 m out, just past its open interval (43.2 m). The d_p part's knots are zero
    // from 30 m on; before ruling rule-2 I4 that zero tail was data and its ramp-out (to 48.2 m) forced a factor < 1. Now the
    // blocking stretch ends at 28 m and the overlap part's ramp-out at 37.65 m: nothing to scale. The scaling case is R4b's second
    // half.
    const auto long_g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -80}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto short_g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {45, -9}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link"))});
    const auto sl = solve_with(long_g, 12);
    const auto ss = solve_with(short_g, 12);
    REQUIRE(sl);
    REQUIRE(ss);
    const auto [kl, dl, fl] = data_knots(*sl);
    const auto [ks, ds, fs] = data_knots(*ss);
    INFO("data stretch ends " << dl << " m (short " << ds << "); short factor " << fs << " knots " << kl.size() << "/" << ks.size());
    CHECK(fl == 1.0);
    CHECK(fs == 1.0);          // ruling rule-2 I4: the zero tail is free, the ramps fit
    REQUIRE(dl > 0);
    CHECK(std::abs(ds - dl) < 1e-9);   // the data stretch ends at the same (located) station
    REQUIRE(ks.size() == kl.size());
    for (std::size_t i = 0; i < ks.size(); ++i) {
        // the two references are fitted through different end nodes on the same line: equal up to rounding
        CHECK(std::abs(ks[i].s_m - kl[i].s_m) < 1e-9);
        CHECK(std::abs(ks[i].v_m - kl[i].v_m) < 1e-9);
        CHECK(std::abs(ks[i].d_m - kl[i].d_m) < 1e-9);   // same slope: dc/ds of the data stretch unchanged by the factor
    }
}

// ROADS ruling rule-2 I4 (2026-11-23, option a): a rule-3 data stretch blocks the other end's ramps only up to its blocking
// stretch. A way with a blocking run at each end and a free middle (zero knots over it) keeps the full 0.875 m Relax ramp; the
// sabotage - the whole data stretch blocks (the pre-ruling rule) - squeezes it to the residue.
TEST_CASE("R4b lane profile: the free runs of a rule-3 data stretch are open to the other end's ramps", "[layer][lane_profile][roads]") {
    const auto build = [](bool whole_blocks) {
        WayProfile w;
        w.way_id = 1;
        w.length_m = 81.0;
        ProfilePart relax;   // rule 2 at end 0: 0.875 m over 30 m
        relax.rule = ProfileRule::Relax; relax.end = 0;
        relax.f = monotone_hermite({{0.0, 0.875, 0.0}, {30.0, 0.0, 0.0}}, 0.0, 0.0);
        ProfilePart near0;   // rule 3 anchored at end 0: overlap over the first 8 m, zero knots to 75 m
        near0.rule = ProfileRule::Secondary; near0.end = 0; near0.data_m = 75.0; near0.block_m = 9.0;
        near0.f = monotone_hermite({{0.0, 0.6, 0.0}, {4.0, 0.3, 0.0}, {8.0, 0.0, 0.0}, {40.0, 0.0, 0.0}, {75.0, 0.0, 0.0}, {80.0, 0.0, 0.0}}, 0.0, 0.0);
        ProfilePart near1;   // rule 3 anchored at end 1: overlap over the last 30 m, zero knots back to 0.04 m
        near1.rule = ProfileRule::Secondary; near1.end = 1; near1.data_m = 0.04; near1.block_m = 50.0;
        near1.f = monotone_hermite({{0.04, 0.0, 0.0}, {21.0, 0.0, 0.0}, {51.0, 0.0, 0.0}, {66.0, 1.4, 0.0}, {81.0, 2.8, 0.0}}, 0.0, 0.0);
        if (whole_blocks) { near0.block_m = near0.data_m; near1.block_m = near1.data_m; }
        w.offset = {relax, near0, near1};
        return w;
    };
    auto w = build(false);
    const auto before = w;
    REQUIRE(apply_length_budget(w));
    CHECK(w.scale_start == 1.0);
    CHECK(w.offset == before.offset);                       // nothing moved: the Relax ramp keeps its 30 m
    CHECK(w.offset[0].f.knots.back().s_m == 30.0);
    auto sab = build(true);
    const bool ok = apply_length_budget(sab);
    CHECK((!ok || sab.offset[0].f.knots.back().s_m < 1.0));   // the sabotage: no room, or the ramp squeezed below 1 m

    // a way too short for the ramps: the Relax ramp is scaled into what the two blocking stretches leave (45 - 9 - 30 = 6 m for
    // 30 - 9 = 21 m beyond D0), every knot inside a blocking stretch keeps its station and value
    auto sh = build(false);
    sh.length_m = 45.0;
    for (auto& k : sh.offset[2].f.knots) k.s_m -= 36.0;   // the end-1 part moved with the way end (stations 0.04 - 36 < 0 clamp)
    for (auto& k : sh.offset[2].f.knots) k.s_m = std::max(k.s_m, 0.0);
    sh.offset[2].f.knots.erase(sh.offset[2].f.knots.begin());   // the two clamped zero knots collapse to one at 0
    sh.offset[2].data_m = 0.0; sh.offset[2].block_m = 15.0;
    sh.offset[1].data_m = 40.0;
    sh.offset[1].f.knots.resize(4);                       // 0, 4, 8, 40
    const auto sh0 = sh;
    REQUIRE(apply_length_budget(sh));
    CHECK(std::abs(sh.scale_start - 6.0 / 21.0) < 1e-12);
    CHECK(std::abs(sh.offset[0].f.knots.back().s_m - 15.0) < 1e-9);   // 9 + 21 * 6 / 21
    for (std::size_t q = 1; q < 3; ++q)
        for (std::size_t i = 0; i < sh.offset[q].f.knots.size(); ++i) {
            const auto& k0 = sh0.offset[q].f.knots[i];
            const double dist = q == 1 ? k0.s_m : 45.0 - k0.s_m;
            const double D = q == 1 ? 9.0 : 30.0;
            if (dist > D) continue;
            CHECK(sh.offset[q].f.knots[i].s_m == k0.s_m);
            CHECK(sh.offset[q].f.knots[i].v_m == k0.v_m);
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

TEST_CASE("G1 lane profile: two opposite Continues onto one Both band form one group (ROADS stop 3, option a)", "[layer][lane_profile][roads]") {
    // a two-way two-lane road (2 x 2750 mm) meets a service road (one Both band, 4000 mm) at a degree-two node
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(10, {1, 2}, {{"highway", "unclassified"}, {"lanes", "2"}}), way(11, {2, 3}, {{"highway", "service"}})});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const auto& r = s->cp.report;
    CAPTURE(r.margin[1], r.worst_way[1], s->cp.fallback);
    REQUIRE(r.measured[1]);
    CHECK(r.margin[1] >= 0.0);
    CHECK(r.split_sum_exact);
    // the group target: the Both band and the carriageway hull meet half way, 4.75 m; the two lanes share it in integer mm
    const WayProfile* svc = nullptr;
    const WayProfile* unc = nullptr;
    for (const auto& w : s->cp.ways) { if (w.way_id == 11) svc = &w; if (w.way_id == 10) unc = &w; }
    REQUIRE(svc);
    REQUIRE(unc);
    double both = 0;
    for (std::size_t b = 0; b < svc->free.bands.size(); ++b)
        if (svc->free.bands[b].width_mm == 4000) both += svc->band_width_m(b, 0.0);
    CHECK(std::abs(both - 4.75) < 1e-9);
    double lanes = 0;
    for (std::size_t b = 0; b < unc->free.bands.size(); ++b)
        if (unc->free.bands[b].width_mm == 2750) lanes += unc->band_width_m(b, unc->length_m);
    CHECK(std::abs(lanes - 4.75) < 1e-9);
}

TEST_CASE("G2 lane profile: a Join of two same-direction lanes into one comes out of the same group path", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}}, {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(1))});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const auto& r = s->cp.report;
    CAPTURE(r.margin[1], s->cp.fallback);
    REQUIRE(r.measured[1]);
    CHECK(r.margin[1] >= 0.0);
    CHECK(r.split_sum_exact);
}

TEST_CASE("B1 lane profile: a Both band continued in one travel direction only keeps its width at the node", "[layer][lane_profile][roads]") {
    // a two-way service road (one Both band) meets a one-way service road: R1 continues the Both band one way and begins it the
    // other way; the Begin starts a travel direction, not the band
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(10, {1, 2}, {{"highway", "service"}}), way(11, {2, 3}, {{"highway", "service"}, {"oneway", "yes"}})});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const auto& r = s->cp.report;
    CAPTURE(r.margin[1], r.worst_way[1], s->cp.fallback);
    REQUIRE(r.measured[1]);
    CHECK(r.margin[1] >= 0.0);
    for (const auto& w : s->cp.ways)
        if (w.way_id == 10)
            for (std::size_t b = 0; b < w.free.bands.size(); ++b)
                if (w.free.bands[b].width_mm == 4000) CHECK(w.band_width_m(b, w.length_m) > 3.0);
}

TEST_CASE("N1 lane profile: the overlap part's data stretch ends at the located d_last', so the nose lands on nose_gap_m (ROADS ruling d_last')", "[layer][lane_profile][roads]") {
    // a motorway_link leaving a two-lane motorway at about 16 deg (the 382037 shape: cos theta about 0.96)
    struct Case { const char* name; std::pair<int, int> end; };
    const Case cases[] = {{"16 deg", {400, -115}}, {"14 deg", {400, -100}}, {"18 deg", {400, -130}}, {"20 deg", {400, -146}}, {"12 deg", {400, -85}}, {"22 deg", {400, -162}}};
    for (const auto& c : cases) {
        DYNAMIC_SECTION(c.name) {
            const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, c.end}},
                {way(11, {1, 2}, oneway(2, "motorway")), way(10, {2, 3}, oneway(2, "motorway")), way(12, {2, 4}, oneway(1, "motorway_link"))});
            const auto s = solve_with(g, 12);
            REQUIRE(s);
            const auto* n = note_of(s->cp, 2, 12);
            REQUIRE(n);
            const ProfileLanding* ld = nullptr;
            for (const auto& l : s->cp.landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
            REQUIRE(ld);
            INFO("nose residual " << ld->nose_residual_m << " d_last " << n->d_last_coarse << " -> " << n->d_last_loc << " push "
                 << n->push_coarse << " -> " << n->push_loc << " L_ov " << n->open_m << " junction " << n->junction);
            CHECK_FALSE(n->junction);
            REQUIRE(ld->nose_valid);
            CHECK(std::abs(ld->nose_residual_m) <= 0.25);
            CHECK(n->d_last_loc >= n->d_last_coarse);
            CHECK(std::abs(n->push_loc) <= std::abs(n->push_coarse));
        }
    }
}

TEST_CASE("A3 lane profile: the abreast I1 check of a pair sharing a node starts at the pair's located L_ov (ROADS ruling abreast I1)", "[layer][lane_profile][roads]") {
    // a four-lane one-way link leaving a two-lane motorway at about 35 deg at a junction-classed fork (its open interval is closed),
    // so the closed-side abreast check sees the inner corner at the shared node. The free overlap from the node ends after L_ov;
    // the check starts there. Recorded sabotage (the abreast check from the node on, skip intervals cleared): fallback I1, margin
    // -0.079 at way 12 s 5 against way 10 s 4.
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {5, {90, 0}}, {3, {900, 0}}, {20, {20, -14}}, {4, {45, -20}}, {21, {70, -14}}, {6, {45, -150}}},
        {way(11, {1, 2}, oneway(2)), way(10, {2, 5}, oneway(2)), way(15, {5, 3}, oneway(2)), way(12, {2, 20, 4}, oneway(4, "trunk_link")),
         way(13, {4, 21, 5}, oneway(4, "trunk_link")), way(14, {4, 6}, {{"highway", "residential"}})});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    REQUIRE(n->junction);
    const auto& r = s->cp.report;
    CAPTURE(r.margin[0], r.worst_tag[0], r.worst_way[0], r.worst_s[0], r.i1_partner_way, s->cp.fallback);
    REQUIRE(r.measured[0]);
    CHECK(r.margin[0] >= 0.0);
    CHECK(s->cp.fallback != ProfileFallback::I1);
}


// ROADS rulings J1 / J1b (2026-11-23): L_ov is one number per pair of rule-3 CHAINS at the node - the largest crossing located on
// either chain's walk from it (a partner way ending is no crossing, only a chain ending ends the walk); every way on either chain
// skips its part of [0, L_ov] along its chain. The A3 fork with (a) the primary continuation cut to a 3 m stub at the node and
// (b) the link cut to a 5 m stub (integer metre nodes; the cases once named 3.34 m / 5.9 m, truncated by graph_of): the overlap carries on past the stub into the next way, which shares no node with the partner.
// Recorded sabotage (the walk stops at the way end: X's first leg, Y's first way): (a) I1 -5.337 at way 12 s 5 vs way 15 s 1;
// (b) I1 -3.717 at way 10 s 10 vs way 16 s 3. A3 (the long pair, no stub) passes either way.
TEST_CASE("J1 lane profile: a short stub at a junction-classed fork skips along the pair of chains (ROADS rulings J1, J1b)", "[layer][lane_profile][roads]") {
    struct Case { const char* name; RoadGraph g; };
    const std::vector<Case> cases{
        {"primary stub 3 m", graph_of({{1, {-400, 0}}, {2, {0, 0}}, {5, {3, 0}}, {3, {900, 0}}, {20, {20, -14}}, {4, {45, -20}},
                                          {21, {70, -14}}, {7, {90, 0}}, {6, {45, -150}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 5}, oneway(2)), way(15, {5, 7, 3}, oneway(2)), way(12, {2, 20, 4}, oneway(4, "trunk_link")),
             way(13, {4, 21, 7}, oneway(4, "trunk_link")), way(14, {4, 6}, {{"highway", "residential"}})})},
        {"secondary stub 5 m", graph_of({{1, {-400, 0}}, {2, {0, 0}}, {5, {90, 0}}, {3, {900, 0}}, {22, {4, -3}}, {20, {20, -14}},
                                            {4, {45, -20}}, {21, {70, -14}}, {6, {45, -150}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 5}, oneway(2)), way(15, {5, 3}, oneway(2)), way(12, {2, 22}, oneway(4, "trunk_link")),
             way(16, {22, 20, 4}, oneway(4, "trunk_link")), way(13, {4, 21, 5}, oneway(4, "trunk_link")), way(14, {4, 6}, {{"highway", "residential"}})})},
    };
    for (const auto& c : cases) {
        DYNAMIC_SECTION(c.name) {
            const auto s = solve_with(c.g, 12);
            REQUIRE(s);
            const auto* n = note_of(s->cp, 2, 12);
            REQUIRE(n);
            REQUIRE(n->junction);
            const auto& r = s->cp.report;
            INFO("I1 margin " << r.margin[0] << " tag " << r.worst_tag[0] << " way " << r.worst_way[0] << " s " << r.worst_s[0]
                 << " partner " << r.i1_partner_way << " s " << r.i1_partner_s << " fallback " << profile_fallback_name(s->cp.fallback));
            REQUIRE(r.measured[0]);
            CHECK(r.margin[0] >= 0.0);
            CHECK(s->cp.fallback != ProfileFallback::I1);
        }
    }
}

// ROADS ruling stale d_p, rewritten with ruling Z4 (2026-11-24). Rule 3 reads the primary's FROZEN edge (every part it carries when
// rule 3 reads it), so "the secondary follows its primary" now means: with the primary's rule-2 shift present at the read, the
// secondary holds its gap against the primary's SOLVED edge over the overlap stretch, and its d_p part is 0 (d_shift is 0 on the
// frozen reference). Sabotage (the raw reference, SA45's code): the d_p part carries the shift again, |v_dp| 5.296 m.
// The other half of the old ruling - a primary edge that changes AFTER the read (a late write, a second sweep) followed by d_p -
// is not asserted: under Z4 no d_p is built at all; a primary changed after the read is the interval-order cycle, which the sweeps
// re-read (V1), and a late write is counted (late_writes, 0 here). A fixture for it would have to fake a d_p that no code path makes.
TEST_CASE("O1 lane profile: a secondary holds its gap against its primary's solved edge (ROADS rulings stale d_p, Z4)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {60, -8}}, {4, {400, -80}}, {6, {600, 51}}, {7, {-140, -30}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link")),
         way(8, {7, 3}, oneway(3)), way(9, {3, 6}, oneway(5))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    solver.set_trace(true);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    CHECK_FALSE(cp->order_cycle);
    CHECK(cp->late_writes == 0);
    // 10 is the secondary at node 3 and its Relax ramp at node 2 is squeezed by rule 4 before 12 reads it (the order of the old ruling)
    const auto* n3 = note_of(*cp, 3, 10);
    REQUIRE(n3);
    CHECK_FALSE(n3->junction);
    double scale = 1;
    for (const auto& w : cp->ways) if (w.way_id == 10) scale = w.scale_start;
    CHECK(scale < 0.9);
    const ProfileLanding* ld = nullptr;
    for (const auto& l : cp->landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
    REQUIRE(ld);
    // the premise: the primary 10 carries its rule-2 shift at the node when the interval reads it
    const auto shift_at = [&](double st) {
        double v = 0;
        for (const auto& w : cp->ways)
            if (w.way_id == 10)
                for (const auto& q : w.offset)
                    if (q.rule == ProfileRule::Relax && !q.f.knots.empty() && q.f.knots.front().s_m <= st && st <= q.f.knots.back().s_m)
                        v = std::max(v, std::abs(q.f.at(st)));
        return v;
    };
    CHECK(shift_at(0.0) > 0.5);
    const double tol = builtin_lane_profile_rules_de().shared_fit_tol_mm / 1000.0;
    double worst_gap = 0, worst_dp = 0;
    int n = 0;
    for (const auto& t : ld->trace) {
        // the 1 m samples over the first 50 m of the chain (way 10, before the step into 9 at its end)
        if (!t.valid || t.parts < 2 || std::fmod(t.dd, 1.0) != 0.0 || t.dd > 50.0) continue;
        worst_dp = std::max(worst_dp, std::abs(t.v[1]));
        if (t.g_free < 0) worst_gap = std::max(worst_gap, std::abs(t.g_solved));   // overlapping on free geometry: held at the gap
        else worst_gap = std::max(worst_gap, std::max(0.0, -t.g_solved));          // open: never overlapping
        ++n;
    }
    INFO("samples " << n << ", worst |g_solved| " << worst_gap << " m, worst |v_dp| " << worst_dp << " m, primary shift at the node " << shift_at(0.0));
    CHECK(n >= 35);   // the trace ends at the free opening, dd 37 on the frozen reference (38 samples; 40+ under Z2)
    CHECK(worst_gap <= tol + 1e-9);
    CHECK(worst_dp <= 1e-9);
}

// ROADS ruling item 3 (2026-11-23): a data stretch blocks only offset parts. The branch 12 of the fork at node 2 is one lane over
// a short way and splits into two lanes at node 5 (way 13); rule 2 widens 12's end at node 5 over its relax. The fork's data
// stretch covers all of 12. Rule 3 reads that widening in g_cur; rule 4 must not squeeze it afterwards, or the secondary is placed
// for a lane 1.75 m wider than the one built and its solved facing edge steps at node 5 (the 527510 shape). Sabotage (rule 4
// ignoring ProfilePart::read): 12's ramp squeezed to 0.24 m, late_width_writes > 0, step 0.844 m (g_solved +0.863 -> +0.018).
// Deviation from the ruling's bound: the step is held to 2 x shared_fit_tol, not shared_fit_tol. Each way's data stretch is a
// Hermite held to the fit tolerance of the same target, so the two sides can differ by twice it; measured 0.026 m (g_solved
// -0.0065 on 12, +0.0178 on 13, each within shared_fit_tol of the touching edge).
// X3ts frame (ROADS ruling 2026-11-25): node 6 moved from (400, -70) to (400, -42). On the old geometry the frame's hard 0.5 m
// corridor makes 13's join-headed clothoid leave the corridor, 13 takes the rounded fallback (its chord heading) and the frame
// broke by 0.0774 rad at node 5 before the fallback honoured join headings; that geometry is S1k.
// With 13 nearly in line with 12's end heading it stays a clothoid and S1's asserts hold unchanged: step 0.0232 m, |g_solved| 0.0055 on 12,
// 0.0165 on 13.
TEST_CASE("S1 lane profile: a secondary's width ramp read by rule 3 is not squeezed by its own data stretch (ROADS item 3)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {5, {52, -5}}, {6, {400, -42}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
         way(13, {5, 6}, oneway(2, "trunk_link"))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    solver.set_trace(true);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    CHECK(cp->late_writes == 0);
    CHECK(cp->late_width_writes == 0);
    const auto* n2 = note_of(*cp, 2, 12);
    REQUIRE(n2);
    CHECK_FALSE(n2->junction);
    // the premise: 12 carries a width ramp at node 5 that rule 3 read, kept at its rule-2 length
    double ramp_len = 0;
    bool read = false;
    for (const auto& w : cp->ways)
        if (w.way_id == 12)
            for (const auto& band : w.width)
                for (const auto& q : band)
                    if (q.node_id == 5 && q.f.knots.size() >= 2) {
                        read = read || q.read;
                        ramp_len = std::max(ramp_len, q.f.knots.back().s_m - q.f.knots.front().s_m);
                    }
    const ProfileLanding* ld = nullptr;
    for (const auto& l : cp->landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
    REQUIRE(ld);
    // the join: the sample where the chain station resets (12 -> 13); the jump against the linear extrapolation of the two before
    const double tol = builtin_lane_profile_rules_de().shared_fit_tol_mm / 1000.0;
    double jump = -1, at = -1, before = 0, after = 0;
    const auto& t = ld->trace;
    for (std::size_t i = 2; i < t.size(); ++i) {
        if (!t[i].valid || !t[i - 1].valid || !t[i - 2].valid) continue;
        if (std::abs((t[i].s - t[i - 1].s) - (t[i].dd - t[i - 1].dd)) < 1e-6) continue;   // same way
        jump = std::abs(t[i].g_solved - (2 * t[i - 1].g_solved - t[i - 2].g_solved));
        at = t[i].dd;
        before = t[i - 1].g_solved;
        after = t[i].g_solved;
        break;
    }
    INFO("width ramp at node 5 on 12: " << ramp_len << " m, read " << read << "; join at dd " << at << ", step " << jump
         << " m (g_solved " << before << " -> " << after << ")"
         << " m; late_offset_writes " << cp->late_offset_writes);
    CHECK(read);
    CHECK(ramp_len >= 20.0);
    REQUIRE(jump >= 0);
    CHECK(jump <= 2 * tol + 1e-9);
    CHECK(std::abs(before) <= tol + 1e-9);
    CHECK(std::abs(after) <= tol + 1e-9);
}

// S1k, S1's old geometry (node 6 at (400, -70)), ROADS ruling 2026-11-25 "rounded fallback honours join headings", item (a). Way 13
// (node 5 -> 6, 354 m) cannot keep the join heading at node 5 inside the frame's 0.5 m corridor to OSM as one clothoid fit, so it
// takes the rounded fallback; that fallback now starts with an entry transition (a clothoid from node 5 on the join heading onto
// the end segment, 10.59 m) instead of its chord heading (atan2(-65, 348), a 0.0774 rad break before). Asserted: heading continuous
// at node 5 (<= 1e-6 rad, no join_heading_breaks), the frame inside the corridor, step <= 2 x shared_fit_tol, |g_solved| on 13
// <= shared_fit_tol. Measured: step 0.0253 m, g_solved -0.0273 on 12 -> -0.0067 on 13. 12's side exceeds shared_fit_tol, see FR2J
// one-sided row (census), so no bound on 12. Sabotage (the fallback ignores the join heading): the break returns.
TEST_CASE("S1k lane profile: a rounded-fallback way keeps the frame heading at a plain way-end join", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {5, {52, -5}}, {6, {400, -70}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
         way(13, {5, 6}, oneway(2, "trunk_link"))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto frame = lane_profile_fit_limits(builtin_road_rules_de(), builtin_lane_profile_rules_de());
    const auto f12 = b->fit(12, frame), f13 = b->fit(13, frame);
    REQUIRE(f12); REQUIRE(f13);
    const auto e12 = f12->at(f12->length_m), s13 = f13->at(0.0);
    REQUIRE(e12); REQUIRE(s13);
    CHECK(std::hypot(e12->x - s13->x, e12->y - s13->y) <= 1e-3);   // position continuous at node 5
    CHECK(f12->join_heading_breaks == 0);
    CHECK(f13->join_heading_breaks == 0);
    const double brk = std::abs(std::remainder(e12->heading - s13->heading, 2 * 3.14159265358979323846));
    CHECK(brk <= 1e-6);   // heading continuous at node 5
    double corridor = 0;   // 13's frame to its raw OSM segment (52, -5) -> (400, -70)
    for (double s = 0; s <= f13->length_m; s += 0.5) {
        const auto p = f13->at(std::min(s, f13->length_m));
        REQUIRE(p);
        const double dx = 348, dy = -65, u = std::clamp(((p->x - 52) * dx + (p->y + 5) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
        corridor = std::max(corridor, std::hypot(p->x - 52 - u * dx, p->y + 5 - u * dy));
    }
    CHECK(corridor <= frame.hard_corridor_m + 1e-9);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    solver.set_trace(true);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    const ProfileLanding* ld = nullptr;
    for (const auto& l : cp->landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
    REQUIRE(ld);
    const double tol = builtin_lane_profile_rules_de().shared_fit_tol_mm / 1000.0;
    double jump = -1, before = 0, after = 0;
    const auto& t = ld->trace;
    for (std::size_t i = 2; i < t.size(); ++i) {   // the join sample, as in S1
        if (!t[i].valid || !t[i - 1].valid || !t[i - 2].valid) continue;
        if (std::abs((t[i].s - t[i - 1].s) - (t[i].dd - t[i - 1].dd)) < 1e-6) continue;
        jump = std::abs(t[i].g_solved - (2 * t[i - 1].g_solved - t[i - 2].g_solved));
        before = t[i - 1].g_solved;
        after = t[i].g_solved;
        break;
    }
    INFO("heading break " << brk << " rad; corridor " << corridor << " m; step " << jump << " m (g_solved " << before << " -> " << after << ")");
    REQUIRE(jump >= 0);
    CHECK(jump <= 2 * tol + 1e-9);
    CHECK(std::abs(after) <= tol + 1e-9);
}

TEST_CASE("J2b lane profile: a part's live support is its knot span, widened to the way end on a side holding a value (ROADS ruling J2b)", "[layer][lane_profile][roads]") {
    const auto part = [](std::vector<std::pair<double, double>> sv) {
        ProfilePart p;
        for (const auto& [s, v] : sv) p.f.knots.push_back({s, v, 0});
        return p;
    };
    double lo = -1, hi = -1;
    CHECK_FALSE(profile_part_support(part({{0, 0}, {30, 0}}), 100, lo, hi));        // all zero: not live
    REQUIRE(profile_part_support(part({{10, 0}, {40, 1.5}, {60, 0}}), 100, lo, hi));  // inner bump: the knot span
    CHECK(lo == 10);
    CHECK(hi == 60);
    REQUIRE(profile_part_support(part({{0, 2}, {25, 0}}), 100, lo, hi));              // a ramp-out from station 0
    CHECK(lo == 0);
    CHECK(hi == 25);
    REQUIRE(profile_part_support(part({{70, 0}, {90, -1}}), 100, lo, hi));            // holds a value at its far end: to the way end
    CHECK(lo == 70);
    CHECK(hi == 100);
    REQUIRE(profile_part_support(part({{-5, 0}, {120, 0.4}}), 100, lo, hi));          // stations clamped to the way
    CHECK(lo == 0);
    CHECK(hi == 100);
}

TEST_CASE("J2b lane profile: a partition without conflicts solves each component once, unchanged (ROADS ruling J2b)", "[layer][lane_profile][roads]") {
    // a fork (trunk_link off a 3 -> 2 trunk) and, L m on, a merge (trunk_link onto a 2 -> 3 trunk): one plan component per junction
    // area plus the two link tails; the parts on the shared trunk way stay within each component's claim
    for (const int L : {30, 100, 250}) {
        DYNAMIC_SECTION("L " << L) {
            const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {5, {L, 0}}, {3, {L + 900, 0}}, {20, {20, -14}}, {4, {45, -40}}, {6, {45, -150}},
                                     {30, {L - 20, -14}}, {31, {L - 45, -40}}, {32, {L - 45, -150}}},
                {way(11, {1, 2}, oneway(3)), way(10, {2, 5}, oneway(2)), way(15, {5, 3}, oneway(3)), way(12, {2, 20, 4}, oneway(1, "trunk_link")),
                 way(14, {4, 6}, oneway(1, "trunk_link")), way(16, {31, 30, 5}, oneway(1, "trunk_link")), way(17, {32, 31}, oneway(1, "trunk_link"))});
            const auto b = RoadReferenceBuilder::make(g);
            REQUIRE(b);
            const auto sr = builtin_surface_plan_rules_de();
            const auto lr = builtin_lane_profile_rules_de();
            const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr);
            const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), sr, lr, plan);
            const auto mp = solve_components(solver, plan, sr, lr);
            CHECK(mp.rounds == 0);
            CHECK(mp.unresolved == 0);
            CHECK(mp.parts_overlap_across_components == 0);
            REQUIRE(mp.components.size() == plan.components.size());
            REQUIRE(mp.profiles.size() == plan.components.size());
            for (std::size_t i = 0; i < plan.components.size(); ++i) {
                INFO("component " << i);
                CHECK(mp.components[i].ways == plan.components[i].ways);
                CHECK(mp.merge_round[i] == 0);
                const auto one = solver.solve(i);
                CHECK(mp.profiles[i].fallback == one.fallback);
                CHECK(mp.profiles[i].ways == one.ways);
            }
            if (L == 100) {   // the shared trunk way 10 holds live parts of two components, apart
                std::size_t holders = 0;
                for (const auto& p : mp.profiles)
                    for (const auto& w : p.ways)
                        if (w.way_id == 10) {
                            double lo = 0, hi = 0;
                            bool live = false;
                            for (const auto& part : w.offset) live = live || profile_part_support(part, w.length_m, lo, hi);
                            for (const auto& band : w.width) for (const auto& part : band) live = live || profile_part_support(part, w.length_m, lo, hi);
                            if (live) ++holders;
                        }
                CHECK(holders == 2);
            }
        }
    }
}


// ROADS ruling K3 (2026-11-23): the J2b merge step on hand-made part intervals (merge_components, no solver). A component's profile
// carries one offset part per (way, [lo, hi]) with a nonzero value inside, zero at both knots' ends (support = the knot span); the
// re-solve returns the merged component's ways without parts. Sabotage (a value test: two components conflict when both hold a nonzero
// part on the same way, whatever the stations): "touching" merges.
TEST_CASE("K3 lane profile: the merge step merges components whose live part intervals overlap on one way (ROADS ruling K3)", "[layer][lane_profile][roads]") {
    using Iv = std::tuple<std::int64_t, double, double>;   // way, lo, hi
    struct Comp { std::int64_t id; std::vector<std::int64_t> ways; std::vector<Iv> parts; };
    const auto make = [](const std::vector<Comp>& cs, std::vector<SurfaceComponent>& comps, std::vector<ComponentProfile>& profs) {
        for (const auto& c : cs) {
            SurfaceComponent sc;
            sc.id = c.id;
            sc.ways = c.ways;
            sc.nodes = {c.id};
            sc.min_x = 0; sc.min_y = 0; sc.max_x = 10; sc.max_y = 10;
            sc.extent_m = std::sqrt(200.0);
            comps.push_back(sc);
            ComponentProfile cp;
            for (const auto w : c.ways) {
                WayProfile wp;
                wp.way_id = w;
                wp.length_m = 100;
                for (const auto& [pw, lo, hi] : c.parts)
                    if (pw == w) {
                        ProfilePart p;
                        p.f.knots = {{lo, 0, 0}, {(lo + hi) / 2, 1.5, 0}, {hi, 0, 0}};
                        wp.offset.push_back(p);
                    }
                cp.ways.push_back(wp);
            }
            profs.push_back(cp);
        }
    };
    std::size_t resolves = 0;
    const auto resolve = [&](const SurfaceComponent& mc) {
        ++resolves;
        ComponentProfile cp;
        for (const auto w : mc.ways) { WayProfile wp; wp.way_id = w; wp.length_m = 100; cp.ways.push_back(wp); }
        return cp;
    };
    const auto sr = builtin_surface_plan_rules_de();
    const auto lr = builtin_lane_profile_rules_de();
    REQUIRE(lr.max_merge_rounds >= 1);
    const auto run = [&](const std::vector<Comp>& cs, const LaneProfileRules& rules) {
        std::vector<SurfaceComponent> comps;
        std::vector<ComponentProfile> profs;
        make(cs, comps, profs);
        resolves = 0;
        return merge_components(comps, profs, resolve, sr, rules);
    };
    SECTION("overlapping intervals on one way: one merged component after round 1") {
        const auto mp = run({{20, {1, 2}, {{1, 0, 30}}}, {10, {1, 3}, {{1, 25, 60}}}}, lr);
        CHECK(mp.rounds == 1);
        REQUIRE(mp.components.size() == 1);
        CHECK(mp.components[0].id == 10);
        CHECK(mp.components[0].ways == std::vector<std::int64_t>{1, 2, 3});
        CHECK(mp.components[0].nodes == std::vector<std::int64_t>{10, 20});
        CHECK(mp.merge_round[0] == 1);
        CHECK(mp.merged_per_round == std::vector<std::size_t>{2});
        CHECK(mp.unresolved == 0);
        CHECK(mp.parts_overlap_across_components == 0);
        CHECK(resolves == 1);
    }
    SECTION("touching, not overlapping: no merge") {
        const auto mp = run({{10, {1, 2}, {{1, 0, 30}}}, {20, {1, 3}, {{1, 30, 60}}}}, lr);
        CHECK(mp.rounds == 0);
        CHECK(mp.components.size() == 2);
        CHECK(mp.parts_overlap_across_components == 0);
        CHECK(resolves == 0);
    }
    SECTION("a chain A-B on way 1, B-C on way 2: one component in one round") {
        const auto mp = run({{30, {1, 4}, {{1, 0, 30}}}, {10, {1, 2}, {{1, 20, 50}, {2, 60, 90}}}, {20, {2, 5}, {{2, 80, 100}}},
                             {40, {6}, {{6, 0, 50}}}}, lr);
        CHECK(mp.rounds == 1);
        REQUIRE(mp.components.size() == 2);
        CHECK(mp.components[0].id == 10);
        CHECK(mp.components[0].ways == std::vector<std::int64_t>{1, 2, 4, 5});
        CHECK(mp.merge_round == std::vector<std::int32_t>{1, 0});
        CHECK(mp.components[1].id == 40);
        CHECK(resolves == 1);
    }
    SECTION("cap exceeded: every conflicting component takes the fallback plan") {
        auto capped = lr;
        capped.max_merge_rounds = 0;
        const auto mp = run({{10, {1, 2}, {{1, 0, 30}}}, {20, {1, 3}, {{1, 25, 60}}}, {40, {6}, {{6, 0, 50}}}}, capped);
        CHECK(mp.rounds == 0);
        CHECK(mp.unresolved == 2);
        REQUIRE(mp.profiles.size() == 3);
        CHECK(mp.profiles[0].fallback == ProfileFallback::Plan);
        CHECK(mp.profiles[1].fallback == ProfileFallback::Plan);
        CHECK(mp.profiles[2].fallback == ProfileFallback::None);
        CHECK(mp.profiles[0].plan_source == PlanFallbackSource::MergeCap);   // R6 list: the plan fallback names its source
        CHECK(mp.profiles[1].plan_source == PlanFallbackSource::MergeCap);
        CHECK(mp.profiles[2].plan_source == PlanFallbackSource::None);
        CHECK(std::string(plan_fallback_source_name(PlanFallbackSource::MergeCap)) == "merge_cap");
        CHECK(mp.parts_overlap_across_components == 0);   // a fallback component's parts are never served
        CHECK(resolves == 0);
    }
}

// ROADS ruling K1 (2026-11-23): I4 (i) reads a hard limit per class group, separate from the design rate the parts are built at. A
// single Relax ramp (trunk 3 -> 2 lanes, then 2 lanes on) on an L m way: rule 4 scales it into the way (f = L / 30, slope / f). Rules
// built in code (the shipped ones cannot separate the two cases here: this half-lane ramp is built at 0.058 m/m): design rate 0.06,
// trunk hard limit 0.09. Sabotage (I4 (i) against max_shift_per_m, the design rate): the f 0.8 case falls back I4.
TEST_CASE("K1 lane profile: a compressed ramp fails I4 only above the class group's hard limit (ROADS ruling K1)", "[layer][lane_profile][roads]") {
    auto lr = builtin_lane_profile_rules_de();
    lr.max_shift_per_m = 0.06;
    lr.shift_max_groups = {{{"motorway", "trunk"}, 0.09}};
    lr.shift_max_default_m_per_m = 0.5;
    CHECK(lr.shift_max_m_per_m("trunk") == 0.09);
    CHECK(lr.shift_max_m_per_m("trunk_link") == 0.5);
    struct Case { int L; double f; bool pass; };
    for (const Case c : {Case{24, 0.8, true}, Case{12, 0.4, false}}) {
        DYNAMIC_SECTION("f " << c.f) {
            // node 5 has a side road (degree 3), so the ramp ends there (S3) and is not continued onto way 15 (ruling Y2b)
            const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {5, {c.L, 0}}, {3, {c.L + 400, 0}}, {6, {c.L, -300}}},
                {way(11, {1, 2}, oneway(3)), way(10, {2, 5}, oneway(2)), way(15, {5, 3}, oneway(2)),
                 way(16, {5, 6}, {{"highway", "residential"}, {"lanes", "2"}})});
            const auto b = RoadReferenceBuilder::make(g);
            REQUIRE(b);
            const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
            const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), lr, plan);
            REQUIRE(plan.components.size() == 1);
            const auto cp = solver.solve(0);
            const WayProfile* w = nullptr;
            for (const auto& x : cp.ways) if (x.way_id == 10) w = &x;
            REQUIRE(w);
            const double slope = 0.09 - cp.report.margin[3];
            INFO("fallback " << profile_fallback_name(cp.fallback) << " scale " << w->scale_start << " slope " << slope);
            CHECK(std::abs(w->scale_start - c.f) < 1e-9);
            CHECK(cp.report.worst_way[3] == 10);
            CHECK(slope > lr.max_shift_per_m);   // compressed past the design rate in both cases
            CHECK(cp.fallback == (c.pass ? ProfileFallback::None : ProfileFallback::I4));
        }
    }
}

// ROADS ruling L2 (2026-11-23): I4 (ii) per sample pair is bounded by max(max_shift_per_m, the free gap's own rate over the pair).
// Where the free gap itself closes faster than the limit the fallback would serve that same geometry, so a solve that keeps the
// free rate passes; a solve that adds rate on top of it fails, and where free is under the limit the limit holds. Sabotage (bound
// max_shift_per_m only): the steep-free neutral pair fails.
TEST_CASE("L2 lane profile: I4 (ii) bounds a pair by max(limit, free rate) (ROADS ruling L2)", "[layer][lane_profile][roads]") {
    const double lim = 0.167;
    // steep free pair: free gap -2.0 -> -1.5 over 1 m (0.5/m)
    CHECK(std::abs(i4_pair_margin(lim, -2.0, -0.2, -1.5, 0.3, 1.0) - (0.0)) < 1e-12);    // neutral solve: shifted by a constant
    CHECK(i4_pair_margin(lim, -2.0, -0.2, -1.5, 0.1, 1.0) > 0.0);                            // solve lowers the rate (0.3/m)
    CHECK(std::abs(i4_pair_margin(lim, -2.0, -0.2, -1.5, 0.4, 1.0) - (-0.1)) < 1e-12);                  // solve adds 0.1/m on top of free
    // free under the limit (0.1/m): the limit holds
    CHECK(std::abs(i4_pair_margin(lim, -2.0, -0.2, -1.9, -0.05, 1.0) - (lim - 0.15)) < 1e-12);
    CHECK(std::abs(i4_pair_margin(lim, -2.0, -0.2, -1.9, 0.0, 1.0) - (lim - 0.2)) < 1e-12);            // 0.2/m > 0.167 fails
    CHECK(i4_pair_margin(lim, -2.0, -0.2, -1.9, 0.0, 1.0) < 0.0);
    // the pair length scales both rates alike
    CHECK(std::abs(i4_pair_margin(lim, -2.0, -0.2, -1.0, 0.8, 2.0) - (0.0)) < 1e-12);
}

TEST_CASE("M2 lane profile: I5's upper bound widens by nose_gap_excess_max_m at the nose and one step before it (ROADS ruling M2)", "[layer][lane_profile][roads]") {
    const SurfacePlanRules& sr = builtin_surface_plan_rules_de();
    REQUIRE(sr.nose_gap_m == 3.0);
    REQUIRE(sr.nose_step_m == 5);
    REQUIRE(sr.nose_gap_excess_max_m == 1.5);
    const double tol = builtin_lane_profile_rules_de().overlap_tol_mm / 1000.0;   // the overlap tolerance I5 uses
    REQUIRE(tol == 0.25);
    const double open = 76.42;    // a located nose between two nose_step_m samples
    const auto margin = [&](double g, double dd, bool reached = true) { return i5_station_margin(sr, tol, g, dd, open, reached); };
    // at the nose: +1.0 m passes, +2.0 m falls back, an overlap beyond the tolerance (g = -0.3 m) falls back (lower side unchanged)
    CHECK(margin(sr.nose_gap_m + 1.0, open) > 0.0);
    CHECK(std::abs(margin(sr.nose_gap_m + 1.0, open) - 0.5) < 1e-12);
    CHECK(margin(sr.nose_gap_m + 2.0, open) < 0.0);
    CHECK(margin(-0.3, open) < 0.0);
    CHECK(std::abs(margin(-0.3, open) - (-0.05)) < 1e-12);
    // before the nose: +1.0 m at 3 m before passes (within one step), at 10 m before falls back (nose_gap_m + tol as before M2)
    CHECK(margin(sr.nose_gap_m + 1.0, open - 3.0) > 0.0);
    CHECK(margin(sr.nose_gap_m + 1.0, open - 10.0) < 0.0);
    CHECK(std::abs(margin(sr.nose_gap_m + 0.1, open - 10.0) - 0.15) < 1e-12);
    // no reached nose: the old bound everywhere
    CHECK(margin(sr.nose_gap_m + 1.0, open, false) < 0.0);
    // an ordinary station: the lower side is the overlap tolerance
    CHECK(std::abs(margin(0.0, 10.0) - tol) < 1e-12);
}

TEST_CASE("P1 lane profile: a junction interval with a steep overlapping sample after the node takes no angle fallback (ROADS ruling P1)", "[layer][lane_profile][roads]") {
    // An arm leaving at 45 deg (cos_node above shared_min_cos, so the plan does not flag it - ROADS ruling P2') that bends steep
    // 5.7 m from the node: its free overlap opens fast (a junction), and a sample after the node still overlaps the wide trunk at
    // cos < shared_min_cos
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {4, -4}}, {4, {44, -400}}},
        {way(11, {1, 2}, oneway(6)), way(10, {2, 3}, oneway(5)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    INFO("open_m " << n->open_m << " min_cos " << n->min_cos << " g_free0 " << n->g_free0);
    CHECK(n->junction);
    CHECK(n->cos_node >= builtin_surface_plan_rules_de().shared_min_cos);  // the node sample passes: not flagged by the plan
    CHECK(n->open_junction);
    CHECK_FALSE(n->angle_junction);
    CHECK(n->min_cos < builtin_surface_plan_rules_de().shared_min_cos);   // the steep overlapping sample exists
    CHECK_FALSE(n->angle);
    CHECK(s->cp.fallback != ProfileFallback::Angle);
    CHECK(s->cp.intervals == 0);
}

TEST_CASE("P4a lane profile: an I2 joint is bounded by max(ctol, its free step) (ROADS ruling P4a)", "[layer][lane_profile][roads]") {
    const double ctol = 0.01;
    CHECK(i2_joint_margin(ctol, 0.0, 0.0) == ctol);                          // no step anywhere
    CHECK(i2_joint_margin(ctol, 0.0, 0.02) < 0.0);                           // the solve makes a step where free has none
    CHECK(std::abs(i2_joint_margin(ctol, 0.5, 0.5)) < 1e-12);                // a free 0.5 m step, neutral solve: passes
    CHECK(i2_joint_margin(ctol, 0.5, 0.5) >= 0.0);
    CHECK(i2_joint_margin(ctol, 0.5, 0.3) > 0.0);                            // the solve reduces the free step
    CHECK(std::abs(i2_joint_margin(ctol, 0.5, 0.8) - (-0.3)) < 1e-12);       // the solve adds 0.3 m: fails
}

TEST_CASE("V2 lane profile: an I1 pair off every shared interval is bounded by max(overlap_tol, its free overlap) (ROADS ruling V2)", "[layer][lane_profile][roads]") {
    const double otol = 0.05;
    CHECK(i1_pair_margin(otol, 0.0, 0.0, false) == otol);                         // no overlap anywhere
    CHECK(i1_pair_margin(otol, -2.0, 0.4, false) < 0.0);                          // the solve creates an overlap free has not
    CHECK(std::abs(i1_pair_margin(otol, 0.95, 0.95, false)) < 1e-12);             // a free 0.95 m overlap, neutral solve: passes
    CHECK(i1_pair_margin(otol, 0.95, 0.95, false) >= 0.0);
    CHECK(i1_pair_margin(otol, 0.95, 0.5, false) > 0.0);                          // the solve reduces the free overlap
    CHECK(std::abs(i1_pair_margin(otol, 0.95, 1.25, false) - (-0.3)) < 1e-12);    // the solve adds 0.3 m: fails
    // a pair on the chains of a live shared interval stays strict (ROADS: the strict path stays strict)
    CHECK(std::abs(i1_pair_margin(otol, 2.3, 2.3, true) - (otol - 2.3)) < 1e-12);
    CHECK(i1_pair_margin(otol, 2.3, 2.3, true) < 0.0);
}

TEST_CASE("X2 lane profile: a chain pair is on a shared interval only at stations inside the interval's reach (ROADS ruling X2)", "[layer][lane_profile][roads]") {
    // A chain pair of a live interval whose last part (ramp-out included) ends 30 m from the node. The same free = solved
    // overlap of 0.6 m at 40 m (beyond the reach: the V2 bound max(otol, free) applies) passes, at 20 m (inside: strict) fails.
    const double otol = 0.05, reach = 30.0, ov = 0.6;
    const auto margin_at = [&](double dist) {
        const bool shared = i1_station_in_reach(dist, reach) && i1_station_in_reach(dist, reach);
        return i1_pair_margin(otol, ov, ov, shared);
    };
    CHECK(margin_at(40.0) >= 0.0);
    CHECK(margin_at(20.0) < 0.0);
    CHECK(std::abs(margin_at(20.0) - (otol - ov)) < 1e-12);
    CHECK(i1_station_in_reach(30.0, reach));                // the end of the ramp-out is still in reach
    CHECK(!i1_station_in_reach(30.001, reach));
    CHECK(!(i1_station_in_reach(40.0, reach) && i1_station_in_reach(5.0, reach)));   // one station out: not a shared pair
}

TEST_CASE("Y0' lane profile: split_sum_exact compares share()'s integer mm, not the frame-scaled widths (ROADS ruling Y0')", "[layer][lane_profile][roads]") {
    // a 4650 mm single shared 2086 + 2564 mm; the 2086 mm lane is a Q-b secondary end (cos(theta(0)) 0.962), realized 2.086 / 0.962 wide
    const double cos0 = 0.962;
    const std::vector<double> k = {cos0, 1.0};
    const std::vector<double> w = {2.086 / cos0, 2.564};
    CHECK(i2_split_sum_exact(4650, w, k));                                   // the shares are exact
    const std::vector<double> off = {2.085 / cos0, 2.564};
    CHECK(!i2_split_sum_exact(4650, off, k));                                // unscaled shares 1 mm short: fails
    const std::vector<double> one = {1.0, 1.0};
    CHECK(!i2_split_sum_exact(4650, w, one));                                // the realized widths themselves do not sum to the single
    CHECK(i2_split_sum_exact(4650, std::vector<double>{2.086, 2.564}, one)); // an unscaled pair
}

// ROADS ruling Y2b (2026-11-23): an offset ramp that reaches beyond its way's far end continues across a plain degree-2 joint onto
// the next way of the component instead of being squeezed by rule 4. Way 11 (13 m) gets rule 2's middle_of:1 ramp at node 2; node 3
// joins it plainly to way 10 (same two lanes, no group). The ramp keeps its design length: way 11 is not compressed, way 10 carries
// the rest of the node-2 ramp, and the offset is continuous across node 3.
TEST_CASE("Y2b lane profile: an offset ramp continues across a plain degree-2 joint (ROADS ruling Y2b)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {3, {0, 0}}, {2, {13, 0}}, {4, {213, 0}}},
        {way(10, {1, 3}, oneway(2)), way(11, {3, 2}, oneway(2)),
         way(12, {2, 4}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "2"}, {"placement", "middle_of:1"}})});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const WayProfile* w10 = nullptr;
    const WayProfile* w11 = nullptr;
    for (const auto& x : s->cp.ways) { if (x.way_id == 10) w10 = &x; if (x.way_id == 11) w11 = &x; }
    REQUIRE(w10);
    REQUIRE(w11);
    double on10 = 0;
    for (const auto& p : w10->offset) if (p.node_id == 2) on10 = std::max(on10, std::abs(p.f.at(w10->length_m)));
    const double v11 = w11->offset_m(0.0), v10 = w10->offset_m(w10->length_m), mid11 = w11->offset_m(6.5);
    CAPTURE(w11->scale_start, w11->scale_end, on10, v10, v11, mid11, profile_fallback_name(s->cp.fallback));
    CHECK(std::abs(w11->offset_m(w11->length_m)) > 0.1);   // the ramp's value at node 2
    CHECK(w11->scale_start == 1.0);                         // not squeezed into the 13 m way
    CHECK(w11->scale_end == 1.0);
    CHECK(on10 > 0.01);                                     // the rest of the ramp lies on way 10
    CHECK(std::abs(v10 - v11) < 1e-9);                      // continuous across the joint
}

TEST_CASE("P2' lane profile: an interval the plan flagged by its node angle is a junction - nothing placed, no angle fallback", "[layer][lane_profile][roads]") {
    // A side arm leaving almost against the incoming trunk (collinear-opposite, cos_node near -1): it overlaps the trunk for a long
    // stretch, so the open rate alone does not make it a junction; the plan's angle flag does (ROADS ruling P2', design (b))
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {-400, -40}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    INFO("open_m " << n->open_m << " open_rate " << n->open_rate << " cos_node " << n->cos_node);
    CHECK(n->angle_junction);
    CHECK_FALSE(n->open_junction);   // the flag alone decides here
    CHECK(n->junction);
    CHECK_FALSE(n->angle);
    CHECK(s->cp.fallback != ProfileFallback::Angle);
    CHECK(s->cp.intervals == 0);
    CHECK(s->cp.junctions == 1);
}

// ROADS ruling S1 (2026-11-23, the R-1 principle): the shear inside a shared-overlap stretch is the secant |dc|/|ds| between
// consecutive served stations (the I6 sampling: whole metres along the fit stretch), not the analytic Hermite slope between them.
// A 1 m Hermite step between whole-metre stations: rise 0.95 with end slopes 0.05 peaks at 1.4 m/m mid-segment but serves a 0.95
// secant - it passes; rise 1.1 (secant 1.1) falls back on shear.
TEST_CASE("SH1 lane profile: the shear is measured on the served stations (ROADS ruling S1)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -187}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    std::size_t idx = plan.components.size();
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) idx = i;
    REQUIRE(idx < plan.components.size());
    const double limit = builtin_lane_profile_rules_de().max_shared_shift_per_m;
    REQUIRE(limit == 1.0);
    const auto shear_of = [&](double rise) {
        ComponentProfile cp = solver.construct(idx);
        WayProfile* w = nullptr;
        for (auto& x : cp.ways) if (x.way_id == 12) w = &x;
        REQUIRE(w);
        REQUIRE(w->length_m > 40.0);
        ProfilePart part;
        part.rule = ProfileRule::Secondary;
        part.node_id = 2;
        part.end = 0;
        part.f.kind = KnotKind::Hermite;
        part.f.knots = {{0.0, 0.0, 0.0}, {20.0, 0.0, 0.05}, {21.0, rise, 0.05}, {40.0, rise, 0.0}};
        w->offset = {part};
        for (auto& bw : w->width) bw.clear();
        cp.stretches.clear();
        ComponentProfile::SharedStretch ss;
        ss.node_id = 2; ss.secondary_way = 12; ss.way_id = 12; ss.s_lo = 0.0; ss.s_hi = 40.0;
        cp.stretches.push_back(ss);
        const auto r = solver.check(idx, cp);
        REQUIRE(r.shear_measured);
        return std::pair<double, double>{cp.stretches.front().max_shear, std::abs(w->offset_slope(20.5))};
    };
    const auto [pass_shear, pass_peak] = shear_of(0.95);
    CAPTURE(pass_shear, pass_peak);
    CHECK(pass_peak > 1.39);                       // the analytic peak between the stations is over the limit
    CHECK(std::abs(pass_shear - 0.95) < 1e-9);     // the served secant is the measure
    CHECK(pass_shear <= limit);
    const auto [fail_shear, fail_peak] = shear_of(1.1);
    CAPTURE(fail_shear, fail_peak);
    CHECK(std::abs(fail_shear - 1.1) < 1e-9);
    CHECK(fail_shear > limit);
}

// ROADS ruling S2 (2026-11-23): a chain stop ends the DATA, not the part. The branch way 12 passes an at-grade crossing (ways 17/18)
// 20 m out, where the plan's secondary chain stops while the shared overlap still runs: the overlap data ends at the chain end. The
// ramp-out is placed on way 12 beyond the crossing and the offset returns to 0 before the way end (before: it was dropped and the
// rule-3 value held to the way end).
TEST_CASE("S2 lane profile: the ramp-out continues on the same way beyond an at-grade chain stop", "[layer][lane_profile][roads]") {
    const Tags cross{{"highway", "primary"}, {"lanes", "2"}};
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -80}}, {5, {20, -4}}, {7, {20, -100}}, {8, {20, 100}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link")),
         way(17, {7, 5}, cross), way(18, {5, 8}, cross)});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    CAPTURE(n->ramp_o, n->ramp_p, n->d_last_loc, n->push_loc, n->junction);
    CHECK_FALSE(n->junction);
    CHECK((n->ramp_o == 1 || n->ramp_p == 1));
    const WayProfile* w = nullptr;
    for (const auto& x : s->cp.ways) if (x.way_id == 12) w = &x;
    REQUIRE(w);
    double v_stop = 0, v_end = w->offset_m(w->length_m), beyond = -1;
    for (double st = 0; st <= w->length_m; st += 0.5) if (st <= 20.5) v_stop = w->offset_m(st);
    for (const auto& p : w->offset) if (p.rule == ProfileRule::Secondary) for (const auto& k : p.f.knots) beyond = std::max(beyond, k.s_m);
    CAPTURE(v_stop, v_end, beyond, w->length_m, profile_fallback_name(s->cp.fallback));
    CHECK(std::abs(v_stop) > 0.01);     // the data reaches the crossing with a nonzero shift
    CHECK(beyond > 21.0);               // a knot beyond the chain stop on the same way
    CHECK(std::abs(v_end) < 1e-9);      // the ramp-out returns to 0 before the way end
}

// ROADS ruling S3 (2026-11-23): a ramp-out never crosses a node of degree >= 3. The branch way 12 forks again 30 m out (node 5:
// ways 13 and 14 leave it); the shared overlap's data ends before that node and its ramp-out would run on past it. It ends at node 5
// with value 0 there: no pure ramp-out part (no data stretch) of the node-2 interval lies beyond it. (The d_p part's own data runs
// on past the node - data, not a ramp-out.)
TEST_CASE("S3 lane profile: the ramp-out ends at a fork node it would cross", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {30, -6}}, {4, {400, -80}}, {9, {200, -150}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(1, "trunk_link")),
         way(13, {5, 4}, oneway(1, "trunk_link")), way(14, {5, 9}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    CAPTURE(n->cap_o, n->cap_p, n->ramp_o, n->ramp_p, n->d_last_loc, n->fo_end, n->fp_end, n->junction);
    CHECK_FALSE(n->junction);
    CHECK((n->cap_o == 1 || n->cap_p == 1));
    const WayProfile* w = nullptr;
    for (const auto& x : s->cp.ways) if (x.way_id == 12) w = &x;
    REQUIRE(w);
    double v_mid = 0;
    for (double st = 0; st <= w->length_m; st += 0.5) v_mid = std::max(v_mid, std::abs(w->offset_m(st)));
    int beyond = 0;
    for (const auto& x : s->cp.ways)
        if (x.way_id == 13 || x.way_id == 14)
            for (const auto& p : x.offset) if (p.rule == ProfileRule::Secondary && p.node_id == 2 && p.data_m < 0) ++beyond;
    CAPTURE(v_mid, beyond, w->length_m, w->offset_m(w->length_m), profile_fallback_name(s->cp.fallback));
    CHECK(v_mid > 0.01);                                  // the shared overlap shifts way 12
    CHECK(std::abs(w->offset_m(w->length_m)) < 1e-9);     // 0 at the fork node
    CHECK(beyond == 0);                                   // no ramp-out of the node-2 interval past it
}

// ROADS ruling T1 (2026-11-23): consecutive chain legs on the same way make ONE part. The branch way 12 runs on through its inner
// node 5, where way 14 leaves it to the right, so the secondary chain has two legs on way 12 (a new leg at the stretch boundary);
// the shared overlap's data ends at node 5, its ramp-outs run on across it. The node-2 interval's offset on way 12 equals the single-leg
// reference (the same geometry without way 14): one part, no end value held over the other leg's stretch.
// ROADS ruling AA0 (2026-11-24): since Z4 the overlap's data ends at 12 m (L_ov 12.21, was 13.95 on the raw reference), short of
// node 5 (13 m), so the ramp-out crosses node 5 - a node of degree 3 in the two-leg fixture only - and ruling S3 ends it there
// (cap_o 1). Equality is asserted up to the data end, plus the cap at node 5. The fixture cannot be moved to make the data end at
// node 5: with node 5 inside the overlap the two fixtures differ in the free geometry itself - the secondary frame takes the
// polyline corner at a stretch boundary and smooths the same vertex otherwise (cos 0.9224 vs 0.9354; node 5 at 12.000 m: L_ov
// 13.397 vs 13.628, the same split on the raw reference) - a separate finding (AA0). A side way at node 5 in the reference too
// would split its chain there as well.
// ROADS ruling AA1 (2026-11-24): the lane-profile frame now has no corner at node 5 (test AA1 below), but the moved fixture still
// differs: the two-leg way is fitted as two stretches (2 -> 5 starts on its segment direction), the one-leg way as one stretch
// 2 -> 5 -> 4 (its own fit, -0.3453 rad at node 5 vs -0.2958 with node 5 at (10, -3)), so the free geometry differs (L_ov 16.85 vs
// 15.28 m). The assertion above stays as it is.
TEST_CASE("T1 lane profile: two chain legs on one way make one part", "[layer][lane_profile][roads]") {
    const auto mk = [](bool side) {
        std::vector<RoadGraphWay> w{way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))};
        if (side) w.push_back(way(14, {5, 9}, oneway(1, "trunk_link")));
        std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts{{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {12, -5}}, {4, {240, -100}}};
        if (side) pts.push_back({9, {80, -120}});
        return graph_of(std::move(pts), std::move(w));
    };
    const auto s = solve_with(mk(true), 12);
    const auto r = solve_with(mk(false), 12);
    REQUIRE(s);
    REQUIRE(r);
    const auto parts_of = [](const Solved& x, std::vector<const ProfilePart*>& out, double& len) {
        for (const auto& w : x.cp.ways)
            if (w.way_id == 12) {
                len = w.length_m;
                for (const auto& p : w.offset) if (p.rule == ProfileRule::Secondary && p.node_id == 2) out.push_back(&p);
            }
    };
    std::vector<const ProfilePart*> ps, pr;
    double ls = 0, lr = 0;
    parts_of(*s, ps, ls);
    parts_of(*r, pr, lr);
    const auto c2 = [](const std::vector<const ProfilePart*>& v, double st) {
        double c = 0;
        for (const auto* p : v) c += p->f.at(st);
        return c;
    };
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    // ROADS ruling B (2026-11-26): the reference rounds its d_last' corner with an arc; in the two-leg fixture the cap at node 5 lies
    // inside the arc's far half, so that arc falls back to the plain corner (arc_status 5). Equality holds up to the earlier arc start.
    const auto* nr = note_of(r->cp, 2, 12);
    REQUIRE(nr);
    double upto = std::min({ls, lr, n->d_last_loc});
    if (n->arc_status == 2) upto = std::min(upto, n->arc_lo_m);
    if (nr->arc_status == 2) upto = std::min(upto, nr->arc_lo_m);
    CAPTURE(n->arc_status, nr->arc_status, nr->arc_lo_m, upto);
    double worst = 0, v_max = 0, at = -1;
    for (double st = 0; st <= upto + 1e-9; st += 0.25) {
        const double d = std::abs(c2(ps, st) - c2(pr, st));
        v_max = std::max(v_max, std::abs(c2(pr, st)));
        if (d > worst) { worst = d; at = st; }
    }
    const double node5 = std::hypot(12.0, 5.0);   // 13 m
    CAPTURE(ps.size(), pr.size(), ls, lr, worst, at, v_max, n->d_last_loc, n->fo_end, n->fp_end, n->cap_o, n->cap_p, c2(ps, node5), c2(pr, node5));
    CHECK(v_max > 0.1);                 // the interval shifts way 12
    CHECK(n->fo_end > 13.0);            // both functions reach past node 5 (13 m out)
    CHECK(n->fp_end > 13.0);
    CHECK(ps.size() == pr.size());      // one part per function, as with one leg
    CHECK(worst < 1e-6);                // up to the data end (or the earlier arc start)
    CHECK(upto >= 8.0);                 // most of the 12 m data stretch is compared
    CHECK(n->d_last_loc < node5);       // the premise of the cap
    CHECK(n->cap_o == 1);               // S3: the overlap's ramp-out ends at node 5 (degree 3) in the two-leg fixture
    CHECK(std::abs(c2(ps, node5)) < 1e-9);
    CHECK(std::abs(c2(pr, node5)) > 0.01);   // the one-leg reference ramps on past it
}

// ROADS ruling AA1 (2026-11-24): at a junction INSIDE a way (node 5 of way 12, where way 14 leaves) the lane-profile frame takes the
// same heading as at an interior vertex: both stretch ends get the length-weighted bisector of the way's own segments (the way's
// continuation as far point, bisector_heading), so the frame has no corner there. The same way without the side way is NOT equal
// at node 5 under the lane profile's limits: its one stretch 2 -> 5 -> 4 is fitted as a whole (-0.3453 rad at node 5).
// Sabotage SA50 (lane_profile_fit_limits without smooth_interior_junctions): the two-leg frame keeps its corner (0.108 rad).
TEST_CASE("AA1 lane profile: the frame has no corner at a way's interior junction (ROADS ruling AA1)", "[layer][lane_profile][roads]") {
    const auto heading_at = [](bool side, bool smooth, double st) {
        std::vector<RoadGraphWay> w{way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))};
        if (side) w.push_back(way(14, {5, 9}, oneway(1, "trunk_link")));
        std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts{{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {10, -3}}, {4, {240, -100}}};
        if (side) pts.push_back({9, {80, -120}});
        const auto g = graph_of(std::move(pts), std::move(w));
        const auto b = RoadReferenceBuilder::make(g);
        REQUIRE(b);
        auto limits = lane_profile_fit_limits(builtin_road_rules_de(), builtin_lane_profile_rules_de());
        if (!smooth) limits.smooth_interior_junctions = false;
        // AA1 alone: on this fixture the smoothed 5 -> 4 stretch leaves the X3t corridor and would break at node 5 (the corridor
        // case is test_road_reference.cpp's 'X3t frame: an interior junction ... breaks').
        limits.hard_corridor_m = 0;
        const auto ref = b->fit(12, limits);
        REQUIRE(ref);
        const auto pose = ref->at(st);
        REQUIRE(pose);
        return pose->heading;
    };
    const double node5 = std::hypot(10.0, 3.0), e = 1e-3;
    const double two_in = heading_at(true, true, node5 - e), two_out = heading_at(true, true, node5 + e);
    const double raw_in = heading_at(true, false, node5 - e), raw_out = heading_at(true, false, node5 + e);
    // the interior-vertex heading at node 5: segment 2 -> 5 turned toward 5 -> 4 by l0 / (l0 + l1)
    const double h0 = std::atan2(-3.0, 10.0), h1 = std::atan2(-97.0, 230.0), l0 = std::hypot(10.0, 3.0), l1 = std::hypot(230.0, 97.0);
    const double bis = h0 + (h1 - h0) * l0 / (l0 + l1);
    CAPTURE(two_in, two_out, raw_in, raw_out, bis);
    CHECK(std::abs(raw_in - raw_out) > 0.05);      // the premise: a stretch boundary without AA1 is a corner (0.108 rad)
    CHECK(std::abs(two_in - two_out) < 1e-4);      // AA1: no corner at the interior junction
    CHECK(std::abs(two_in - bis) < 1e-4);          // and the heading there is the interior vertex's
}

// ROADS ruling T3 (2026-11-23): pointwise data is never compressed. A rule-3 offset part at end 0 blocks to 10 m but its data runs
// to 25 m; a Relax ramp at end 1 needs 30 m of a 40 m way, so f < 1. The tail beyond D = 10 m is replaced by the class ramp-out
// from v(10) = 1.5 (max(2 x 1.5 x 20, 5) = 60 m), which rule 4 then scales with the Relax ramp: f = 30 / 90, the ramp-out ends at
// 10 + 60 / 3 = 30 m. The knots up to D keep station and value; nothing beyond D is data.
TEST_CASE("T3 lane profile: rule 4 replaces a data tail beyond D by the class ramp-out", "[layer][lane_profile][roads]") {
    WayProfile w;
    w.way_id = 1;
    w.length_m = 40.0;
    ProfilePart sec;
    sec.rule = ProfileRule::Secondary; sec.end = 0; sec.data_m = 25.0; sec.block_m = 10.0;
    sec.ramp_shift = 20.0; sec.ramp_step = 5.0;
    sec.f = monotone_hermite({{0.0, 2.0, 0.0}, {5.0, 1.8, 0.0}, {10.0, 1.5, 0.0}, {15.0, 1.2, 0.0}, {20.0, 0.8, 0.0}, {25.0, 0.5, 0.0},
                              {45.0, 0.0, 0.0}}, 0.0, 0.0);
    ProfilePart relax;
    relax.rule = ProfileRule::Relax; relax.end = 1;
    relax.f = monotone_hermite({{10.0, 0.0, 0.0}, {40.0, 1.0, 0.0}}, 0.0, 0.0);
    w.offset = {sec, relax};
    const auto before = w;
    REQUIRE(apply_length_budget(w));
    const auto& k = w.offset[0].f.knots;
    CAPTURE(k.size(), w.scale_start, w.scale_end);
    CHECK(std::abs(w.scale_start - 1.0 / 3.0) < 1e-12);
    REQUIRE(k.size() == 4);                                // 0, 5, 10 and the ramp-out end: no data knot beyond D
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(k[i].s_m == before.offset[0].f.knots[i].s_m);
        CHECK(k[i].v_m == before.offset[0].f.knots[i].v_m);
    }
    CHECK(std::abs(k[3].s_m - 30.0) < 1e-9);
    CHECK(k[3].v_m == 0.0);
    CHECK(std::abs(w.offset[1].f.knots.front().s_m - 30.0) < 1e-9);   // the Relax ramp: 30 m scaled into 10 m
    double prev = w.offset[0].f.at(10.0);
    for (double s = 10.25; s <= 30.0; s += 0.25) {          // the ramp-out is monotone toward 0
        const double v = w.offset[0].f.at(s);
        CHECK(v <= prev + 1e-12);
        CHECK(v >= -1e-12);
        prev = v;
    }
}

// ROADS ruling U1 (2026-11-23): a 20 m way with a rule-3 data stretch at each end (fork at station 0: -1.5 m over 4 m; merge at
// 20: -0.9 m over the last 4 m). The two class ramp-outs (60 m and 36 m) do not fit; rule 4 joins them into one transition from
// (4, v0) to (16, v1): c(s) runs monotone between the two values, uncompressed. Opposite signs: one transition through 0. One end
// only: unchanged (the ramp-out is scaled by f as before, no transition).
namespace {
WayProfile u1_way(double v0, double v1, bool both) {
    WayProfile w;
    w.way_id = 1;
    w.length_m = 20.0;
    ProfilePart a;
    a.rule = ProfileRule::Secondary; a.end = 0; a.data_m = 4.0; a.block_m = 4.0; a.ramp_shift = 20.0; a.ramp_step = 5.0;
    const double ra = std::max(2.0 * std::abs(v0) * 20.0, 5.0);
    a.f = monotone_hermite({{0.0, v0, 0.0}, {2.0, v0, 0.0}, {4.0, v0, 0.0}, {4.0 + ra, 0.0, 0.0}}, 0.0, 0.0);
    w.offset.push_back(a);
    if (both) {
        ProfilePart b;
        b.rule = ProfileRule::Secondary; b.end = 1; b.data_m = 16.0; b.block_m = 16.0; b.ramp_shift = 20.0; b.ramp_step = 5.0;
        const double rb = std::max(2.0 * std::abs(v1) * 20.0, 5.0);
        b.f = monotone_hermite({{16.0 - rb, 0.0, 0.0}, {16.0, v1, 0.0}, {18.0, v1, 0.0}, {20.0, v1, 0.0}}, 0.0, 0.0);
        w.offset.push_back(b);
    } else {
        ProfilePart r;   // a Relax ramp at end 1 so that rule 4 has to compress
        r.rule = ProfileRule::Relax; r.end = 1;
        r.f = monotone_hermite({{0.0, 0.0, 0.0}, {20.0, 0.6, 0.0}}, 0.0, 0.0);
        w.offset.push_back(r);
    }
    return w;
}
}

TEST_CASE("U1 lane profile: facing ramps on one way join into one transition", "[layer][lane_profile][roads]") {
    for (const auto& [v0, v1] : {std::pair{-1.5, -0.9}, std::pair{-1.5, 0.9}}) {
        auto w = u1_way(v0, v1, true);
        REQUIRE(apply_length_budget(w));
        CAPTURE(v0, v1, w.scale_start, w.scale_end);
        for (const auto& q : w.offset) CHECK(q.transition);
        CHECK(std::abs(w.offset_m(4.0) - v0) < 1e-12);
        CHECK(std::abs(w.offset_m(16.0) - v1) < 1e-12);
        CHECK(std::abs(w.offset_m(1.0) - v0) < 1e-12);      // the data stretches keep their values
        CHECK(std::abs(w.offset_m(19.0) - v1) < 1e-12);
        double prev = w.offset_m(4.0), peak = 0;
        for (double s = 4.05; s <= 16.0 + 1e-9; s += 0.05) {   // one transition: monotone from v0 to v1
            const double c = w.offset_m(s);
            CHECK(c >= prev - 1e-12);
            peak = std::max(peak, std::abs(w.offset_slope(s)));
            prev = c;
        }
        CHECK(std::abs(peak - 1.5 * std::abs(v1 - v0) / 12.0) < 1e-6);   // a zero-slope cubic over the 12 m of room
    }
    {   // a rule-3 end ramp without data (smooth-step kind) at end 0 joins too: it becomes the Hermite of the same curve, so its
        // values inside end 0's data stretch are unchanged, and it is part of the one transition
        auto w = u1_way(-1.5, -0.9, true);
        ProfilePart s;
        s.rule = ProfileRule::Secondary; s.end = 0;
        s.f.kind = KnotKind::Step;
        s.f.knots = {{0.0, -0.8, 0.0}, {30.0, 0.0, 0.0}};
        const KnotFunction before = s.f;
        w.offset.push_back(s);
        REQUIRE(apply_length_budget(w));
        const auto& q = w.offset.back();
        CHECK(q.transition);
        CHECK(q.f.kind == KnotKind::Hermite);
        for (double x = 0.0; x <= 4.0 + 1e-9; x += 0.25) CHECK(std::abs(q.f.at(x) - before.at(x)) < 1e-9);   // the knot slope at D is rounded to 1e-9
        const double c0 = w.offset_m(4.0), c1 = w.offset_m(16.0);
        CHECK(std::abs(c1 - (-0.9)) < 1e-12);
        double prev = c0;
        for (double x = 4.05; x <= 16.0 + 1e-9; x += 0.05) {   // one transition, monotone
            const double c = w.offset_m(x);
            CHECK(c >= prev - 1e-12);
            prev = c;
        }
    }
    auto one = u1_way(-1.5, 0.0, false);
    REQUIRE(apply_length_budget(one));
    CAPTURE(one.scale_start, one.scale_end);
    CHECK_FALSE(one.offset[0].transition);
    CHECK(one.scale_start < 1.0);
    CHECK(std::abs(one.offset[0].f.knots.back().s_m - (4.0 + 60.0 * one.scale_start)) < 1e-9);   // scaled as before
}

// ROADS ruling V1: two short links between two one-way carriageways, each leaving one and joining the other upstream of where the
// other leaves - each merge interval's secondary walk runs back over its link onto the other carriageway, which is the other
// interval's primary. A real layout (renumbered, local mm coordinates, layout tags only).
namespace {
RoadGraph v1_cycle_graph() {
    return graph_mm({{1, {212650, -85996}}, {2, {209634, -84455}}, {3, {205606, -82508}}, {4, {141250, -55464}}, {5, {85782, -32387}}, {6, {47956, -16741}}, {7, {-82722, -46141}}, {8, {-79706, -51029}}, {9, {-60998, -81273}}, {10, {-63000, -108925}}, {11, {-63866, -122252}}, {12, {-63670, -142245}}, {13, {88076, -27630}}, {14, {143924, 45036}}, {15, {-29458, -19973}}, {16, {-20386, -18125}}, {17, {-11366, -17590}}, {18, {-3684, -17735}}, {19, {-862, -17941}}, {20, {10784, -18866}}, {21, {18236, -19822}}, {22, {27278, -21855}}, {23, {35608, -24673}}, {24, {54256, -32556}}, {25, {80530, -43664}}, {26, {129740, -64458}}, {27, {153802, -74630}}, {28, {206508, -96956}}, {29, {209790, -98299}}, {30, {-10784, 18866}}, {31, {-39024, 45608}}, {32, {-45604, 50151}}, {33, {-51596, 52966}}, {34, {-58270, 54985}}, {35, {-66624, 55991}}, {36, {-157010, 59087}}, {37, {-188132, 60473}}, {38, {-23478, -16005}}, {39, {-15114, -9295}}, {40, {-10738, -4706}}, {41, {-8416, -1396}}, {42, {-7668, 1524}}, {43, {-6804, 7312}}, {44, {-7042, 9593}}, {45, {-7926, 12523}}, {46, {-216496, -114493}}, {47, {-212012, -112251}}, {48, {-177220, -94424}}, {49, {-142428, -76663}}, {50, {-136582, -73685}}, {51, {-130140, -70387}}, {52, {-93454, -51626}}, {53, {44588, 49593}}, {54, {132986, 49170}}, {55, {166440, 45392}}, {56, {178314, 118651}}, {57, {56394, 108487}}, {58, {56124, 106587}}, {59, {55638, 84886}}, {60, {170678, 87230}}, {61, {15594, 83178}}, {62, {15564, 104726}}, {63, {107016, 113024}}, {64, {24496, -75054}}, {65, {-11378, -61799}}, {66, {-14674, -60589}}, {67, {-18472, -59588}}, {68, {-22670, -60508}}, {69, {-8574, -55755}}, {70, {14982, -63456}}, {71, {-78874, -133637}}, {72, {-71524, -88305}}, {73, {-70728, -86953}}, {74, {-67338, -84382}}, {75, {16682, -1000}}, {76, {10858, -1288}}, {77, {7858, -3238}}, {78, {6494, -5376}}, {79, {6038, -7452}}, {80, {5962, -10665}}, {81, {6852, -13561}}, {82, {-40988, -24808}}, {83, {-35408, -22239}}, {84, {12472, 1638}}, {85, {10546, 2750}}, {86, {6654, 5887}}, {87, {33282, -10594}}, {88, {23502, -5043}}, {89, {54278, -36070}}, {90, {54362, -48568}}, {91, {74354, -57481}}, {92, {79304, -46403}}},
    {way(100, {1, 2, 3, 4, 5, 6}, {{"highway", "secondary"}, {"lanes", "1"}, {"oneway", "yes"}}),
     way(101, {7, 8, 9, 10, 11, 12}, {{"highway", "residential"}}),
     way(102, {5, 13, 14}, {{"highway", "residential"}}),
     way(103, {15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29}, {{"highway", "secondary"}, {"lanes", "1"}, {"oneway", "yes"}}),
     way(104, {30, 31, 32, 33, 34, 35, 36, 37}, {{"highway", "secondary"}, {"lanes", "2"}, {"oneway", "yes"}}),
     way(105, {15, 38, 39, 40, 41, 42, 43, 44, 45, 30}, {{"highway", "secondary_link"}, {"lanes", "1"}, {"oneway", "yes"}}),
     way(106, {46, 47, 48, 49, 50, 51, 52}, {{"embedded_rails:lanes", "tram|"}, {"highway", "secondary"}, {"lanes", "2"}, {"oneway", "yes"}}),
     way(107, {53, 54, 14, 55}, {{"highway", "residential"}}),
     way(108, {57, 58, 59, 60}, {{"access", "no"}, {"highway", "service"}}),
     way(109, {61, 62, 57, 63, 56}, {{"access", "no"}, {"highway", "service"}}),
     way(110, {64, 65, 66, 67, 68, 9}, {{"highway", "residential"}}),
     way(111, {65, 69, 70}, {{"highway", "service"}, {"service", "parking_aisle"}}),
     way(112, {71, 72, 73, 74, 9}, {{"highway", "service"}, {"service", "parking_aisle"}}),
     way(113, {75, 76, 77, 78, 79, 80, 81, 20}, {{"highway", "secondary_link"}, {"lanes", "1"}, {"oneway", "yes"}}),
     way(114, {7, 82, 83, 15}, {{"embedded_rails:lanes", "tram|"}, {"highway", "secondary"}, {"lanes", "2"}, {"oneway", "yes"}, {"turn:lanes", "left|through"}}),
     way(115, {75, 84, 85, 86, 30}, {{"highway", "secondary"}, {"lanes", "1"}, {"oneway", "yes"}}),
     way(116, {6, 87, 88, 75}, {{"highway", "secondary"}, {"lanes", "2"}, {"oneway", "yes"}, {"placement", "middle_of:2"}, {"turn:lanes", "reverse|through"}}),
     way(117, {52, 7}, {{"highway", "secondary"}, {"lanes", "2"}, {"oneway", "yes"}}),
     way(118, {24, 89, 90, 91, 92, 25}, {{"highway", "service"}})});
}
std::optional<Solved> v1_cycle_component(const LaneProfileRules& rules) {
    const auto g = v1_cycle_graph();
    for (const auto& w : g.ways)
        if (auto s = solve_with(g, w.osm_id, rules); s && s->cp.order_cycle) return s;
    return std::nullopt;
}
}  // namespace

// Recorded sabotage (the first sweep accepted without the convergence test): 5 failures - sweeps 1 (needs 2..3), the one-sweep
// case keeps fallback none, the zero-tolerance case stops at sweep 1 with fallback none.
TEST_CASE("V1 lane profile: an interval-order cycle is solved by sweeps", "[layer][lane_profile][roads]") {
    const auto& base = builtin_lane_profile_rules_de();
    CHECK(base.order_converge_m == 0.005);
    CHECK(base.order_max_sweeps == 4);
    const auto s = v1_cycle_component(base);
    REQUIRE(s);
    // PINNED (ROADS ruling on V1, 2026-11-24; re-pinned with ROADS R6 item 6, 2026-11-27): the fixture failed I5, the secondary's
    // node-push c0 not decayed at the located nose (way 105, s 9.79), the residual accepted with ruling Z4 (552866 / 558215 /
    // 1038636375 in the region). Its free overlap closes before the first nose_step_m sample; with the fine data end
    // (landing_fine_data_end) the overlap part keeps a data stretch and I5 passes. The old pin is the switch-off control below.
    CHECK(s->cp.fallback == ProfileFallback::None);
    CHECK(s->cp.report.margin[4] >= 0.0);
    {
        auto nofine = base;
        nofine.landing_fine_data_end = false;
        const auto so = v1_cycle_component(nofine);
        REQUIRE(so);
        CHECK(so->cp.fallback == ProfileFallback::I5);
        CHECK(so->cp.report.margin[4] > -0.40);
        CHECK(so->cp.report.margin[4] < -0.30);
    }
    CHECK(s->cp.order_sweeps >= 2);
    CHECK(s->cp.order_sweeps <= 3);
    CHECK(s->cp.order_change_m >= 0.0);
    CHECK(s->cp.order_change_m < base.order_converge_m);
    const auto again = v1_cycle_component(base);   // determinism
    REQUIRE(again);
    CHECK(again->cp.order_sweeps == s->cp.order_sweeps);
    REQUIRE(again->cp.ways.size() == s->cp.ways.size());
    for (std::size_t i = 0; i < s->cp.ways.size(); ++i) CHECK(again->cp.ways[i].offset.size() == s->cp.ways[i].offset.size());

    auto one = base;   // one sweep cannot show convergence: fallback plan
    one.order_max_sweeps = 1;
    const auto s1 = v1_cycle_component(one);
    REQUIRE(s1);
    CHECK(s1->cp.fallback == ProfileFallback::Plan);
    CHECK(s1->cp.order_sweeps == 1);

    auto never = base;   // a tolerance no change meets: every sweep runs, then fallback plan
    never.order_converge_m = 0.0;
    const auto sn = v1_cycle_component(never);
    REQUIRE(sn);
    CHECK(sn->cp.fallback == ProfileFallback::Plan);
    CHECK(sn->cp.order_sweeps == static_cast<std::size_t>(never.order_max_sweeps));

    auto off = base;   // no sweeps at all: the old fallback
    off.order_max_sweeps = 0;
    const auto s0 = v1_cycle_component(off);
    REQUIRE(s0);
    CHECK(s0->cp.fallback == ProfileFallback::Plan);
    CHECK(s0->cp.order_sweeps == 0);
}

TEST_CASE("W1 lane profile: rule 2 aligns a split group without the far end's compressible ramp", "[layer][lane_profile][roads]") {
    // a one-lane way (10) splits into a 13 m two-lane pair way (11) at node 3; at its far node 2 the pair way continues into a
    // two-lane way placed middle_of:1, so rule 2 at node 2 (solved first, the lower node id) gives way 11 a 0.875 m offset ramp
    // over its relax length, far longer than the way. Rule 4 compresses that ramp into the way; the group's c0 at node 3 must
    // not compensate the value it still has at node 3 before that.
    const auto g = graph_of({{1, {-200, 0}}, {3, {0, 0}}, {2, {13, 0}}, {4, {213, 0}}},
        {way(10, {1, 3}, oneway(1)), way(11, {3, 2}, oneway(2)),
         way(12, {2, 4}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "2"}, {"placement", "middle_of:1"}})});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const auto& r = s->cp.report;
    const WayProfile* w = nullptr;
    for (const auto& x : s->cp.ways) if (x.way_id == 11) w = &x;
    REQUIRE(w);
    CAPTURE(r.margin[1], r.worst_tag[1], r.worst_way[1], w->scale_end, profile_fallback_name(s->cp.fallback));
    REQUIRE(r.measured[1]);
    CHECK(w->scale_end < 1.0);                                       // the far ramp was compressed
    CHECK(r.margin[1] >= 0.0);                                       // the pair's outer edge meets the single's edge (delta 0)
    CHECK(s->cp.fallback != ProfileFallback::I2);
    for (const auto& p : w->offset)
        if (p.node_id == 2) CHECK(std::abs(p.f.at(0.0)) < 1e-12);   // compressed: no value left at the group node
        else if (p.node_id == 3) CHECK(std::abs(p.f.at(0.0)) < 0.05);   // the group's own c0, not the far ramp's 0.55 m
}

TEST_CASE("W1 lane profile: rule 2's width deltas at a split group ignore the far end's compressible width ramps", "[layer][lane_profile][roads]") {
    // as above, but the far way 12 has 4.5 m lanes (width:lanes): rule 2 at node 2 gives the 13 m pair way 11 width ramps toward the
    // mean width, longer than the way. The group's width deltas at node 3 must be measured without them, like its c0.
    const auto g = graph_of({{1, {-200, 0}}, {3, {0, 0}}, {2, {13, 0}}, {4, {213, 0}}},
        {way(10, {1, 3}, oneway(1)), way(11, {3, 2}, oneway(2)),
         way(12, {2, 4}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "2"}, {"width:lanes", "4.5|4.5"}, {"placement", "middle_of:1"}})});
    const auto s = solve_with(g, 11);
    REQUIRE(s);
    const auto& r = s->cp.report;
    const WayProfile* w = nullptr;
    for (const auto& x : s->cp.ways) if (x.way_id == 11) w = &x;
    REQUIRE(w);
    CAPTURE(r.margin[1], r.worst_tag[1], r.worst_way[1], w->scale_end, profile_fallback_name(s->cp.fallback));
    bool far_width = false;
    for (const auto& b : w->width) for (const auto& p : b) if (p.node_id == 2) far_width = true;
    CHECK(far_width);                                                // the far node did write width parts
    CHECK(w->scale_end < 1.0);
    REQUIRE(r.measured[1]);
    CHECK(r.margin[1] >= 0.0);
    CHECK(s->cp.fallback != ProfileFallback::I2);
}

// ROADS ruling Z2 (2026-11-24): rule 3's pointwise data reads the secondary's g_cur without the parts anchored at its far end that
// rule 4 compresses (W1's far_compressible). The branch 12 of the fork at node 2 is a short one-lane way; at node 5 it continues
// into a two-lane way placed middle_of:1, so rule 2 at node 5 gives 12 an offset ramp far longer than the way. Rule 4 compresses
// that ramp away at node 2; the overlap data placed at node 2 must not compensate the value it still has there before that.
// Measured: I1 = I5 +0.212 (sabotage SA44: -0.529, the 36140661 shape), 12's ramp compressed to 0.0074 of its length.
TEST_CASE("Z2 lane profile: rule 3's data ignores the secondary's far compressible ramp (ROADS ruling Z2)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {5, {20, -3}}, {6, {400, -70}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(2, "trunk_link")),
         way(13, {5, 6}, {{"highway", "trunk_link"}, {"oneway", "yes"}, {"lanes", "2"}, {"placement", "middle_of:1"}})});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    const auto& r = cp->report;
    const auto* n2 = note_of(*cp, 2, 12);
    REQUIRE(n2);
    bool far_ramp = false;
    double scale = 1;
    for (const auto& w : cp->ways)
        if (w.way_id == 12) {
            scale = w.scale_end;
            for (const auto& q : w.offset) if (q.node_id == 5) far_ramp = true;
        }
    CAPTURE(n2->junction, far_ramp, scale, r.margin[0], r.worst_tag[0], r.worst_s[0], r.margin[4], r.worst_tag[4], r.worst_s[4],
            r.margin[3], profile_fallback_name(cp->fallback));
    CHECK_FALSE(n2->junction);
    // ROADS item 16: the far ramp (0.22 m of room, I4 (i) slope 7.9 outside the shared stretch) is folded into the node-2 landing by V-C
    // (relax_fixes), no longer a part of its own; before item 16 it stayed and the component fell back on I4
    CHECK((far_ramp || (cp->relax_fixes.size() == 1 && cp->relax_fixes[0].variant == 'C')));
    CHECK(scale < 1.0);
    REQUIRE(r.measured[0]);
    REQUIRE(r.measured[4]);
    CHECK(r.margin[0] >= 0.0);
    CHECK(r.margin[4] >= 0.0);
}

// ROADS ruling Y3b (2026-11-24): I1 is checked on every 1 m station of an overlap landing up to the located open end, not only on
// the nose_step_m samples (tag 4 either way). The Z2 fixture's worst I1 lies at dd 11, between the samples at 10 and 15. Measured:
// I1 +0.2054 at 11 m, equal to overlap_tol + the solved gap there (sabotage SA49, the 1 m loop removed: the worst moves to the 10 m sample, +0.2123).
TEST_CASE("Y3b lane profile: I1 sees the 1 m stations between the nose_step_m samples (ROADS ruling Y3b)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {5, {20, -3}}, {6, {400, -70}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5}, oneway(2, "trunk_link")),
         way(13, {5, 6}, {{"highway", "trunk_link"}, {"oneway", "yes"}, {"lanes", "2"}, {"placement", "middle_of:1"}})});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    solver.set_trace(true);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    const auto& r = cp->report;
    const ProfileLanding* ld = nullptr;
    for (const auto& l : cp->landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
    REQUIRE(ld);
    const double otol = builtin_lane_profile_rules_de().overlap_tol_mm / 1000.0;
    const double step = builtin_surface_plan_rules_de().nose_step_m;
    // the worst 1 m station of the landing and the worst nose_step_m sample, both before the located open end
    double m1 = 1e9, m5 = 1e9, at1 = -1;
    for (const auto& t : ld->trace) {
        if (!t.valid || t.dd >= ld->open_m - 1e-9 || std::fmod(t.dd, 1.0) != 0.0) continue;
        const double mg = otol + t.g_solved;
        if (mg < m1) { m1 = mg; at1 = t.dd; }
        if (std::fmod(t.dd, step) == 0.0) m5 = std::min(m5, mg);
    }
    CAPTURE(r.margin[0], r.worst_tag[0], r.worst_way[0], r.worst_s[0], m1, at1, m5);
    REQUIRE(r.measured[0]);
    CHECK(std::fmod(at1, step) != 0.0);   // the premise: the landing's worst metre lies between two samples
    CHECK(m1 < m5 - 1e-3);
    CHECK(r.worst_tag[0] == 4);
    CHECK(r.worst_way[0] == 12);
    CHECK(r.worst_s[0] == at1);
    CHECK(std::abs(r.margin[0] - m1) < 1e-9);
}

// ROADS ruling Z4 (2026-11-24): rule 3's free reference is the primary's FROZEN edge (every part it carries when rule 3 reads it).
// A one-lane rule-2 step at a way switch of the primary chain (2 -> 1 lanes at node 3, past the overlap, before the nose) shifts the
// primary's edge there; the raw reference let that shift into the secondary's rule-3 data as a step. Measured: I4 +0.1645 (sabotage
// SA45: -2.491 at the switch, tag 3).
namespace {
RoadGraph z4_switch_graph() {
    return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {60, 0}}, {4, {400, 0}}, {5, {400, -40}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(14, {3, 4}, oneway(1)), way(12, {2, 5}, oneway(1, "trunk_link"))});
}
}
TEST_CASE("Z4 lane profile: the secondary's edge rate across a primary way switch with a rule-2 step (ROADS ruling Z4)", "[layer][lane_profile][roads]") {
    const auto s = solve_with(z4_switch_graph(), 12);
    REQUIRE(s);
    const auto& r = s->cp.report;
    const auto* n2 = note_of(s->cp, 2, 12);
    REQUIRE(n2);
    bool step = false;   // the primary's rule-2 part at the switch
    for (const auto& w : s->cp.ways)
        if (w.way_id == 10)
            for (const auto& q : w.offset) if (q.node_id == 3 && q.rule == ProfileRule::Relax && !q.f.knots.empty()) step = true;
    CAPTURE(r.margin[3], r.worst_tag[3], r.worst_way[3], r.worst_s[3], n2->d_hi, profile_fallback_name(s->cp.fallback));
    CHECK(step);
    CHECK(n2->d_hi < 60.0);              // the switch lies past the overlap stretch
    REQUIRE(r.measured[3]);
    CHECK(r.margin[3] >= 0.0);
    CHECK(s->cp.fallback == ProfileFallback::None);
}

// ROADS ruling Z4: the primary of the interval at node 3 is the secondary of an earlier interval (node 2) - its way carries rule-3
// parts from node 2 - and switches ways at node 7 (a one-lane step). The 507110 pattern; the Relax-only reference (Z3 tp2) leaves
// those rule-3 parts out. Measured: I4 +0.1486 (sabotage SA46: -0.641, tag 3, on the secondary 12). The earlier interval's own I1
// (-0.391, its open end at the lane-adding switch) belongs to the fixture, not to this ruling, and is not asserted.
TEST_CASE("Z4 lane profile: a primary that is an earlier interval's secondary is read with its rule-3 parts (ROADS ruling Z4)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {40, -3}}, {7, {105, -6}}, {4, {400, 0}}, {5, {400, -50}}, {6, {400, -20}}},
        {way(11, {1, 2}, oneway(3)), way(15, {2, 4}, oneway(2)), way(10, {2, 3, 7}, oneway(1, "trunk_link")),
         way(17, {7, 6}, oneway(2, "trunk_link")), way(12, {3, 5}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto& r = s->cp.report;
    REQUIRE(note_of(s->cp, 2, 10));
    REQUIRE(note_of(s->cp, 3, 12));
    bool earlier = false;   // the primary way 10 carries rule-3 parts of the interval at node 2
    for (const auto& w : s->cp.ways)
        if (w.way_id == 10)
            for (const auto& q : w.offset) if (q.node_id == 2 && q.rule == ProfileRule::Secondary && !q.f.knots.empty()) earlier = true;
    CAPTURE(r.margin[3], r.worst_tag[3], r.worst_way[3], r.worst_s[3], profile_fallback_name(s->cp.fallback));
    CHECK(earlier);
    REQUIRE(r.measured[3]);
    CHECK(r.margin[3] >= 0.0);
}

// ROADS ruling Z4-claim: a nose located beyond the plan's claim on a way of the interval's own component is not a fallback; it is
// counted (nose_beyond_claim, the largest forward move). Measured: 0.841 m past the claim, no fallback (sabotage SA47: fallback).
TEST_CASE("Z4 lane profile: a nose moved past the plan's claim on an own-component way passes (ROADS ruling Z4-claim)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {80, 0}}, {4, {400, 0}}, {5, {400, -60}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(14, {3, 4}, oneway(3)), way(12, {2, 5}, oneway(1, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    const auto& r = s->cp.report;
    const auto* n2 = note_of(s->cp, 2, 12);
    REQUIRE(n2);
    CAPTURE(n2->nose_m, n2->nose_status, n2->nose_beyond_claim_m, s->cp.nose_beyond_claim_max_m, r.margin[4], profile_fallback_name(s->cp.fallback));
    CHECK(n2->nose_status == 1);
    CHECK(n2->nose_beyond_claim_m > 0.5);
    CHECK(s->cp.nose_moved == 1);
    CHECK(s->cp.nose_beyond_claim == 1);
    CHECK(s->cp.nose_beyond_claim_max_m == n2->nose_beyond_claim_m);
    CHECK(s->cp.fallback == ProfileFallback::None);
    REQUIRE(r.measured[4]);
    CHECK(r.margin[4] >= 0.0);
    bool landed = false;   // I5 reads the located nose
    for (const auto& l : s->cp.landings)
        if (l.node_id == 2 && l.secondary_way == 12) { landed = l.nose_valid; CHECK(l.open_m == n2->nose_m); }
    CHECK(landed);
}

// ROADS ruling Z4-verify: the verifier classifies a sample pair as overlapping / open on free geometry with the same reference as
// rule 3. On the switch fixture (the primary's rule-2 ramp toward the switch reaches the overlap's end) the verifier's free gap
// (landing trace, 0.25 m samples) equals rule 3's at the node (the primary shifted 0.875 m there), and rule 3's free opening L_ov - located linear between its 1 m samples
// - is where the verifier's samples cross 0. Sabotage SA48 (the verifier on the raw reference) moves both.
TEST_CASE("Z4 lane profile: the verifier and rule 3 classify a pair on the same free reference (ROADS ruling Z4-verify)", "[layer][lane_profile][roads]") {
    const auto g = z4_switch_graph();
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                             builtin_lane_profile_rules_de(), plan);
    solver.set_trace(true);
    std::optional<ComponentProfile> cp;
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) cp = solver.solve(i);
    REQUIRE(cp);
    const auto* n2 = note_of(*cp, 2, 12);
    REQUIRE(n2);
    const ProfileLanding* ld = nullptr;
    for (const auto& l : cp->landings) if (l.node_id == 2 && l.secondary_way == 12) ld = &l;
    REQUIRE(ld);
    REQUIRE_FALSE(ld->trace.empty());
    const auto at = [&](double dd) -> const ProfileLanding::TraceSample* {
        for (const auto& t : ld->trace) if (std::abs(t.dd - dd) < 1e-9) return &t;
        return nullptr;
    };
    const auto* t0 = at(0.0);
    REQUIRE(t0);
    REQUIRE(t0->valid);
    CHECK(t0->g_free == n2->g_free0);           // the node sample: one function, one value
    REQUIRE(n2->open_m > 0.0);
    const double x = std::ceil(n2->open_m);      // rule 3's first 1 m sample with g_free >= 0
    const auto* hi = at(x);
    const auto* lo = at(x - 1.0);
    REQUIRE(hi);
    REQUIRE(lo);
    double shift0 = 0, shift = 0;                // the primary is shifted at the node and where the pair opens (else the checks
    for (const auto& w : cp->ways)               // prove nothing)
        if (w.way_id == 10)
            for (const auto& q : w.offset)
                if (q.rule == ProfileRule::Relax && !q.f.knots.empty()) {
                    if (q.f.knots.front().s_m <= 0.0 && 0.0 <= q.f.knots.back().s_m) shift0 = std::max(shift0, std::abs(q.f.at(0.0)));
                    if (q.f.knots.front().s_m <= x && x <= q.f.knots.back().s_m) shift = std::max(shift, std::abs(q.f.at(x)));
                }
    CAPTURE(n2->open_m, lo->g_free, hi->g_free, shift0, shift, t0->g_free, n2->g_free0);
    CHECK(shift0 > 0.5);
    CHECK(shift > 0.01);
    CHECK(lo->g_free < 0.0);
    CHECK(hi->g_free >= 0.0);
    CHECK(std::abs(n2->open_m - ((x - 1.0) + (-lo->g_free) / (hi->g_free - lo->g_free))) < 1e-9);
}

// ROADS ruling B (2026-11-26): a fork 2 -> 5 -> 4 whose single-lane branch takes the outer lane of the 3-lane primary. At the node the
// overlap part's node slope is the linked lane's data slope (the centre leaves parallel to that lane: h0 = 0 within the 1 deg gate);
// the d_last' corner is replaced by a two-sided arc of the largest fitting radius.
RoadGraph ruling_b_fork() {
    return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {40, -8}}, {4, {400, -150}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))});
}

// Control in the test: the old node slope (landing_node_data_slope = false) gives h0 11.28 deg here; with the target's data slope
// h0 is 2e-8 deg.
TEST_CASE("B lane profile: at a lane-linked end the overlap part leaves parallel to the linked lane (ROADS ruling B)", "[layer][lane_profile][roads]") {
    const auto rules = builtin_lane_profile_rules_de();
    const auto s = solve_with(ruling_b_fork(), 12, rules);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    CAPTURE(n->node_slope_source, n->node_slope, n->node_slope_want, n->h0_deg, profile_fallback_name(s->cp.fallback));
    CHECK(s->cp.fallback == ProfileFallback::None);
    CHECK(n->node_slope_source == 1);
    CHECK(std::abs(n->node_slope - n->node_slope_want) < 1e-8);   // the slope is stored truncated to 1e-9
    CHECK(n->h0_deg >= 0.0);
    CHECK(n->h0_deg <= rules.landing_node_heading_tol_deg);
    auto old = rules;
    old.landing_node_data_slope = false;
    const auto so = solve_with(ruling_b_fork(), 12, old);
    REQUIRE(so);
    const auto* no = note_of(so->cp, 2, 12);
    REQUIRE(no);
    CAPTURE(no->h0_deg);
    CHECK(no->h0_deg > rules.landing_node_heading_tol_deg);   // control: the old node slope misses the gate
}

// The d_last' arc: at least the floor radius, inside the break-angle tolerance, and only away from the primary - the arc's knots
// never pull the overlap part toward 0 against its plain corner (ProfilePart::arc_plain).
// Recorded sabotage SA51: the deviation measured with the opposite sign (Fo - arc: only arcs toward the primary accepted) builds no arc
// here (arc_status 4: the corner is convex, every candidate pushes away) and the REQUIRE fails.
TEST_CASE("B lane profile: the d_last' corner becomes an arc away from the primary, within its tolerance (ROADS ruling B)", "[layer][lane_profile][roads]") {
    const auto rules = builtin_lane_profile_rules_de();
    const auto s = solve_with(ruling_b_fork(), 12, rules);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    CAPTURE(n->arc_status, n->arc_break_deg, n->arc_t_m, n->arc_r_m, n->arc_turn_deg, n->arc_dev_m, n->arc_tol_m);
    REQUIRE(n->arc_status == 2);
    CHECK(n->arc_r_m >= rules.landing_arc_floor_radius_m);
    CHECK(n->arc_dev_m <= n->arc_tol_m + 1e-12);
    CHECK(n->arc_tol_m <= rules.landing_arc_dev_mm_per_deg * n->arc_turn_deg / 1000.0 + 1e-12);
    CHECK(n->arc_tol_m <= static_cast<double>(rules.landing_arc_dev_max_mm) / 1000.0 + 1e-12);
    const ProfilePart* part = nullptr;
    for (const auto& w : s->cp.ways)
        if (w.way_id == 12) for (const auto& q : w.offset) if (!q.arc_plain.empty()) part = &q;
    REQUIRE(part);
    KnotFunction plain = part->f;
    plain.knots = part->arc_plain;
    const double lo = std::max(part->f.knots.front().s_m, plain.knots.front().s_m), hi = std::min(part->f.knots.back().s_m, plain.knots.back().s_m);
    double dmin = 0, dmax = 0;
    for (double st = lo; st <= hi; st += 0.05) {
        const double pv = plain.at(st), dv = part->f.at(st) - pv;
        const double away = pv > 0 ? dv : pv < 0 ? -dv : std::abs(dv);   // growing |value| = pushing away from the primary
        dmin = std::min(dmin, away); dmax = std::max(dmax, away);
    }
    CAPTURE(dmin, dmax);
    CHECK(dmin >= -1e-9);
    CHECK(dmax > 0.0);
    CHECK(dmax <= n->arc_tol_m + 1e-9);
    auto noarc = rules;
    noarc.landing_arc = false;
    const auto sn = solve_with(ruling_b_fork(), 12, noarc);
    REQUIRE(sn);
    const auto* nn = note_of(sn->cp, 2, 12);
    REQUIRE(nn);
    CHECK(nn->arc_status == 0);
}

// Rule 4 moves only the knots beyond D, which would squeeze the arc's far half: a way that must be compressed restores every
// arc part's plain corner first; a way that need not be keeps the arc.
// Recorded sabotage SA52: without the restore in apply_length_budget the compressed part keeps its arc knots and differs from the
// reference compressed from the plain corner (5 knots vs 4, arc_plain not cleared).
TEST_CASE("B lane profile: rule 4 restores the plain corner of an arc part before it compresses a way (ROADS ruling B)", "[layer][lane_profile][roads]") {
    const auto build = [](double len) {
        WayProfile w;
        w.way_id = 1;
        w.length_m = len;
        ProfilePart sec;
        sec.rule = ProfileRule::Secondary; sec.end = 0; sec.data_m = 20.0; sec.block_m = 10.0;
        sec.f = monotone_hermite({{0.0, 2.0, 0.0}, {10.0, 1.5, 0.0}, {16.0, 1.2, -0.05}, {24.0, 0.7, -0.07}, {45.0, 0.0, 0.0}}, 0.0, 0.0);
        sec.arc_plain = monotone_hermite({{0.0, 2.0, 0.0}, {10.0, 1.5, 0.0}, {20.0, 1.0, 0.0}, {45.0, 0.0, 0.0}}, 0.0, 0.0).knots;
        ProfilePart relax;
        relax.rule = ProfileRule::Relax; relax.end = 1;
        relax.f = monotone_hermite({{len - 30.0, 0.0, 0.0}, {len, 1.0, 0.0}}, 0.0, 0.0);
        w.offset = {sec, relax};
        return w;
    };
    auto roomy = build(100.0);
    const auto before = roomy;
    REQUIRE(apply_length_budget(roomy));
    CHECK(roomy.offset == before.offset);                     // nothing to compress: the arc stays, arc_plain kept
    auto tight = build(40.0);
    auto ref = tight;
    ref.offset[0].f.knots = ref.offset[0].arc_plain;
    ref.offset[0].arc_plain.clear();
    REQUIRE(apply_length_budget(tight));
    REQUIRE(apply_length_budget(ref));
    CAPTURE(tight.offset[0].f.knots.size(), ref.offset[0].f.knots.size(), tight.scale_start);
    CHECK(tight.scale_start < 1.0);
    CHECK(tight.offset[0].arc_plain.empty());
    CHECK(tight.offset == ref.offset);
}

// ROADS ruling 3 as amended 2026-11-26 (item 4): a fork 2 -> 2 whose single-lane branch takes no lane of the primary (the lane count
// does not drop, so the end is not lane-linked). The overlap part's node slope is the target's data secant at the node (the same data
// knots as source 2 at a lane-linked end), so the centre leaves the node along the data; with node slope 0 it leaves parallel to the
// branch's reference and the first data knot carries the whole heading difference (11.31 deg here).
// Recorded sabotage SA53: o_slope0 = 0 at the free end (source 3 still set) gives brk_node 11.31 deg and the brk_node CHECK fails.
TEST_CASE("B lane profile: a free node end leaves along the target's data slope (ROADS ruling 3 amended, item 4)", "[layer][lane_profile][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {40, -8}}, {4, {400, -150}}},
        {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))});
    const auto rules = builtin_lane_profile_rules_de();
    const auto s = solve_with(g, 12, rules);
    REQUIRE(s);
    const auto* n = note_of(s->cp, 2, 12);
    REQUIRE(n);
    CAPTURE(n->node_slope_source, n->node_slope, n->node_slope_want, n->brk_node_deg, n->brk_deg, n->brk_at_m, profile_fallback_name(s->cp.fallback));
    CHECK(s->cp.fallback == ProfileFallback::None);
    CHECK(n->node_slope_source == 3);
    CHECK(n->h0_deg < 0.0);                                       // not lane-linked: h0 is not measured
    CHECK(std::abs(n->node_slope - n->node_slope_want) < 1e-8);   // the slope is stored truncated to 1e-9
    CHECK(n->brk_node_deg < 1.0);
    auto old = rules;
    old.landing_free_node_data_slope = false;
    const auto so = solve_with(g, 12, old);
    REQUIRE(so);
    const auto* no = note_of(so->cp, 2, 12);
    REQUIRE(no);
    CAPTURE(no->brk_node_deg);
    CHECK(no->node_slope_source == 0);
    CHECK(no->brk_node_deg > 10.0);   // control: node slope 0 puts the heading difference into the first data knot
}

// ROADS R6 item 7 ruling (b'): a fork whose single-lane branch bends hard close to the node. The symmetric d_last' arc fits only
// T = 0.75 m (wider ones exceed the K1 cap beyond d_last'); lengthening the ramp-out side (Ta < Tb) keeps every check, K1 strict, and
// gives a much larger radius and a far smaller break. A second fork whose symmetric arc already has T = 4.5 m (over the gate) stays as
// it is; the gate is what keeps it: with the gate dropped the lengthened search re-picks it (and its break grows, 4.93 -> 5.48 deg).
// Recorded sabotage SA54: the gate test removed (every arc may lengthen) - the control fork's arc changes and its CHECKs fail.
// Recorded sabotage SA55: the corridor condition of the lengthened arc removed - the third fork takes the long arc and its
// "shorter than without the corridor" CHECKs fail.
TEST_CASE("B lane profile: a tight d_last' arc lengthens its ramp-out side, gated by its symmetric T (ROADS R6 item 7 (b'))", "[layer][lane_profile][roads]") {
    const auto fork = [](int lanes, int x5, int y5, int x4, int y4) {
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {x5, y5}}, {4, {x4, y4}}},
            {way(11, {1, 2}, oneway(lanes)), way(10, {2, 3}, oneway(lanes - 1)), way(12, {2, 5, 4}, oneway(1, "trunk_link"))});
    };
    const auto rules = builtin_lane_profile_rules_de();
    REQUIRE(rules.landing_arc_lengthen_below_t_m > 0.0);
    auto off = rules;
    off.landing_arc_lengthen_below_t_m = 0.0;
    off.landing_corridor_excess_m = 0.0;   // item 11 would re-pick this fork too: the item 7 baseline is without it
    const auto note = [](const RoadGraph& g, const LaneProfileRules& r) {
        const auto s = solve_with(g, 12, r);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        return *n;
    };
    const double k1 = rules.shift_max_m_per_m("trunk_link");
    {   // the tight arc
        const auto g = fork(3, 30, -4, 400, -300);
        const auto a = note(g, off), b = note(g, rules);
        CAPTURE(a.arc_t_m, a.arc_lo_m, a.arc_hi_m, a.arc_r_m, a.brk_deg, b.arc_t_m, b.arc_lo_m, b.arc_hi_m, b.arc_r_m, b.brk_deg, k1);
        REQUIRE(a.arc_status == 2);
        REQUIRE(b.arc_status == 2);
        CHECK(a.arc_t_m <= rules.landing_arc_lengthen_below_t_m);
        const double d1 = a.arc_lo_m + a.arc_t_m;                 // d_last': the symmetric arc is centred on it
        CHECK(std::abs(a.arc_hi_m - d1 - a.arc_t_m) < 1e-9);
        CHECK(std::abs(b.arc_lo_m - (d1 - b.arc_t_m)) < 1e-9);    // Ta on the node side
        CHECK(b.arc_hi_m - d1 > b.arc_t_m + 1.0);                 // Tb clearly longer
        CHECK(b.arc_r_m > 4.0 * a.arc_r_m);
        CHECK(b.brk_deg < 0.5 * a.brk_deg);
        CHECK(b.arc_dev_m <= b.arc_tol_m + 1e-12);
        CHECK(b.arc_r_m >= rules.landing_arc_floor_radius_m);
    }
    {   // the control: symmetric T over the gate, unchanged by the ruling
        const auto g = fork(2, 10, -4, 400, -30);
        const auto a = note(g, off), b = note(g, rules);
        CAPTURE(a.arc_t_m, a.arc_lo_m, a.arc_hi_m, a.brk_deg, b.arc_t_m, b.arc_lo_m, b.arc_hi_m, b.brk_deg);
        REQUIRE(a.arc_status == 2);
        CHECK(a.arc_t_m > rules.landing_arc_lengthen_below_t_m);
        CHECK(b.arc_t_m == a.arc_t_m);
        CHECK(b.arc_lo_m == a.arc_lo_m);
        CHECK(b.arc_hi_m == a.arc_hi_m);
        CHECK(b.brk_deg == a.brk_deg);
        auto wide = rules;                                        // the gate's own effect: a gate above T re-picks it
        wide.landing_arc_lengthen_below_t_m = 100.0;
        const auto w = note(g, wide);
        CAPTURE(w.arc_t_m, w.arc_hi_m, w.brk_deg);
        CHECK(w.arc_hi_m != a.arc_hi_m);
    }
    {   // ruling (i): the longest fitting candidate would take the centre out of frame_corridor_m beyond d_last'; a shorter
        // lengthened arc inside it is taken instead (not all-or-nothing)
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {20, -12}}, {4, {400, -300}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "tertiary"))});
        auto nocorr = rules;
        nocorr.landing_arc_lengthen_corridor = false;
        const auto a = note(g, off), b = note(g, rules), c = note(g, nocorr);
        CAPTURE(a.arc_t_m, a.arc_hi_m, a.brk_deg, b.arc_t_m, b.arc_hi_m, b.arc_r_m, b.brk_deg, c.arc_t_m, c.arc_hi_m, c.arc_r_m, c.brk_deg);
        REQUIRE(a.arc_status == 2);
        REQUIRE(b.arc_status == 2);
        REQUIRE(c.arc_status == 2);
        CHECK(a.arc_t_m <= rules.landing_arc_lengthen_below_t_m);
        const double d1 = a.arc_lo_m + a.arc_t_m;
        CHECK(b.arc_hi_m - d1 > a.arc_t_m);        // still lengthened
        CHECK(b.arc_hi_m < c.arc_hi_m - 1.0);      // but shorter than without the corridor
        CHECK(b.arc_r_m < c.arc_r_m);
        CHECK(b.arc_r_m > a.arc_r_m);
        CHECK(b.brk_deg < a.brk_deg);
    }
}

// ROADS R6 item 6 ruling B: a lane-linked fork whose single-lane branch leaves at 30 deg, so the free overlap closes at 4.56 m, before
// the first nose_step_m sample. Without a coarse data end the overlap part is the one-knot curve with node slope 0: the centre leaves
// the node 29.95 deg off the linked lane and I5 falls back. With the d_last' search anchored at the node, d_last' is the 4 m sample,
// the node slope is the lane's and the gates hold. A 20 deg fork of the same roads (overlap closing at 7.32 m, a coarse data end at
// 5 m) is the control: byte-identical with the switch on or off.
// Recorded sabotage SA56: the fine search disabled (its condition never true) - d_last_loc stays -1, h0 29.95 deg, fallback I5, and
// five CHECKs on the 30 deg fork fail (fallback, d_last_coarse, d_last_loc > 0, h0 <= 1 deg, g1 measured).
TEST_CASE("B lane profile: an overlap closing before the first nose_step_m sample ends its data on the fine samples (ROADS R6 item 6)", "[layer][lane_profile][roads]") {
    const auto fork = [](int x5, int y5) {
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {x5, y5}}, {4, {x5 + 400, y5 - 150}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(1)), way(12, {2, 5, 4}, oneway(1, "tertiary"))});
    };
    const auto rules = builtin_lane_profile_rules_de();
    REQUIRE(rules.landing_fine_data_end);
    const double nose = static_cast<double>(builtin_surface_plan_rules_de().nose_step_m);
    auto old = rules;
    old.landing_fine_data_end = false;
    {   // 30 deg: the overlap closes at 4.56 m
        const auto g = fork(26, -15);
        const auto s = solve_with(g, 12, rules);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        CAPTURE(n->open_m, n->d_last_coarse, n->d_last_loc, n->h0_deg, n->g1_dev_m, n->node_slope_source, profile_fallback_name(s->cp.fallback));
        CHECK(n->open_m < nose);
        CHECK(s->cp.fallback == ProfileFallback::None);
        CHECK(n->d_last_coarse == 0.0);
        CHECK(n->d_last_loc > 0.0);
        CHECK(n->d_last_loc < nose);
        CHECK(n->node_slope_source == 1);
        CHECK(n->h0_deg >= 0.0);
        CHECK(n->h0_deg <= 1.0);
        CHECK(n->g1_dev_m >= 0.0);
        CHECK(n->g1_dev_m <= 0.05);
        const auto so = solve_with(g, 12, old);
        REQUIRE(so);
        const auto* no = note_of(so->cp, 2, 12);
        REQUIRE(no);
        CAPTURE(no->d_last_loc, no->h0_deg, profile_fallback_name(so->cp.fallback));
        CHECK(no->d_last_loc < 0.0);                                  // control: no data end, the one-knot curve
        CHECK(no->h0_deg > rules.landing_node_heading_tol_deg);
    }
    {   // 20 deg: a coarse data end exists, the ruling does not apply
        const auto g = fork(28, -10);
        const auto a = solve_with(g, 12, rules), b = solve_with(g, 12, old);
        REQUIRE(a);
        REQUIRE(b);
        const auto* na = note_of(a->cp, 2, 12);
        const auto* nb = note_of(b->cp, 2, 12);
        REQUIRE(na);
        REQUIRE(nb);
        CAPTURE(na->open_m, na->d_last_coarse, na->d_last_loc);
        CHECK(na->d_last_coarse >= nose);
        CHECK(a->cp.fallback == b->cp.fallback);
        REQUIRE(a->cp.ways.size() == b->cp.ways.size());
        for (std::size_t i = 0; i < a->cp.ways.size(); ++i) {
            CHECK(a->cp.ways[i].way_id == b->cp.ways[i].way_id);
            CHECK(a->cp.ways[i].offset == b->cp.ways[i].offset);
        }
        CHECK(na->d_last_loc == nb->d_last_loc);
        CHECK(na->h0_deg == nb->h0_deg);
        CHECK(na->g1_dev_m == nb->g1_dev_m);
    }
}

// ROADS R6 item 10 ruling B: two tertiary forks whose symmetric d_last' arc uses its tolerance to the full and so takes the centre
// past frame_corridor_m beyond d_last' where the plain corner is inside it. In the first the corridor-limited symmetric arc
// (T 4.25 -> 1.75 m) keeps its 2 m break at or below landing_corridor_break_max_deg and replaces it; in the second the
// corridor-limited arc (T 1.25 m, break 19.2 deg) would exceed the key, so the arc stays as it was. With the key at 0 both forks
// keep their arcs.
// Recorded sabotage SA57: the break gate ignored (every corridor-limited arc taken) - the second fork takes the T 1.25 m arc, its
// break rises to 19.16 deg and the "unchanged" and "at most the key" CHECKs fail.
TEST_CASE("B lane profile: a symmetric d_last' arc is limited to the frame corridor when its break stays low (ROADS R6 item 10)", "[layer][lane_profile][roads]") {
    const auto fork = [](int x5, int y5) {
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {x5, y5}}, {4, {400, -150}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(1)), way(12, {2, 5, 4}, oneway(1, "tertiary"))});
    };
    const auto rules = builtin_lane_profile_rules_de();
    REQUIRE(rules.landing_corridor_break_max_deg == 10.0);
    auto off = rules;
    off.landing_corridor_break_max_deg = 0.0;
    auto any = rules;
    any.landing_corridor_break_max_deg = 45.0;
    const auto note = [](const RoadGraph& g, const LaneProfileRules& r) {
        const auto s = solve_with(g, 12, r);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        return *n;
    };
    {   // applied: the corridor-limited arc's break stays within the key
        const auto g = fork(30, -10);
        const auto a = note(g, off), b = note(g, rules);
        CAPTURE(a.arc_t_m, a.arc_r_m, a.brk_deg, b.arc_t_m, b.arc_r_m, b.brk_deg);
        REQUIRE(a.arc_status == 2);
        REQUIRE(b.arc_status == 2);
        const double d1 = a.arc_lo_m + a.arc_t_m;
        CHECK(b.arc_t_m < a.arc_t_m - 1.0);
        CHECK(std::abs(b.arc_lo_m - (d1 - b.arc_t_m)) < 1e-9);   // still symmetric about d_last'
        CHECK(std::abs(b.arc_hi_m - (d1 + b.arc_t_m)) < 1e-9);
        CHECK(b.arc_r_m < a.arc_r_m);
        CHECK(b.arc_r_m >= rules.landing_arc_floor_radius_m);
        CHECK(b.arc_dev_m <= b.arc_tol_m + 1e-12);
        CHECK(b.brk_deg <= rules.landing_corridor_break_max_deg);
        CHECK(b.brk_deg > a.brk_deg);                             // the price: a tighter arc
    }
    {   // kept: the corridor-limited arc would break above the key
        const auto g = fork(20, -10);
        const auto a = note(g, off), b = note(g, rules), c = note(g, any);
        CAPTURE(a.arc_t_m, a.brk_deg, b.arc_t_m, b.brk_deg, c.arc_t_m, c.brk_deg);
        REQUIRE(a.arc_status == 2);
        CHECK(b.arc_t_m == a.arc_t_m);
        CHECK(b.arc_lo_m == a.arc_lo_m);
        CHECK(b.arc_hi_m == a.arc_hi_m);
        CHECK(b.brk_deg == a.brk_deg);
        CHECK(b.brk_deg <= rules.landing_corridor_break_max_deg);
        CHECK(c.arc_t_m < a.arc_t_m);                             // the gate's own effect: a 45 deg key takes the corridor arc
        CHECK(c.brk_deg > rules.landing_corridor_break_max_deg);
    }
}

// ROADS R6 item 11 ruling (R-A): a landing whose result still breaks over landing_defect_break_deg gives up position, and only as much
// as needed. Forks whose symmetric arc (and item 7's corridor-limited lengthened arc) keeps a 2 m break over the defect level: with the
// key the (Ta, Tb) search runs again with the corridor widened by landing_corridor_excess_m and takes the candidate with the
// smallest excess past frame_corridor_m whose break is at most the defect level. Rows at or under the level, and rows with no candidate
// inside the cap, are unchanged; with the key at 0 nothing changes.
// Recorded sabotage SA58: the defect gate dropped (the search runs for every landing) - a fork at or under the level changes
// and the "unchanged" CHECKs fail.
TEST_CASE("B lane profile: a landing over the defect break may exceed the corridor by the item 11 key, never more (ROADS R6 item 11)", "[layer][lane_profile][roads]") {
    const auto rules = builtin_lane_profile_rules_de();
    REQUIRE(rules.landing_defect_break_deg == 20.0);
    REQUIRE(rules.landing_corridor_excess_m == 0.5);
    auto off = rules;
    off.landing_corridor_excess_m = 0.0;
    const auto note = [](const RoadGraph& g, const LaneProfileRules& r) {
        const auto s = solve_with(g, 12, r);
        REQUIRE(s);
        const auto* n = note_of(s->cp, 2, 12);
        REQUIRE(n);
        return *n;
    };
    int changed = 0, same = 0;
    for (const int x5 : {5, 6, 8, 10, 12})
        for (const int y5 : {-2, -3, -4, -6, -8})
            for (const int x4 : {200, 400}) {
                const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {5, {x5, y5}}, {4, {x4, -300}}},
                    {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 5, 4}, oneway(1, "tertiary"))});
                const auto a = note(g, off), b = note(g, rules);
                CAPTURE(x5, y5, x4, a.arc_status, a.brk_deg, b.arc_status, b.brk_deg, b.far_off_m, b.excess_m);
                if (a.arc_status == 0) continue;
                CHECK(b.brk_deg <= a.brk_deg + 1e-9);                       // no row gets a larger break
                if (b.rule_a == 0) {                                          // not replaced: exactly as today
                    CHECK(b.arc_lo_m == a.arc_lo_m);
                    CHECK(b.arc_hi_m == a.arc_hi_m);
                    CHECK(b.arc_r_m == a.arc_r_m);
                    ++same;
                    continue;
                }
                ++changed;
                CHECK(a.brk_deg > rules.landing_defect_break_deg);           // only a defective landing
                CHECK(b.brk_deg <= rules.landing_defect_break_deg + 1e-9);
                CHECK(b.excess_m <= rules.landing_corridor_excess_m + 1e-9); // the cap
                CHECK(b.excess_m >= 0.0);
                CHECK(b.arc_dev_m <= b.arc_tol_m + 1e-12);
                CHECK(b.arc_r_m >= rules.landing_arc_floor_radius_m);
            }
    CAPTURE(changed, same);
    CHECK(changed >= 1);
    CHECK(same >= 1);
}

// ROADS R6 item 13a (2026-11-29): I3's band is widened to the partner's counted free width over the stations of a rule-2 Relax width part.
// Recorded sabotage SA60: the widening removed (the I3 band is the band's own always)   -> I3-13a fails (the 6100 -> 6600 pair falls back on I3)
TEST_CASE("I3-13a lane profile: I3 admits the partner's width inside a rule-2 relax part and nowhere else", "[layer][lane_profile][roads]") {
    // two one-way ways meet at node 2: one wide lane of 6.1 m, one of 6.6 m. The relax moves each toward the other (half the 0.5 m
    // difference), so way 10 is 6.35 m wide at the node: above its own band (6.1 m, the free width widened over max_lane 6.0 m)
    // but inside the partner's 6.6 m
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(10, {1, 2}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "6.1"}}),
         way(11, {2, 3}, {{"highway", "trunk"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "6.6"}})});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    std::size_t index = plan.components.size();
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{10})) index = i;
    REQUIRE(index < plan.components.size());
    auto cp = solver.solve(index);
    CAPTURE(profile_fallback_name(cp.fallback), cp.report.margin[2]);
    CHECK(cp.fallback != ProfileFallback::I3);
    REQUIRE(cp.report.measured[2]);
    CHECK(cp.report.margin[2] >= 0.0);
    // the relax part carries the partner's counted free width
    const WayProfile* w10 = nullptr;
    std::size_t wi = 0;
    for (std::size_t i = 0; i < cp.ways.size(); ++i) if (cp.ways[i].way_id == 10) { w10 = &cp.ways[i]; wi = i; }
    REQUIRE(w10);
    std::size_t band = w10->width.size();
    const ProfilePart* relax = nullptr;
    for (std::size_t k = 0; k < w10->width.size(); ++k)
        for (const auto& pt : w10->width[k]) if (pt.rule == ProfileRule::Relax && !pt.taper && pt.partner_m >= 0.0) { band = k; relax = &pt; }
    REQUIRE(relax);
    CHECK(relax->partner_m == 6.6);
    CHECK(w10->band_width_m(band, w10->length_m) > 6.1 + 0.1);     // above the way's own band at the node
    CHECK(w10->band_width_m(band, w10->length_m) <= 6.6);
    // exactly the partner's width at the node passes; 1 mm more fails
    const double shift = 6.6 - w10->band_width_m(band, w10->length_m);
    auto bump = [&](double extra) {
        auto q = cp;
        for (auto& pt : q.ways[wi].width[band]) if (pt.rule == ProfileRule::Relax && !pt.taper) {
            for (auto& kn : pt.f.knots) if (kn.s_m >= q.ways[wi].length_m - 1e-9) kn.v_m += shift + extra;
            // the part is a linear/step ramp in the knots: keep the other knot, only the node value moves
        }
        return solver.check(index, q);
    };
    const auto at_partner = bump(0.0);
    CAPTURE(at_partner.margin[2]);
    CHECK(at_partner.margin[2] >= -1e-9);
    const auto over = bump(0.001);
    CAPTURE(over.margin[2]);
    CHECK(over.margin[2] < -0.0009);
    CHECK(over.margin[2] > -0.0011);
    // outside the part the band is the way's own: 1 mm above the own hi at a station beyond the relax ramp fails
    auto q = cp;
    ProfilePart extra;
    extra.rule = ProfileRule::Secondary;
    extra.f.knots = {{0.0, 0.001, 0.0}, {2.0, 0.001, 0.0}};   // a constant +1 mm over [0, 2] m, far from the node end
    q.ways[wi].width[band].push_back(extra);
    const auto outside = solver.check(index, q);
    CAPTURE(outside.margin[2]);
    CHECK(outside.margin[2] < 0.0);
}

// ROADS R6 item 13b (ruling 2026-11-29): the rule-2 relax target is the midpoint unless a side's relax part would pass the edge rate
// shift_max_m_per_m over the room it has; then it moves toward the squeezed side (a short stub) and the longer partner takes the rest.
// Recorded sabotage SA61: relax_weight returns 0.5 always (the plain midpoint)  -> I4-13b fails (the 3 m stub takes half of the difference)
TEST_CASE("I4-13b lane profile: a short stub's relax target moves toward the long partner, a node within the limit keeps the midpoint", "[layer][lane_profile][roads]") {
    // way 10 (40 m, 3.0 m) - node 2 - way 11 (3 m stub, 5.0 m) - node 3 - way 12 (40 m, 8.0 m), one-way, on a line
    const auto g = graph_of({{1, {-40, 0}}, {2, {0, 0}}, {3, {3, 0}}, {4, {43, 0}}},
        {way(10, {1, 2}, {{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.0"}}),
         way(11, {2, 3}, {{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "5.0"}}),
         way(12, {3, 4}, {{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "8.0"}})});
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    std::size_t index = plan.components.size();
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{11})) index = i;
    REQUIRE(index < plan.components.size());
    const auto cp = solver.solve(index);
    CAPTURE(profile_fallback_name(cp.fallback));
    const auto at = [&](std::int64_t id, bool end) {
        for (const auto& p : cp.ways) if (p.way_id == id) {
            double w = 0; for (std::size_t k = 0; k < p.width.size(); ++k) w += p.band_width_m(k, end ? p.length_m : 0.0);
            return w;
        }
        return -1.0;
    };
    // node 3: the stub (5.0 -> ?) meets way 12 (8.0 -> ?): one shared width
    const double stub3 = at(11, true), far3 = at(12, false);
    CAPTURE(stub3, far3);
    CHECK(std::abs(stub3 - far3) < 1e-6);
    CHECK(stub3 - 6.0 < 0.75);      // counted band widths plus shoulders: stub 6.0, way 12 9.0; the midpoint (7.5) would move the stub by 1.5 m
    CHECK(stub3 - 6.0 > 0.0);
    CHECK(9.0 - far3 > 1.5);        // the long partner takes the rest
    // node 2: way 10 (40 m, 3.0) against the stub: the stub is squeezed here too, the long way takes more than half
    const double a2 = at(10, true), s2 = at(11, false);
    CAPTURE(a2, s2);
    CHECK(std::abs(a2 - s2) < 1e-6);
    CHECK(a2 - 4.0 > 1.0);
    // a node within the limit keeps the midpoint exactly: two long ways
    const auto g2 = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(20, {1, 2}, {{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "3.0"}}),
         way(21, {2, 3}, {{"highway", "residential"}, {"oneway", "yes"}, {"lanes", "1"}, {"width:lanes", "4.0"}})});
    const auto b2 = RoadReferenceBuilder::make(g2);
    REQUIRE(b2);
    const auto plan2 = plan_road_surfaces(*b2, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver2(*b2, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                    builtin_lane_profile_rules_de(), plan2);
    std::size_t i2 = 0;
    for (std::size_t i = 0; i < plan2.components.size(); ++i)
        if (std::binary_search(plan2.components[i].ways.begin(), plan2.components[i].ways.end(), std::int64_t{20})) i2 = i;
    const auto cq = solver2.solve(i2);
    double w20 = 0, w21 = 0;
    for (const auto& p : cq.ways) {
        double w = 0; for (std::size_t k = 0; k < p.width.size(); ++k) w += p.band_width_m(k, p.way_id == 20 ? p.length_m : 0.0);
        (p.way_id == 20 ? w20 : w21) = w;
    }
    CHECK(w20 == 4.5);
    CHECK(w21 == 4.5);
}

// ROADS item 14 (2026-11-29): a rule-3 decay landing that rule 4 squeezed past the class's shift_max_m_per_m has its shift reduced to
// d_fit = limit x room / 2, so its ramp-out runs at the limit; a landing that fits is bit-identical. Fixture: a 20 m trunk_link branch
// leaving a 2-lane trunk (8.75 m counted width, landing d 4.375 m) at 40 degrees: a junction-class end whose ramp-out has about 19 m.
// Sabotage (cap removed): the landing keeps d 4.375, its rate 2 d / room = 0.46 passes the class limit and the component falls back on I4.
TEST_CASE("I14 lane profile: a short secondary landing is capped to the class shift limit over the room it has (ROADS item 14)", "[layer][lane_profile][roads]") {
    const auto solve_branch = [&](double branch_m) {
        const double ang = 0.70;
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {static_cast<int>(std::lround(branch_m * std::cos(ang))), -static_cast<int>(std::lround(branch_m * std::sin(ang)))}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        return solve_with(g, 12);
    };
    const auto s = solve_branch(20.0);
    REQUIRE(s);
    INFO("fallback " << profile_fallback_name(s->cp.fallback) << " capped " << s->cp.capped_landings.size());
    const double lim = builtin_lane_profile_rules_de().shift_max_m_per_m("trunk_link");
    REQUIRE(s->cp.capped_landings.size() == 1);
    const auto& cl = s->cp.capped_landings[0];
    CHECK(cl.way_id == 12);
    CHECK(cl.node_id == 2);
    CHECK(std::abs(cl.d_m - 4.375) < 1e-3);
    CHECK(cl.d_fit_m < cl.d_m);
    CHECK(std::abs(cl.d_fit_m - lim * cl.room_m / 2.0) < 1e-9);
    CHECK(std::abs(cl.gap_m - (cl.d_m - cl.d_fit_m)) < 1e-12);
    CHECK(s->cp.fallback == ProfileFallback::None);
    // the served ramp-out starts at d_fit and its slope never passes the limit
    double peak = 0, start = 0;
    for (const auto& w : s->cp.ways)
        if (w.way_id == 12)
            for (const auto& p : w.offset)
                if (p.rule == ProfileRule::Secondary && p.data_m < 0) {
                    start = std::max(std::abs(p.f.knots.front().v_m), std::abs(p.f.knots.back().v_m));
                    for (std::size_t k = 0; k + 1 < p.f.knots.size(); ++k)
                        for (int i = 0; i <= 64; ++i) {
                            const double a = p.f.knots[k].s_m, b = p.f.knots[k + 1].s_m, h = 1e-4;
                            const double s0 = a + (b - a) * (0.001 + 0.998 * i / 64.0);
                            peak = std::max(peak, std::abs(p.f.at(s0 + h) - p.f.at(s0 - h)) / (2 * h));
                        }
                }
    CHECK(std::abs(start - cl.d_fit_m) < 1e-9);
    CHECK(peak <= lim + 1e-6);
    // a branch with room for the full landing is not touched
    const auto l = solve_branch(30.0);
    REQUIRE(l);
    CHECK(l->cp.capped_landings.empty());
    CHECK(l->cp.fallback == ProfileFallback::None);
}

// ROADS item 16 (2026-11-30): a rule-2 relax part that rule 4 compressed past the way's I4 (i) limit is repaired where the way has the room:
// V-B lengthens it to the length at which it sits at the limit (the other end gives up what it does not need), V-C drops it and adds its
// value to the other end's rule-3 landing when the room beyond that landing is shorter than the part needs. Both judge by the I4 check's own
// expression (i4_slope_margin); a part within the limit is untouched and keeps today's uniform factor bit for bit.
// Fixtures: trunk ways of 3 / 2 / 4 lanes (a 0.875 m shift at each lane-count change), the middle way 10 m long.
// Sabotage (acting on every relax part, `viol = rr > 1e-9`): the passing-today case below gets a repair record / a changed factor.
namespace {
RoadGraph relax_chain(int la, int lb, int lc, int mid_len) {
    return graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {mid_len, 0}}, {4, {mid_len + 200, 0}}},
                    {way(11, {1, 2}, oneway(la)), way(10, {2, 3}, oneway(lb)), way(12, {3, 4}, oneway(lc))});
}
}  // namespace

TEST_CASE("I16 lane profile: V-B gives a violating relax part its room, the other end only what it needs (ROADS item 16)", "[layer][lane_profile][roads]") {
    const double lim = builtin_lane_profile_rules_de().shift_max_m_per_m("trunk");
    // one violating end (3 -> 2 lanes, the 2 -> 4 end passes): the part grows from 5 m to the length at the limit and the component solves
    const auto s = solve_with(relax_chain(3, 2, 4, 10), 10);
    REQUIRE(s);
    INFO("fallback " << profile_fallback_name(s->cp.fallback));
    REQUIRE(s->cp.relax_fixes.size() == 1);
    const auto& f = s->cp.relax_fixes[0];
    CHECK(f.variant == 'B');
    CHECK(f.way_id == 10);
    CHECK(f.end == 0);
    CHECK(std::abs(f.d_m - 0.875) < 1e-9);
    CHECK(f.len_after_m > f.len_before_m);
    CHECK(f.slope_after <= lim);
    CHECK(s->cp.fallback == ProfileFallback::None);
    // both ends violating: the half share each cannot reach the limit, nothing is repaired and the component still falls back on I4
    const auto h = solve_with(relax_chain(3, 2, 1, 10), 10);
    REQUIRE(h);
    CHECK(h->cp.relax_fixes.empty());
    CHECK(h->cp.fallback == ProfileFallback::I4);
}

TEST_CASE("I16 lane profile: V-C folds a squeezed relax part into the other end's landing (ROADS item 16)", "[layer][lane_profile][roads]") {
    // a 10 m trunk_link (2 lanes) leaves a 2-lane trunk at node 2 (its rule-3 landing) and meets a 3-lane way at node 4: the relax part
    // at node 4 has no room beyond the landing's data stretch, so it is dropped and its value joins the landing
    const double ang = 0.70;
    const int M = 10;
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {static_cast<int>(std::lround(M * std::cos(ang))), -static_cast<int>(std::lround(M * std::sin(ang)))}},
                             {5, {static_cast<int>(std::lround((M + 200) * std::cos(ang))), -static_cast<int>(std::lround((M + 200) * std::sin(ang)))}}},
        {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(2, "trunk_link")), way(13, {4, 5}, oneway(3, "trunk_link"))});
    const auto s = solve_with(g, 12);
    REQUIRE(s);
    INFO("fallback " << profile_fallback_name(s->cp.fallback));
    REQUIRE(s->cp.relax_fixes.size() == 1);
    const auto& f = s->cp.relax_fixes[0];
    CHECK(f.variant == 'C');
    CHECK(f.way_id == 12);
    CHECK(f.end == 1);
    CHECK(f.len_after_m == 0.0);
    CHECK(s->cp.fallback == ProfileFallback::None);
}

TEST_CASE("I16 lane profile: a relax part within the limit is untouched and keeps the uniform factor (ROADS item 16)", "[layer][lane_profile][roads]") {
    const auto s = solve_with(relax_chain(3, 2, 4, 16), 10);   // today's way: both parts squeezed to 16 / 60, still inside the limit
    REQUIRE(s);
    CHECK(s->cp.relax_fixes.empty());
    CHECK(s->cp.fallback == ProfileFallback::None);
    bool seen = false;
    for (const auto& w : s->cp.ways)
        if (w.way_id == 10) {
            seen = true;
            CHECK(w.scale_start == w.scale_end);
            CHECK(std::abs(w.scale_start - 16.0 / 60.0) < 1e-15);
        }
    CHECK(seen);
}
