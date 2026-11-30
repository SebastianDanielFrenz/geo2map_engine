// Street fidelity P3, layer 3: lateral placement (design docs/street_fidelity/p3_lane_surface_design.md section 2.4, vault
// G2M-037). For every surface component of the plan (road_surface_plan.h) the construction gives each way a lane profile: its free
// placement (resolve_cross_section_base) plus an offset c(s) and per-band width deltas, each a sum of C1 knot functions, built in the
// dependency order of 2.4 (rule 2 primary-primary nodes, rule 4 scaling, rule 3 secondaries in topological order). One checker
// (I1-I5) decides whether the component keeps it or takes the fallback.
//
// Phase R3: measurement only. Nothing served reads this; roads.geom stays encoding 10. Only + - * / and the det math; no iteration
// to convergence; nothing iterates an unordered container. Bounds and tolerances: the "profile" block of
// data/road_rules/de_lane_graph.json.
#pragma once
#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_lane_graph.h"
#include "g2m/layer/road_marking_table.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_surface_plan.h"
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace g2m {

struct LaneProfileRules {
    double max_shift_per_m = 0;          // I4 (ii) bound on |dc/ds| (ruling Q2); the design rate the parts are built at
    // ROADS ruling K1 (2026-11-23): the hard limit of I4 (i) (offset-part slope outside shared-overlap stretches), separate from the
    // design rate: rule 4 may compress a ramp past the rate it is built at; I4 (i) fails only above this. Per class group: the first
    // group listing the way's highway value, else the default.
    struct ShiftLimitGroup {
        std::vector<std::string> highways;   // exact highway values, ascending
        double value = 0;
        friend bool operator==(const ShiftLimitGroup&, const ShiftLimitGroup&) = default;
    };
    std::vector<ShiftLimitGroup> shift_max_groups;
    double shift_max_default_m_per_m = 0;
    double shift_max_m_per_m(const std::string& highway) const noexcept {
        for (const auto& g : shift_max_groups)
            for (const auto& x : g.highways) if (x == highway) return g.value;
        return shift_max_default_m_per_m;
    }
    std::int32_t min_lane_mm = 0, max_lane_mm = 0;   // I3 band (ruling Q3)
    std::int32_t overlap_tol_mm = 0;     // I1 / I5 (ruling Q5)
    std::int32_t continuity_tol_mm = 0;  // I2 (ruling Q5)
    std::int32_t max_knots = 0;          // a way's offset with more knots takes the fallback `knots` (ruling Q4)
    double max_shared_shift_per_m = 0;   // I4 (ii): the shear bound inside a shared-overlap stretch (ruling A)
    double shared_knot_min_step_m = 0;   // rule 3 knot refinement: the target sample step and the smallest knot spacing (ruling Q-a)
    std::int32_t shared_fit_tol_mm = 0;  // rule 3 knot refinement: max |Hermite - target| a segment may keep (ruling Q-a)
    double junction_open_rate = 0;       // rule 3: an end whose free overlap opens faster than this (|g(0)| / L_ov) is a junction (ruling c)
    std::int32_t max_merge_rounds = 0;   // ROADS ruling J2b: merge-and-re-solve rounds of conflicting components before fallback plan
    // ROADS ruling V1: a cycle in the interval order is solved by whole sweeps until no knot value moves by order_converge_m or more
    // between two sweeps, at most order_max_sweeps sweeps; not converged -> fallback plan
    double order_converge_m = 0;
    std::int32_t order_max_sweeps = 0;
    double frame_corridor_m = 0;         // ROADS ruling X3t: the hard corridor of the lane-profile frame (ReferenceFitLimits::hard_corridor_m)
    double join_floor_break_deg = 0;     // ROADS ruling 2026-11-25: ReferenceFitLimits::join_floor_break_deg
    double corner_corridor_last_resort_m = 0;   // ROADS item 15: ReferenceFitLimits::corner_last_resort_m (key optional, absent = 0 = today)
    // ROADS landing-shape ruling 2026-11-25, census gates only (nothing built reads them): g1 |built rule-3 centre - per-station
    // lane-linked target| over [0, d_last'], and g3 the residual to the way's own reference at d_last' above which a landing is listed
    std::int32_t landing_target_tol_mm = 0;
    std::int32_t landing_residual_list_mm = 0;
    // ROADS split47 ruling 2026-11-25 (C1), census gate only: the largest in-gap length of a shifted run edge of a two-component way
    std::int32_t split_shifted_edge_max_mm = 0;
    // ROADS ruling B (2026-11-26), census gate h0 only: at a lane-linked landing node end the resulting centre's heading stays within
    // this many degrees of the linked lane's heading at the node
    double landing_node_heading_tol_deg = 0;
    // census A/B only (no rules-file key): false restores the node slope 0 of the overlap part at a lane-linked landing end (pre-B)
    bool landing_node_data_slope = true;
    // census A/B only (no rules-file key): false restores the node slope 0 of the overlap part at an end that is not lane-linked
    // (before ROADS ruling 3 as amended 2026-11-26, item 4)
    bool landing_free_node_data_slope = true;
    // ROADS R6 item 6 (2026-11-27): at a lane-linked landing end whose free overlap closes before the first nose_step_m sample (no
    // coarse data end), d_last' is located on the shared_knot_min_step_m samples from the node (the d_last' search anchored at the
    // node), unless every overlap-part target in [0, d_last'] is 0; false = no data end there (the one-knot curve, node slope 0)
    bool landing_fine_data_end = false;
    // ROADS ruling B (2026-11-26), the d_last' end of a rule-3 landing: the corner between the data stretch and the ramp-out is
    // replaced by an arc tangent to both legs (two-sided), the largest radius that fits, at least landing_arc_floor_radius_m (the
    // 7a470b0 floor), deviating only away from the primary and by at most min(landing_arc_dev_mm_per_deg x the corner's break
    // angle, landing_arc_dev_max_mm) (I5's nose tolerance as a function of the break angle); a break of at most
    // join_floor_break_deg is kept (7a470b0), as is one no arc fits. The arc also keeps its heading between its legs' headings and,
    // beyond d_last' (outside the shared-overlap stretch, where I4 (i) applies), its slope within the class K1 limit or the plain
    // ramp-out's; rule 4 restores the plain corner before it compresses a way (ProfilePart::arc_plain)
    double landing_arc_floor_radius_m = 0;
    double landing_arc_dev_mm_per_deg = 0;
    std::int32_t landing_arc_dev_max_mm = 0;
    // ROADS R6 item 7 ruling (b'): when the symmetric arc's tangent length is at most this (0 = off), the ramp-out side may be
    // lengthened (Ta on the node side, Tb >= Ta beyond d_last', the same checks with the K1 cap strict, Tb inside the way's own
    // free length and short of its next junction node, and - ruling (i) - the centre inside frame_corridor_m beyond d_last'
    // wherever the plain corner is inside it); the largest radius (Ta + Tb) / 2 / tan(beta / 2) wins, else the symmetric arc stays
    double landing_arc_lengthen_below_t_m = 0;
    // ROADS R6 item 10 (ruling B, 2026-11-27): a symmetric d_last' arc is limited to frame_corridor_m (the centre inside it beyond
    // d_last' wherever the plain corner is inside it, as ruling (i)) only when that corridor-limited arc's largest 2 m heading break
    // over every 2 m window touching today's arc or the new one (0.25 m grid from station 0) stays at or below this many degrees; else, or with no arc inside the corridor, the arc stays.
    // 0 = off
    double landing_corridor_break_max_deg = 0;
    // ROADS R6 item 11 (ruling 2026-11-28): a landing whose result (the rules above) still has a 2 m heading break over
    // landing_defect_break_deg (item 7's defect level) may give up position: the (Ta, Tb) arc search runs again, without the lengthen
    // gate, with the corridor widened by up to landing_corridor_excess_m, and takes the candidate with the smallest excess past
    // frame_corridor_m (beyond d_last', where the plain corner is inside the corridor) whose break over every 2 m window of the curve is at most the
    // defect level; none inside the cap: the landing stays as found. landing_corridor_excess_m 0 = off
    double landing_defect_break_deg = 0;
    double landing_corridor_excess_m = 0;
    // test / census A/B only (no rules-file key): false drops the corridor condition of the lengthened arc (before ruling (i))
    bool landing_arc_lengthen_corridor = true;
    // census A/B only (no rules-file key): false keeps the d_last' corner as built before ruling B
    bool landing_arc = true;
    ContentHash content_sha256{};
    friend bool operator==(const LaneProfileRules&, const LaneProfileRules&) = default;
};
// Reads the "profile" block of a g2m.lane_graph_rules/1 file (strict: unknown or missing keys rejected, {value, source} entries with
// a source beginning "[assumed]" or "[measured]").
Result<LaneProfileRules> load_lane_profile_rules(std::span<const std::byte> json);
const LaneProfileRules& builtin_lane_profile_rules_de();
// The planar reference fit the lane profile uses for its frames: the served limits (chord bound from the road rules,
// curvature exceptions) plus smooth_interior_junctions (ROADS ruling AA1) and the hard corridor to the OSM line from the
// profile rules (ROADS ruling X3t).
ReferenceFitLimits lane_profile_fit_limits(const RoadRules& rules, const LaneProfileRules& profile);

// The station rounding of section 9 (ROADS ruling 3): metres along an entry to the station grid, in mm. Shared by
// lane_surface_record (open-interval ends, length, edge band) and served_boundaries, so both read the same interval ends.
inline std::int64_t lane_station_round_mm(double metres, std::int64_t step_mm) {
    return std::llround(metres * 1000.0 / static_cast<double>(step_mm)) * step_mm;
}
struct ProfileKnot {
    double s_m = 0, v_m = 0;
    double d_m = 0;   // dv/ds at the knot: read only by a Hermite function
    friend bool operator==(const ProfileKnot&, const ProfileKnot&) = default;
};
// Step: between two knots v_k + (v_k+1 - v_k) S((s - s_k) / (s_k+1 - s_k)) with S road_smooth_step (slope 0 at every knot).
// Hermite (rule-3 offset parts, ROADS ruling 3): the cubic Hermite through (s_k, v_k, d_k) and (s_k+1, v_k+1, d_k+1).
enum class KnotKind : std::uint8_t { Step = 0, Hermite = 1 };
// A C1 function over ascending knots; the first value before the first knot, the last after the last. Two knots at the same
// station are a step (never constructed).
// The value on one segment a <= s <= b (b.v_m when the segment is empty): the arithmetic of KnotFunction::at, shared with the
// allocation-free reader of a stored part (lane_part_value, road_lane_surface.h).
double knot_segment_value(KnotKind kind, const ProfileKnot& a, const ProfileKnot& b, double s) noexcept;
struct KnotFunction {
    KnotKind kind = KnotKind::Step;
    std::vector<ProfileKnot> knots;
    double at(double s) const noexcept;
    double slope(double s) const noexcept;
    // the largest |dv/ds| (Step: 2 |dv| / ds of a segment, at its midpoint; Hermite: the extremum of each segment's quadratic slope)
    double max_slope() const noexcept;
    // the knot's own slope when s is a knot station (Hermite), else slope(s)
    double slope_at_or_knot(double s) const noexcept;
    friend bool operator==(const KnotFunction&, const KnotFunction&) = default;
};

// A monotone cubic Hermite through ascending (s, v) knots (d ignored), Fritsch-Carlson: an interior knot takes the mean of its two
// secants when they have the same sign, else 0; the end slopes are given (d_first, d_last) and set to 0 when their sign differs from
// the end secant's; then per segment both slopes are limited to [0, 3] x the secant (0 on a flat segment), the box inside the
// Fritsch-Carlson monotonicity region - so no segment overshoots its two knot values. Closed form, + - * / and min only (no sqrt,
// no trig); slopes truncated toward zero to 1e-9 m/m, so the same knots give the same bits in any tile context.
KnotFunction monotone_hermite(const std::vector<ProfileKnot>& knots, double d_first, double d_last);

enum class ProfileRule : std::uint8_t { Relax = 2, Secondary = 3 };
// One term of a way's offset or of a band's width delta.
struct ProfilePart {
    KnotFunction f;                    // stations along the way's fitted reference, value in metres
    ProfileRule rule = ProfileRule::Relax;
    std::int64_t node_id = 0;          // the node the part was built for
    bool taper = false;                // a width ramp of a lane that begins / ends / splits (I3 is not checked over it)
    std::int8_t end = -1;              // 0: anchored at station 0, 1: at the way's end, -1: at an inner station (never scaled)
    // rule 2 Relax width part (ROADS item 13a): the counted free width, metres, of the partner the part was built toward at its node (a
    // continuing lane's own width, or the outer width of the pair a single lane meets); the I3 band of the way is widened to include it
    // over the part's stations. -1: none (every other part)
    double partner_m = -1;
    double data_m = -1;                // rule 3: the station where its data stretch (geometry, never scaled) ends; -1: no data stretch
    double block_m = -1;               // rule 3: the farthest station from its end where the data stretch blocks (g_free < 0, padded by
                                       // shared_knot_min_step_m); rule 4 keeps the other end's ramps out of [end, block_m]; -1: none
    // rule 3 offset parts: the ramp-out's class shift (taper.shift_m_per_m) and nose_step_m; rule 4 replaces a data tail it would
    // compress by that ramp-out (ROADS ruling T3) and then clears ramp_shift (0: nothing to replace)
    double ramp_shift = 0, ramp_step = 0;
    // rule 4 (ROADS ruling U1): a rule-3 offset part whose ramp-out became its share of the one transition between the two ends'
    // data stretches; rule 4 neither counts nor scales it again
    bool transition = false;
    bool read = false;                 // a width part rule 3 has read on a secondary leg: rule 4 never moves it again (ROADS item 3)
    // rule 3 offset part carrying the d_last' arc (ROADS ruling B): its knots without the arc (empty: no arc on this part). The arc
    // straddles the data end; rule 4 moves only the knots beyond it, which would squeeze the arc's far half and steepen it - so when
    // rule 4 has to compress a way it restores these knots first (the corner stays as built before ruling B)
    std::vector<ProfileKnot> arc_plain;
    friend bool operator==(const ProfilePart&, const ProfilePart&) = default;
};
struct WayProfile {
    std::int64_t way_id = 0;
    double length_m = 0;               // fitted reference length
    RoadCrossSection free;             // rule 1: the way's own tags
    std::vector<ProfilePart> offset;   // c(s) = sum, metres, positive left of the reference
    std::vector<std::vector<ProfilePart>> width;   // per band: width delta (m) = sum
    double scale_start = 1, scale_end = 1;         // rule 4: the factor the end's Relax parts were scaled by
    double relax_limit = 0;                        // ROADS item 16: the class shift_max_m_per_m for this way (0: unknown)
    // ROADS item 16: a rule-2 relax part rule 4 compressed past relax_limit and was repaired (V-B: lengthened to the limit; V-C: merged into
    // the other end's landing). Not serialized. len_*_m: the part's length before / after; slope_after: its served peak slope (V-C: 0).
    struct RelaxFix { std::int64_t way_id = 0; char variant = 'B'; std::int8_t end = 0; double d_m = 0, len_before_m = 0, len_after_m = 0, slope_after = 0; };
    struct RelaxFixes : std::vector<RelaxFix> { bool operator==(const RelaxFixes&) const noexcept { return true; } };   // a census record: never part of a profile's identity
    RelaxFixes relax_fixes;
    // ROADS item 16: the way's shared-overlap stretches [s_lo, s_hi] where the I4 (i) check does not apply (set before the final length budget; empty before).
    struct Exempt : std::vector<std::pair<double, double>> { bool operator==(const Exempt&) const noexcept { return true; } };
    Exempt i4_exempt;
    double offset_m(double s) const noexcept;
    double offset_slope(double s) const noexcept;
    double band_width_m(std::size_t band, double s) const noexcept;
    double band_width_slope(std::size_t band, double s) const noexcept;
    // d/ds of boundaries_at: the slope of every boundary from the parts (the free widths are constant along the way)
    bool boundary_slopes_at(double s, std::span<double> out) const noexcept;
    bool in_taper(std::size_t band, double s) const noexcept;
    // bands.size() + 1 boundaries, left to right, as RoadCrossSection::boundaries_at with c(s) and the width deltas
    bool boundaries_at(double s, std::span<double> out) const noexcept;
    std::size_t offset_knots() const noexcept;
    // max |dc/ds| (analytic slopes summed at every part segment midpoint and every metre)
    double max_offset_slope() const noexcept;
    friend bool operator==(const WayProfile&, const WayProfile&) = default;
};
// Rule 4: a way's length budget over its anchored parts (see road_lane_profile.cpp). False: fallback `length`. Exposed for tests.
bool apply_length_budget(WayProfile& p);

enum class ProfileFallback : std::uint8_t { None = 0, Plan = 1, Geometry = 2, I1 = 3, I2 = 4, I3 = 5, I4 = 6, I5 = 7, Rate = 8, Knots = 9, Angle = 10, Shear = 11, Length = 12, Mesh = 13, NoseOutsideComponent = 14,
                                       // ROADS R6 bake ruling (2026-11-27): the component's section-9 data exceeds a format limit
                                       // (LaneSurfaceLimits); decided in solve_lane_surfaces from the component's own data, so the
                                       // same in every tile that serves it
                                       OverLimit = 15 };
const char* profile_fallback_name(ProfileFallback f);
// Which of its three sources made a component fallback `plan` (R6 list, ROADS 2026-11-26). Not serialized: the served tile keeps
// ProfileFallback::Plan alone, so tile bytes do not depend on it. SurfacePlan: the surface plan already declined the component
// (SurfaceFallback); OrderCycle: its interval order has a cycle and cycle sweeps are off; MergeCap: it still conflicts with another
// component after max_merge_rounds.
enum class PlanFallbackSource : std::uint8_t { None = 0, SurfacePlan = 1, OrderCycle = 2, MergeCap = 3 };
const char* plan_fallback_source_name(PlanFallbackSource s);

// The one invariant checker's result. margin[k] (I1..I5 at k = 0..4): the bound minus the worst measured value (I1 / I2 / I5 metres,
// I3 metres to the nearer band edge, I4 per metre); negative = violated; `measured` false when the component has nothing to measure.
// I4 (ruling A): outside shared-overlap stretches |dc/ds| of every way; inside them the facing edge's lateral rate in the primary's
// frame. The shear (|dc/ds| of the secondary inside a stretch) has its own margin and fallback.
struct InvariantReport {
    double margin[5] = {0, 0, 0, 0, 0};
    bool measured[5] = {false, false, false, false, false};
    std::int64_t worst_way[5] = {0, 0, 0, 0, 0};
    double worst_s[5] = {0, 0, 0, 0, 0};
    // where the worst value of an invariant came from (census breakdown). I4: 1 the facing edge's rate in the primary's frame
    // (inside the shared overlap), 2 a way's slope outside the shared overlap from a rule-2 part, 3 from a rule-3 part, 4 from a
    // rule-3 ramp-out. I1: 1 a band width, 2 a closed-side abreast overlap, 3 a live interval's node sample, 4 a live interval
    // beyond the node, 5 the last metre before L_ov (0.1 m samples). I2: 1 a continue, 2 a Begin / End, 3 a group's edges, 4 a group's split sum.
    int worst_tag[5] = {0, 0, 0, 0, 0};
    // I6 (ROADS V3, R-1): the served mesh of every way, per fit stretch (no quad spans a stretch boundary), 1 m samples: no band narrower
    // than -overlap_tol_mm across the sample chord (tag 1, negative width) and no quad of a band with a triangle of signed area below
    // -overlap_tol_mm x the sample step (tag 2, fold; only where the band is wider than overlap_tol_mm). Counted, not a fallback reason
    // (ROADS ruling R-1: a meshing matter; `mesh` stays reserved).
    double i6_margin = 0;
    bool i6_measured = false;
    std::int64_t i6_worst_way = 0;
    double i6_worst_s = 0;
    int i6_worst_tag = 0;
    std::size_t i6_negative = 0, i6_folds = 0;   // census: offending band x sample-step counts
    bool split_sum_exact = true;       // I2: every Split / Join pair sums to the single lane's width in integer mm
    bool i1_rate = false;              // the worst I1 violation lies on an open side whose construction was rate-limited
    std::int64_t i1_partner_way = 0;   // census: the other way of a closed-side abreast I1 worst (worst_tag[0] 2), and its station
    double i1_partner_s = 0;
    double i1_free_ov = 0;             // census: the free (served map) overlap of that pair at that sample
    bool i1_shared_pair = false;       // census: that pair lies on the chains of a live shared interval (strict bound)
    std::size_t free_overlap_pairs = 0;   // census (ROADS ruling V2): way pairs whose free geometry overlaps by more than overlap_tol
                                          // on a closed side outside every shared interval (the R2 gap)
    double shear_margin = 0;           // max_shared_shift_per_m minus the largest shear
    bool shear_measured = false;
    ProfileFallback reason = ProfileFallback::None;   // the first failing invariant (I1 reported as Rate when i1_rate)
};
// Landing figures of one secondary end (census, acceptance): travel frame at the node, metres.
struct ProfileLanding {
    std::int64_t node_id = 0, secondary_way = 0, primary_way = 0;
    bool fork = false, live = false;   // live: a shared interval (nose, rejoin, junction) drove rule 3
    bool node_valid = false;
    double gap_node_m = 0;             // facing driving-lane edges apart at the node (+ apart, - overlapping)
    double centre_m = 0;               // the largest |linked lane centre - its partner lane's centre| at the node
    bool gap_valid = false;
    double min_gap_m = 0;              // the smallest solved facing gap from the node to the open end (I5 stations)
    double max_gap_m = 0;              // the largest
    std::size_t invalid = 0;           // I5 stations without a valid projection
    double open_m = 0;
    // ruling I5 (ii), census: a reached nose's solved facing gap at its located open end minus nose_gap_m (nose_valid false: none)
    bool nose_valid = false;
    double nose_residual_m = 0;
    double nose_free_m = 0, nose_dshift_m = 0;   // census: the free gap and the primary facing edge shift there
    double max_gap_at_m = 0, max_gap_free_m = 0, max_gap_dshift_m = 0;   // census: where max_gap_m is, its free gap and primary shift
    // census (ROADS ruling d_last'): the I1 margin (overlap_tol + solved gap) at its worst on 0.1 m samples over the last metre
    // before L_ov, and where; not checked
    bool lov_valid = false;
    double lov_i1_margin_m = 0, lov_at_m = 0;
    // census (ROADS item 2, report only): past the open end, while the facing non-counted bands ramp in (served geometry, design
    // 2.3), the gap between the two ways' facing outer edges every 0.5 m over the larger class edge_band_m; overs: samples below
    // -overlap_tol_mm. I1 abreast compares counted-lane extents only and skips open sides, so it does not see this.
    bool outer_valid = false;
    double outer_min_m = 0, outer_at_m = 0;
    std::size_t outer_overs = 0;
    // census (ROADS item 3, report only): the first secondary chain station (0.5 m samples, located linearly) where the solved lane
    // gap reaches w_p + w_s, the free facing non-counted widths of the two ways there; full_m < 0: not reached
    double full_m = -1, full_wsum_m = 0;
    // census views: the gore polygon (world x, y) - the secondary's solved facing lane edge from the node to the open end, then the
    // primary's facing lane edge back; empty without an open end
    std::vector<std::pair<double, double>> gore;
    // R4 (marking table): the gore polygon's samples - every metre from the node to the open end (valid gap samples only), the
    // solved facing gap and where each facing edge lies (way, station along its fitted reference, the facing side in refs order)
    struct GoreSample {
        double dd = 0, g_solved = 0;
        std::int64_t secondary_way = 0, primary_way = 0;
        double secondary_s = 0, primary_s = 0;
        bool secondary_left = false, primary_left = false;
        bool primary_valid = false;
    };
    std::vector<GoreSample> gore_samples;
    bool rate_clamped = false;
    // census trace (LaneProfileSolver::set_trace): the gap samples every 0.25 m from min(d_lo, d_last' - 3 m) to L_ov + 1 m, with the
    // secondary's rule-3 parts at this node (value and slope at the sample's way station, up to two parts); not checked
    struct TraceSample {
        double dd = 0, s = 0, g_free = 0, g_cur = 0, g_solved = 0, d_shift = 0, a_sol = 0, cos_theta = 1;
        bool valid = false;
        int parts = 0;
        double v[2] = {0, 0}, dv[2] = {0, 0};
        std::int64_t way_id = 0;   // the secondary chain's way at dd (0: none)
    };
    std::vector<TraceSample> trace;
    double trace_d_last_m = -1, trace_d_lo_m = -1;
};
struct ComponentProfile {
    std::int64_t id = 0;
    std::vector<WayProfile> ways;      // ascending way id
    std::size_t intervals = 0;         // live shared intervals placed by rule 3
    bool fork_merge = false;           // the component holds a secondary end that is not a junction (ROADS ruling 4b)
    std::size_t junctions = 0;         // intervals whose outcome is junction
    bool order_cycle = false;          // the interval dependency order has a cycle (ROADS ruling stale d_p; solved by sweeps, ruling V1)
    std::size_t order_sweeps = 0;      // ROADS ruling V1: sweeps run for a cycle (0: no cycle)
    double order_change_m = -1;        // ROADS ruling V1: the largest knot value change of the last sweep (-1: none; inf: parts differ)
    std::size_t late_writes = 0;       // rule-3 / decay parts placed on a way already read as a primary (census only)
    std::size_t late_width_writes = 0;  // width parts changed after rule 3 read them on a secondary leg (census only; ROADS item 3)
    std::size_t late_offset_writes = 0; // offset parts changed after rule 3 read them on a secondary leg (census only, information)
    std::size_t tangled = 0;           // lanes linked to two or more lanes that are themselves such lanes (no group, design 2.4 rule 2)
    bool rate_clamped = false;
    // census (ROADS ruling Q1): every Begin / End lane end rules 2 and 3 saw, once per (way, end, band); via: 0 a live shared interval,
    // 1 the way end continues through the node by a continue link, 2 by a rule-2 group, -1 neither (no width part: full width at the node)
    struct BeginEndRecord { std::int64_t way_id = 0; std::int8_t end = 0; std::uint8_t band = 0; std::int64_t node_id = 0; std::uint32_t degree = 0; std::int8_t via = -1; };
    std::vector<BeginEndRecord> begin_ends;
    std::size_t outer_overlap_landings = 0;   // census (ROADS ruling Q2, I1 (d) report only): placed landings with served outer overlap past the nose
    // census (ROADS ruling Z4-claim): reached intervals whose nose rule 3 located away from the plan's station, those located beyond the
    // plan's claim (not a fallback while on a way of the component) and the largest such forward move past the claim (metres)
    std::size_t nose_moved = 0, nose_beyond_claim = 0;
    double nose_beyond_claim_max_m = 0;
    // ROADS item 14: rule-3 decay landings (ramp-out parts) whose shift was capped to shift_max_m_per_m x room / 2 after rule 4; not a failure,
    // listed by the census as the residual class "capped landing". Not serialized. gap_m = d - d_fit, the primary-side edge mismatch left at the node.
    struct CappedLanding { std::int64_t way_id = 0, node_id = 0; std::int8_t end = 0; double d_m = 0, d_fit_m = 0, gap_m = 0, room_m = 0; };
    std::vector<CappedLanding> capped_landings;
    // ROADS item 16: the repaired rule-2 relax parts of this component's ways (census RLXF rows). Not serialized.
    std::vector<WayProfile::RelaxFix> relax_fixes;
    // ROADS item 15: corners the last-resort corner pass (corner_corridor_last_resort_m) accepted on this component's ways; listed by the census (RELC rows). Not serialized.
    struct RelaxedCorner { std::int64_t way_id = 0; double x_m = 0, y_m = 0, turn_deg = 0, deviation_m = 0; };
    std::vector<RelaxedCorner> relaxed_corners;
    // one per live interval rule 3 placed, ascending (node, secondary way)
    struct IntervalNote {
        std::int64_t node_id = 0, secondary_way = 0;
        bool clamped = false;          // unused since ruling A (rule 3 follows its target inside the overlap)
        double need_rate = 0;          // the largest |du/ds| of the targets (per metre)
        double class_rate = 0;         // 1 / taper.shift_m_per_m of the secondary's class (the ramp-out rate)
        bool node_target = false;      // c(0) came from linked lanes (else from the gap rule at the node)
        double overlap_m = 0;          // chain length of the shared-overlap stretch (0: none)
        double d_lo = -1, d_hi = -1;   // the stretch along the secondary chain (d_lo < 0: none)
        bool cos_node_valid = false, cos_last_valid = false;
        double cos_node = 1;           // cos(theta) at the node (d = 0)
        double cos_last = 1;           // at the last sample with g < 0
        double min_cos = 1;            // the smallest over the samples with g < 0
        bool angle = false;            // min_cos < shared_min_cos over the samples beyond the node (and the node when c(0) is free)
        // ROADS ruling 4b: g < 0 only at the node, c(0) not from linked lanes, theta(0) below shared_min_cos - a junction, not a
        // gore: no shared interval, no open sides, a plain end (rule3_decay); not a fallback, not a fork/merge for this layer
        bool junction = false;
        // census (ROADS ruling P2'): the cause - the open rate (c) and / or the plan's node-angle flag
        bool open_junction = false, angle_junction = false;
        // ROADS ruling (c): the free opening of the end. g_free(0) < 0: L_ov = the first g_free >= 0 crossing (linear between the
        // nose_step_m samples), open_rate = |g_free(0)| / L_ov (-1: no crossing up to the open end); g_free(0) >= 0: open_rate 0
        double g_free0 = 0, open_m = -1, open_rate = 0;
        // ROADS ruling Z4: the nose rule 3 and I5 use - located on rule 3's reference (the secondary's raw edge against the primary's
        // frozen edge) at nose_gap_m, near the plan's station (-1: the plan's station). nose_status 0 the plan's station (no primary
        // shift there), 1 located, 2 no crossing in the window (the plan's station kept); nose_beyond_claim_m > 0: located that far
        // past the plan's claim
        double nose_m = -1, nose_beyond_claim_m = 0;
        int nose_status = 0;
        double g_free_mean = 0;   // census only: the mean free gap over the valid rule-3 samples up to the open end
        // census only: the last g_free < 0 nose_step_m sample, the located d_last' (the data end of the overlap part) and the overlap
        // part's value at each (the ramp-out start on the coarse sample, and as built)
        double d_last_coarse = -1, d_last_loc = -1, push_coarse = 0, push_loc = 0;
        // census only (ROADS J2): the largest free overlap -g_free over the valid nose_step_m samples with g_free < 0, the chain
        // distance where the overlap part's ramp-out ends and where the d_p part's ends, that part's last data value
        double g_max = 0, fo_end = 0, fp_end = 0, fp_v = 0;
        // census only (ROADS LANDING row): the largest |target| (overlap part + d_p part) over the nose_step_m samples
        double max_shift = 0;
        // census only (ROADS landing design note): the centre's heading relative to the secondary's reference, atan((Fo + Fp)'),
        // sampled every 0.25 m from the node to 2 m past the later ramp-out end; brk_deg the largest change over any 2 m, at brk_at_m
        // (window start), and the relative heading at the node (head0_deg)
        double brk_deg = 0, brk_at_m = 0, head0_deg = 0;
        // census only (ROADS ruling B): the same largest 2 m change split by the window start - the node half (start below half of
        // d_last') and the rest - and gate h0: at a lane-linked end the angle between the centre and the linked lane at the node
        // (h0_deg -1: not lane-linked or not measured); node_slope the overlap part's node slope as built
        double brk_node_deg = 0, brk_far_deg = 0, h0_deg = -1, node_slope = 0;
        // node_slope_want: the slope asked of the Hermite (before its sign / 3 x secant limits); source 1 the linked lane's heading,
        // 2 the target's data slope (a linked lane unreadable), 3 the target's data slope at an end that is not lane-linked
        // (ruling 3 amended 2026-11-26), 0 node slope 0 (the census flag --landing-free-node-zero)
        double node_slope_want = 0; int node_slope_source = 0;
        // census only (ROADS ruling B, the d_last' arc): status 0 no corner (no located data end or no ramp-out), 1 break at most
        // join_floor_break_deg kept, 2 arc built, 3 kept: room too short for the floor radius, 4 kept: no arc within the deviation
        // tolerance away from the primary at or above the floor radius (or none keeping its heading between the legs' and, beyond
        // d_last', its slope within the class K1 limit or the plain ramp-out's), 5 built, then dropped: a ramp-out cap at or before
        // the arc's end fell back to the plain curve; the corner's 2 m break angle, the arc's tangent length,
        // radius, turn, largest deviation and its tolerance; [arc_lo_m, arc_hi_m] the replaced stretch (chain distance)
        int arc_status = 0;
        // census only (ROADS R6 item 11): the largest |centre| (overlap part + d_p part, the offset from the way's reference = the OSM
        // line) over [d_last', the ramp-out end]; excess_m the largest amount by which it passes frame_corridor_m there where the
        // plain corner is inside it (0: none); rule_a 1 when the item 11 search replaced the arc
        double far_off_m = 0, excess_m = 0; int rule_a = 0;
        double arc_break_deg = 0, arc_t_m = 0, arc_r_m = 0, arc_turn_deg = 0, arc_dev_m = 0, arc_tol_m = 0, arc_lo_m = -1, arc_hi_m = -1;
        // census only: g1 inside the arc's stretch, the largest |built centre - target| there (restated gate: <= the landing target
        // tolerance plus arc_tol_m)
        double g1_arc_m = 0, g1_arc_at_m = 0;
        // census only (ROADS landing-shape ruling 2026-11-25, gates g1-g3) over the landing [0, d_last'] (g1_dev_m -1: no overlap
        // stretch): g1 the largest |built centre (overlap part + d_p part) - per-station lane-linked target| on the
        // shared_knot_min_step_m samples, at g1_at_m; g2 the largest station past either facing side's open interval (a facing part
        // still served there), at g2_at_m; g3 |built centre| at d_last', the residual to the way's own reference
        double g1_dev_m = -1, g1_at_m = 0, g2_short_m = 0, g2_at_m = 0, g3_resid_m = 0;
        // ROADS rule c (2026-11-25): primary_need_m the primary-chain station of the projection of the secondary's point at d_last'
        // (linear between the fine samples; -1: no valid projection) - solve_lane_surfaces extends the primary's open interval to
        // cover it; census: fa_max_m the largest primary station over the samples in (0, d_last'], g2_sec_m g2's secondary-side
        // part alone (the census judges the primary side against the extended interval)
        double primary_need_m = -1, fa_max_m = -1, g2_sec_m = 0;
        // census only (ROADS ruling S2): where the overlap part's (ramp_o) and the d_p part's (ramp_p) ramp-out went when the data
        // reached the chain end: -1 the data stopped before the chain end (or no last leg), 0 not at the chain end, 1 placed on the
        // same way beyond the chain stop, 2 the way ends at the stop at a node of degree >= 3 (dropped, as before), 3 the way ends at
        // a plain two-way joint (dropped; reported, not continued)
        int ramp_o = -1, ramp_p = -1;
        // census only (ROADS ruling S3): the ramp-out ended early at a node of degree >= 3 - 0 no, 1 at a chain leg's start node, 2 at
        // a junction on the way beyond an S2 chain stop
        int cap_o = 0, cap_p = 0;
    };
    std::vector<IntervalNote> notes;
    // One per secondary way a shared-overlap stretch lies on (ascending node, interval way, way, s_lo). Shear figures filled by check.
    struct SharedStretch {
        std::int64_t node_id = 0, secondary_way = 0, way_id = 0;
        double s_lo = 0, s_hi = 0;     // stations along the way's fitted reference
        double max_shear = 0;          // the largest |dc/ds| inside
        double over_half_m = 0;        // metres with |dc/ds| > 0.5
        double over_one_m = 0;         // metres with |dc/ds| > 1.0
        double max_edge_rate = 0;      // the facing edge's lateral rate in the primary's frame (I4 ii), per interval
    };
    std::vector<SharedStretch> stretches;
    std::size_t max_offset_knots = 0;
    ProfileFallback fallback = ProfileFallback::None;
    PlanFallbackSource plan_source = PlanFallbackSource::None;   // set exactly when fallback == Plan
    InvariantReport report;
    std::vector<ProfileLanding> landings;
};

// Solves the components of `plan` (made by plan_road_surfaces over the same builder and rules). Not thread safe (caches).
class LaneProfileSolver {
public:
    LaneProfileSolver(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneGraphRules& lg_rules,
                      const SurfacePlanRules& surface_rules, const LaneProfileRules& rules, const SurfacePlan& plan);
    ~LaneProfileSolver();
    LaneProfileSolver(const LaneProfileSolver&) = delete;
    LaneProfileSolver& operator=(const LaneProfileSolver&) = delete;
    // Rules 1-4 for plan.components[index]; fallback Plan / Geometry / Knots are set here, the invariants are not checked.
    ComponentProfile construct(std::size_t index) const;
    // The one checker (I1-I5) over `profile` (tests may alter it first); also fills profile.landings.
    InvariantReport check(std::size_t index, ComponentProfile& profile) const;
    // construct + check; a failing invariant sets fallback to its reason.
    ComponentProfile solve(std::size_t index) const;
    // the same for any component of the plan's graph (ROADS ruling J2b: a merged component)
    ComponentProfile solve(const SurfaceComponent& component) const;
    // census only: fill ProfileLanding::trace (costly; off by default)
    void set_trace(bool on);
    // R5 serving (design 2.3 / 2.7): the way's boundaries from `p` (the free cross-section when null) with the facing non-counted
    // bands absent inside an open interval and ramping in over the class edge_band_m outside it (smooth step); an interval whose
    // nodes all lie in `closed` is not open. False when the way has no cross-section or out has the wrong size.
    // With a finite `entry_cut_m` (the entry's cut station along the way) every open-interval end is rounded as the entry's section 9
    // record stores it: cut + lane_station_round_mm(end - cut, station_step_mm) (ROADS ruling 3: the record is what is served).
    bool served_boundaries(std::int64_t way_id, const WayProfile* p, const std::vector<std::int64_t>& closed, double s, std::span<double> out,
                           double entry_cut_m = std::numeric_limits<double>::quiet_NaN(), std::int64_t station_step_mm = 1) const;
    // R5 serving: the way's open intervals as served_boundaries applies them - stations along the fitted reference (metres), an
    // interval whose nodes all lie in `closed` dropped; ascending (left, from_m). The facing bands ramp in over edge_band_m(way)
    // outside each interval (smooth step).
    std::vector<OpenInterval> served_open(std::int64_t way_id, const std::vector<std::int64_t>& closed) const;
    double edge_band_m(std::int64_t way_id) const;
    // the component's junction-only nodes (ROADS ruling 4b), ascending: the `closed` argument above
    std::vector<std::int64_t> junction_nodes(const ComponentProfile& profile) const;
    // R4 (design 2.6 / 2.7, road_marking_table.h): the marking runs of every interior boundary touching a counted lane of every way
    // of a checked profile (check / solve filled its landings), and its gore areas. A fallback component gets no runs.
    // With `shared` (ROADS C2 ruling): the gore and open sides of the component's ways are the stretches listed there for each way
    // (every owner's, its own included) instead of its own landings' and its own counted open intervals; gore areas,
    // gore_stretches and open_stretches stay the component's own.
    ComponentMarkings markings(const SurfaceComponent& component, const ComponentProfile& profile, const MarkingTable& table,
                               const WayEdgeStretches* shared = nullptr) const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ROADS ruling J2b (design 2.5): the claims are a free estimate that decides the first partition. After placement, two components
// conflict when parts of both are live on the same way over overlapping station intervals (a part's support: its knot span, widened
// to the way end on a side where it holds a nonzero value). The conflicting components of a round are merged (union-find over the
// round: the result does not depend on order; a merged component is the union of ways and nodes, its id the smallest member id,
// its extent the union bbox's diagonal) and re-solved; repeated to a fixed point, at most max_merge_rounds rounds. A merged
// component over component_max_ways / component_max_extent_m takes the fallback plan (over_ways / over_extent, as in the plan); a
// component still conflicting after the cap takes the fallback plan. Both components of a conflict contain the way (parts are only
// placed on a component's own ways), so every tile that holds the way discovers both.
// I4 (ii) for one sample pair (ROADS ruling L2, 2026-11-23): the margin of the solved gap's rate |dg_solved| / da against
// max(max_shift_per_m, the free gap's own rate |dg_free| / da over the same pair). da = |a_sol1 - a_sol0| > 0.
double i4_pair_margin(double max_shift_per_m, double g_free0, double g_solved0, double g_free1, double g_solved1, double da) noexcept;
// I2 at one continuation joint (ROADS ruling P4a, 2026-11-23, the L2 principle): the margin of the solved cross-section step against
// max(ctol, the free step at the same joint) - the fallback serves the free step, the solve may not add to it.
double i2_joint_margin(double ctol, double free_step, double solved_step) noexcept;
// I1 on a closed-side abreast pair (ROADS ruling V2, 2026-11-23, the L2 principle): the margin of the solved overlap against
// max(overlap_tol, the free overlap of the same sample pair) for a pair off every shared interval - the fallback serves the free
// overlap, the solve may not add to it. A pair on the chains of a live shared interval keeps the strict overlap_tol.
double i1_pair_margin(double overlap_tol, double free_overlap, double solved_overlap, bool shared_pair) noexcept;
// The station rule of a shared pair (ROADS ruling X2, 2026-11-23): a sample is on a live shared interval only if its chain
// distance from the interval's node is within the interval's reach (the node to the end of its last part on the secondary
// chain, ramp-out included); a V2 shared pair has both stations in reach. Chain membership alone is not enough.
bool i1_station_in_reach(double chain_distance_m, double reach_m) noexcept;
// I2 split_sum_exact (ROADS ruling Y0', 2026-11-23): a bookkeeping check on share(). Each pair lane's realized width w is taken back
// to the frame share() produced it in (w x k, k = the lane's I2 frame factor: cos(theta(0)) for a Q-b scaled secondary end, else 1) and
// rounded to integer mm; the pair's shares must sum to the single lane's (single_mm, the same way). Never the realized widths themselves.
bool i2_split_sum_exact(std::int64_t single_mm, std::span<const double> pair_width_m, std::span<const double> pair_frame_k) noexcept;
// I5 at one station dd of a live landing (ROADS ruling M2, 2026-11-23): the margin of the solved facing gap g against
// [-tol, upper]. upper = nose_gap_m + nose_gap_excess_max_m at a reached nose's located station `open` and at the stations within one
// nose_step_m before it (open - nose_step_m <= dd <= open); further back, or with no reached nose, upper = nose_gap_m + tol.
double i5_station_margin(const SurfacePlanRules& rules, double tol, double g, double dd, double open, bool reached) noexcept;
struct MergedProfiles {
    std::vector<SurfaceComponent> components;   // the final partition, ascending id
    std::vector<ComponentProfile> profiles;     // parallel to components
    std::vector<std::int32_t> merge_round;      // parallel: 0 an original component, k the round it was merged in
    std::vector<std::size_t> merged_per_round;  // per round: the number of components merged away (members of a merge)
    std::int32_t rounds = 0;                    // rounds that found a conflict
    std::size_t unresolved = 0;                 // components still conflicting after the cap (fallback plan)
    std::size_t parts_overlap_across_components = 0;   // after the fixed point: way stretches live in two components (must be 0)
};
// The live support [lo, hi] of a profile part on a way of length `len`; false when every knot is 0.
bool profile_part_support(const ProfilePart& part, double len, double& lo, double& hi);
MergedProfiles solve_components(const LaneProfileSolver& solver, const SurfacePlan& plan, const SurfacePlanRules& surface_rules,
                                const LaneProfileRules& rules);
// The merge step itself (ROADS ruling K3: testable without a solver): `components` with their solved `profiles` (parallel), `resolve`
// solves a merged component. solve_components is this with the plan's components, solver.solve(i) and solver.solve(merged).
MergedProfiles merge_components(std::vector<SurfaceComponent> components, std::vector<ComponentProfile> profiles,
                                const std::function<ComponentProfile(const SurfaceComponent&)>& resolve,
                                const SurfacePlanRules& surface_rules, const LaneProfileRules& rules);
} // namespace g2m
