// Street fidelity P3, layer 2 planning (design docs/street_fidelity/p3_lane_surface_design.md sections 2.3 and 2.5, vault
// G2M-037): the shared interval of every secondary way end at a fork or merge, the length each way end claims at its node, which
// ways are anchored, and the surface components those claims tie together.
//
// Phase R2/R2b: measurement only (R2b applies ROADS' rulings Q1-Q3, the cycle rule and the fallback). Nothing served reads this; the census (g2m_lane_census --surfaces) prints it. Everything is a pure
// function of the graph, the road rules (cross-sections, class tapers), the lane graph and the "surface" block of
// data/road_rules/de_lane_graph.json. Only + - * / and the det math; nothing iterates an unordered container.
#pragma once
#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/layer/road_lane_graph.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_cross_section.h"
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {

struct SurfacePlanRules {
    double nose_gap_m = 0;               // the nose: the first station where the facing lane edges are this far apart
    std::int32_t nose_step_m = 0;        // station step of the nose search
    double nose_gap_excess_max_m = 0;    // ruling M2: I5's upper bound at and one nose_step_m before the nose is nose_gap_m + this
    std::int32_t shared_max_m = 0;       // the search gives up here (nose not reached)
    std::int32_t relax_m_per_m = 0;      // primary-primary relax length per metre of boundary offset
    std::int32_t relax_min_m = 0, relax_max_m = 0;
    double relax_zero_offset_mm = 0;     // Q1: a join whose linked boundaries and lane widths all match within this claims no relax
    std::int32_t component_max_ways = 0;     // go criterion bounds (census)
    std::int32_t component_max_extent_m = 0;
    double projection_invalid_max_fraction = 0;   // N1 rule 4: more invalid nose-search samples than this share -> bad_projection
    // ROADS ruling P2' (2026-11-23): an end whose free tangents at the node meet below this cosine is flagged a junction (kept as is);
    // the same value bounds the lane profile's rule-3 angle check (moved here from the profile block, one number)
    double shared_min_cos = 0;
    // ROADS R6 item 8 (2026-11-27): the longest stretch ROADS rule c may carry a primary's open interval across an at-grade chain stop
    // onto the primary's continuation (SharedInterval::primary_carry); a rounding remainder, not a junction opening
    double at_grade_carry_max_m = 0;
    // ROADS R6 item 9 (2026-11-26, owner reference 4000567): the counted lane a merge.add / fork.drop adds or drops on its single arm
    // (and on the plain degree-2 continuation of that arm within aux_lane_walk_max_m, see aux_lane_bands) takes lane_mm instead of
    // the class default (outer_lane_mm), and the shoulder band next to it on its outer side takes shoulder_mm, where the way's tags
    // set neither width (provenance Inferred). Per class group: the first group listing the way's highway value; none = unchanged.
    struct AuxLaneGroup {
        std::vector<std::string> highways;   // exact highway values, ascending
        std::int32_t lane_mm = 0, shoulder_mm = 0;
        friend bool operator==(const AuxLaneGroup&, const AuxLaneGroup&) = default;
    };
    std::vector<AuxLaneGroup> aux_lane_groups;
    std::int32_t aux_lane_walk_max_m = 0;
    const AuxLaneGroup* aux_lane_group(std::string_view highway) const noexcept;
    ContentHash content_sha256{};
    friend bool operator==(const SurfacePlanRules&, const SurfacePlanRules&) = default;
};
// Reads the "surface" block of a g2m.lane_graph_rules/1 file: unknown or missing keys rejected, every entry {value, source} with a
// value in range (nose_gap_m and relax_zero_offset_mm numbers, the rest integers) and a source beginning with "[assumed]" or "[measured]".
Result<SurfacePlanRules> load_surface_plan_rules(std::span<const std::byte> json);
const SurfacePlanRules& builtin_surface_plan_rules_de();
// ROADS ruling P2: the one node-tangent cosine of a secondary against its primary - the dot product of the two unit tangents
// (s_dx, s_dy) and (p_dx, p_dy), both walking away from the node. Used by the plan (pass 1, the node sample) and by the lane
// profile's rule 3 (gap_at, every sample).
double node_tangent_cos(double s_dx, double s_dy, double p_dx, double p_dy) noexcept;

// Why a chain walk stopped (N1, design 2.3): its length limit, no outgoing link for any of its lanes (or no way to continue on),
// an at-grade node, the partner chain, or a missing stretch / sample.
enum class ChainStop : std::uint8_t { Limit = 0, DeadEnd = 1, AtGrade = 2, Partner = 3, Missing = 4 };
const char* chain_stop_name(ChainStop s);
// One way of a chain: entered at `ref`, walked along the refs when `leaves`; chain distances [from_m, to_m].
struct ChainLeg {
    std::int64_t way_id = 0;
    std::uint32_t ref = 0;
    bool leaves = false;
    double from_m = 0, to_m = 0;
    double ref_m = 0;   // the way station of node `ref` (filled by plan_road_surfaces; read by the open-interval builder)
};

// The shared interval of one secondary way end: from the node along the secondary chain and its partner primary chain to the nose.
struct SharedInterval {
    std::int64_t node_id = 0;
    LaneGraphEnd secondary, primary;   // the partner: the nearest primary end on the secondary's side of the node
    bool fork = false;                 // the two ends leave the node (else they arrive: a merge)
    bool secondary_left = false;       // in the walk direction (away from the node) the secondary lies left of the primary
    bool reached = false;
    double nose_m = 0;                 // nose station from the node (shared_max_m when not reached)
    double min_gap_m = 0;              // the smallest sampled facing-edge gap before the nose
    std::vector<std::int64_t> secondary_ways, primary_ways;   // the ways each chain crossed up to the nose (the first is the end's)
    bool fit_failed = false;           // a chain way had no served fit: its polyline was used
    bool no_partner = false;           // no primary end on the secondary's side, or (same_way) the partner is the same way
    bool same_way = false;             // Q2: the partner primary is another end of the secondary's own (closed) way
    // ROADS ruling P2': the node sample's tangent cosine (free geometry, node_tangent_cos); below shared_min_cos the end is flagged
    // a junction (angle_junction) and nothing else changes - rule 3 places nothing there and raises no angle fallback
    bool cos_node_valid = false;
    double cos_node = 1;
    bool angle_junction = false;
    // Q3, a not-reached interval: the secondary chain ends on the primary chain (rejoin: the whole secondary is a lane group of the
    // primary's surface, no nose) or it does not (the node falls back).
    bool rejoin = false;
    std::int64_t rejoin_node = 0;
    double rejoin_m = 0;               // the secondary chain's length up to the rejoin node
    // Census diagnostics (not read by the plan): the walked chain lengths and the node each walk stopped at (0 = it ran
    // to its length limit or the window edge).
    double secondary_chain_m = 0, primary_chain_m = 0;
    std::int64_t secondary_stop_node = 0, primary_stop_node = 0;
    ChainStop secondary_stop = ChainStop::Limit, primary_stop = ChainStop::Limit;
    std::vector<ChainLeg> secondary_legs, primary_legs;
    // ROADS R6 item 8 (2026-11-27): where the primary chain stops at an at-grade node, the leg the open interval may be carried onto:
    // the continuation - the same way through the node, else the one arm whose direction meets the walk direction at or above
    // shared_min_cos - provided no other arm at the node leaves on the facing side. from_m = primary_chain_m, to_m = from_m + the
    // shorter of at_grade_carry_max_m and the continuation's length to its next node. Empty otherwise. Only ROADS rule c's
    // extension reads it (the open interval reaches it only when primary_open_m exceeds primary_chain_m).
    std::vector<ChainLeg> primary_carry;
    // N1 rule 3: how far along each chain the facing side is open (nose, or the rejoin for a lane group; 0 when neither).
    double secondary_open_m = 0, primary_open_m = 0;
    // N1 rule 4: nose-search samples whose gap is below -(primary paved width): invalid projections.
    std::int32_t projection_samples = 0, projection_invalid = 0;
    bool bad_projection = false;
    // R2d ruling P2, a not-reached interval: a chain stops at an at-grade node (the secondary, or the primary first) before the nose:
    // one paved surface up to that node, open facing sides from the node to `junction_m` on both chains, no nose, no fallback.
    bool to_junction = false;
    std::int64_t junction_node = 0;
    double junction_m = 0;
};

// Why a node or component is built by the one fallback (plain separate ribbons) instead of a shared surface.
enum class SurfaceFallback : std::uint8_t { None = 0, NoRejoin = 1, Cycle = 2, OverWays = 3, OverExtent = 4, Truncated = 5, BadProjection = 6 };
const char* surface_fallback_name(SurfaceFallback f);
struct SurfaceFallbackNode {
    std::int64_t node_id = 0;
    SurfaceFallback reason = SurfaceFallback::None;
    std::int64_t way_id = 0;           // the secondary way that caused it
};

// The claim of one way end (design 2.4): max(relax, nose) + taper.
struct SurfaceEndClaim {
    double relax_m = 0;      // primary-primary relax from the linked boundary offset (clamped; 0 when relax_zero)
    double relax_offset_m = 0;   // the offset the relax was read from (0: no linked lanes)
    double boundary_diff_m = 0;  // Q1: the largest linked lane-boundary difference at the node
    double width_diff_m = 0;     // Q1: the largest linked lane-width difference at the node
    bool relax_zero = false;     // Q1: every linked boundary and width matches within relax_zero_offset_mm
    double nose_m = 0;       // the shared interval's nose when the end belongs to one
    double taper_m = 0;      // lane_add_m of the arm's class when a lane of the arm begins or ends at the node
    double claim_m = 0;
    bool linked = false;     // the end has a non-Turn link at its node
};
// N1 rule 3: an open (facing) side of a way, stations along the way's refs; `left` in the refs' direction. Overlapping intervals
// on one side are merged; `nodes` lists every fork/merge node that owns a part (ascending).
struct OpenInterval {
    bool left = false;
    double from_m = 0, to_m = 0;
    std::vector<std::int64_t> nodes;
};
struct SurfaceWay {
    std::int64_t way_id = 0;
    double length_m = 0;               // polyline length
    SurfaceEndClaim start, end;
    bool anchored = false;             // length_m > start.claim_m + end.claim_m
    bool lane_group = false;           // Q3a: part of a rejoining secondary chain - claimed whole, never anchored
    bool truncated = false;            // a node of the way is missing from the graph
    std::int64_t component = 0;        // the lowest way id of its component (0: the way has no linked end)
    std::vector<OpenInterval> open;    // ascending (left, from_m)
};
struct SurfaceComponent {
    std::int64_t id = 0;               // the smallest node id (a node lies in exactly one component)
    std::vector<std::int64_t> ways;    // ascending
    std::vector<std::int64_t> nodes;   // the linked nodes, ascending
    double extent_m = 0;               // bbox diagonal of the claimed geometry (whole ways for unanchored ones)
    double min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    bool truncated = false;
    bool outside_coverage = false;     // holds a way end at a node whose own roads.graph tile is absent (truncated, coverage edge)
    SurfaceFallback fallback = SurfaceFallback::None;   // OverWays / OverExtent / Truncated: the whole component falls back
};
struct SurfacePlan {
    std::vector<SharedInterval> intervals;   // ascending (node, secondary way, ref)
    std::vector<SurfaceWay> ways;            // ascending way id; only ways with at least one linked end
    std::vector<SurfaceComponent> components;   // ascending id
    std::vector<std::vector<std::int64_t>> cycles;   // strongly connected sets of the secondary -> primary dependency, ascending
    std::vector<SurfaceFallbackNode> fallback_nodes;   // NoRejoin / BadProjection / Cycle, ascending (node, way)
    std::size_t nodes_matched = 0;
    std::size_t fork_merge_nodes = 0;  // grade-separated nodes with at least one secondary end
    std::vector<std::int64_t> outside_coverage_nodes;   // way-end nodes in an absent roads.graph tile (coverage edge), ascending
};

// N1 rule 3: rebuilds every plan way's open (facing) intervals from the live intervals (not no_partner, node not a fallback node):
// each opens the facing side of both chains from the node to secondary_open_m / primary_open_m along its legs (ChainLeg::ref_m), and
// intervals on one side of a way that overlap are merged, keeping every owning node. plan_road_surfaces builds the same intervals;
// solve_lane_surfaces calls this after ROADS rule c changed primary_open_m.
void rebuild_open_intervals(SurfacePlan& plan);

// ROADS R6 item 9: the bands of `way_id`'s counted lanes that a merge.add / fork.drop node adds or drops (ascending). The way is the
// single arm at such a node N (one arm on one side, two on the other, exactly one secondary arm, every link of the secondary's lanes
// a Continue): its lanes linked to the secondary's lanes are the auxiliary lanes. Or N is reached from one of the way's two end
// nodes across plain degree-2 joints (two ends, every link a Continue, the next way with the same highway value), the ways walked
// in between at most aux_lane_walk_max_m long in total; the lanes are carried through each joint's links. Empty unless the way's
// highway value has an aux_lane group. graph_of gives the lane graph of a node (the caller's cache; the solver's is coverage-aware).
std::vector<std::uint8_t> aux_lane_bands(const RoadReferenceBuilder& builder, std::int64_t way_id, const SurfacePlanRules& rules,
                                         const std::function<const NodeLaneGraph&(std::int64_t)>& graph_of);
// The way's base cross-section (resolve_cross_section_base) with the aux_lane widths applied to `bands`: a counted lane among them
// whose width is Inferred takes the group's lane_mm, and the Shoulder band beside it on the carriageway's outer side (the next band
// outward when the lane is the outermost counted lane of that side) whose kind is Inferred takes shoulder_mm. Only the lane-surface
// path (encoding 11) calls it: with lane_surfaces off nothing reads it, so encoding-10 tiles are unchanged.
Result<CrossSectionBase> resolve_lane_cross_section_base(const RoadReferenceBuilder& builder, const RoadGraphWay& way, const RoadRules& road_rules,
                                                         const SurfacePlanRules& rules,
                                                         const std::function<const NodeLaneGraph&(std::int64_t)>& graph_of);

// The shared interval of `secondary` at node `graph` (match_node_lanes' result there).
SharedInterval measure_shared_interval(const RoadReferenceBuilder& builder, const NodeLaneGraph& graph, const LaneGraphEnd& secondary,
                                       const RoadRules& road_rules, const LaneGraphRules& lg_rules, const SurfacePlanRules& rules);

// The whole plan over every node of the builder's graph shared by two or more ways.
// Coverage edge (ROADS ruling 2026-11-25, 2b): `absent_graph_tiles` (sorted, level-2 roads.graph keys of one zone) are the tiles the
// caller knows to be absent (outside the release's coverage). A node whose OWN tile is listed is outside the graph for the plan: it is
// never matched as a junction, whatever ways a covered neighbour tile shows there, and every way end at it seeds a component of its own
// (never united with another way's end there) that is truncated, so the component holding it takes the Truncated fallback in every
// tile. A component that merely shares a way with it is unaffected (the two-component rule).
SurfacePlan plan_road_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneGraphRules& lg_rules,
                               const SurfacePlanRules& rules, std::span<const TileKey> absent_graph_tiles = {});
} // namespace g2m
