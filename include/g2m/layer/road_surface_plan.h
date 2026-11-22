// Street fidelity P3, layer 2 planning (design docs/street_fidelity/p3_lane_surface_design.md sections 2.3 and 2.5, vault
// G2M-037): the shared interval of every secondary way end at a fork or merge, the length each way end claims at its node, which
// ways are anchored, and the surface components those claims tie together.
//
// Phase R2: measurement only. Nothing served reads this; the census (g2m_lane_census --surfaces) prints it. Everything is a pure
// function of the graph, the road rules (cross-sections, class tapers), the lane graph and the "surface" block of
// data/road_rules/de_lane_graph.json. Only + - * / and the det math; nothing iterates an unordered container.
#pragma once
#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/layer/road_lane_graph.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include <cstdint>
#include <span>
#include <vector>

namespace g2m {

struct SurfacePlanRules {
    double nose_gap_m = 0;               // the nose: the first station where the facing lane edges are this far apart
    std::int32_t nose_step_m = 0;        // station step of the nose search
    std::int32_t shared_max_m = 0;       // the search gives up here (nose not reached)
    std::int32_t relax_m_per_m = 0;      // primary-primary relax length per metre of boundary offset
    std::int32_t relax_min_m = 0, relax_max_m = 0;
    std::int32_t component_max_ways = 0;     // go criterion bounds (census)
    std::int32_t component_max_extent_m = 0;
    ContentHash content_sha256{};
    friend bool operator==(const SurfacePlanRules&, const SurfacePlanRules&) = default;
};
// Reads the "surface" block of a g2m.lane_graph_rules/1 file: unknown or missing keys rejected, every entry {value, source} with a
// value in range (nose_gap_m a number, the rest integers) and a source beginning with "[assumed]" or "[measured]".
Result<SurfacePlanRules> load_surface_plan_rules(std::span<const std::byte> json);
const SurfacePlanRules& builtin_surface_plan_rules_de();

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
    bool no_partner = false;           // no primary end on the secondary's side: nothing measured
};

// The claim of one way end (design 2.4): max(relax, nose) + taper.
struct SurfaceEndClaim {
    double relax_m = 0;      // primary-primary relax from the linked boundary offset (literal clamp)
    double relax_offset_m = 0;   // the offset the relax was read from (0: no linked lanes)
    double nose_m = 0;       // the shared interval's nose when the end belongs to one
    double taper_m = 0;      // lane_add_m of the arm's class when a lane of the arm begins or ends at the node
    double claim_m = 0;
    bool linked = false;     // the end has a non-Turn link at its node
};
struct SurfaceWay {
    std::int64_t way_id = 0;
    double length_m = 0;               // polyline length
    SurfaceEndClaim start, end;
    bool anchored = false;             // length_m > start.claim_m + end.claim_m
    bool anchored_zero_relax = false;  // the same with relax 0 where the boundary offset is 0 (variant)
    bool truncated = false;            // a node of the way is missing from the graph
    std::int64_t component = 0;        // the lowest way id of its component (0: the way has no linked end)
};
struct SurfaceComponent {
    std::int64_t id = 0;               // the lowest way id
    std::vector<std::int64_t> ways;    // ascending
    std::vector<std::int64_t> nodes;   // the linked nodes, ascending
    double extent_m = 0;               // bbox diagonal of the claimed geometry (whole ways for unanchored ones)
    double min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    bool truncated = false;
};
struct SurfacePlan {
    std::vector<SharedInterval> intervals;   // ascending (node, secondary way, ref)
    std::vector<SurfaceWay> ways;            // ascending way id; only ways with at least one linked end
    std::vector<SurfaceComponent> components;   // ascending id
    std::vector<SurfaceComponent> components_zero_relax;   // the variant: zero-offset joins claim nothing
    std::vector<std::vector<std::int64_t>> cycles;   // strongly connected sets of the secondary -> primary dependency, ascending
    std::size_t nodes_matched = 0;
};

// The shared interval of `secondary` at node `graph` (match_node_lanes' result there).
SharedInterval measure_shared_interval(const RoadReferenceBuilder& builder, const NodeLaneGraph& graph, const LaneGraphEnd& secondary,
                                       const RoadRules& road_rules, const LaneGraphRules& lg_rules, const SurfacePlanRules& rules);

// The whole plan over every node of the builder's graph shared by two or more ways.
SurfacePlan plan_road_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneGraphRules& lg_rules,
                               const SurfacePlanRules& rules);
} // namespace g2m
