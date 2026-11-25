// Street fidelity P3 phase R5 (design docs/street_fidelity/p3_lane_surface_design.md 2.7, vault G2M-037, plan roads1_r5_plan.md):
// the step from the lane-profile solver (road_lane_profile.h) to the section-9 records of roads.geom encoding 11
// (road_lane_surface.h). solve_lane_surfaces runs the plan, the solver, the merge rounds and the marking table over one
// reference builder (the deriver's context graph); lane_surface_record cuts one solved way into the record of one of its
// entries.
//
// Frame (ROADS ruling, option (a)): a solved way's reference is the solver's whole-way fit (lane_profile_fit_limits), and an entry
// is that fit cut at its stretch's start station. RoadReferenceBuilder::fit concatenates fit_stretch per stretch, summing the stretch
// lengths in stretch order, so the cut station is the same sum over the way's earlier entries: a knot's entry station is its way
// station minus the cut, nothing re-mapped. A part keeps the knots that bracket the entry (road_lane_surface.h: only the first may
// lie before it, only the last beyond it), so the stored function equals the solver's on the entry exactly up to the mm rounding.
#pragma once
#include "g2m/core/result.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_lane_surface.h"
#include "g2m/layer/road_marking_table.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_surface_plan.h"
#include <cstdint>
#include <vector>

namespace g2m {

// The rule sets the serving pass reads; null = the built-in German set.
struct LaneSurfaceRules {
    const LaneGraphRules* lane_graph = nullptr;
    const SurfacePlanRules* surface = nullptr;
    const LaneProfileRules* profile = nullptr;
    const MarkingTable* markings = nullptr;
    const LaneSurfaceLimits* limits = nullptr;
    const LaneGraphRules& lane_graph_rules() const { return lane_graph ? *lane_graph : builtin_lane_graph_rules_de(); }
    const SurfacePlanRules& surface_rules() const { return surface ? *surface : builtin_surface_plan_rules_de(); }
    const LaneProfileRules& profile_rules() const { return profile ? *profile : builtin_lane_profile_rules_de(); }
    const MarkingTable& marking_table() const { return markings ? *markings : builtin_marking_table_de(); }
    const LaneSurfaceLimits& surface_limits() const { return limits ? *limits : builtin_lane_surface_limits_de(); }
};

// One way of a solved component (fallback None).
struct ServedLaneWay {
    std::int64_t way_id = 0, component = 0;
    WayProfile profile;                       // stations along the solver's whole-way fit
    std::vector<OpenInterval> open;           // LaneProfileSolver::served_open: reference stations, junction-only intervals dropped
    std::vector<BoundaryMarkings> boundaries; // ascending boundary; runs tile [0, round(profile.length_m)] in mm
};
struct ServedLaneSurfaces {
    std::vector<LaneComponentRecord> components;              // every component of the final partition, ascending id
    std::vector<std::pair<std::int64_t, std::int64_t>> way_component;   // (way, component) of every planned way, ascending way
    std::vector<ServedLaneWay> ways;                          // the ways of solved components, ascending way id
    std::vector<GoreArea> gores;                              // of solved components, ascending (node, secondary way)
    const ServedLaneWay* find(std::int64_t way_id) const noexcept;
    std::int64_t component_of(std::int64_t way_id) const noexcept;   // 0: the way has no linked end
    const LaneComponentRecord* component(std::int64_t id) const noexcept;
};
// plan_road_surfaces, LaneProfileSolver, solve_components (merge rounds) and the marking table over `builder`'s graph. A component
// with a node outside that graph is truncated and takes the plan fallback, so the caller's graph must hold whole components (the
// deriver's ring walk).
Result<ServedLaneSurfaces> solve_lane_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneSurfaceRules& rules = {});

// The section-9 record of one entry of `way`: its parts restricted to [cut_m, cut_m + length_m] (bracketing knots kept, a part
// constant on the entry reduced to one knot at 0, a part zero on the entry dropped), the open intervals clipped, the runs clipped to
// [round(cut_m), round(cut_m) + round(length_m)] in mm and re-tiled (the last run ends at the entry length). Fails when the record
// breaks a format limit.
Result<LaneSurfaceRecord> lane_surface_record(const ServedLaneWay& way, double cut_m, double length_m, const LaneSurfaceLimits& limits);

} // namespace g2m
