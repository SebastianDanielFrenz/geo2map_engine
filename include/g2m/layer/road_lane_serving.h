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
#include "g2m/layer/deriver.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_lane_surface.h"
#include "g2m/layer/road_marking_table.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_surface_plan.h"
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace g2m {

// The rule sets the serving pass reads; null = the built-in German set.
struct LaneSurfaceRules {
    const LaneGraphRules* lane_graph = nullptr;
    const SurfacePlanRules* surface = nullptr;
    const LaneProfileRules* profile = nullptr;
    const MarkingTable* markings = nullptr;
    const LaneSurfaceLimits* limits = nullptr;
    // ROADS C2 ruling (2026-11-26): every component's markings read the per-way gore / open lists (way_edge_stretches). False only
    // for the census A/B row MKSHARE (each component's own lists, the served form before the ruling); production leaves it true.
    // CENSUS-ONLY knob: no production caller may set it false.
    bool share_way_edges = true;
    const LaneGraphRules& lane_graph_rules() const { return lane_graph ? *lane_graph : builtin_lane_graph_rules_de(); }
    const SurfacePlanRules& surface_rules() const { return surface ? *surface : builtin_surface_plan_rules_de(); }
    const LaneProfileRules& profile_rules() const { return profile ? *profile : builtin_lane_profile_rules_de(); }
    const MarkingTable& marking_table() const { return markings ? *markings : builtin_marking_table_de(); }
    const LaneSurfaceLimits& surface_limits() const { return limits ? *limits : builtin_lane_surface_limits_de(); }
};

// One way of one or two solved components (fallback None). An anchored way's two ends may lie in two components (design 2.5); its
// served profile is then both components' parts together (ROADS ruling D2, 2026-11-25): the parts are additive and, after the
// merge rounds, live on disjoint stations, so the sum is each component's solve on its own side. A fallback component adds
// nothing: its end of the way is served as any fallback component's way is.
struct ServedLaneWay {
    std::int64_t way_id = 0;
    std::vector<std::int64_t> components;     // the solved components, in way direction: the one nearer the way's start first
    WayProfile profile;                       // stations along the solver's whole-way fit
    std::vector<OpenInterval> open;           // LaneProfileSolver::served_open: reference stations, junction-only intervals dropped
    std::vector<std::int64_t> closed;         // the junction nodes `open` was taken with (both components' with two), ascending
    double edge_band_m = 0;                   // LaneProfileSolver::edge_band_m: the facing bands' ramp outside an open interval
    // The way's first / last node is not a linked node of its solved components (a fallback component's node, or no link): no solved
    // rule governs that end, so encoding 10's join ramp there is kept (keep_join_ramps, ROADS ruling 1). An end at a node outside
    // coverage (SurfacePlan::outside_coverage_nodes) is never free: its encoding-10 ramp depends on the tile, so it keeps none.
    bool start_free = false, end_free = false;
    std::int64_t start_node = 0, end_node = 0;
    std::vector<BoundaryMarkings> boundaries; // ascending boundary; runs tile [0, round(profile.length_m)] in mm
    // Two components: the marking split in mm along the fit. Each component classifies the whole way; the start side's runs serve
    // [0, split_mm], the end side's [split_mm, length]. The split is the middle of the anchor gap, start.claim + (L - start.claim -
    // end.claim) / 2 in polyline metres, scaled to the fit length. -1 with one component.
    std::int64_t split_mm = -1;
};
// A way served from two components whose marking classifications differ inside the anchor gap (census row, ROADS ruling D2: 0
// expected). length_mm sums the differing stretches over every boundary.
// One boundary of a split disagreement: the kinds each side gives inside the anchor gap [gap_from_mm, gap_to_mm] (adjacent equal
// kinds merged). Equal sequences mean the two sides only place a run edge at different stations (a shifted edge).
struct SplitBoundaryDetail {
    std::uint16_t boundary = 0;
    std::int64_t length_mm = 0;                  // differing length on this boundary
    std::vector<MarkingKind> start_kinds, end_kinds;
    // ROADS ruling 2026-11-25 (split47 C1): the gap-only sequences above cannot tell an edge that falls across the gap boundary from a
    // kind conflict, so the class is taken over the WHOLE way: the two components' full run lists (adjacent equal kinds merged) give
    // the same kind sequence, or the same after dropping an unmarked (none) run at a way end that only one component has (a landing's
    // unmarked stretch of zero length in the other). Census only; nothing served reads it.
    bool whole_way_shifted = false;
    bool shifted_edge() const noexcept { return whole_way_shifted; }
};
struct SplitDisagreement {
    std::int64_t way_id = 0;
    std::uint16_t boundaries = 0;   // boundaries with a difference
    std::int64_t length_mm = 0;
    std::int64_t gap_from_mm = 0, gap_to_mm = 0;
    std::vector<SplitBoundaryDetail> detail;   // one entry per differing boundary
};
struct ServedLaneSurfaces {
    std::vector<LaneComponentRecord> components;              // every component of the final partition, ascending id
    std::vector<std::pair<std::int64_t, std::int64_t>> way_component;   // (way, component) of every planned way, ascending way
    std::vector<ServedLaneWay> ways;                          // the ways of solved components, ascending way id
    std::vector<GoreArea> gores;                              // of solved components, ascending (node, secondary way)
    std::size_t two_component_ways = 0;                       // served ways with two solved components
    std::vector<SplitDisagreement> split_disagreements;       // ascending way id
    // ROADS rule c (2026-11-25): a landing whose secondary point at d_last' projects past the primary's open interval. The primary's
    // open length is extended to that station (need_m), rounded up to the station step, clipped at the primary chain's end - or, at
    // an at-grade chain stop with a carry leg (R6 item 8, SharedInterval::primary_carry), at the carry leg's end (clipped: the rest
    // stays uncovered, listed). One entry per affected interval, ascending (node, secondary way).
    struct OpenExtension {
        std::int64_t node_id = 0, secondary_way = 0;
        double old_m = 0, need_m = 0, new_m = 0;
        bool clipped = false;
    };
    std::vector<OpenExtension> open_extensions;
    const ServedLaneWay* find(std::int64_t way_id) const noexcept;
    // every component of the way (solved or not), ascending id; empty: the way has no linked end
    std::vector<std::int64_t> components_of(std::int64_t way_id) const;
    const LaneComponentRecord* component(std::int64_t id) const noexcept;
};
// plan_road_surfaces, LaneProfileSolver, solve_components (merge rounds) and the marking table over `builder`'s graph. A component
// with a node outside that graph is truncated and takes the plan fallback, so the caller's graph must hold whole components (the
// deriver's ring walk). `absent_graph_tiles`: plan_road_surfaces' coverage edge (the absent roads.graph tiles the caller knows).
// ROADS rule c: sets each listed interval's primary open length to the extension's new_m and rebuilds the ways' open intervals
// (rebuild_open_intervals). solve_lane_surfaces applies its own extensions to its plan with it; a caller holding a second plan of the
// same graph (the census) applies served.open_extensions so its solver reads the same open intervals as the served record.
void apply_open_extensions(SurfacePlan& plan, std::span<const ServedLaneSurfaces::OpenExtension> extensions);

// ROADS C2 ruling (2026-11-26): every solved component's own gore and counted open stretches (ComponentMarkings::gore_stretches,
// open_stretches), merged and sorted - the per-way lists each component's markings read (LaneProfileSolver::markings `shared`).
// The census calls it too.
// `skip` (indexed like mp.components, empty = none): components left out, as a fallback component is (the OverLimit components of
// solve_lane_surfaces).
WayEdgeStretches way_edge_stretches(const LaneProfileSolver& solver, const MergedProfiles& mp, const MarkingTable& table,
                                    std::span<const char> skip = {});

// ROADS R6 bake ruling (2026-11-27): whether a solved component's section-9 data can exceed a format limit in any record or gore of
// any tile that serves it. Read from the component's own whole-way data (markings `mk`, open intervals with its junction nodes
// `closed`) as an upper bound of every entry's record: an entry keeps a subset of the whole way's parts, knots, open intervals and
// runs; keep_join_ramps adds at most one part per free end and band, and one offset part per open interval. Returns the first
// limit it exceeds ("" when none). solve_lane_surfaces serves such a component as a fallback (ProfileFallback::OverLimit).
std::string lane_surface_over_limit(const LaneProfileSolver& solver, const ComponentProfile& cp, const ComponentMarkings& mk,
                                    const std::vector<std::int64_t>& closed, const LaneSurfaceLimits& limits);

Result<ServedLaneSurfaces> solve_lane_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneSurfaceRules& rules = {},
                                               std::span<const TileKey> absent_graph_tiles = {});

// The section-9 record of one entry of `way`: its parts restricted to [cut_m, cut_m + length_m] (bracketing knots kept, a part
// constant on the entry reduced to one knot at 0, a part zero on the entry dropped), the open intervals clipped, the runs clipped to
// [round(cut_m), round(cut_m) + round(length_m)] in mm and re-tiled (the last run ends at the entry length). Fails when the record
// breaks a format limit.
Result<LaneSurfaceRecord> lane_surface_record(const ServedLaneWay& way, double cut_m, double length_m, const LaneSurfaceLimits& limits);

// ROADS ruling 1 (R5 plan item 3): at a free end of a solved way (ServedLaneWay::start_free / end_free) the entry keeps encoding 10's
// join ramp. `ramped` is the entry's encoding-10 cross-section (resolve_cross_section on the served stretch fit); its smooth-step
// ramps at that end become step parts of the record, exactly: an offset ramp c(L) = d over a is the step part (L - a, 0) -> (L, d)
// (d S((s - L + a) / a) = d (1 - S((L - s) / a))), a band taper the same on the width delta from_width - width; the start side
// mirrored ((0, d) -> (a, 0)). Stations are on the record's grid (L = the entry length rounded as lane_surface_record does). A Hold or
// Transition offset spans the whole entry, so it has no one-sided equivalent: counted, not translated; so is a band count that
// differs from the record's.
// ROADS ruling 2026-11-29 (CLIP, option A): the step the census gate allows at a clip point beyond the value step
inline constexpr std::int64_t kClipStepSlackMm = 1;
struct KeptJoinRamps {
    std::size_t offset_ramps = 0, width_ramps = 0;
    std::size_t untranslated_offsets = 0;   // Hold / Transition at a free end (= dropped + kept + mixed)
    // where such an offset lies (ROADS ruling 2026-11-25 (3)): wholly outside the record's open intervals, where the solved parts
    // set the centre - dropped; wholly inside one, where no solved part reaches - kept as one whole-entry part, so the served
    // centre there is encoding 10's; both - clipped (ROADS ruling B1): one part per open piece of the entry, encoding 10's shift
    // inside it, back to 0 one station step beyond each clip point inside the entry
    std::size_t dropped_offsets = 0, kept_offsets = 0, clipped_offsets = 0;
    // ROADS ruling 2026-11-25 (1, C): of the kept / clipped classes, each open piece keeps encoding 10's shift only where the solver's
    // own offset is identically zero (every knot value and slope of every record offset part reaching into the piece is 0); where it
    // is not, the solver owns the centre and the shift is dropped for that piece. The two are never added.
    // blend_mm > 0: the piece touches the free end's node, its clip step exceeded the gate, so the shift is kept AT THE NODE and blended
    // to the solver value over blend_mm (a join-ramp part d (1 - S) from the node, d = blend_d_mm, peak slope blend_slope m/m = 2 |d| / a);
    // blend_refused: the blend's peak slope would pass max_shift_per_m - the clip step stays (a clip residual)
    struct HoldPiece { std::int64_t from_mm = 0, to_mm = 0; bool kept = false; std::int64_t blend_mm = 0, blend_d_mm = 0; double blend_slope = 0; bool blend_refused = false; };
    std::vector<HoldPiece> pieces;          // the open pieces of a kept / clipped Hold or Transition, ascending
    std::size_t solver_owned_pieces = 0;    // pieces dropped because the solver's offset is nonzero there
    std::size_t band_mismatches = 0;
    // ROADS ruling 1 amendment (R6 item 9, 2026-11-26): a band whose served width (`served`, the stored base) differs from encoding
    // 10's (an aux lane or its shoulder) ramps from the served width to encoding 10's end width, d = encoding-10 end width - served
    // width, so the free end meets the kind-0 neighbours exactly. Length: encoding 10's ramp where it has one, else relax_m_per_m |d|
    // clamped to [relax_min_m, relax_max_m] (`surface`), capped by the entry length (counted in aux_capped).
    std::size_t aux_ramps = 0, aux_capped = 0;
};
KeptJoinRamps keep_join_ramps(LaneSurfaceRecord& record, const RoadCrossSection& ramped, bool at_start, bool at_end, std::int64_t start_node,
                              std::int64_t end_node, double length_m, const LaneSurfaceLimits& limits,
                              const RoadCrossSection* served = nullptr, const SurfacePlanRules* surface = nullptr,
                              double max_shift_per_m = 0);

// One round of the deriver's lane-surface ring walk (R5 D2, design 2.5). Every tile holding a way must see the same solve of its
// component, so the context must hold, completely (every way incident to every node of their ways), the component of each tile way
// and every component its merge rounds can meet. Over `context` (the context known so far) the plan is built; the walk starts at
// the plan components holding a way of `tile_graph` and follows shared ways to further components, taking one only when one of its
// linked nodes lies within the reach of the bounding box of every node of the tile's ways. The reach is 2 * component_max_extent_m +
// shared_max_m: a served component (at most component_max_extent_m) holding a tile way has every linked node within
// component_max_extent_m of a node of that way, a component whose parts can overlap its parts on a shared way lies within one more
// extent, and the nose search reads up to shared_max_m beyond a node. Returned: the roads.graph tiles of every node of every way of
// the taken components and of the ways their shared intervals walked (road_context_dependencies, `exclude` omitted), sorted and
// unique. The deriver repeats the round with the tiles it gets until a round names no new tile (derive_road_geom.cpp).
Result<std::vector<InputTileRef>> lane_surface_dependencies(const RoadGraph& tile_graph, const RoadGraph& context, geo::UtmZone zone,
    const RoadRules& road_rules, const LaneSurfaceRules& rules = {}, const TileKey* exclude = nullptr);

} // namespace g2m
