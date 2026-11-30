#pragma once
#include "g2m/core/geom/clothoid.h"
#include "g2m/layer/road_graph.h"
#include <optional>
namespace g2m {
struct RoadReferenceSegment {
    std::uint32_t original_pair_index = 0;
    double station_m = 0;
    geom::Clothoid curve;
    std::uint32_t piece_index = 0; // 0 reference piece, 1 rounded corner
    bool break_before = false; // a topological junction separates G1 chains
};
struct RoadReferenceAnchor { std::int64_t node_id = 0; double station_m = 0; };
struct RoadReferenceLine {
    std::int64_t way_id = 0;
    double length_m = 0;
    std::size_t coincident_pairs = 0;
    std::vector<RoadReferenceSegment> segments;
    std::vector<RoadReferenceAnchor> anchors; // endpoints and branching junctions
    bool curvature_exception = false;
    // The chord bound (ReferenceFitLimits::chord_*) made the stretch unfittable, so it keeps its unbounded fit.
    bool chord_bound_relaxed = false;
    // Hard corridor only: line ends whose join heading the rounded fallback could not meet inside the corridor (the frame
    // keeps a heading break there).
    std::size_t join_heading_breaks = 0;
    // ... and line ends whose break was at most ReferenceFitLimits::join_floor_break_deg with no transition at the class min
    // radius: kept as a break on purpose (not counted in join_heading_breaks)
    std::size_t join_small_breaks_kept = 0;
    // Hard corridor only, census: each line end's join (0 start, 1 end): a join heading was given, the break the end segment
    // has against it, and the transition used (length 0: none)
    // break_rad: this side's end segment vs the join heading; join_break_rad: the join's total break (both raw end segments)
    struct JoinEnd { bool join = false; double break_rad = 0, join_break_rad = 0, transition_length_m = 0, transition_radius_m = 0; };
    JoinEnd join_end[2];
    double requested_min_radius_m = 0;
    double fitted_min_radius_m = 0; // certified bound, not a measured radius
    // ROADS item 15: corners the last-resort pass (ReferenceFitLimits::corner_last_resort_m) accepted past the corridor: position (m), turn, and
    // the deviation R (1 / cos(turn / 2) - 1) of the 1 m fillet from the OSM vertex. Empty on every fit that passes without it. Not serialized.
    struct RelaxedCorner { double x_m = 0, y_m = 0, turn_deg = 0, deviation_m = 0; };
    std::vector<RelaxedCorner> relaxed_corners;
    Result<geom::CurvePose> at(double station) const;
};
struct ReferenceFitLimits {
    // Zero selects the physical class policy. Major roads use a 0.5 m
    // deviation corridor, local roads 3 m. Bounds fail instead of relaxing.
    double min_radius_m = 0;
    double max_deviation_m = 0;
    double max_bow_m = 32; // curve/chord bow, separate from original vertex tolerance
    std::size_t max_segments = 100000;
    double max_length_m = 100000;
    bool allow_curvature_exceptions = false; // bounded retries; corridor/budgets stay fixed
    // Bound on how far a fitted clothoid may leave the OSM polyline (vault G2M-024). The clothoid of a knot pair takes
    // its end headings from the neighbours (join bisectors, extrapolation) and may bow far from the chord the mapper
    // drew; max_bow_m (32 m) only stops absurd cases. Per segment the curve may be at most
    //   chord_half_width_factor * (half the way's resolved width) + chord_margin_m
    // away from the chord (perpendicular distance to the segment), else the stretch takes the rounded straight/arc
    // fallback. Both zero = no bound (the fitter's behaviour before G2M-024). Set from the road rules (reference block).
    double chord_half_width_factor = 0;
    double chord_margin_m = 0;
    // ROADS ruling AA1 (2026-11-24): a stretch end at a junction (degree >= 3) INSIDE the way takes the same bisector
    // heading as an interior vertex, from the way's own continuation beyond the node (as JoinHeadings does at a degree-2
    // way join), so the way's frame has no corner at its interior junctions. Off: the end keeps the extrapolated or end-
    // segment heading. Junctions at a way's end are untouched (a different-way continuation is ambiguous: the reference is
    // shared by every chain through the node). Set by the lane profile only.
    bool smooth_interior_junctions = false;
    // ROADS ruling X3t (2026-11-24; owner: the OSM line is the position reference): > 0 makes every stretch's curve stay within
    // this distance of its OSM polyline (two-sided Hausdorff) whatever the class. It replaces the class deviation and the
    // width-scaled chord bound; the vertices may be smoothed but the bound is checked against the raw OSM segments (ruling
    // X3ts); a stretch that cannot hold it fails (no relaxation), and
    // an AA1 interior-junction heading stays only when the stretch holds the corridor with it (else the stretch breaks
    // there and takes the served end heading). Zero = off. Set by the lane profile only (lane_profile_fit_limits).
    double hard_corridor_m = 0;
    // ROADS ruling 2026-11-25 (hard corridor only): at a plain way-end join the rounded fallback meets the join heading with the
    // largest-radius transition that fits; below the class min radius, a break of at most this many degrees (the end segment
    // against the join heading) is kept instead (RoadReferenceLine::join_small_breaks_kept), a larger one takes the transition
    // down to the 1 m floor. Set by the lane profile only.
    double join_floor_break_deg = 0;
    // ROADS item 15 (data: corner_corridor_last_resort_m): when every rescue of a stretch (vertex smoothing, class-radius halving down to 1 m, chord-bound
    // relaxation) has failed on "rounded corner corridor", one more fit at the 1 m floor radius accepts a corner whose fillet deviation
    // R (1 / cos(turn / 2) - 1) is at most this. Zero = off (bit-identical). "Overlapping rounded corners" is not relaxed. Set by the lane profile only.
    double corner_last_resort_m = 0;
    // Internal to the builder: true only during that last pass. Callers leave it false.
    bool corner_last_resort_pass = false;
};
struct RoadStretch { std::uint32_t start_ref = 0, end_ref = 0; };
// The single other way at a degree-two stretch end (a way join), as seen in the
// builder's graph. `ref` is the index of the join node in the neighbour way's
// node_ids. `leaves_node`: the neighbour's refs run away from the node
// (increasing index), otherwise they arrive at it. The neighbour may be the
// stretch's own way (a ring that is split elsewhere).
struct RoadStretchJoin {
    std::int64_t way_id = 0;
    std::uint32_t ref = 0;
    bool leaves_node = false;
    friend bool operator==(const RoadStretchJoin&, const RoadStretchJoin&) = default;
};
// One edge ending at a node, seen from the node: `ref` is the index of the node in the way's node_ids, `leaves_node`
// whether the way's refs run away from the node (increasing index) or arrive at it.
struct RoadNodeArm {
    std::int64_t way_id = 0;
    std::uint32_t ref = 0;
    bool leaves_node = false;
    friend bool operator==(const RoadNodeArm&, const RoadNodeArm&) = default;
};
struct RoadStretchFit { RoadStretch stretch; Result<RoadReferenceLine> reference; };
// Fits a G1 chain through a complete way with shared bisector tangents.
// Stable original ref-pair ids survive coincident/repeated refs. This is the
// Interpolation falls back to minimum-radius circular corner fitting inside
// the same corridor. Infeasible overlapping corners still fail explicitly.
Result<RoadReferenceLine> fit_road_reference(const RoadGraph& graph, std::int64_t way_id,
    const ReferenceFitLimits& limits = {});
// Validates topology once and reuses its immutable incidence view for many ways.
// The caller-owned graph must outlive the builder and must not be mutated.
// Node degree is the number of graph edges ending at the node, so the graph
// must hold EVERY way incident to the nodes of the ways being fitted. A tile
// graph alone does not (it stops at its halo); the roads.geom deriver therefore
// builds the builder over the merge of the tile graph and the graphs of the
// tiles that contain the nodes (merge_road_graphs). Stretch extents and join
// headings then depend only on the world, never on the tile.
class RoadReferenceBuilder {
public:
    static Result<RoadReferenceBuilder> make(const RoadGraph& graph);
    const RoadGraph& graph() const { return *graph_; }
    Result<std::vector<RoadStretch>> stretches(std::int64_t way_id) const;
    Result<RoadReferenceLine> fit_stretch(std::int64_t way_id, RoadStretch stretch,
        const ReferenceFitLimits& limits = {}) const;
    Result<std::vector<RoadStretchFit>> fit_stretches(std::int64_t way_id,
        const ReferenceFitLimits& limits = {}) const;
    Result<RoadReferenceLine> fit(std::int64_t way_id, const ReferenceFitLimits& limits = {}) const;
    // Edges ending at a node of the builder's graph (0 when the node is absent).
    std::uint32_t degree(std::int64_t node_id) const;
    // The edges ending at a node of the builder's graph, in graph edge order (empty when the node is absent).
    std::vector<RoadNodeArm> arms(std::int64_t node_id) const;
    // The neighbour way at a stretch end whose node has degree two and whose
    // second edge is not part of the stretch itself; nullopt at junctions, dead
    // ends and closed rings. `end` selects the stretch end (false = start).
    Result<std::optional<RoadStretchJoin>> join(std::int64_t way_id, RoadStretch stretch, bool end) const;
private:
    RoadReferenceBuilder() = default;
    std::size_t node_index(std::int64_t node_id) const; // graph nodes size when absent
    const RoadGraph* graph_ = nullptr;
    std::vector<std::uint32_t> incident_begin_, incident_edges_; // CSR over graph nodes
};
}
