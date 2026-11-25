// Street fidelity P3, layer 5 (phase R5): roads.geom section 9, the served lane surfaces of encoding 11 (design
// docs/street_fidelity/p3_lane_surface_design.md 2.7, vault G2M-037, plan roads1_r5_plan.md). Sections 1-8 stay those of
// encoding 10; section 9 holds, per entry, either nothing (section 3's cross-section serves it: a fallback component, a way
// with no linked end) or the way's solved lane profile as knot lists, its open sides and the marking runs of its interior
// boundaries; then the tile's gore areas and the components its records belong to.
//
// Everything is integer: stations and values in mm, Hermite slopes in nm/m (the solver truncates its slopes to 1e-9 m/m, so a
// slope is stored exactly). Every bound and quantisation step comes from LaneSurfaceLimits (data). Nothing here reads a WayProfile; the conversion from a solved profile is separate.
#pragma once
#include "g2m/core/bytes.h"
#include "g2m/core/result.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_marking_table.h"
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace g2m {

// Format limits and quantisation steps (ROADS R5 addition a): read from data/road_rules/de_lane_graph.json, never literals. A
// record above any limit, or with a stored value off its quantisation grid, is malformed; the decoder rejects it.
struct LaneSurfaceLimits {
    std::int32_t max_knots = 0;            // per part: the profile block's max_knots (a part never holds more than its function)
    std::int32_t max_parts = 0;            // per function (the offset, or one band's width)
    std::int32_t max_open = 0;             // open intervals per entry
    std::int32_t max_open_nodes = 0;       // nodes per open interval
    std::int32_t max_boundaries = 0;       // marked boundaries per entry
    std::int32_t max_runs = 0;             // runs per boundary
    std::int32_t max_gore_points = 0;      // vertices per gore polygon
    std::int32_t max_record_components = 0;   // solved components per record (an anchored way's two ends)
    std::int64_t max_value_mm = 0;         // |knot value|
    std::int64_t max_length_mm = 0;        // an entry's length, a station delta, a run, a gore's widest
    std::int64_t station_step_mm = 0;      // quantisation of stations (and open-interval / run ends)
    std::int64_t value_step_mm = 0;        // of knot values
    std::int64_t slope_step_nm_per_m = 0;  // of Hermite slopes
    ContentHash content_sha256{};
};
// Reads the "lane_surface" block (and the profile block's max_knots) of a g2m.lane_graph_rules/1 file; strict like its siblings.
Result<LaneSurfaceLimits> load_lane_surface_limits(std::span<const std::byte> json);
const LaneSurfaceLimits& builtin_lane_surface_limits_de();

struct LaneKnotMm {
    std::int64_t s_mm = 0;           // along the entry's reference, 0..length
    std::int64_t v_mm = 0;
    std::int64_t d_nm_per_m = 0;     // Hermite parts only (0 and not stored for a Step part)
    friend bool operator==(const LaneKnotMm&, const LaneKnotMm&) = default;
};
struct LanePartRecord {
    KnotKind kind = KnotKind::Step;
    ProfileRule rule = ProfileRule::Relax;
    bool taper = false;
    std::int64_t node_id = 0;
    std::vector<LaneKnotMm> knots;   // >= 1, strictly ascending s
    friend bool operator==(const LanePartRecord&, const LanePartRecord&) = default;
};
struct LaneOpenRecord {
    bool left = false;
    // -edge_band <= from < to <= length + edge_band: an interval up to one edge band beyond the entry still ramps its facing bands
    std::int64_t from_mm = 0, to_mm = 0;
    std::vector<std::int64_t> nodes;       // ascending, unique, non-empty
    friend bool operator==(const LaneOpenRecord&, const LaneOpenRecord&) = default;
};
struct LaneRunRecord {
    std::int64_t length_mm = 0;            // > 0; the runs of a boundary tile [0, length]
    MarkingKind kind = MarkingKind::None;  // neighbours differ
    friend bool operator==(const LaneRunRecord&, const LaneRunRecord&) = default;
};
struct LaneBoundaryRecord {
    std::uint16_t boundary = 0;            // interior: 1..band_count-1
    std::vector<LaneRunRecord> runs;
    friend bool operator==(const LaneBoundaryRecord&, const LaneBoundaryRecord&) = default;
};
struct LaneSurfaceRecord {
    // 1..max_record_components, distinct, each listed in LaneSurfaceSection::components with fallback None; in way direction (the
    // component of the way's start side first), never sorted by id
    std::vector<std::int64_t> components;
    // the way class's edge_band_m: outside an open interval the facing non-counted bands ramp back in over this length (smooth
    // step); 0 when the record has no open interval
    std::int64_t edge_band_mm = 0;
    std::vector<LanePartRecord> offset;                // c(s), positive left of the reference
    std::vector<std::vector<LanePartRecord>> width;    // per band of the entry's cross-section: the width delta
    std::vector<LaneOpenRecord> open;                  // ascending (left, from_mm); non-overlapping per side
    std::vector<LaneBoundaryRecord> boundaries;        // ascending boundary, unique
    friend bool operator==(const LaneSurfaceRecord&, const LaneSurfaceRecord&) = default;
};
struct LaneGoreRecord {
    std::int64_t node_id = 0, secondary_way = 0;
    bool hatched = false;
    std::int64_t widest_mm = 0;                        // >= 0
    std::vector<std::pair<std::int64_t, std::int64_t>> polygon;   // world x, y in mm, 3..max_gore_points vertices
    friend bool operator==(const LaneGoreRecord&, const LaneGoreRecord&) = default;
};
struct LaneComponentRecord {
    std::int64_t id = 0;
    ProfileFallback fallback = ProfileFallback::None;
    friend bool operator==(const LaneComponentRecord&, const LaneComponentRecord&) = default;
};
struct LaneSurfaceSection {
    std::vector<std::optional<LaneSurfaceRecord>> entries;   // parallel to RoadGeomTile::entries
    std::vector<LaneGoreRecord> gores;                       // ascending (node, secondary way), unique
    std::vector<LaneComponentRecord> components;             // ascending id, unique
    friend bool operator==(const LaneSurfaceSection&, const LaneSurfaceSection&) = default;
};
// What the section needs to know about each entry: its cross-section band count (0: no cross-section, so no record) and its
// reference length rounded to mm.
struct LaneSurfaceEntryShape {
    std::size_t bands = 0;
    std::int64_t length_mm = 0;
};

Result<void> validate_lane_surface_section(const LaneSurfaceSection& section, std::span<const LaneSurfaceEntryShape> shapes,
                                           const LaneSurfaceLimits& limits = builtin_lane_surface_limits_de());
Result<std::vector<std::uint8_t>> encode_lane_surface_section(const LaneSurfaceSection& section, std::span<const LaneSurfaceEntryShape> shapes,
                                                              const LaneSurfaceLimits& limits = builtin_lane_surface_limits_de());
// Rejects anything validate rejects, a count above a limit before reading it, a truncated body and trailing bytes.
Result<LaneSurfaceSection> decode_lane_surface_section(std::span<const std::uint8_t> bytes, std::span<const LaneSurfaceEntryShape> shapes,
                                                       const LaneSurfaceLimits& limits = builtin_lane_surface_limits_de());

// The stored part as the function the solver built (metres); exact up to the mm rounding of the stations and values.
KnotFunction lane_part_function(const LanePartRecord& part);

// R5 D3: a kind-1 entry's record in metres, built once (allocates) and read by the consumer API (road_cross_section.h:
// carriageway_edges, driving_lane_edges, carve_footprint, driving_lanes_at take it as their optional last argument) through
// lane_surface_boundaries, which is allocation-free: LaneProfileSolver::served_boundaries from the record alone.
struct LaneSurfaceEval {
    struct Open { bool left = false; double from_m = 0, to_m = 0; };
    std::vector<KnotFunction> offset;
    std::vector<std::vector<KnotFunction>> width;   // per band
    std::vector<Open> open;
    double edge_band_m = 0;
};
LaneSurfaceEval lane_surface_eval(const LaneSurfaceRecord& record);
// The solved part as stored: stations, values and Hermite slopes rounded (llround) to the limits' steps (data: 1 mm, 1 mm,
// 1 nm/m; the solver's slopes are already on that grid). Inverse of lane_part_function up to that rounding.
LanePartRecord lane_part_record(const ProfilePart& part, const LaneSurfaceLimits& limits = builtin_lane_surface_limits_de());

} // namespace g2m
