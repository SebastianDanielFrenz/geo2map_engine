// Street fidelity P3, layer 4: the marking table (design docs/street_fidelity/p3_lane_surface_design.md 2.6, vault G2M-037).
// One table, keyed on what lies on the two sides of one lane boundary at one station; no per-way marking flags. The side kinds
// are classified from the solved lane profile, the lane graph's links and the surface plan's open intervals and gore samples
// (LaneProfileSolver::markings, road_lane_profile.h); this file holds the table, its loader and the lookup.
//
// Phase R4: measurement only. Nothing served reads this; roads.geom stays encoding 10 (marking runs and gore areas are
// serialised in R5). Data: data/road_rules/de_marking_table.json ("g2m.marking_table/1").
#pragma once
#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/layer/tile_container.h"
#include <compare>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace g2m {

// What lies on one side of a boundary. lane_through / lane_change_end / lane_opposite are counted lanes; open, gore and outer
// are the carriageway's side beyond its outermost counted lane (inside an open interval before / after the lines diverge, else).
enum class MarkingSideKind : std::uint8_t { LaneThrough = 0, LaneChangeEnd = 1, LaneOpposite = 2, Open = 3, Gore = 4, Outer = 5 };
inline constexpr int kMarkingSideKinds = 6;
const char* marking_side_kind_name(MarkingSideKind k);
// solid_broken: solid on the boundary's left (refs order), broken on its right - the right lane may cross, the left may not.
enum class MarkingKind : std::uint8_t { None = 0, Broken = 1, Block = 2, Centre = 3, Solid = 4, SolidBroken = 5, BrokenSolid = 6 };
inline constexpr int kMarkingKinds = 7;
const char* marking_kind_name(MarkingKind k);

struct MarkingSide {
    MarkingSideKind kind = MarkingSideKind::Outer;
    bool forbid = false;   // the side's lane change tag forbids crossing this boundary (lanes only)
    friend bool operator==(const MarkingSide&, const MarkingSide&) = default;
};
// A key the classifier can produce: forbid only on a lane facing a lane; lane_opposite only facing lane_opposite (two lanes of
// different travel directions are both lane_opposite); at least one side a lane; never two non-lane sides.
bool marking_pair_valid(MarkingSide left, MarkingSide right) noexcept;
// Every valid key, in a fixed order (the loader's coverage check and the tests).
std::vector<std::pair<MarkingSide, MarkingSide>> marking_valid_pairs();
// ROADS gore-start ruling (R4): the monotone opening of a landing's facing-gap samples, ordered from the node to the nose (the
// last sample). Walking back from the nose, the first sample at or below overlap_tol ends it; returns the index of the first
// sample after it (gaps.size() when the nose itself is at or below overlap_tol). Gore sides only from that index on; a sample
// above overlap_tol before it is a pre-nose bulge.
std::size_t gore_monotone_opening(std::span<const double> gaps, double overlap_tol);

// A row's side pattern: one kind, Lane (through or change_end) or Any.
enum class MarkingSidePattern : std::uint8_t { LaneThrough = 0, LaneChangeEnd = 1, LaneOpposite = 2, Open = 3, Gore = 4, Outer = 5,
                                               Lane = 6, Any = 7 };
enum class MarkingForbidPattern : std::uint8_t { Any = 0, None = 1, Both = 2, LeftOnly = 3, RightOnly = 4 };
struct MarkingRow {
    MarkingSidePattern left = MarkingSidePattern::Any, right = MarkingSidePattern::Any;
    MarkingForbidPattern forbid = MarkingForbidPattern::Any;   // in the row's own left / right order
    bool symmetric = false;
    MarkingKind marking = MarkingKind::None;
    bool has_unmarked = false;
    MarkingKind if_unmarked = MarkingKind::None;   // the marking on an unmarked way (has_unmarked)
    friend bool operator==(const MarkingRow&, const MarkingRow&) = default;
};
// Stored for R5; R4 does not read it. dash_mm 0: solid.
struct MarkingPattern {
    std::int32_t dash_mm = 0, gap_mm = 0, width_mm = 0;
    friend bool operator==(const MarkingPattern&, const MarkingPattern&) = default;
};
struct MarkingClassGroup {
    std::vector<std::string> highways;   // exact highway values; empty for the default group
    std::int32_t block_marking_m = 0;    // a lane change within this distance of its node is lane_change_end
    MarkingPattern lane_line, block, centre, edge;
    friend bool operator==(const MarkingClassGroup&, const MarkingClassGroup&) = default;
};
struct MarkingTable {
    std::vector<MarkingRow> rows;        // priority order
    std::vector<MarkingClassGroup> groups;
    MarkingClassGroup default_group;
    double gore_hatch_min_m = 0;         // ROADS ruling 3 (R4): hatched when the gore's widest point is at least this
    ContentHash content_sha256{};
    // the first group listing `highway`, else the default group
    const MarkingClassGroup& group(const std::string& highway) const noexcept;
    // The first matching row (index into rows, -1: none - impossible for a loaded table and a valid pair).
    int match(MarkingSide left, MarkingSide right) const noexcept;
    // The row's marking; `marked`: the way's lanes are marked (else a row's if_unmarked applies).
    MarkingKind classify(MarkingSide left, MarkingSide right, bool marked, int* row = nullptr) const noexcept;
    friend bool operator==(const MarkingTable&, const MarkingTable&) = default;
};
// Strict loader: format "g2m.marking_table/1", unknown or missing keys rejected, every number and row with a source beginning
// [D], [RMS, unverified], [OSM wiki], [assumed] or [measured]; a table with a valid side pair no row covers is rejected and the
// message names the pair.
Result<MarkingTable> load_marking_table(std::span<const std::byte> json);
// The embedded data/road_rules/de_marking_table.json, parsed once. A corrupt build aborts.
const MarkingTable& builtin_marking_table_de();
std::span<const std::byte> builtin_marking_table_de_bytes();

// ---- R4 output (census only; serialised in R5)
// One run along one interior boundary of a way: stations along the way's fitted reference, integer mm, from < to; neighbouring
// runs of one boundary differ in kind and tile [0, round(length)] without gap or overlap.
struct MarkingRun {
    std::int64_t from_mm = 0, to_mm = 0;
    MarkingKind kind = MarkingKind::None;
    std::int8_t row = -1;                // the table row that decided it
    MarkingSide left, right;             // the key at the run's midpoint (census)
    friend bool operator==(const MarkingRun&, const MarkingRun&) = default;
};
struct BoundaryMarkings {
    std::int64_t way_id = 0;
    std::uint16_t boundary = 0;          // RoadCrossSection boundary index (left to right in refs order)
    std::vector<MarkingRun> runs;
    friend bool operator==(const BoundaryMarkings&, const BoundaryMarkings&) = default;
};
struct GoreArea {
    std::int64_t node_id = 0, secondary_way = 0;
    std::vector<std::pair<double, double>> polygon;   // world x, y (the census gore polygon)
    double widest_m = 0;                 // the largest solved facing gap from the node to the open end
    bool hatched = false;                // widest_m >= gore_hatch_min_m
    friend bool operator==(const GoreArea&, const GoreArea&) = default;
};
// One gore or counted open stretch of a way side (stations along the way's fitted reference, metres), from the component that owns
// it. ROADS C2 ruling (2026-11-26): a property of the way - built once by the component that solved the landing (gore) or that
// counts the open interval (its node is not a junction-only node there), and read by every component that contains the way.
struct EdgeStretch {
    std::int64_t way_id = 0;
    bool left = false;
    double lo_m = 0, hi_m = 0;
    friend bool operator==(const EdgeStretch&, const EdgeStretch&) = default;
    friend auto operator<=>(const EdgeStretch&, const EdgeStretch&) = default;
};
// The per-way lists every component's markings read (LaneProfileSolver::markings `shared`): each ascending, duplicates removed.
// solved_nodes: the linked nodes of the solved components. An open interval with a node there is decided by that component (listed
// in `open` or closed); one with no such node (its node in a fallback component or in none) is decided by each component as before.
struct WayEdgeStretches {
    std::vector<EdgeStretch> gore, open;
    std::vector<std::int64_t> solved_nodes;
};
struct ComponentMarkings {
    bool fallback = false;               // the component took a fallback: no runs, encoding 10's flags stay
    std::size_t fallback_boundaries = 0; // then: the boundaries touching a counted lane left on encoding 10's marked_right
    std::vector<BoundaryMarkings> boundaries;   // ascending (way, boundary)
    std::vector<GoreArea> gores;                // ascending (node, secondary way)
    std::vector<EdgeStretch> gore_stretches;    // the component's own landings' gore stretches, ascending (way, left, lo, hi)
    std::vector<EdgeStretch> open_stretches;    // the open intervals the component counts on its ways, ascending (way, left, lo, hi)
    // ROADS ruling 2 (R4), census: boundaries where a lane that ends (lane_change_end by an End link) carries a change tag that
    // forbids its only possible lane change (this boundary; its other side is no lane). Counted, not special-cased.
    std::size_t forbid_end = 0;
    std::vector<std::pair<std::int64_t, std::uint16_t>> forbid_end_examples;   // (way, boundary), at most 10
    // ROADS gore-start ruling (R4): a landing whose solved facing gap exceeds overlap_tol somewhere before its monotone opening
    // (the samples from the nose back to the last one at or below overlap_tol). An R3 solve defect (the facing edges should touch
    // there), not a marking fact: no gore side there, counted with its largest gap and that sample's secondary station.
    struct PreNoseBulge {
        std::int64_t node_id = 0, secondary_way = 0;
        double secondary_s = 0, gap_m = 0;
        friend bool operator==(const PreNoseBulge&, const PreNoseBulge&) = default;
    };
    std::vector<PreNoseBulge> bulges;           // ascending (node, secondary way) as the landings
    friend bool operator==(const ComponentMarkings&, const ComponentMarkings&) = default;
};
} // namespace g2m
