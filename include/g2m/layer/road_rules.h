// Street fidelity P1: country road rules as data (data/road_rules/de.json).
// Lane counts, lane/shoulder/verge widths, taper lengths and the added-lane
// side that the cross-section resolver falls back to when OSM is silent. Every
// number is an integer (millimetres or metres) so a decision made from them is
// platform independent. The JSON is embedded into the library at build time;
// its SHA-256 enters the roads.geom config hash.
#pragma once
#include "g2m/core/result.h"
#include "g2m/layer/structure_classify.h"
#include "g2m/layer/tile_container.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace g2m {
enum class AddedLaneSide : std::uint8_t { Left = 0, Right = 1 };
enum class ParkingOrientation : std::uint8_t { Parallel = 0, Diagonal = 1, Perpendicular = 2 };

// Vertical traffic-calming and similar features at a way node (design 8.3, owner decision Q2). The values are the
// encoded kind byte of roads.geom section 4 and the order of RoadRules::traffic_calming.
enum class ProfileFeatureKind : std::uint8_t { Bump = 0, MiniBumps = 1, RumbleStrip = 2, Cushion = 3, Hump = 4,
    Table = 5, Chicane = 6, Choker = 7, Island = 8, Dip = 9 };
inline constexpr std::size_t kProfileFeatureKindCount = 10;
// Defaults of one traffic_calming=* value. A kind with height_mm > 0 is carved into the road heights; height 0 is
// render only (the lateral kinds: chicane, choker, island). width_mm 0 = across the full carriageway.
struct TrafficCalmingRules {
    std::int32_t length_mm = 0, height_mm = 0, width_mm = 0;
    friend bool operator==(const TrafficCalmingRules&, const TrafficCalmingRules&) = default;
};

// Junction geometry parameters (P2 design 3 and 8.1). Lengths are integer millimetres or metres as the key says.
// The loader enforces the tile-invariance proof of design 5.2/5.3 (cap sums against reach and carver radius).
struct JunctionRules {
    std::int32_t trim_min_mm = 0;              // smallest approach trim before the margin
    std::int32_t trim_margin_mm = 0;           // added to the farthest corner station
    std::int32_t edge_station_spacing_mm = 0;  // spacing of the sampled approach edge polylines
    std::int32_t link_trim_cap_m = 0;          // cap of a single trim in the cluster link test
    std::int32_t cluster_max_extent_m = 0;     // bounding box limit per axis
    std::int32_t cluster_max_nodes = 0;
    std::int32_t reach_max_m = 0;              // farthest ring vertex from the nearest cluster node
    std::int32_t bowtie_rounds = 0;            // trim-extension rounds before the hull fallback
    std::int32_t bowtie_step_mm = 0;           // trim extension per round
    // Corner fillets (kerb returns): each block corner of a junction ring is rounded with the radius of the lower of
    // its two approaches' classes (the road bed edge; the paved and outer edges follow concentrically).
    std::int32_t corner_radius_default_mm = 0;
    std::vector<std::pair<std::string, std::int32_t>> corner_radius_mm;   // highway -> radius, ascending; 0 = sharp
    std::int32_t corner_min_wedge_deg = 0;      // narrower wedges (gores, shallow merges) keep their sharp corner
    std::int32_t corner_tangent_max_percent = 0;// tangent length cap, in percent of the radius (acute wedges)
    std::int32_t corner_oneway_pair_radius_mm = 0;      // nose radius between two one-way approaches ...
    std::int32_t corner_oneway_pair_max_wedge_deg = 0;  // ... whose wedge is narrower than this (carriageway splits)
    // The corner radius of a highway class (the default for a class without its own entry).
    std::int32_t corner_radius_for(std::string_view highway) const;
    friend bool operator==(const JunctionRules&, const JunctionRules&) = default;
};
// Painted pattern of a crossing (design 2). The values are the encoded pattern byte of roads.geom section 6.
enum class CrossingPattern : std::uint8_t { None = 0, Zebra = 1, Dashes = 2, Ladder = 3, Lines = 4, Surface = 5 };
inline constexpr std::size_t kCrossingPatternCount = 6;
struct CrossingPatternEntry {
    std::string value;                          // the OSM tag value (key of the JSON map)
    CrossingPattern pattern = CrossingPattern::None;
    friend bool operator==(const CrossingPatternEntry&, const CrossingPatternEntry&) = default;
};
// Junction furniture parameters (P2 design 7 and 8.1).
struct FurnitureRules {
    std::int32_t crossing_zebra_mm = 0, crossing_signalised_mm = 0, crossing_other_mm = 0; // crossing length along the road
    std::int32_t stop_line_before_crossing_mm = 0;
    std::int32_t junction_stop_setback_mm = 0, sign_line_setback_mm = 0;
    std::int32_t line_stop_mm = 0, line_give_way_mm = 0, line_signal_mm = 0; // line width along the road
    std::int32_t signal_assoc_max_m = 0, sign_assoc_max_m = 0;
    std::int32_t signal_lateral_offset_mm = 0, signal_left_min_lanes = 0;
    std::vector<CrossingPatternEntry> crossing_markings; // crossing:markings=* value -> pattern, ascending value
    std::vector<CrossingPatternEntry> crossing_kind;     // crossing=* value -> pattern, ascending value
    friend bool operator==(const FurnitureRules&, const FurnitureRules&) = default;

    // The pattern a crossing:markings / crossing value maps to (nullptr for a value without an entry).
    const CrossingPattern* find_marking(std::string_view value) const;
    const CrossingPattern* find_kind(std::string_view value) const;
};
// Tunnel profiles (owner ruling 2026-10-15: long tunnels follow straight lines). A tunnel stretch at least
// straight_grade_min_length_m long takes one constant grade between its two portal heights instead of the DEM floor
// (served through RoadCompletionOptions::tunnel_chord_min_length_m, served_road_completion_options()); 0 = never.
struct TunnelRules {
    std::int32_t straight_grade_min_length_m = 0;
    // D65: a tunnel stretch at most cut_max_length_m long (0 = never) whose DEM rises between cut_hump_min_mm and
    // cut_hump_max_mm above the straight chord of its portal heights is an open cut through an embankment (a road
    // under a railway on a bank, tagged tunnel in OSM): its floor is the chord, and the terrain carve cuts the bank.
    std::int32_t cut_max_length_m = 0, cut_hump_min_mm = 0, cut_hump_max_mm = 0;
    friend bool operator==(const TunnelRules&, const TunnelRules&) = default;
};
// Structure classification (terrain migration phase 7a-2, docs/structure_classification.md 3.2/3.3): the design floor and run
// thresholds per structure class. Roads read StructureClass::Road; the rail classes are read by rail.geom. All lengths are
// integer mm / m, so a decision made from them is platform independent.
enum class StructureClass : std::uint8_t { Road = 0, Rail = 1, Subway = 2, LightRail = 3, Tram = 4, NarrowGauge = 5 };
inline constexpr std::size_t kStructureClassCount = 6;
struct StructureRules {
    std::array<std::int32_t, kStructureClassCount> clearance_mm{}, max_grade_per_mille{};
    std::int32_t roof_mm = 0, min_tube_m = 0, min_gap_m = 0, bored_min_length_m = 0, bored_min_cover_m = 0;
    std::int32_t box_wall_mm = 0, bored_lining_mm = 0, box_side_margin_mm = 0, bored_segments = 0;
    friend bool operator==(const StructureRules&, const StructureRules&) = default;
    // The classification thresholds of one structure class (metres and a fractional grade).
    structure::Thresholds thresholds(StructureClass c) const {
        structure::Thresholds t;
        const auto i = static_cast<std::size_t>(c);
        t.clearance_m = static_cast<double>(clearance_mm[i]) / 1000.0; t.roof_m = static_cast<double>(roof_mm) / 1000.0;
        t.min_tube_m = min_tube_m; t.min_gap_m = min_gap_m;
        t.bored_min_length_m = bored_min_length_m; t.bored_min_cover_m = bored_min_cover_m;
        t.max_grade = static_cast<double>(max_grade_per_mille[i]) / 1000.0;
        return t;
    }
};
// Underpass decks (owner decision 2026-10-15, racing_game PR #5; design D53-D58): where a ground stretch crosses a
// lower road (a lower OSM layer or a tunnel, not a bridge) over a DEM cutting, the profile ignores the cutting and the
// span over it is served as a deck (roads.geom encoding 9, section 8). All lengths integer mm or m; road_underpass.h
// uses them. enabled = false: no span is searched, the profile follows the DEM as before.
struct UnderpassRules {
    bool enabled = false;
    std::int32_t min_depth_mm = 0;       // depth of the DEM under the rim chord at the crossing, below it: no deck
    std::int32_t window_m = 0;           // half-width of the DEM window along the upper road (<= 60: the 65 m DEM margin)
    std::int32_t sag_radius_m = 0;       // the rim search tolerates a vertical sag of this radius (0 = plain hull)
    std::int32_t max_span_m = 0;         // longest deck; a longer one is declined (never a whole stretch)
    std::int32_t abutment_mm = 0;        // deck length added beyond the depression on each side
    std::int32_t depth_tol_mm = 0;       // the depression ends where the DEM is within this of the rim chord
    std::int32_t lower_margin_mm = 0;    // added to the lower road's half width for the deck core
    std::int32_t end_clearance_mm = 0;   // a deck must end at least this far from both stretch ends
    bool overpass = true;                // D64: mask the hump under an upper bridge (not in de.json: the tests' sabotage switch)
    friend bool operator==(const UnderpassRules&, const UnderpassRules&) = default;
};
// Reference-line fitting (vault G2M-024). The clothoid of a knot pair takes its end headings from the neighbouring ways (join
// bisectors), so on a short or sparsely mapped way it can bow far away from the polyline the mapper drew (a 215 m track
// bowing 15 m across the road beside it). A fitted segment may leave its chord by at most
//   chord_half_width_percent / 100 * (half the way's resolved width) + chord_margin_mm
// else the stretch takes the rounded straight/arc fallback (the unbounded fit when even that is infeasible). Both 0 = no
// bound. Feeds ReferenceFitLimits::chord_half_width_factor / chord_margin_m in build_road_geom_tile.
struct ReferenceRules {
    std::int32_t chord_half_width_percent = 0;
    std::int32_t chord_margin_mm = 0;
    friend bool operator==(const ReferenceRules&, const ReferenceRules&) = default;
};
// Constants the junction block is validated against (design 5.2, 5.3): the widest carve blend and the radius
// of roads.geom tiles a carved L0 tile reads.
inline constexpr std::int32_t kCarveBlendMaxM = 15;
inline constexpr std::int32_t kCarverRadiusM = 192;

// Merge lanes and lane drops at a node of degree three (vault G2M-028). A one-way link that merges into a one-way
// carriageway at a node where the carriageway gains a lane (or leaves it where it loses one) is a parallel lane in
// the OSM data: the two through ways meet in a lane-add / lane-drop join and the link lands on the centre line of
// the added lane instead of the way line. enabled = false: such a node stays a plain junction as before.
struct MergeLaneRules {
    bool enabled = false;
    std::int32_t max_through_deflection_deg = 0;  // the through arms (merge: the arriving one of the two, diverge: the leaving one) bend less than this
    std::int32_t max_ramp_angle_deg = 0;          // and the link meets the single arm at less than this
    std::int32_t direction_probe_m = 0;           // an arm's direction is read to the first node this far away (or the way's last)
    std::int32_t landing_m_per_m = 0;             // lateral landing shift length per metre of landing offset
    std::int32_t landing_min_m = 0, landing_max_m = 0;
    std::int32_t max_landing_offset_mm = 0;       // a landing farther off the link's own line is not made
    // Gore shoulders (ROADS stage 1): from a landed node to the gore nose the facing shoulders of the ramp and the through
    // carriageway beside it ramp in from 0, so the two never overlap; the nose is sampled every gore_step_m, at most gore_max_m.
    std::int32_t gore_max_m = 0, gore_step_m = 0;
    // Clearance landing (ROADS stage 2a): the landing lasts at least until the ramp's own (unshifted) line has cleared the through
    // carriageway's lanes, and is lengthened in gore_step_m steps while the shifted lanes still cross; at most landing_clear_max_m
    // (0 = off, only in rules built in code: the loader requires at least landing_max_m).
    std::int32_t landing_clear_max_m = 0;
    // Overlap-free gore ramp (ROADS stage 2b): the facing shoulders' smoothstep may run ahead of the lane-edge gap by this much.
    std::int32_t gore_overlap_tol_mm = 0;
    // Landing widths (ROADS stage 3b): the landed lane and outer shoulder widths ramp back to the ramp's own over the landing
    // length, but end before the stretch's other end when that end is a junction, so the junction sees the ramp's own widths at
    // its trim; a remaining ramp shorter than gore_step_m makes no landing widths. ROADS stage 3c-3: the clearance is the
    // resolve-time estimate of that junction's trim (from the node's arms) plus landing_width_far_margin_m, at most
    // landing_width_far_max_m (which also stands in when no estimate can be made; 0 and 0 = no clearance).
    std::int32_t landing_width_far_margin_m = 0;
    std::int32_t landing_width_far_max_m = 0;
    // Taper nodes (ROADS stage 6): a one-lane link meeting a carriageway whose lanes do not change (S == T) lands with its counted
    // width 0 at the node on the through arm's ramp-side lane edge and widens to its own over at least this length (0 = off,
    // only in rules built in code: the loader requires 1..2000).
    std::int32_t taper_length_m = 0;
    // ROADS stage 6r: a taper only where the link meets the single arm at no more than taper_max_angle_deg and the link's stretch
    // leaves at least taper_min_length_m for the taper (the stretch less the far-end clearance and what the other end claims);
    // else the node stays a junction (0 and 0 only in rules built in code: the loader requires both).
    std::int32_t taper_max_angle_deg = 0;
    std::int32_t taper_min_length_m = 0;
    // ROADS stage 7b: a non-link arm R is a merge/diverge arm where the lanes balance (S = T + R) and every arm of the node is a link or
    // of one of non_link_arm_classes (empty = only _link arms, as before); it gets the lane-add landing, gore and markings of a link and
    // never a taper. At a fork of two non-link arms whose deflections from S differ by at most fork_tie_deg the through arm is the one
    // with more counted lanes, then the left one.
    std::vector<std::string> non_link_arm_classes;
    std::int32_t fork_tie_deg = 0;
    // ROADS stage 9: the ramp-side join hint of stage 8a-4 is kept at a node only if the ramp's landed lanes then keep a lane-edge
    // gap of at least -accept_min_gap_mm to the through lanes over the whole landing (the clearance landing's worst gap); else the
    // node is classified without the hint (0 = no check, only in rules built in code: the loader requires 1..5000).
    std::int32_t accept_min_gap_mm = 0;
    // ROADS stage 10: where both candidate arms deflect at most role_tag_max_deflection_deg from S, the through/ramp roles follow S's
    // turn:lanes (at a merge the arms' merge_to tokens) where they decide, else ref continuity where it decides, else the geometry
    // above; turn tokens and ref naming different arms leave the geometry (0 = off, only in rules built in code or set so).
    std::int32_t role_tag_max_deflection_deg = 0;
    // ROADS stage 14: at a landed lane-add node the through pair takes the merge's lane mapping (the residual counts the added lanes
    // at full width), kept only where the ramp's landing gap does not get worse and stays at least -accept_min_gap_mm. Not a rules
    // file key: always on as loaded (the roads.geom config text carries its token); false only in rules built in code (tests).
    bool landed_align = true;
    // ROADS stage 16: at a landed end of a stretch whose two ends' ramps are scaled to fit it (a short ramp landed at both ends),
    // the landing's counted-lane centre is probed with the served (scaled) ramp lengths, so the other end's ramp - which no longer
    // reaches this end - is not subtracted; kept only where every changed end's worst landing lane gap does not get worse. Not a
    // rules file key (the roads.geom config text carries its token); false only in rules built in code (tests).
    bool landed_centre = true;
    friend bool operator==(const MergeLaneRules&, const MergeLaneRules&) = default;
};

struct RoadTaperRules {
    std::int32_t lane_add_m = 0;      // length of a counted lane that starts or ends
    std::int32_t width_change_m = 0;  // length of a width change of a matched band
    std::int32_t edge_band_m = 0;     // length of a non-counted band that starts or ends
    std::int32_t shift_m_per_m = 0;   // lateral shift length per metre of offset
    std::int32_t shift_min_m = 0, shift_max_m = 0;
    friend bool operator==(const RoadTaperRules&, const RoadTaperRules&) = default;
};
struct RoadClassRules {
    std::string highway;
    bool single_lane_both = false;    // untagged roads have one unmarked lane for both directions
    std::int32_t oneway_lanes = 1, twoway_lanes = 2; // default counted lanes (twoway = total)
    std::int32_t lane_mm = 0;         // lane width; for single_lane_both classes equal to single_lane_mm
    std::int32_t outer_lane_mm = 0;   // 0 = none; rightmost counted lane of a oneway road
    std::int32_t single_lane_mm = 0;  // 0 unless single_lane_both
    std::int32_t shoulder_outer_mm = 0, shoulder_inner_mm = 0, verge_mm = 0;
    bool markings_default = false;
    RoadTaperRules taper;
    std::int32_t min_edge_radius_m = 0; // the radius the taper was validated against
    friend bool operator==(const RoadClassRules&, const RoadClassRules&) = default;
};
struct RoadRules {
    std::string country;
    std::int32_t min_lane_mm = 0;
    AddedLaneSide added_lane_side = AddedLaneSide::Right;
    std::int32_t cycle_lane_mm = 0, sidewalk_mm = 0;
    std::int32_t tagged_shoulder_mm = 0; // shoulder=* asks for a shoulder where the class has none
    std::int32_t max_band_mm = 0;        // stage 12-3: a stretch with a wider cross-section band is declined (1..20000 mm)
    std::array<std::int32_t, 3> parking_mm{}; // indexed by ParkingOrientation
    std::array<TrafficCalmingRules, kProfileFeatureKindCount> traffic_calming{}; // indexed by ProfileFeatureKind
    JunctionRules junction;
    FurnitureRules furniture;
    TunnelRules tunnel;
    StructureRules structure;
    UnderpassRules underpass;
    ReferenceRules reference;
    MergeLaneRules merge_lane;
    std::vector<RoadClassRules> classes;      // ascending highway value
    ContentHash content_sha256{};             // SHA-256 of the JSON bytes the rules were loaded from

    // nullptr for a highway value without rules.
    const RoadClassRules* find_class(std::string_view highway) const;
    std::int32_t parking_width_mm(ParkingOrientation o) const { return parking_mm[static_cast<std::size_t>(o)]; }
    const TrafficCalmingRules& calming(ProfileFeatureKind k) const { return traffic_calming[static_cast<std::size_t>(k)]; }
};

// Strict loader: format "g2m.road_rules/1", integers only, unknown or missing
// keys rejected, every highway class of the default RoadStyle present, widths
// 0..20000 mm, tapers consistent with min_edge_radius_m, junction and furniture
// blocks (P2) with every length in (0, 200] m and the cluster caps consistent
// with reach_max_m and the carver radius, and the tunnel block (straight-grade
// threshold 0..100000 m, 0 = never), the reference block (chord_half_width_percent 0..1000, chord_margin_mm 0..100000)
// and the merge_lane block (G2M-028; angles 1..89 degrees, landing shift length
// per metre 1..1000 with min <= max in 1..2000 m, maximum landing offset 1..20000 mm, and the landing S-ramp
// curvature bound 4 W / a^2 <= 1 / min_edge_radius_m of every link class at the largest offset;
// gore_max_m 1..1000, gore_step_m 1..50 <= gore_max_m, landing_clear_max_m landing_max_m..2000, gore_overlap_tol_mm 0..2000,
// landing_width_far_margin_m 0..100, landing_width_far_max_m margin..500, taper_length_m 1..landing_clear_max_m with the same
// S-ramp curvature bound at the largest landing offset, taper_max_angle_deg 1..89, taper_min_length_m 1..landing_clear_max_m,
// accept_min_gap_mm 1..5000).
Result<RoadRules> load_road_rules(std::span<const std::byte> json);
// The embedded data/road_rules/de.json, parsed once. A corrupt build aborts.
const RoadRules& builtin_road_rules_de();
// Bytes of the embedded file (for the pin test and diagnostics).
std::span<const std::byte> builtin_road_rules_de_bytes();
} // namespace g2m
