// Street fidelity P1: the lane-aware cross-section of a road stretch.
// A stretch is a set of lateral bands (lanes, shoulders, verges, sidewalks,
// parking and cycle lanes) with integer-millimetre widths, a placement anchor
// that ties the bands to the OSM way line, and end ramps / an offset correction
// that make the section continuous at way joins. Boundaries are computed on
// demand from this compact form (design: docs/street_fidelity/p1_cross_section_design.md).
//
// Conventions: lengths stored in integer millimetres; stations s in metres along
// the stretch's RoadReferenceLine; lateral t in metres, positive to the LEFT of
// the reference direction (normal (-sin h, cos h)); bands are ordered left to
// right in the way direction, index 0 leftmost. Turn and lane-change data of a
// band are in the band's own travel direction, as in OSM.
#pragma once
#include "g2m/layer/road_graph.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace g2m {
enum class Provenance : std::uint8_t { Tagged = 0, Derived = 1, Inferred = 2, Official = 3 };
// Tagged   = read directly from an OSM tag on this way.
// Derived  = computed from other tagged fields (width split from `width`, count from lanes:forward+backward,
//            added-lane side chosen from turn tokens or tagged placement).
// Inferred = country-rules default.
// Official = reserved for P1b ATKIS values; P1 never writes it, the decoder accepts it.

enum class LaneKind : std::uint8_t { Driving = 0, Turn = 1, Bus = 2, Cycle = 3, Parking = 4,
                                     Shoulder = 5, Verge = 6, Sidewalk = 7 };
// Shoulder = paved (Randstreifen/Standstreifen), Verge = unpaved Bankett.
enum class LaneDirection : std::uint8_t { Forward = 0, Backward = 1, Both = 2, None = 3 };
enum class LaneChange : std::uint8_t { Unspecified = 0, Yes = 1, No = 2, NotLeft = 3, NotRight = 4 };

// turn:lanes tokens as bits. Unknown tokens -> field decline TurnToken.
enum TurnBit : std::uint16_t {
    kTurnNone = 1u << 0, kTurnThrough = 1u << 1, kTurnLeft = 1u << 2, kTurnSlightLeft = 1u << 3,
    kTurnSharpLeft = 1u << 4, kTurnRight = 1u << 5, kTurnSlightRight = 1u << 6, kTurnSharpRight = 1u << 7,
    kTurnReverse = 1u << 8, kTurnMergeToLeft = 1u << 9, kTurnMergeToRight = 1u << 10,
    kTurnDefinedMask = (1u << 11) - 1 };
// One value token of turn:lanes (a single piece between ';', no '|'): its TurnBit. An empty token and "none" give
// kTurnNone; nullopt = not an OSM value. The one token table: parse_turn of the cross-section resolver and the road
// ribbons' turn arrows (g2m::world, road_ribbons.cpp) both read it, so what the resolver calls a merge the painter
// draws as one.
std::optional<std::uint16_t> parse_turn_token(std::string_view token);

struct WidthRamp {                  // one end of a band
    std::int32_t length_mm = 0;     // 0 = no ramp at this end
    std::int32_t from_width_mm = 0; // band width exactly AT this end (at the join); ramps to width_mm
    bool operator==(const WidthRamp&) const = default;
};
struct BandProvenance {
    Provenance kind = Provenance::Inferred, direction = Provenance::Inferred, width = Provenance::Inferred,
               turn = Provenance::Inferred, change = Provenance::Inferred;
    bool operator==(const BandProvenance&) const = default;
};

struct CrossSectionBand {
    LaneKind kind = LaneKind::Driving;
    LaneDirection direction = LaneDirection::Forward;
    LaneChange change = LaneChange::Unspecified;
    bool counted = false;           // one of the OSM `lanes` (motor lanes incl. bus/turn); placement counts these only
    bool paved = true;              // Verge false; everything else true unless the surface is unpaved
    bool marked_right = false;      // render: a lane line on this band's right boundary
    std::int32_t width_mm = 0;      // nominal width away from ramps
    std::uint16_t turn = 0;         // TurnBit mask, 0 = no turn data
    BandProvenance provenance{};
    WidthRamp start{}, end{};
    bool operator==(const CrossSectionBand&) const = default;
};

enum class AnchorEdge : std::uint8_t { Left = 0, Centre = 1, Right = 2 };
enum class PlacementSource : std::uint8_t { Absent = 0, Explicit = 1, Transition = 2 };
struct PlacementAnchor {            // which point of which band lies on the OSM way line (before correction)
    std::uint8_t band = 0;          // index into bands; must be a counted band
    AnchorEdge edge = AnchorEdge::Centre;
    PlacementSource source = PlacementSource::Absent;
    bool operator==(const PlacementAnchor&) const = default;
};

enum class OffsetMode : std::uint8_t { None = 0, Ramps = 1, Hold = 2, Transition = 3 };
struct OffsetCorrection {           // lateral shift c(s) added to the anchor position, metres = mm/1000
    OffsetMode mode = OffsetMode::None;
    std::int32_t start_mm = 0, start_length_mm = 0; // Ramps: c(0)=start_mm decaying to 0 over start_length_mm
    std::int32_t end_mm = 0, end_length_mm = 0;     // Ramps: c(L)=end_mm ...; Hold: c(s)=start_mm everywhere;
                                                    // Transition: c(s)=start_mm+(end_mm-start_mm)*S(s/L)
    bool operator==(const OffsetCorrection&) const = default;
};

enum class JoinKind : std::uint8_t { None = 0 /*junction or dead end*/, Consistent = 1, LaneChange = 2,
                                     InferredAlignment = 3, PlacementConflict = 4,
                                     Landing = 5 /* a merge / exit ramp's end, landed on the added lane of the single arm (G2M-028): neighbour = that way, raw_delta_mm = the landing offset */ };
struct JoinRecord {
    JoinKind kind = JoinKind::None;
    std::int64_t neighbour_way_id = 0;   // 0 when kind == None
    std::int32_t raw_delta_mm = 0;       // delta before absorption (signed, + = B left of A)
    bool operator==(const JoinRecord&) const = default;
};

enum CrossSectionFlag : std::uint16_t {
    kXsOneway = 1u << 0, kXsMarkedTagged = 1u << 1, kXsTaperShortenedStart = 1u << 2,
    kXsTaperShortenedEnd = 1u << 3, kXsReversedOneway = 1u << 4 /* oneway=-1 */,
    kXsDualCarriagewayCandidate = 1u << 5 /* reserved for the optional dual-carriageway probe, never set in P1 */,
    kXsDefinedMask = (1u << 6) - 1 };

// Field-level declines: a tag that was present but unusable. The field falls back to inference.
enum FieldDecline : std::uint32_t {
    kDeclineLanesValue = 1u << 0, kDeclineDirectionCounts = 1u << 1, kDeclineTurnCount = 1u << 2,
    kDeclineTurnToken = 1u << 3, kDeclineChangeCount = 1u << 4 /* also an unknown change token */,
    kDeclineWidthLanesCount = 1u << 5, kDeclineWidthValue = 1u << 6, kDeclineWidthInconsistent = 1u << 7,
    kDeclinePlacementValue = 1u << 8, kDeclinePlacementRange = 1u << 9, kDeclineBusLanesCount = 1u << 10,
    kDeclineParkingScheme = 1u << 11, kDeclineSidewalkValue = 1u << 12, kDeclineCyclewayValue = 1u << 13,
    kDeclineDefinedMask = (1u << 14) - 1 };

// C1 smooth step: 2u^2 on [0, 1/2], 1 - 2(1-u)^2 on [1/2, 1], clamped outside [0, 1]. Only + - * /.
double road_smooth_step(double u) noexcept;

struct RoadCrossSection {
    std::vector<CrossSectionBand> bands;  // 1..32
    PlacementAnchor anchor;
    OffsetCorrection offset;
    JoinRecord start_join, end_join;
    std::uint16_t flags = 0;
    std::uint32_t field_declines = 0;
    Provenance count_provenance = Provenance::Inferred;     // lane count
    Provenance placement_provenance = Provenance::Inferred; // Tagged iff anchor.source == Explicit
    double length_m = 0;                  // copy of the reference length, not encoded (filled at decode from the profile)

    // Evaluation: pure, allocation-free with caller storage, plain + - * / only.
    // Width of band `band` at station s (ramps applied), metres.
    double band_width_m(std::size_t band, double s) const;
    // Lateral correction c(s), metres.
    double offset_m(double s) const;
    // Writes bands.size()+1 boundary t values, left to right (decreasing). False if out has the wrong size.
    bool boundaries_at(double s, std::span<double> out) const;
    friend bool operator==(const RoadCrossSection&, const RoadCrossSection&) = default;
};

enum class CrossSectionDeclineCode : std::uint16_t { TooManyBands = 1, TotalWidthLimit = 2, NoCountedLane = 3 };
struct CrossSectionDecline {
    CrossSectionDeclineCode code = CrossSectionDeclineCode::TooManyBands;
    std::int32_t detail = 0;
    bool operator==(const CrossSectionDecline&) const = default;
};

// The cross-section of one way from its own tags and the rules alone: bands, anchor and field declines;
// ramps, offset and joins stay zero (they need neighbours). A whole-section decline (too many bands, more than
// 100 m total, no counted lane) is reported in `decline` with `xs` left empty. Errors are for a way that is not
// a supported road (unsupported highway, noncanonical tags) or a highway the rules do not know.
struct CrossSectionBase {
    std::optional<RoadCrossSection> xs;
    std::optional<CrossSectionDecline> decline;
};
Result<CrossSectionBase> resolve_cross_section_base(const RoadGraphWay& way, const RoadRules& rules);

// The join-aware cross-section of one stretch (design section 4): resolve_cross_section_base of the way, then at
// each end that is a degree-two way join the lane matching, width ramps, offset residual and its absorber, and the
// end ramps clipped to the stretch length. A pure function of the two ways' tags, the orientation relation and the
// rules (lengths enter only through the clipping), so both stretches of a join, resolved in different tiles, agree
// and the result is tile invariant. `length_m` is the stretch's reference length; the result's length_m is set.
// A way whose base declines (or has no rules) yields the decline; a neighbour whose base declines is treated as
// "no join" because it has no section to meet.
//
// Diagnostics (g2m_xs_probe --merge-census only; never read by the product): why a node of degree three is or is not a
// merge-lane / lane-drop node (G2M-028), one code per refusal in the classification, in its order.
enum class MergeNodeReason : std::uint8_t {
    Ok = 0, Disabled, ArmsNot3, WayPassesThrough, NodeMissing,
    ArmWayMissing, ArmNoClass, ArmNoSection, ArmNotOneway, ArmNoCountedLane, ArmNoDirection,
    AllSameDirection, ThroughDeflection, RampAngle, RampNotLink, LaneSum, JoinSplit,
    AddedCountMismatch, AddedNotContiguous, AddedNotOnRampSide, Boundaries, RampBackward, LandingTooFar,
    TaperRampLanes,   // ROADS stage 6: S == T, but the link has more than one counted lane
    TaperAngle,       // ROADS stage 6r: S == T, but the link meets the single arm steeper than taper_max_angle_deg
    TaperNoRoom,      // ... its stretch leaves less than taper_min_length_m for the taper
    TaperOffsetHeld,  // ... its stretch is shifted whole (a hold or transition offset): its end cannot land
    TaperSide,        // ... the link lies on one side of the through arm and on the other of the single arm (the carriageway bends
                      // at the node with the link between its two lines): a taper would land it across the through lanes
    LandingCurvature, // ROADS stage 8a-3: a non-link ramp's landing S-ramp (4 W / a^2) is sharper than its own class's min_edge_radius_m
};
const char* merge_node_reason_name(MergeNodeReason reason);
// The classification of one node with its refusal reason and, when Ok, the roles and the landing offset.
struct MergeNodeDiagnosis {
    MergeNodeReason reason = MergeNodeReason::Ok;
    bool merge = true;
    std::int64_t through_id = 0, single_id = 0, ramp_id = 0;
    std::int32_t landing_mm = 0, landing_length_mm = 0;
    // ROADS stage 5a: what the classification measured before it refused or accepted (filled as far as it got; roles valid
    // when `roles`): the arms' counted lanes, the through arm's deflection and the ramp's angle against the single arm (deg),
    // the added lanes found and the landing offset needed (mm, valid when `landing_known`, also when it is too far).
    bool roles = false, landing_known = false;
    int single_counted = 0, through_counted = 0, ramp_counted = 0, added_count = -1;
    double through_deflection_deg = 0, ramp_angle_deg = 0;
    std::int32_t landing_needed_mm = 0;
    bool taper = false;   // ROADS stage 6: accepted as a taper node (no added lane)
    // ROADS stage 6r: the room of a taper candidate (S == T, one-lane link), measured whenever the classification got that far
    // (also when the angle gate refuses it): the link's stretch length, the far-end clearance (3c-3; 0 unless that end is a
    // junction), the length the other end claims (its longest ramp: a lane-add landing, a join's ramps; half the stretch when
    // the other end is a taper of the same link) and what is left for the taper, all mm; held: the stretch is shifted whole.
    bool taper_candidate = false, room_known = false, two_tapers = false, offset_held = false;
    std::int64_t stretch_mm = 0, far_clear_mm = 0, claim_mm = 0, avail_mm = 0;
    // the angle of the link's fitted reference at the node against the single arm (deg; -1 = not fitted); the angle gate
    // takes the larger of this and ramp_angle_deg (a chord over direction_probe_m misses a kink in the last metres)
    double ramp_fit_angle_deg = -1;
    // ROADS stage 9: the ramp-side hint changed the through join and its landing gap was checked (known: the end landed on a Ramps
    // offset); dropped: the gap was below -accept_min_gap_mm and the node was classified without the hint (the fields above are
    // that classification's).
    bool hint_checked = false, hint_gap_known = false, hint_dropped = false;
    std::int32_t hint_gap_mm = 0;
    // ROADS stage 10 (valid when `roles`): the two candidate arms X/Y (way ids, their deflections from S in deg), the arm geometry
    // makes the through arm, and the arm each role signal names the through arm (0 = the signal does not decide): S's turn:lanes
    // (at a merge the arms' merge_to tokens), ref continuity, name continuity; rule_applied: the role-tag rule chose the roles
    // (they may equal geometry's), conflict: turn tokens and ref named different arms inside the rule's window.
    std::int64_t role_x_id = 0, role_y_id = 0, role_geom_through_id = 0, role_turn_through_id = 0, role_ref_through_id = 0,
                 role_name_through_id = 0;
    double role_x_defl_deg = 0, role_y_defl_deg = 0;
    bool role_rule_applied = false, role_conflict = false;
    // ROADS stage 10r: role_checked: the tag-chosen roles differed from geometry's and were checked (resolved with them: landed,
    // worst landing gap role_gap_mm when role_gap_known); role_dropped: the check failed and the node is the geometric roles' result.
    bool role_checked = false, role_gap_known = false, role_dropped = false;
    std::int32_t role_gap_mm = 0;
    // ROADS stage 14: align_changed: the landed alignment (the through pair's residual with the added lanes at full width) changed
    // the join; align_checked: it was gap-checked - the ramp's worst landing gap with it (new) and with the join as before (old);
    // align_applied: the node keeps it; align_dropped: the check failed, or the landing refused with it (align_checked false), and
    // the node is the unaligned result.
    bool align_changed = false, align_checked = false, align_applied = false, align_dropped = false;
    bool align_old_known = false, align_new_known = false;
    std::int32_t align_old_gap_mm = 0, align_new_gap_mm = 0;
};
MergeNodeDiagnosis diagnose_merge_node(const RoadReferenceBuilder& builder, std::int64_t node_id, const RoadRules& rules);
// What resolve_cross_section did at each end of the stretch (0 = start, 1 = end).
enum class CrossSectionEndNote : std::uint8_t {
    NoJoin = 0,             // no degree-two join and no merge-node role (the merge reason says why)
    Joined,                 // a join was resolved (kind in `kind`)
    NeighbourMissing,       // the joined way is not in the graph
    NeighbourNoSection,     // the joined way has no section (unsupported or declined)
    NeighbourNoClass,       // the joined way's highway has no rules
    Landed,                 // this way is the ramp of a merge node and its end landed
    LandingZero,            // ... the landing offset (or its length) is 0: nothing to land
    LandingOffsetHold,      // ... the stretch's offset is a Hold (a whole-stretch shift) and keeps it
    LandingOffsetTransition,// ... the stretch's offset is a Transition and keeps it
    LandingEndTaken,        // ... this end already carries a join correction
};
const char* cross_section_end_note_name(CrossSectionEndNote note);
struct CrossSectionEndTrace {
    CrossSectionEndNote note = CrossSectionEndNote::NoJoin;
    bool merge_ran = false;                                // the degree-three classification ran at this end
    MergeNodeReason merge_reason = MergeNodeReason::Ok;
    JoinKind kind = JoinKind::None;                        // the resolved join's kind (Joined)
    bool tapered = false;                                  // some band of this end got a width ramp (before clipping)
    bool split = false;                                    // the join's direction groups did not match (section 4.7)
    std::int32_t delta_mm = 0;                             // the join residual before absorption (A's frame)
    std::int8_t partner[32]{};                             // per band of A: the matched band of the neighbour in ITS own
                                                           // band order, -1 unmatched (valid when note == Joined)
    bool neighbour_same = true;                            // the neighbour runs in A's direction at the node
    // Gore shoulders (ROADS stage 1): this end is the ramp or the through arm of a landed merge node.
    bool gore = false;                                     // the rule ran at this end (a landing applies at the node)
    std::int32_t gore_nose_mm = 0;                         // the nose station from the node (the cap when not reached)
    bool gore_nose_reached = false;                        // the gap reached both full shoulders within the cap
    std::int32_t gore_min_gap_mm = 0;                      // the smallest sampled lane-edge gap before the nose (negative: lanes cross)
    std::int32_t gore_min_gap_at_mm = 0;                   // ... and its station from the node
    // ROADS stage 2b: the facing shoulder's ramp length, shared by both ways of the node (from the link's gap profile).
    std::int32_t gore_link_nose_mm = 0;                    // the link's nose (both ways use it)
    bool gore_link_nose_reached = false;
    std::int32_t gore_ramp_mm = 0;                         // L_g before the served-section trim
    std::int32_t gore_overlap_mm = 0;                      // the worst shoulder overlap with L_g (<= gore_overlap_tol_mm unless capped)
    std::int32_t gore_overlap_at_mm = 0;                   // ... and its station from the node
    bool gore_capped = false;                              // no length within the cap met the condition
    bool gore_stretch_bound = false;                       // ... and a stretch (not gore_max_m) set the cap
    bool gore_other_shorter = false;                       // the other way's stretch allows less than this one's (and binds the cap)
    bool gore_ramp_trimmed = false;                        // the served section's far-end ramps cut L_g further
    std::int32_t gore_shoulder_mm = 0;                     // this way's full facing shoulder (0: none, nothing ramped)
    // Clearance landing (ROADS stage 2a): this end is the ramp's landed end.
    bool landing_clear = false;                            // the rule ran at this end
    std::int32_t landing_base_mm = 0;                      // the slope-derived landing length (after the stretch fit)
    std::int32_t landing_clear_mm = 0;                     // the first station where the unshifted lanes are clear (the cap when never)
    bool landing_clear_reached = false;                    // ... found within the cap
    std::int32_t landing_final_mm = 0;                     // the landing length served
    std::int32_t landing_min_gap_mm = 0;                   // the smallest sampled lane-edge gap over the served landing
    std::int32_t landing_min_gap_at_mm = 0;                // ... and its station from the node
    // ROADS stage 9 (diagnostics only): the same gap at that station with the landing offset 0 (the ramp's unshifted line;
    // INT32_MIN when no through way is abreast there)
    std::int32_t landing_raw_gap_at_worst_mm = 0;
    // ROADS stage 16 (diagnostics only, never read back into geometry): the smallest sampled lane-edge gap over the served
    // landing from gore_step_m on (the node station excluded; INT32_MAX when the landing is shorter than one step)
    std::int32_t landing_min_gap_beyond_node_mm = 0;
    bool landing_no_outer_shoulder = false;                 // ROADS 3b: a landed end with no outer shoulder band to widen
    bool landing_shoulder_added = false;                    // ROADS 3c-2: ... and one was added there (the single arm has a shoulder)
    std::int32_t landing_centre_mm = 0;                     // ROADS 3b: counted-lane centre at the node before the landing (subtracted)
    // ROADS stage 16: the centre was probed with the served (scaled) ramp lengths and differs from the unscaled probe's
    bool landing_centre_scaled = false;
    std::int32_t landing_centre_unscaled_mm = 0;            // ... the unscaled probe's centre in this resolve (stage 3b's probe)
    bool landing_centre_dropped = false;                    // ... and the guard kept the unscaled result (the landing gap got worse)
    std::int32_t landing_centre_gap_old_mm = 0;             // ... the guard's worst landing gap without / with the rule (mm)
    std::int32_t landing_centre_gap_new_mm = 0;
    std::int32_t landing_width_mm = 0;                      // ROADS 3b: the landed width ramps' length (min of L and the far-end cap)
    bool landing_widths_skipped = false;                    // ROADS 3b: that length is below gore_step_m: no landing widths at this end
    std::int32_t far_trim_estimate_mm = 0;                  // ROADS 3c-3: the trim estimate at the stretch's far junction (0: none)
    std::int32_t far_clear_mm = 0;                          // ROADS 3c-3: the landing widths' far-end clearance (0: no far junction)
};
struct CrossSectionTrace { CrossSectionEndTrace ends[2]{}; };
// `fit_limits`: the planar reference fit of the served profiles (the gore-shoulder rule measures the ramp and the through
// carriageway on it); nullptr = curvature exceptions on and the rules' chord bound, as the served tiles fit.
Result<CrossSectionBase> resolve_cross_section(const RoadReferenceBuilder& builder, std::int64_t way_id,
    RoadStretch stretch, double length_m, const RoadRules& rules, CrossSectionTrace* trace = nullptr,
    const ReferenceFitLimits* fit_limits = nullptr);

// World-space point at station s and lateral offset t (metres, positive left of the reference direction), in the
// same UTM frame as RoadReferenceLine::at.
struct LateralPoint { double x = 0, y = 0; };
Result<LateralPoint> lateral_point(const RoadReferenceLine& reference, double s, double t);

// ---- Consumer API (design sections 8.1 and 9.1). All pure, allocation-free, noexcept. ----
// R5 D3: every query takes an optional LaneSurfaceEval (road_lane_surface.h, built once from the entry's section-9 record): with
// it the boundaries are the solved lane surface's (lane_surface_boundaries) instead of xs.boundaries_at; xs is then the entry's
// free cross-section (section 3). Without it (a kind-0 entry, encoding 10) nothing changes.
struct LaneSurfaceEval;
bool lane_surface_boundaries(const RoadCrossSection& xs, const LaneSurfaceEval& lane, double s, std::span<double> out) noexcept;

// t of the carriageway edges at station s: counted lanes plus the Parking and Cycle bands that sit on the
// carriageway (design 3.4: the order outward is Parking, Cycle, Shoulder, Verge or Sidewalk).
struct CarriagewayEdges { double left = 0, right = 0; };
CarriagewayEdges carriageway_edges(const RoadCrossSection& xs, double s, const LaneSurfaceEval* lane = nullptr) noexcept;
// t of the driving-lane edges at station s: the outer edges of the outermost counted non-Parking bands (design 2.3 /
// rule 3: the facing edge of a shared surface). No such band: the carriageway edges.
CarriagewayEdges driving_lane_edges(const RoadCrossSection& xs, double s, const LaneSurfaceEval* lane = nullptr) noexcept;

enum class CrownKind : std::uint8_t { Roof = 0, OneSidedRight = 1, OneSidedLeft = 2 };
// The one footprint that carving, the render ribbon and the grip raster all use (lateral t in metres,
// positive left of the reference direction, at station s).
struct CarveFootprint {
    double paved_left = 0, paved_right = 0;               // carriageway plus Shoulder and Sidewalk bands (sidewalks flush)
    double roadbed_left = 0, roadbed_right = 0;           // paved without the Sidewalk bands: what the grip raster paints as road
    double carriageway_left = 0, carriageway_right = 0;   // as carriageway_edges
    double outer_left = 0, outer_right = 0;               // every band incl. Verge: the flat area carving levels
    double crown_pivot = 0;                               // t of the crown line (8.2)
    CrownKind crown = CrownKind::Roof;
    // Kerb data (owner decision Q1: a raised VISUAL 12 cm kerb in the data and render API, physics flush):
    // has_kerb_* is true on a side with a Sidewalk band; kerb_* is the t of the kerb line, the boundary between
    // the sidewalk and the road bed. The height is kRoadKerbHeightM; no carved height ever includes it.
    bool has_kerb_left = false, has_kerb_right = false;
    double kerb_left = 0, kerb_right = 0;
};
inline constexpr double kRoadKerbHeightM = 0.12;
// Crown: a two-way road is a roof whose ridge is the boundary between the Backward and the Forward counted
// lanes (the carriageway centre if the lanes have no such boundary); a one-way carriageway falls one-sided
// (RoadAttributes::crown_per_mille, 25 per mille) to the right of the TRAVEL direction: OneSidedRight with the
// pivot on the left carriageway edge, or OneSidedLeft with the pivot on the right edge for oneway=-1.
CarveFootprint carve_footprint(const RoadCrossSection& xs, double s, const LaneSurfaceEval* lane = nullptr) noexcept;

// Lane queries for traffic. A lane's own turn data is in its travel direction as in OSM.
struct LaneQuery {
    std::size_t band = 0;
    double centre_t = 0;                 // in the reference frame (positive left of the way direction)
    double width_m = 0;
    LaneDirection direction = LaneDirection::Forward;
    std::uint16_t turn = 0;
    LaneKind kind = LaneKind::Driving;
};
// Counted, non-Parking lanes whose direction matches `travel` (Forward or Backward; Both lanes match either),
// ordered left to right in the TRAVEL direction; lanes narrower than 0.5 m (mid-taper) are excluded. Writes at
// most out.size() entries and returns how many were written (any other `travel` value returns 0).
std::size_t driving_lanes_at(const RoadCrossSection& xs, double s, LaneDirection travel, std::span<LaneQuery> out,
                             const LaneSurfaceEval* lane = nullptr) noexcept;
} // namespace g2m
