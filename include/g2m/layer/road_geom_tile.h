#pragma once
#include "g2m/layer/road_graph_tile.h"
#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_profile.h"
#include "g2m/layer/road_geom_records.h"
#include "g2m/layer/road_lane_surface.h"
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <optional>
#include <span>
namespace g2m {
inline constexpr std::string_view kRoadGeomLayer = "g2m.roads.geom";
// Encoding 10 (merge lanes and exits, decision G2M-028): the byte layout of encoding 9. The value domains grew: JoinKind 5
// (Landing) in the cross-section joins and JunctionDecline 6 (MergeLane) in section 5, so an encoding-9 decoder rejects
// such a tile. The deriver writes 10.
inline constexpr std::uint16_t kRoadGeomEncoding = 10;
// Encoding 11 (street fidelity P3 phase R5, design 2.7, G2M-037): encoding 10 plus section 9, the served lane surfaces
// (road_lane_surface.h). Not written by the deriver yet: only when RoadGeomTile::encoding asks for it (R5, behind a switch).
inline constexpr std::uint16_t kRoadGeomEncodingLaneSurfaces = 11;
// Encoding 9 (underpass decks, decisions D53-D58): encoding 8 plus section 8, the underpass deck spans of ground
// stretches over a lower road in a DEM cutting (RoadGeomTile::underpasses). Still decoded, and written when
// RoadGeomTile::encoding asks for it.
inline constexpr std::uint16_t kRoadGeomEncodingUnderpass = 9;
// Encoding 8 (terrain migration phase 4, decision D47): the byte layout of encoding 7, with provenance 4 (TunnelFloor)
// allowed in section 7 and a profile on a tunnel stretch carrying it. Still decoded, and written when
// RoadGeomTile::encoding asks for it (a tile without underpass decks).
inline constexpr std::uint16_t kRoadGeomEncodingTunnels = 8;
// Encoding 7 (street fidelity P2 slice 8): encoding 6 plus junctions (section 5), furniture (section 6) and the
// profile provenance (section 7, values 0..3). Still decoded, and written when RoadGeomTile::encoding asks for it (a
// tile without tunnel floors).
inline constexpr std::uint16_t kRoadGeomEncodingJunctions = 7;
// The P1 body format (cross-sections and features, no junctions, furniture or provenance). Still decoded, and written
// when RoadGeomTile::encoding asks for it (a tile without junctions, furniture and completed profiles): the
// compatibility tests reproduce the encoding-6 bodies with it. The deriver never writes it.
inline constexpr std::uint16_t kRoadGeomEncodingPrevious = 6;
// The previous body format (profiles only, no cross-sections); still decoded, never written.
inline constexpr std::uint16_t kRoadGeomEncodingLegacy = 5;
// The encodings that carry section 8 (the underpass decks): 9, 10 and 11.
inline constexpr bool has_underpass_section(std::uint16_t encoding) { return encoding == kRoadGeomEncoding || encoding == kRoadGeomEncodingUnderpass || encoding == kRoadGeomEncodingLaneSurfaces; }
struct RoadGeomEntry {
    std::int64_t way_id = 0;
    RoadStretch stretch;
    std::optional<RoadProfile> profile;
    std::optional<Error> decline;
    // Encoding 6. Exactly one of the two is set for an entry with a profile, neither for a declined
    // entry (no profile means no reference to place a cross-section on) and neither for an encoding-5 tile.
    std::optional<RoadCrossSection> cross_section;
    std::optional<CrossSectionDecline> cross_section_decline;
};
// A traffic-calming feature at a shape node inside a stretch (design 8.3, owner decision Q2: every feature that has
// a height is carved, the lateral kinds render only; ProfileFeatureKind is declared in road_rules.h).
// Lateral extent: width_mm 0 = across the whole carriageway (carriageway_edges), else that width centred on it;
// a cushion is carved across the lane group because a partial width cannot be represented on the 1 m grid.
// height_mm is a height above the profile, except for a Dip where it is the depth below it.
struct ProfileFeature {
    std::size_t entry_index = 0;     // into RoadGeomTile::entries; the entry has a cross-section
    std::int64_t node_id = 0;
    double station_m = 0;            // along the entry's reference line
    ProfileFeatureKind kind = ProfileFeatureKind::Bump;
    bool carve = false;              // true: part of the carved height; false: render only
    std::int32_t length_mm = 0, height_mm = 0, width_mm = 0; // width 0 = full carriageway
    Provenance provenance = Provenance::Inferred;
    friend bool operator==(const ProfileFeature&, const ProfileFeature&) = default;
};
// Where an entry's profile came from (design 6.6). Strict is build_road_profile at the policy limits; the others are
// the completion tier and exist only in a tile built with RoadCompletionOptions::enabled.
enum class ProfileProvenance : std::uint8_t {
    Strict = 0,              // build_road_profile at the policy limits (also a still-declined entry)
    Retry = 1,               // 20 m samples, 16384 iterations, same limits (game parity)
    BridgeCompleted = 2,     // span re-fitted between abutments at relaxed limits
    GroundCompleted = 3,     // relaxed ground fit of a stretch the strict pass declined
    TunnelFloor = 4,         // tunnel stretch fitted to the DEM floor (or the portal chord), encoding 8 only (D47)
};
struct RoadProfileOrigin {
    ProfileProvenance provenance = ProfileProvenance::Strict;
    std::uint16_t strict_decline_code = 0;  // the ErrorCode of the strict decline that was replaced (0 for Strict)
    friend bool operator==(const RoadProfileOrigin&, const RoadProfileOrigin&) = default;
};
// The completion tier of design 6.6 (road_completion.h). Off by default in the library; the deriver turns it on with
// served_road_completion_options() (slice 8). Encoding 6 cannot carry a completed profile (encode_road_geom refuses
// one); encoding 7 stores the provenance of every entry (section 7).
struct RoadCompletionOptions {
    bool enabled = false;
    double retry_spacing_m = 20;          // step 1: the game's retry
    int retry_iterations = 16384;
    double abutment_ground_m = 32;        // ground path to a support point (game: 32 m)
    double abutment_path_m = 200;         // total walk, bridge edges included (D25 locality; 200 m since D48, owner Q2)
    double ground_spacing_m = 40;         // step 3 samples
    double ground_ramp_m = 32;            // step 3 anchor ramps
    // Tunnel floors (D47, the game's tunnel step): DEM samples every tunnel_spacing_m along the reference, fitted at
    // tunnel_max_grade / tunnel_min_radius_m with the clamped first/last sample secants as end grades. A tunnel at
    // least tunnel_chord_min_length_m long is fitted to the straight chord between its two portal samples instead (the
    // DEM above a deep tunnel is the mountain, not the floor); 0 = never (every tunnel follows the DEM, the game's
    // rule, and this struct's default). Owner ruling 2026-10-15 (Q1): long tunnels follow straight lines; the served
    // threshold is de.json's tunnel.straight_grade_min_length_m (200 m), see served_road_completion_options().
    bool tunnel_floors = true;
    double tunnel_spacing_m = 5;
    double tunnel_max_grade = 0.30;
    double tunnel_min_radius_m = 20;
    double tunnel_chord_min_length_m = 0;
    // D65: a tunnel shorter than tunnel_chord_min_length_m but at most tunnel_cut_max_length_m long whose DEM rises
    // between tunnel_cut_hump_min_m and tunnel_cut_hump_max_m above its portal chord also takes the chord (an open cut
    // through an embankment, the terrain carve cuts the bank); 0 = never. Served from de.json's tunnel block.
    double tunnel_cut_max_length_m = 0, tunnel_cut_hump_min_m = 0, tunnel_cut_hump_max_m = 0;
    // D47: at a bridge end node the end plane of an accepted bridge stretch ending there (its height, its end grade
    // along its heading) takes precedence over the walk, as the game's anchor map does; the walk tries every incident
    // bridge edge in order, not only the first.
    bool bridge_anchor_reuse = true;
    // Terrain migration phase 7a-1 (docs/structure_classification.md section 5): the ground side owns the join at a
    // tunnel portal. A tunnel stretch end takes the plane of the ground road that joins it: the end height and grade of
    // an accepted (strict or retried) ground profile ending at the node, else the approach level (median DEM 2-8 m out
    // along the joining ground way, portal_approach.h) with that way's measured grade; two tunnel stretches meeting
    // at a node without a ground way share the junction plane. A ground stretch still declined after the strict pass
    // and the retry then ends on that plane (step 3). Default off: the previous release's tunnel step (the game's).
    bool tunnel_portal_anchor = false;
    // Terrain migration phase 7a-2 (docs/structure_classification.md sections 3.2 and 5): the tunnel floor is the design floor of
    // the whole connected tunnel component (structure_floor.h): the highest profile that stays structure_clearance_m +
    // structure_roof_m under the bare earth (except within that depth / structure_max_grade of a portal), meets every portal
    // anchor and climbs at most structure_max_grade, one value at every shared node. It replaces the D47/D52/D65 floors (the
    // chord and cut options are then unused). Needs tunnel_floors and tunnel_portal_anchor. Anchors the floor cannot meet
    // under the grade are handled by the 7a-1 reach rule on the adjacent portal pairs (the ground gives way). Default off.
    bool tunnel_design_floor = false;
    double structure_clearance_m = 4.7, structure_roof_m = 1.0, structure_max_grade = 0.05;
};
// The outer bounds of the tunnel options; the validator certifies a TunnelFloor profile against them.
inline constexpr double kRoadCompletionMaxTunnelGrade = 0.30;
inline constexpr double kRoadCompletionMinTunnelRadiusM = 20;
// The completion options of the served roads.geom tiles: the tier on, every value at its default except the tunnel
// straight-grade threshold, which comes from the embedded de.json (tunnel.straight_grade_min_length_m). RoadGeomDeriver
// builds with them and writes each value into its config hash text; the goldens and the tests that mean "what the
// deriver serves" use this function too.
inline RoadCompletionOptions served_road_completion_options() {
    RoadCompletionOptions o; o.enabled = true;
    o.tunnel_chord_min_length_m = builtin_road_rules_de().tunnel.straight_grade_min_length_m;
    o.tunnel_cut_max_length_m = builtin_road_rules_de().tunnel.cut_max_length_m;
    o.tunnel_cut_hump_min_m = static_cast<double>(builtin_road_rules_de().tunnel.cut_hump_min_mm) / 1000.0;
    o.tunnel_cut_hump_max_m = static_cast<double>(builtin_road_rules_de().tunnel.cut_hump_max_mm) / 1000.0;
    o.tunnel_portal_anchor = true;
    {   // 7a-2: the design floor of the tunnel components, the road column of de.json's structure block
        const auto t = builtin_road_rules_de().structure.thresholds(StructureClass::Road);
        o.tunnel_design_floor = true; o.structure_clearance_m = t.clearance_m; o.structure_roof_m = t.roof_m; o.structure_max_grade = t.max_grade;
    }
    return o;
}
// What the completion tier did, per kind (design 6.6; diagnostics only, never stored).
struct RoadCompletionStats {
    std::size_t retry_candidates = 0, retry_accepted = 0;
    std::size_t bridge_candidates = 0, bridge_completed = 0, bridge_no_support = 0, bridge_fit_failed = 0;
    std::size_t ground_candidates = 0, ground_completed = 0, ground_failed = 0;
    std::size_t ground_bridge_anchored = 0;  // completed stretches with at least one end on a bridge abutment plane
    std::size_t ground_grades_eased = 0;     // completed only after easing both end grades toward the chord (D43)
    std::size_t ground_base_fallback = 0;    // completed on the base anchors after the accepted bridge planes left no cubic (D47)
    std::size_t tunnel_candidates = 0, tunnel_completed = 0, tunnel_chord = 0, tunnel_cut = 0, tunnel_failed = 0;
    std::size_t bridge_anchor_reused = 0;    // end nodes whose plane came from an accepted bridge stretch (D47), once per node
    std::size_t walk_other_side = 0;         // bridging nodes whose walk found support only away from a later bridge edge (D47)
    std::size_t strict_anchors = 0;          // bridging end nodes that took the strict pass's anchor (D30), once per node
    // 7a-1 portal planes, once per node: from an accepted ground profile / from the approach level / the junction plane
    // of tunnel stretches meeting without a ground way.
    std::size_t portal_ground = 0, portal_approach = 0, portal_joint = 0;
    std::size_t portal_clamped = 0;          // portal nodes the ground gave way at (the tunnel could not climb to the ground anchor), once per node
    std::size_t portal_free_end = 0;         // unjoined tunnel ends moved to the nearest height the floor can reach from the anchored end
    std::size_t ground_portal_unreachable = 0; // ground stretches that could not reach a moved portal plane and keep the unmoved one (a step of the shift remains)
    std::size_t ground_portal_refit = 0;     // retry-accepted ground stretches re-fitted to such a moved portal plane
    std::size_t portal_tunnel_ends = 0;      // tunnel floor ends anchored on a portal plane
    std::size_t portal_tunnel_straight = 0;  // ... on the straight floor between the portal heights (the portal grades left no cubic)
    std::size_t portal_tunnel_unfit = 0;     // tunnel floors whose portal planes left no floor (kept on the DEM)
    std::size_t ground_tunnel_anchored = 0;  // declined ground stretches completed on a tunnel portal plane
    std::size_t ground_tunnel_chord = 0;     // ... completed on the chord from the portal (the stretch departs from the DEM's grade)
    std::size_t ground_tunnel_unfit = 0;     // ... whose portal plane left no cubic (completed on the DEM planes, or declined)
    // 7a-2 design floor, per connected tunnel component solved in this call (a component is solved once, whichever of its
    // stretches asks first; a component that crosses the tile is counted by every tile that reads it).
    std::size_t floor_components = 0, floor_stretches = 0, floor_stations = 0, floor_portals = 0, floor_free_portals = 0;
    std::size_t floor_pairs = 0, floor_pairs_shifted = 0, floor_pairs_beyond_grade = 0, floor_pairs_still_beyond_grade = 0, floor_anchor_misses = 0;
    std::size_t floor_not_converged = 0, floor_unsolved = 0;   // components that hit the pass cap / that have no finite floor or an unreadable stretch
    std::size_t floor_entries = 0, floor_entry_own_grades = 0, floor_entry_straight = 0, floor_entry_failed = 0;   // entries fitted: designed grades / own-side slopes / straight chord / no profile
    std::size_t floor_fit_over_250mm = 0;    // entries whose fitted floor leaves the design floor by more than 0.25 m
    double floor_fit_max_deviation_m = 0;    // the largest |fitted floor - design floor| over the entries
    double floor_max_shift_m = 0;            // the largest anchor move of the reach handler
    struct FloorComponentReport {
        std::int64_t first_way = 0; std::uint32_t first_start_ref = 0;   // the lowest (way id, start ref) of the component: its identity
        std::size_t stretches = 0, stations = 0, portals = 0, free_portals = 0, pairs = 0, pairs_shifted = 0, pairs_beyond_grade = 0, pairs_still_beyond_grade = 0, passes = 0;
        double length_m = 0, max_shift_m = 0; bool ok = false;
    };
    std::vector<FloorComponentReport> floor_reports;
};
// Encoding 9, section 8 (decisions D53-D58): a deck span of a ground stretch over a lower road that runs in a DEM
// cutting under it without a bridge tag (road_underpass.h). The profile over [start_m, end_m] is the rim chord, not
// the DEM; a consumer builds a deck (structure surface and collider) over the span from the served profile, as for a
// bridge, and carves the ground stretch only outside it. Stations in integer mm, strictly inside the stretch.
struct RoadUnderpass {
    std::size_t entry_index = 0;        // a ground entry (profile, neither bridge nor tunnel)
    double start_m = 0, end_m = 0;      // deck stations along the entry's reference, 0 < start < end < length
    std::int32_t depth_mm = 0;          // the deepest crossing's depression under the rim chord (diagnostic)
    std::uint16_t flags = 0;            // reserved, 0
    std::vector<std::int64_t> lower_ways;   // the lower ways under the deck, ascending, unique, non-empty
    friend bool operator==(const RoadUnderpass&, const RoadUnderpass&) = default;
};
struct RoadUnderpassStats;   // road_underpass.h
class RoadUnderpassFinder;   // road_underpass.h
// The underpass pass of build_road_geom_tile (D53). `crossings` is a canonical graph holding every way that crosses a
// segment of a tile way (merge_road_graphs over road_crossing_dependencies, the tile graph included); null = the
// context (or the tile graph). Off by default in the library; the deriver turns it on when de.json's underpass block
// is enabled. On, the built tile has encoding 9 and the ground profiles are masked over the spans it serves.
struct RoadUnderpassOptions {
    bool enabled = false;
    const RoadGraph* crossings = nullptr;
    RoadUnderpassStats* stats = nullptr;
};
struct LaneSurfaceRules;   // road_lane_serving.h
// The lane-surface pass of build_road_geom_tile (street fidelity P3 phase R5, design 2.7). Off by default: the tile is built exactly as
// before. On, the tile has encoding 11: the lane-profile solver runs over the context (solve_lane_surfaces), every way of a solved
// component is fitted on the solver's frame (lane_profile_fit_limits) and its strict entries carry the free cross-section in section 3
// and their cut of the solved profile in section 9 (kind 1); every other entry is kind 0, built as before. The gores whose node the
// tile owns (road_tile_contains) and the components of the tile's ways are listed in section 9.
struct RoadLaneSurfaceOptions {
    bool enabled = false;
    const LaneSurfaceRules* rules = nullptr;   // null: the built-in German set
    // the context's roads.graph tiles that are absent (outside coverage), sorted: the lane plan's coverage edge
    std::span<const TileKey> absent_graph_tiles;
};
// Every graph stretch has exactly one accepted profile or explicit decline.
// Consumers must inspect declines; this is never an implicitly complete mesh.
struct RoadGeomTile {
    RoadGraphTile source;
    std::vector<RoadGeomEntry> entries;
    // The P1 traffic-calming features as resolved per entry. Junction suppression and the raised-junction ramps
    // (decisions D22/D23) are NOT applied here: they are a pure function of the junction records
    // (adjust_features_for_junctions), which only the owner tile holds, so a consumer applies them with the junctions
    // it has loaded. Sorted by (entry_index, station bits, node_id).
    std::vector<ProfileFeature> features;
    // 10 for everything built with the underpass pass, else 8; 9 for a decoded body without merge lanes; 7, 6 or 5 for a decoded older body. 8 has no underpass
    // decks; 7 has no tunnel floors; 6 has no junctions, furniture
    // or origins; 5 also no cross-sections or features (consumers fall back to the symmetric RoadAttributes::width_mm path).
    std::uint16_t encoding = kRoadGeomEncodingTunnels;
    // One per entry (design 6.6, section 7 of encoding 7): every built tile has them (all Strict without the
    // completion tier). Empty for a decoded encoding-6/5 body.
    std::vector<RoadProfileOrigin> origins;
    // Encoding 7, design 5.1: the junctions whose owner node (nodes.front(), the smallest id) lies in this tile's
    // level-2 square (half-open floor membership on integer mm, as for edge midpoints), ascending by owner, a
    // single-node record before the owner's ClusterTooLarge record. Entry indices refer to this tile's entries.
    std::vector<RoadJunction> junctions;
    // Encoding 7: build_road_furniture over this tile with `junctions` (entry furniture of every entry the record's
    // owning entry rule picks in this tile, plus the furniture of the junctions above; junction_index refers to them).
    std::vector<RoadFurniture> furniture;
    // Encoding 9 (D53-D58): underpass deck spans, sorted by (entry_index, start_m), non-overlapping per entry.
    std::vector<RoadUnderpass> underpasses;
    // Encoding 11 (R5): section 9, parallel to entries. Empty (no entries, gores or components) for every other encoding.
    LaneSurfaceSection lane_surfaces;
};
// R5 D3: the entry's section-9 record when it is kind 1, else nullptr (kind 0, encoding 10). Every consumer of a tile entry's
// edges passes it to the consumer API (carve_footprint and the others), so a solved way is read with its solved edges.
inline const LaneSurfaceRecord* lane_record_of(const RoadGeomTile& tile, std::size_t entry) noexcept {
    return entry < tile.lane_surfaces.entries.size() && tile.lane_surfaces.entries[entry] ? &*tile.lane_surfaces.entries[entry] : nullptr;
}
// The per-entry shape section 9 is checked against: band count of the entry's cross-section (0 without one) and its reference
// length in mm.
std::vector<LaneSurfaceEntryShape> lane_surface_shapes(const RoadGeomTile& tile);
// Feature shape (owner decision Q2: representable on the 1 m grid). Every carved feature is a plateau with two C1
// smooth-step ramps (road_smooth_step), at least kFeatureMinRampMm per side, so the narrowest carved feature is 2 m
// long. Bump, MiniBumps, RumbleStrip, Cushion, Dip and Hump have no plateau: ramp = half the length. A Table ramps
// at 1:kFeatureTableRampRatio (ramp = 10 x height), clamped to [kFeatureMinRampMm, length / 2]. `length_mm` stays
// the nominal length; the carved length is feature_effective_length_m.
inline constexpr std::int32_t kFeatureMinRampMm = 1000;
inline constexpr std::int32_t kFeatureTableRampRatio = 10;
double feature_ramp_m(const ProfileFeature& f) noexcept;             // per side
double feature_effective_length_m(const ProfileFeature& f) noexcept; // max(length, 2 x ramp)
// The carved height of one feature at station s of its entry: 0 for a render-only feature, a plateau of height h
// with smooth-step ramps otherwise, negative for a Dip. Pure, + - * / only.
double feature_height_contribution_m(const ProfileFeature& f, double station_m) noexcept;

// `context` (optional) is a canonical graph holding every way incident to the
// nodes of graph.graph's ways (merge_road_graphs over the tiles named by
// road_context_dependencies). Stretch extents, join headings and profiles then
// depend on the world, not on the tile. Without it the tile graph itself is the
// context, which is only exact for a graph that is complete at its own nodes.
// Order: strict profiles, the completion tier (when enabled), cross-sections and features, the junctions
// (build_road_junctions, then the owner filter of 5.1), the furniture (build_road_furniture with the owned
// junctions), the origins (all Strict without the tier), the underpass decks (with `underpass` on and the rules'
// underpass block enabled: the strict and completed ground profiles are masked, encoding 9), then validate_road_geom_tile.
Result<RoadGeomTile> build_road_geom_tile(const RoadGraphTile& graph,
    const RoadDemSampler& dem, const RoadProfileLimits& limits = {}, const RoadGraph* context = nullptr,
    const RoadRules& rules = builtin_road_rules_de(), const RoadCompletionOptions& completion = {},
    RoadCompletionStats* completion_stats = nullptr, const RoadUnderpassOptions& underpass = {},
    const RoadLaneSurfaceOptions& lanes = {});
// Sum of every carved feature of `entry` at station s (metres, 0 without one). Features are sorted by entry, so this
// is a binary search plus the entry's own features. A consumer adds it to the vertical profile and the crown:
// z = profile(s) + crown(t) + feature_height_m(tile, entry, s), over the feature's lateral extent.
double feature_height_m(const RoadGeomTile& tile, std::size_t entry, double s) noexcept;
// The features of one entry from the node tags of its way (build_road_geom_tile calls this). Every INTERIOR node of
// the stretch (end nodes belong to the junction, P2) with a recognised `traffic_calming` value (bump, mini_bumps,
// rumble_strip, cushion, hump, table, chicane, choker, island, painted_island as Island, dip; anything else, `yes`
// included, is ignored). Length: a clean `traffic_calming:length` in metres (0 < L <= 50, Tagged) else the rules
// default (Inferred). A feature whose carved length would cross a stretch end is shortened to fit (Derived); one
// with less than 1 m to either end (render-only kinds: 0.5 m) is dropped. The station is that of the reference
// point nearest the node: the knot itself or the middle of the rounded corner arc. Sorted by (station, node id).
// `entry` needs its profile; an entry without a cross-section has no features.
Result<std::vector<ProfileFeature>> resolve_profile_features(const RoadGraph& graph, const RoadGeomEntry& entry,
    std::size_t entry_index, const RoadRules& rules);
// Design 5.1: true iff the point lies in the key's square (half-open floor membership on integer mm): the junction
// owner rule of encoding 7.
bool road_tile_contains(const TileKey& key, const geom::PointMm& p) noexcept;
Result<void> validate_road_geom_tile(const RoadGeomTile& tile);
Result<TileBody> encode_road_geom(const RoadGeomTile& tile);
Result<RoadGeomTile> decode_road_geom(const TileBody& body);
LayerDesc road_geom_desc();
// The deriver's switches. lane_surfaces (street fidelity P3 phase R5): the lane-surface ring walk (lane_surface_dependencies,
// one discovery stage per round after the tunnel walk) and build_road_geom_tile's lane-surface pass with the built-in rule
// sets (encoding 11). Off: the deriver, its config text and every tile are exactly as before (encoding 10). On by default
// since ROADS R6 (2026-11-27); the default must equal LayerOptIn::lane_surfaces (terrain_service.h, static_assert in
// terrain_service.cpp).
struct RoadGeomDeriverOptions {
    bool lane_surfaces = true;
};
// The text RoadGeomDeriver hashes into its config hash (design 9.3); with lane_surfaces it adds the lane rule files' hashes.
std::string road_geom_config_text(const RoadGeomDeriverOptions& options = {});
// Test hook (ROADS R6 bake, 2026-11-27): the dependency closure of the tunnel walk and the lane ring with a caller's round
// function; returns every ref any round named (a later round may name fewer).
Result<std::vector<InputTileRef>> road_dependency_closure_for_test(const RoadGraphTile& graph, std::span<const InputTile> inputs,
    std::span<const InputTileRef> stage_context, bool* complete, const std::function<Result<std::vector<InputTileRef>>(const RoadGraph&)>& step);
// Closure-round memo (ROADS G, 2026-12-01): one round of the tunnel-component walk or the lane ring is a pure function of the
// merged context graph, and every discovery stage of one request (and the derive itself) repeats the rounds of the stage before
// it. The memo keys a round's result by the FULL input set of that round: walk kind, the target graph's body hash and the ordered
// (ref, body hash) of every context graph tile merged into it - so a hit can only ever return what the round would compute.
// It lives in the deriver, is mutex guarded, holds at most kMax entries (cleared when full) and drops a target's entries when
// its derive() finishes. Derived bytes and the dependency lists are unchanged; the first request of a tile computes as before.
struct RoadClosureMemo {
    static constexpr std::size_t kMax = 2048;
    struct Entry { TileKey target; std::vector<InputTileRef> refs; };
    std::mutex mu;
    std::map<std::string, Entry> rounds;
    std::uint64_t hits = 0, misses = 0;   // diagnostics, never hashed
};
class RoadGeomDeriver final : public IDeriver {
public:
    explicit RoadGeomDeriver(RoadGeomDeriverOptions options = {}) : desc_(road_geom_desc()), options_(options) {}
    const LayerDesc& output() const override { return desc_; }
    ContentHash config_hash() const override;
    std::span<const std::string> coverage_inputs() const override { return std::span<const std::string>(desc_.inputs).first(1); }
    std::vector<InputTileRef> inputs_for(const TileKey& target) const override;
    Result<std::vector<InputTileRef>> additional_inputs_for(const DeriveRequest& request) const override;
    // Up to 24 stages: the stretch context first (D35), then the far ends of the bridges incident to the tile's nodes, then one stage per
    // ring of roads.graph tiles the tile's tunnel components reach (7a-2, road_component_dependencies); a tile with no tunnel stops at 2.
    // With lane_surfaces, 24 more for the lane-surface walk's rounds.
    std::size_t discovery_stages() const override { return options_.lane_surfaces ? 48 : 24; }
    Result<DeriveResult> derive(const DeriveRequest& request) const override;
private:
    LayerDesc desc_;
    RoadGeomDeriverOptions options_;
    std::shared_ptr<RoadClosureMemo> memo_ = std::make_shared<RoadClosureMemo>();
public:
    // Test/diagnostic hook: (hits, misses) of the round memo since construction.
    std::pair<std::uint64_t, std::uint64_t> memo_counts() const { std::lock_guard lock(memo_->mu); return {memo_->hits, memo_->misses}; }
};
}
