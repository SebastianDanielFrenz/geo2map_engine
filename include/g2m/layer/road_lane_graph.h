// Street fidelity P3, layer 1: the lane graph (design docs/street_fidelity/p3_lane_surface_design.md sections 2.1 and 2.2,
// vault G2M-037). At an OSM node shared by two or more road ways one matcher links the lanes that arrive at the node to the
// lanes that leave it (Continue, Split, Join, Begin, End; Turn at an at-grade junction) by one cost assignment, and gives every
// way end at a fork or merge a carriageway role (primary / secondary).
//
// Phase R1: nothing in the served path reads this. It is a pure function of the node's star - the incident ways' tags (through
// resolve_cross_section_base, the only reader of way tags) and their geometry within direction_probe_m and the fitted reference
// at the node - so it is tile invariant like the join resolve. Only + - * / and the det math; nothing iterates an unordered
// container. Weights are data: data/road_rules/de_lane_graph.json ("g2m.lane_graph_rules/1"), kept out of de.json so that
// roads.geom's config text does not change before phase R5.
#pragma once
#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace g2m {

struct LaneGraphRules {
    std::int32_t direction_probe_m = 0;     // an arm's direction is read to the first node at least this far away
    std::int32_t lateral_cost_per_m = 0;    // cost per metre between linked lane centres at the node
    std::int32_t cost_begin = 0, cost_end = 0, cost_split = 0, cost_join = 0;
    std::int32_t cost_turn_mismatch = 0;    // a lane whose tagged turn tokens do not allow the arm it is sent to
    std::int32_t cost_merge_continue = 0;   // a lane tagged merge_to_* that is linked by Continue or Split
    std::int32_t cost_ref_mismatch = 0, cost_name_mismatch = 0;
    std::int32_t max_lanes_per_side = 0;    // a flow with more lanes on one side is not matched (kLgTooManyLanes)
    std::int32_t turn_through_max_deg = 0, turn_slight_max_deg = 0, turn_sharp_min_deg = 0;   // at-grade turn classes
    std::int32_t margin_near_percent = 0;   // census only
    std::int32_t role_deflection_margin_deg = 0;     // roles: direction decides only when the two deflections differ by this much
    std::int32_t begin_end_link_factor_percent = 0;  // fork / merge: Begin / End price of a *_link arm's lane beside a non-link single arm
    ContentHash content_sha256{};           // of the file bytes
    friend bool operator==(const LaneGraphRules&, const LaneGraphRules&) = default;
};
// Strict loader: format "g2m.lane_graph_rules/1", unknown or missing keys rejected, every entry {value, source} with an integer
// value in its range and a source beginning with "[assumed]" or "[measured]".
Result<LaneGraphRules> load_lane_graph_rules(std::span<const std::byte> json);
// The embedded data/road_rules/de_lane_graph.json, parsed once. A corrupt build aborts.
const LaneGraphRules& builtin_lane_graph_rules_de();
std::span<const std::byte> builtin_lane_graph_rules_de_bytes();

enum class LaneLinkKind : std::uint8_t { Continue = 0, Split = 1, Join = 2, Begin = 3, End = 4, Turn = 5 };
const char* lane_link_kind_name(LaneLinkKind kind);

// One lane of a way in one travel direction. `counted` is the lane's index among the way's lanes of that travel direction, left
// to right in the travel direction (driving_lanes_at order): it does not change when the way is reversed, `band` does.
inline constexpr std::uint8_t kLaneWholeArm = 0xFF;   // a Turn link's `to.counted`: the movement goes to the arm, not a lane
struct Lane {
    std::int64_t way_id = 0;   // 0: no lane (the from of a Begin, the to of an End)
    std::uint8_t band = 0;
    std::uint8_t counted = 0;
    LaneDirection direction = LaneDirection::Forward;   // Forward: along the way's refs
    friend bool operator==(const Lane&, const Lane&) = default;
};
struct LaneLink {
    Lane from, to;
    LaneLinkKind kind = LaneLinkKind::Continue;
    friend bool operator==(const LaneLink&, const LaneLink&) = default;
};

enum class CarriagewayRole : std::uint8_t { None = 0, Primary = 1, Secondary = 2 };
const char* carriageway_role_name(CarriagewayRole role);
// One way end at the node (a way passing through the node has two).
struct LaneGraphEnd {
    std::int64_t way_id = 0;
    std::uint32_t ref = 0;        // index of the node in the way's node_ids
    bool leaves_node = false;     // the way's refs run away from the node
    CarriagewayRole role = CarriagewayRole::None;
    friend bool operator==(const LaneGraphEnd&, const LaneGraphEnd&) = default;
};

enum LaneGraphFlag : std::uint16_t {
    kLgAtGrade = 1u << 0,         // crossing movements: Turn links only, no roles
    kLgArmNoSection = 1u << 1,    // an arm's way is missing, has no rules class or no cross-section: nothing matched
    kLgArmNoDirection = 1u << 2,  // an arm's direction cannot be read: nothing matched
    kLgTooManyLanes = 1u << 3,    // a flow has more than max_lanes_per_side lanes on a side: nothing matched
    kLgOneSideEmpty = 1u << 4,    // a flow has lanes on one side only (all Begin or all End)
    kLgPassThrough = 1u << 5,     // a way passes through the node (two of its arms meet there)
    kLgNotShared = 1u << 6,       // fewer than two distinct ways: not a lane-graph node
};

struct NodeLaneGraph {
    std::int64_t node_id = 0;
    std::vector<LaneLink> links;  // per flow in lane order (in lanes left to right, then the Begin lanes in place)
    std::vector<LaneGraphEnd> ends;   // every arm, in graph edge order (RoadReferenceBuilder::arms), sorted by (way id, ref)
    std::int64_t cost = 0;
    std::int64_t runner_up_cost = -1; // the cheapest different assignment; -1 when there is none
    std::uint16_t flags = 0;
    // What the matcher saw (census): the arms arriving at / leaving the node, each side left to right (empty at a degree-two node,
    // whose two flows are matched arm to arm).
    std::vector<LaneGraphEnd> in_arms, out_arms;
};

// The lane graph of one node (design 2.1, 2.2). `road_rules` give the cross-sections, `rules` the weights.
NodeLaneGraph match_node_lanes(const RoadReferenceBuilder& builder, std::int64_t node_id, const RoadRules& road_rules,
                               const LaneGraphRules& rules);

// Census name of a node's result (no code path branches on it): unresolved, at_grade, join, lane_add, lane_drop, lane_shift,
// join_split, merge.add / merge.taper / merge.mixed / merge.multi, fork.drop / fork.taper / fork.mixed / fork.multi, other.
std::string lane_graph_class_name(const NodeLaneGraph& graph);
} // namespace g2m
