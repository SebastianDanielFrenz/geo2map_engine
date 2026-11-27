// Street fidelity P3 phase R1: the lane graph matcher (road_lane_graph.h, design docs/street_fidelity/p3_lane_surface_design.md
// 2.1/2.2, vault G2M-037). Synthetic stars on +x, one-way trunks and links unless a test says otherwise.
//
// Recorded sabotages (2026-11-22; each makes the named tests fail, then reverted):
//   S1 road_lane_graph.cpp Matcher::turn_cost's angle rule returns 0 (tags ignored)              -> L4 fails (R1b: fallback section)
//   S2 order_side sorts by cross ascending (multi side right to left)                            -> L2, L4, L5, L5b, L11 fail
//   S3 the roles' first_wins compares `linked` the wrong way round                               -> L10 fails (R1b; was L2, L4, L5, L6)
//   S4 match_node_lanes: no at-grade test for two-way arms (only two in and two out arms)          -> L8 fails
//   S5 the roles ignore ref continuity (Score::ref always false)                                 -> L5b fails
//   S6 Matcher::before ignores the move-sequence tie-break (cost only, the first candidate stays)  -> L9 fails
//   S7 loader: the source prefix check removed                                                   -> the loader test fails
//   S8 a fork allows `through` on the straightest out arm only (the M2 finding, see the R1 report)   -> L4 fails (fallback section)
// R1b (2026-11-22):
//   S9  roles: class continuity removed                                                          -> L10 fails
//   S10 roles: direction decides at any deflection difference (margin ignored)                   -> L10 fails
//   S11 the ordinal turn rule never applies (angle rule only)                                    -> L4 fails (ordinal section)
//   S12 no row: a fork / merge is matched on the free placement                                  -> L4, L11 fail
//   S13 begin_end_link_factor_percent ignored (full price for link lanes)                        -> L11 fails
// R1c (2026-11-22):
//   S14 row_place: every block left-aligned (the rightmost arm's block not right-aligned)         -> L4, L11 fail
// R3 (2026-11-22, ROADS ruling B):
//   S15 no pass-through pre-match (Flow lanes keep pt = -1)                                      -> L12 fails (Continue + End as at the census node)
// R3 (2026-11-22, ROADS ruling A1):
//   S16 role rule 0 off (a pair arm that continues no lane may be primary)                            -> L13 fails in both sections
// A flipped reference normal is not a sabotage the matcher can see: it mirrors every lane of every arm about the node (an
// isometry), so no link cost changes.
#include "road_fixture.h"
#include "g2m/layer/road_lane_graph.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <map>
#include <string>
using namespace g2m;
namespace {
constexpr std::int64_t m = 1000;
using Tags = std::vector<std::pair<std::string, std::string>>;

RoadGraphWay way(std::int64_t id, std::vector<std::int64_t> nodes, Tags tags) {
    std::sort(tags.begin(), tags.end());
    return RoadGraphWay{id, 3, std::move(nodes), std::move(tags)};
}
RoadGraph graph_of(std::vector<std::pair<std::int64_t, std::pair<int, int>>> pts, std::vector<RoadGraphWay> ways) {
    RoadGraph g;
    for (const auto& [id, p] : pts) g.nodes.push_back({id, {p.first * m, p.second * m}});
    std::sort(g.nodes.begin(), g.nodes.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    std::sort(ways.begin(), ways.end(), [](const auto& a, const auto& b) { return a.osm_id < b.osm_id; });
    g.ways = std::move(ways);
    for (const auto& w : g.ways) for (std::size_t i = 1; i < w.node_ids.size(); ++i)
        g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i - 1), w.node_ids[i - 1], w.node_ids[i]});
    return g;
}
Tags oneway(int lanes, const char* hw = "trunk") { return {{"highway", hw}, {"oneway", "yes"}, {"lanes", std::to_string(lanes)}}; }
Tags with(Tags t, std::initializer_list<std::pair<std::string, std::string>> extra) { for (const auto& e : extra) t.push_back(e); return t; }

NodeLaneGraph match(const RoadGraph& g, std::int64_t node) {
    const auto builder = RoadReferenceBuilder::make(g);
    REQUIRE(builder);
    return match_node_lanes(*builder, node, builtin_road_rules_de(), builtin_lane_graph_rules_de());
}
int count(const NodeLaneGraph& g, LaneLinkKind k) {
    return static_cast<int>(std::count_if(g.links.begin(), g.links.end(), [&](const LaneLink& l) { return l.kind == k; }));
}
bool has(const NodeLaneGraph& g, std::int64_t fw, int fc, std::int64_t tw, int tc, LaneLinkKind k) {
    for (const auto& l : g.links)
        if (l.kind == k && l.from.way_id == fw && l.to.way_id == tw && (fw == 0 || l.from.counted == fc) && (tw == 0 || l.to.counted == tc)) return true;
    return false;
}
CarriagewayRole role(const NodeLaneGraph& g, std::int64_t w) {
    for (const auto& e : g.ends) if (e.way_id == w) return e.role;
    return CarriagewayRole::None;
}
// A canonical text of the links with way ids renamed (`rename`), independent of the band index and the direction field.
std::string canon(const NodeLaneGraph& g, const std::map<std::int64_t, std::int64_t>& rename = {}) {
    const auto id = [&](std::int64_t w) { const auto it = rename.find(w); return it == rename.end() ? w : it->second; };
    std::vector<std::string> v;
    for (const auto& l : g.links)
        v.push_back(std::to_string(id(l.from.way_id)) + ":" + std::to_string(l.from.counted) + ">" + std::to_string(id(l.to.way_id)) + ":" +
                    std::to_string(l.to.counted) + lane_link_kind_name(l.kind));
    std::sort(v.begin(), v.end());
    std::string s;
    for (const auto& x : v) s += x + " ";
    return s;
}
std::span<const std::byte> bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), s.size()}; }
} // namespace

TEST_CASE("lane graph rules: the builtin loads, strict rejections", "[layer][lane_graph][roads]") {
    const auto& r = builtin_lane_graph_rules_de();
    CHECK(r.lateral_cost_per_m > 0);
    CHECK(r.cost_begin > 0);
    std::string text(reinterpret_cast<const char*>(builtin_lane_graph_rules_de_bytes().data()), builtin_lane_graph_rules_de_bytes().size());
    const auto loaded = load_lane_graph_rules(bytes(text));
    REQUIRE(loaded);
    CHECK(*loaded == r);
    SECTION("unknown key") {
        auto t = text; t.replace(t.find("\"lane_graph\": {"), 15, "\"lane_graph\": { \"bogus\": {\"value\": 1, \"source\": \"[assumed] x reason\"},");
        CHECK_FALSE(load_lane_graph_rules(bytes(t)));
    }
    SECTION("missing source") {
        auto t = text; const auto p = t.find("\"value\": 1000, \"source\":"); REQUIRE(p != std::string::npos);
        const auto e = t.find('}', p); t.replace(p, e - p, "\"value\": 1000 ");
        CHECK_FALSE(load_lane_graph_rules(bytes(t)));
    }
    SECTION("bad source") {
        auto t = text; const auto p = t.find("[assumed] the unit"); REQUIRE(p != std::string::npos);
        t.replace(p, 9, "[guessed]");
        CHECK_FALSE(load_lane_graph_rules(bytes(t)));
    }
    SECTION("wrong format") {
        auto t = text; t.replace(t.find("lane_graph_rules/1"), 18, "lane_graph_rules/9");
        CHECK_FALSE(load_lane_graph_rules(bytes(t)));
    }
}

TEST_CASE("L1 lane graph: a plain join 2->2 continues both lanes", "[layer][lane_graph][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}}, {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(2))});
    const auto r = match(g, 2);
    CHECK(r.flags == 0);
    CHECK(count(r, LaneLinkKind::Continue) == 2);
    CHECK(r.links.size() == 2);
    CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
    CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
    CHECK(r.cost == 0);
    CHECK(lane_graph_class_name(r) == "join");
    CHECK(role(r, 10) == CarriagewayRole::Primary);
    CHECK(role(r, 11) == CarriagewayRole::Primary);
}

TEST_CASE("L2 lane graph: a lane add 2+1->3, the link continues into the added lane", "[layer][lane_graph][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, -12}}},
        {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, with(oneway(3), {{"placement", "right_of:1"}})),
         way(12, {4, 2}, oneway(1, "trunk_link"))});
    const auto r = match(g, 2);
    CHECK(r.flags == 0);
    REQUIRE(r.in_arms.size() == 2);
    CHECK(r.in_arms[0].way_id == 10);   // the carriageway is left of the link
    CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
    CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
    CHECK(has(r, 12, 0, 11, 2, LaneLinkKind::Continue));
    CHECK(lane_graph_class_name(r) == "merge.add");
    CHECK(role(r, 10) == CarriagewayRole::Primary);
    CHECK(role(r, 11) == CarriagewayRole::Primary);
    CHECK(role(r, 12) == CarriagewayRole::Secondary);
    CHECK(r.runner_up_cost > r.cost);
}

TEST_CASE("L3 lane graph: a lane drop 3->2 ends the right lane", "[layer][lane_graph][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(10, {1, 2}, with(oneway(3), {{"placement", "left_of:1"}})), way(11, {2, 3}, with(oneway(2), {{"placement", "left_of:1"}}))});
    const auto r = match(g, 2);
    CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
    CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
    CHECK(has(r, 10, 2, 0, 0, LaneLinkKind::End));
    CHECK(r.links.size() == 3);
    CHECK(lane_graph_class_name(r) == "lane_drop");
}

TEST_CASE("L4 lane graph: a fork 3->2+1 with turn:lanes", "[layer][lane_graph][roads]") {
    SECTION("tags agree with the geometry") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(11, {1, 2}, with(oneway(3), {{"turn:lanes", "through|through|slight_right"}})), way(10, {2, 3}, oneway(2)),
             way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        CHECK(r.flags == 0);
        CHECK(has(r, 11, 0, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 1, 10, 1, LaneLinkKind::Continue));
        CHECK(has(r, 11, 2, 12, 0, LaneLinkKind::Continue));
        CHECK(lane_graph_class_name(r) == "fork.drop");
        CHECK(role(r, 10) == CarriagewayRole::Primary);
        CHECK(role(r, 12) == CarriagewayRole::Secondary);
    }
    SECTION("tags decide: 2 -> 2+1 with the right lane tagged slight_right") {
        // Geometry alone continues both lanes into the carriageway and begins the link lane; the tag sends lane 2 to the link.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(11, {1, 2}, with(oneway(2), {{"turn:lanes", "through|slight_right"}})), way(10, {2, 3}, oneway(2)),
             way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        CHECK(has(r, 11, 1, 12, 0, LaneLinkKind::Continue));
        CHECK(count(r, LaneLinkKind::Begin) == 1);
        // R1c layout: the through block is left-aligned, the link block right-aligned, so the extra width opens at the split: the
        // left lane continues, the through's interior lane (beside the split) begins.
        CHECK(has(r, 11, 0, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 0, 0, 10, 1, LaneLinkKind::Begin));
        const auto u = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(11, {1, 2}, oneway(2)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto ru = match(u, 2);
        CHECK(has(ru, 11, 1, 10, 1, LaneLinkKind::Continue));
        CHECK(has(ru, 0, 0, 12, 0, LaneLinkKind::Begin));
    }
    SECTION("a tagged through branch may bend more than the other branch") {
        // slight_left|through|through: the two through lanes follow the 2-lane branch that bends 12 deg right, although the 1-lane
        // branch is straighter (a link fork in the census, node class fork.drop, not End/Begin).
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, -42}}, {4, {200, 0}}},
            {way(11, {1, 2}, with(oneway(3, "motorway_link"), {{"turn:lanes", "slight_left|through|through"}})),
             way(10, {2, 3}, oneway(2, "motorway_link")), way(12, {2, 4}, oneway(1, "motorway_link"))});
        const auto r = match(g, 2);
        CHECK(has(r, 11, 0, 12, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 1, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 2, 10, 1, LaneLinkKind::Continue));
        // R1b roles: same class, no ref, the 1-lane branch is 12 deg straighter (>= role_deflection_margin_deg): it is primary
        CHECK(role(r, 12) == CarriagewayRole::Primary);
        CHECK(role(r, 10) == CarriagewayRole::Secondary);
    }
    SECTION("fallback to the angle rule: one token group for two arms, through allowed on every arm within turn_through_max_deg") {
        // through|through|through: one group, two out arms -> the angle rule; the 2-lane branch bends 12 deg beside a straight 1-lane
        // branch and still allows `through` (46f38c1).
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, -42}}, {4, {200, 0}}},
            {way(11, {1, 2}, with(oneway(3, "motorway_link"), {{"turn:lanes", "through|through|through"}})),
             way(10, {2, 3}, oneway(2, "motorway_link")), way(12, {2, 4}, oneway(1, "motorway_link"))});
        const auto r = match(g, 2);
        CHECK(has(r, 11, 0, 12, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 1, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 2, 10, 1, LaneLinkKind::Continue));
        CHECK(r.cost < 1000);
    }
    SECTION("fallback to the angle rule: three token groups for two arms, slight_right goes to the arm right of the straightest") {
        // through;slight_left|slight_right on 2 -> 2+1: three groups, two arms -> the angle rule. Untagged, the row would continue both
        // lanes into the through carriageway and begin the link lane.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(11, {1, 2}, with(oneway(2), {{"turn:lanes", "through;slight_left|slight_right"}})), way(10, {2, 3}, oneway(2)),
             way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        CHECK(has(r, 11, 1, 12, 0, LaneLinkKind::Continue));
        CHECK(count(r, LaneLinkKind::Begin) == 1);
    }
    SECTION("ordinal tokens: slight_right|slight_right;right|right at a 3 -> 2+1 fork, both branches bending right") {
        // German fork marking is relative: slight_right for the left branch, right for the right branch. Two groups, two arms: group 1
        // (slight_right) is the left branch, group 2 (right) the right branch, the middle lane may take either.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, -30}}, {4, {150, -60}}},
            {way(11, {1, 2}, with(oneway(3, "trunk_link"), {{"turn:lanes", "slight_right|slight_right;right|right"}})),
             way(10, {2, 3}, oneway(2, "trunk_link")), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        CHECK(has(r, 11, 0, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 1, 10, 1, LaneLinkKind::Continue));
        CHECK(has(r, 11, 2, 12, 0, LaneLinkKind::Continue));
        CHECK(r.cost < 1000);
    }
}

TEST_CASE("L5 lane graph: a fork without tags is decided by the geometry", "[layer][lane_graph][roads]") {
    for (const int side : {-12, 12}) {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, side}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        CAPTURE(side);
        CHECK(r.flags == 0);
        if (side < 0) {   // link on the right: lane 3 takes it
            CHECK(has(r, 11, 0, 10, 0, LaneLinkKind::Continue));
            CHECK(has(r, 11, 2, 12, 0, LaneLinkKind::Continue));
        } else {          // link on the left: lane 1 takes it
            CHECK(has(r, 11, 0, 12, 0, LaneLinkKind::Continue));
            CHECK(has(r, 11, 2, 10, 1, LaneLinkKind::Continue));
        }
        CHECK(lane_graph_class_name(r) == "fork.drop");
        CHECK(role(r, 10) == CarriagewayRole::Primary);
        CHECK(role(r, 12) == CarriagewayRole::Secondary);
    }
}

TEST_CASE("L5b lane graph: a symmetric fork 2->1+1, ref continuity makes the primary arm", "[layer][lane_graph][roads]") {
    for (const bool left_keeps_ref : {true, false}) {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 20}}, {4, {200, -20}}},
            {way(11, {1, 2}, with(oneway(2), {{"ref", "A 5"}})),
             way(10, {2, 3}, with(oneway(1), {{"ref", left_keeps_ref ? "A 5" : "B 3"}})),
             way(12, {2, 4}, with(oneway(1), {{"ref", left_keeps_ref ? "B 3" : "A 5"}}))});
        const auto r = match(g, 2);
        CAPTURE(left_keeps_ref);
        CHECK(has(r, 11, 0, 10, 0, LaneLinkKind::Continue));
        CHECK(has(r, 11, 1, 12, 0, LaneLinkKind::Continue));
        CHECK(role(r, left_keeps_ref ? 10 : 12) == CarriagewayRole::Primary);
        CHECK(role(r, left_keeps_ref ? 12 : 10) == CarriagewayRole::Secondary);
    }
}

TEST_CASE("L6 lane graph: a taper 1+2->2 ends (or joins) the link lane", "[layer][lane_graph][roads]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, -12}}},
        {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(2)), way(12, {4, 2}, oneway(1, "trunk_link"))});
    const auto r = match(g, 2);
    CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
    CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
    CHECK((has(r, 12, 0, 0, 0, LaneLinkKind::End) || has(r, 12, 0, 11, 1, LaneLinkKind::Join)));
    CHECK(lane_graph_class_name(r) == "merge.taper");
    CHECK(role(r, 10) == CarriagewayRole::Primary);
    CHECK(role(r, 12) == CarriagewayRole::Secondary);
}

TEST_CASE("L12 lane graph (R3 ruling B): a way passing through the node continues its own lanes", "[layer][lane_graph][roads]") {
    // way 10 runs through node 2; way 12 joins from the left. The row puts both in lanes on the one out lane, so without the
    // pre-match the cost ties and the tie-break (Continue first, lanes left to right) continued the joining lane and ended the
    // through lane - a lane that "ends" at a node its own way passes through
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, 15}}},
        {way(10, {1, 2, 3}, oneway(1)), way(12, {4, 2}, oneway(1))});
    const auto r = match(g, 2);
    CHECK((r.flags & kLgPassThrough) != 0);
    CHECK((has(r, 10, 0, 10, 0, LaneLinkKind::Continue) || has(r, 10, 0, 10, 0, LaneLinkKind::Join)));
    CHECK(!has(r, 10, 0, 0, 0, LaneLinkKind::End));
    CHECK((has(r, 12, 0, 0, 0, LaneLinkKind::End) || (has(r, 12, 0, 10, 0, LaneLinkKind::Join) && has(r, 10, 0, 10, 0, LaneLinkKind::Join))));
    CHECK(!has(r, 12, 0, 10, 0, LaneLinkKind::Continue));
    CHECK(role(r, 12) == CarriagewayRole::Secondary);
}

TEST_CASE("L7 lane graph: a two-way degree-two join with a lane count change", "[layer][lane_graph][roads]") {
    const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}},
        {way(10, {1, 2}, {{"highway", "primary"}, {"lanes", "2"}}), way(11, {2, 3}, {{"highway", "primary"}, {"lanes", "4"}})});
    const auto r = match(g, 2);
    CHECK((r.flags & kLgAtGrade) == 0);
    // forward: the inner lane continues, the outer one begins; backward: the inner continues, the outer ends
    CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
    CHECK(has(r, 0, 0, 11, 1, LaneLinkKind::Begin));
    CHECK(has(r, 11, 1, 0, 0, LaneLinkKind::End));
    CHECK(count(r, LaneLinkKind::Continue) == 2);
    CHECK(lane_graph_class_name(r) == "lane_shift");
    CHECK(role(r, 10) == CarriagewayRole::Primary);
}

TEST_CASE("L8 lane graph: an at-grade crossing is flagged, Turn links only, no roles", "[layer][lane_graph][roads]") {
    const Tags two = {{"highway", "primary"}, {"lanes", "2"}};
    const auto g = graph_of({{1, {-100, 0}}, {2, {0, 0}}, {3, {100, 0}}, {4, {0, -100}}, {5, {0, 100}}},
        {way(10, {1, 2}, two), way(11, {2, 3}, two), way(12, {4, 2}, two), way(13, {2, 5}, two)});
    const auto r = match(g, 2);
    CHECK((r.flags & kLgAtGrade) != 0);
    CHECK(lane_graph_class_name(r) == "at_grade");
    CHECK(count(r, LaneLinkKind::Turn) == static_cast<int>(r.links.size()));
    CHECK(count(r, LaneLinkKind::Turn) == 4 * 3);   // each of the four in lanes to the three other arms
    for (const auto& e : r.ends) CHECK(e.role == CarriagewayRole::None);
    SECTION("one-way arms, two in and two out") {
        const auto h = graph_of({{1, {-100, 0}}, {2, {0, 0}}, {3, {100, 0}}, {4, {0, -100}}, {5, {0, 100}}},
            {way(10, {1, 2}, oneway(1, "primary")), way(11, {2, 3}, oneway(1, "primary")), way(12, {4, 2}, oneway(1, "primary")),
             way(13, {2, 5}, oneway(1, "primary"))});
        CHECK((match(h, 2).flags & kLgAtGrade) != 0);
    }
    SECTION("a two-way arm makes a three-arm node at-grade even with only one out arm") {
        // Two one-way side streets arrive at a two-way road's end: one out arm only, but the two-way arm decides.
        const auto h = graph_of({{1, {-100, 0}}, {2, {0, 0}}, {4, {0, -100}}, {5, {0, 100}}},
            {way(10, {1, 2}, two), way(12, {4, 2}, oneway(1, "primary")), way(13, {5, 2}, oneway(1, "primary"))});
        const auto rh = match(h, 2);
        CHECK((rh.flags & kLgAtGrade) != 0);
        CHECK(lane_graph_class_name(rh) == "at_grade");
    }
    SECTION("turn:lanes restrict the movements") {
        const auto h = graph_of({{1, {-100, 0}}, {2, {0, 0}}, {3, {100, 0}}, {4, {0, -100}}, {5, {0, 100}}},
            {way(10, {1, 2}, with(oneway(2, "primary"), {{"turn:lanes", "left|through"}})), way(11, {2, 3}, two), way(12, {4, 2}, two),
             way(13, {2, 5}, two)});
        const auto rh = match(h, 2);
        int from10 = 0;
        for (const auto& l : rh.links) if (l.from.way_id == 10) ++from10;
        CHECK(from10 == 2);   // lane 1 to the left arm (13, north), lane 2 through (11)
        CHECK(has(rh, 10, 0, 13, kLaneWholeArm, LaneLinkKind::Turn));
        CHECK(has(rh, 10, 1, 11, kLaneWholeArm, LaneLinkKind::Turn));
    }
}

TEST_CASE("L10 lane graph roles (R1b): class, ref, direction beyond the margin, linked lanes", "[layer][lane_graph][roads]") {
    SECTION("class continuity beats lane count and direction") {
        // trunk 3 -> trunk 1 lane (12 deg right) + trunk_link 2 lanes (straight): the trunk keeps the primary role.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, -42}}, {4, {200, 0}}},
            {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(1)), way(12, {2, 4}, oneway(2, "trunk_link"))});
        const auto r = match(g, 2);
        CHECK(count(r, LaneLinkKind::Continue) == 3);
        CHECK(role(r, 10) == CarriagewayRole::Primary);
        CHECK(role(r, 12) == CarriagewayRole::Secondary);
    }
    SECTION("direction decides only when the deflections differ by role_deflection_margin_deg, else the linked lanes") {
        // trunk 3 -> trunk 2 lanes bending right + trunk 1 lane straight
        for (const int dy : {-10, -35}) {   // about 3 deg (below the 5 deg margin) and 10 deg
            const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, dy}}, {4, {200, 0}}},
                {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1))});
            const auto r = match(g, 2);
            CAPTURE(dy);
            CHECK(count(r, LaneLinkKind::Continue) == 3);
            CHECK(role(r, dy == -10 ? 10 : 12) == CarriagewayRole::Primary);
            CHECK(role(r, dy == -10 ? 12 : 10) == CarriagewayRole::Secondary);
        }
    }
}

TEST_CASE("L13 lane graph roles (R3 rule 0): a pair arm no lane continues into cannot be primary", "[layer][lane_graph][roads]") {
    // The incoming two lanes both continue into one out arm; the other out arm's only lane begins. Rule 0 of 2.2 makes the arm that
    // continues the lanes primary, whatever ref or heading say.
    SECTION("ref on the branch (the census fork.drop shape: the branch shares the incoming ref, the continuing way has none)") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 0}}, {4, {400, -40}}},
            {way(10, {1, 2}, with(oneway(2), {{"ref", "A 9"}})), way(11, {2, 3}, oneway(2)), way(12, {2, 4}, with(oneway(1), {{"ref", "A 9"}}))});
        const auto r = match(g, 2);
        CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
        CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
        CHECK(has(r, 0, 0, 12, 0, LaneLinkKind::Begin));
        CHECK(role(r, 11) == CarriagewayRole::Primary);
        CHECK(role(r, 12) == CarriagewayRole::Secondary);
    }
    SECTION("deflection beyond the margin (about 3.3 vs 8.6 deg: the straighter arm's lane begins)") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {400, 60}}, {4, {400, -23}}},
            {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1))});
        const auto r = match(g, 2);
        CAPTURE(r.links.size());
        CHECK(count(r, LaneLinkKind::Continue) == 2);
        CHECK(has(r, 0, 0, 12, 0, LaneLinkKind::Begin));
        CHECK(role(r, 11) == CarriagewayRole::Primary);
        CHECK(role(r, 12) == CarriagewayRole::Secondary);
    }
}

TEST_CASE("L11 lane graph rows (R1c): a fork / merge is matched on one block layout", "[layer][lane_graph][roads]") {
    SECTION("4 -> 2+2: the left block left-aligned, the right block right-aligned, every lane continues") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(10, {1, 2}, oneway(4, "motorway")), way(11, {2, 3}, oneway(2, "motorway")), way(12, {2, 4}, oneway(2, "motorway_link"))});
        const auto r = match(g, 2);
        CHECK(count(r, LaneLinkKind::Continue) == 4);
        CHECK(r.links.size() == 4);
        CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
        CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
        CHECK(has(r, 10, 2, 12, 0, LaneLinkKind::Continue));
        CHECK(has(r, 10, 3, 12, 1, LaneLinkKind::Continue));
        CHECK(r.cost < 1000);   // only the narrower link lanes' small offset in the right-aligned block
    }
    SECTION("2 -> 2 + link 1: the through block sits on the single row, all Continue, the link lane begins") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {150, -12}}},
            {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        const auto& lg = builtin_lane_graph_rules_de();
        CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
        CHECK(has(r, 10, 1, 11, 1, LaneLinkKind::Continue));
        CHECK(has(r, 0, 0, 12, 0, LaneLinkKind::Begin));
        CHECK(r.cost == static_cast<std::int64_t>(lg.cost_begin) * lg.begin_end_link_factor_percent / 100);
    }
    SECTION("2+2 -> 4: both in arms sit on the node point, the row continues every lane") {
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, -12}}},
            {way(10, {1, 2}, oneway(2, "motorway")), way(11, {2, 3}, oneway(4, "motorway")), way(12, {4, 2}, oneway(2, "motorway_link"))});
        const auto r = match(g, 2);
        CHECK(count(r, LaneLinkKind::Continue) == 4);
        CHECK(r.links.size() == 4);
        CHECK(has(r, 10, 0, 11, 0, LaneLinkKind::Continue));
        CHECK(has(r, 12, 1, 11, 3, LaneLinkKind::Continue));
        CHECK(lane_graph_class_name(r) == "merge.add");
    }
    SECTION("a link lane ends at begin_end_link_factor_percent of the price") {
        // 2 + link 1 -> 2: the link lane ends; the through block sits on the single row, its lanes continue with no lateral offset.
        const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, -12}}},
            {way(10, {1, 2}, oneway(2)), way(11, {2, 3}, oneway(2)), way(12, {4, 2}, oneway(1, "trunk_link"))});
        const auto r = match(g, 2);
        const auto& lg = builtin_lane_graph_rules_de();
        CHECK(has(r, 12, 0, 0, 0, LaneLinkKind::End));
        CHECK(r.cost == static_cast<std::int64_t>(lg.cost_end) * lg.begin_end_link_factor_percent / 100);
    }
}

TEST_CASE("L9 lane graph: independent of the arm order and of way reversal", "[layer][lane_graph][roads][determinism]") {
    // The same lane add with permuted way ids (so the graph lists the arms in another order) and with ties (no placement).
    const auto scene = [](std::int64_t a, std::int64_t b, std::int64_t r) {
        return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {200, 0}}, {4, {-150, -12}}},
            {way(a, {1, 2}, oneway(2)), way(b, {2, 3}, oneway(3)), way(r, {4, 2}, oneway(1, "trunk_link"))});
    };
    const auto base = match(scene(10, 11, 12), 2);
    for (const auto& ids : std::vector<std::array<std::int64_t, 3>>{{12, 11, 10}, {30, 20, 25}, {11, 12, 10}, {25, 30, 20}}) {
        const auto r = match(scene(ids[0], ids[1], ids[2]), 2);
        CAPTURE(ids[0], ids[1], ids[2]);
        CHECK(canon(r, {{ids[0], 10}, {ids[1], 11}, {ids[2], 12}}) == canon(base));
        CHECK(r.cost == base.cost);
        CHECK(r.runner_up_cost == base.runner_up_cost);
        CHECK(lane_graph_class_name(r) == lane_graph_class_name(base));
        CHECK(role(r, ids[2]) == role(base, 12));
    }
    SECTION("a cost tie breaks on the move sequence in lane order (Continue first)") {
        // One lane into two with the lateral weight set to 0 (real cross sections are not exact mirror images, so only a zero lateral
        // weight gives an exact tie): [Continue, Begin] and [Begin, Continue] both cost one Begin; the tie keeps [Continue, Begin].
        const auto g = graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}}, {way(10, {1, 2}, oneway(1)), way(11, {2, 3}, oneway(2))});
        const auto builder = RoadReferenceBuilder::make(g);
        REQUIRE(builder);
        auto rules = builtin_lane_graph_rules_de();
        rules.lateral_cost_per_m = 0;
        const auto t = match_node_lanes(*builder, 2, builtin_road_rules_de(), rules);
        CHECK(has(t, 10, 0, 11, 0, LaneLinkKind::Continue));
        CHECK(has(t, 0, 0, 11, 1, LaneLinkKind::Begin));
        CHECK(t.cost == rules.cost_begin);
        CHECK(t.runner_up_cost == t.cost);
    }
    SECTION("a two-way way reversed") {
        const Tags t2 = {{"highway", "primary"}, {"lanes", "2"}}, t4 = {{"highway", "primary"}, {"lanes", "4"}};
        const auto fwd = match(graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}}, {way(10, {1, 2}, t2), way(11, {2, 3}, t4)}), 2);
        const auto rev = match(graph_of({{1, {-200, 0}}, {2, {0, 0}}, {3, {200, 0}}}, {way(10, {2, 1}, t2), way(11, {2, 3}, t4)}), 2);
        CHECK(canon(fwd) == canon(rev));
        CHECK(fwd.cost == rev.cost);
        CHECK(lane_graph_class_name(fwd) == lane_graph_class_name(rev));
    }
}

TEST_CASE("L13 lane graph: a node that three one-way arms only leave (or only enter) gives Begin (End) lanes, no fork tokens (Hessen bake crash)", "[layer][lane_graph][roads]") {
    // Hessen trial bake: a node of three one-way ways that all start there read the fork tokens of an in arm that does not exist.
    for (const bool leave : {true, false}) {
        const auto g = leave ? graph_of({{1, {-200, 50}}, {2, {0, 0}}, {3, {200, 0}}, {4, {0, -200}}},
                                         {way(10, {2, 1}, oneway(1)), way(11, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1))})
                             : graph_of({{1, {-200, 50}}, {2, {0, 0}}, {3, {200, 0}}, {4, {0, -200}}},
                                         {way(10, {1, 2}, oneway(1)), way(11, {3, 2}, oneway(2)), way(12, {4, 2}, oneway(1))});
        const auto r = match(g, 2);
        CHECK((r.flags & kLgOneSideEmpty) != 0);
        CHECK(r.links.size() == 4);
        CHECK(count(r, leave ? LaneLinkKind::Begin : LaneLinkKind::End) == 4);
    }
}
