// Street fidelity P3 phase R4: the marking table (road_marking_table.h, design docs/street_fidelity/p3_lane_surface_design.md 2.6,
// vault G2M-037) and the marking runs of a solved lane profile (LaneProfileSolver::markings).
//
// Recorded sabotages (2026-11-24; each makes the named tests fail, then reverted):
//   SM1 the loader's coverage check removed                          -> M2 coverage sections fail (the tables load)
//   SM2 data: the block row moved ahead of the forbid rows            -> M3, M4, M8 fail (row keys moved; block instead of solid / broken_solid)
//   SM3 marking runs not merged (one run per event interval)          -> M6, M7, M8 fail (the edge line in several runs)
//   SM4 lane_kind always lane_through (no lane_change_end)            -> M6 fails (no block marking before the fork)
//   SM5 gore_monotone_opening returns the first upcrossing            -> M9 fails (5 expected, 1 given)
#include "road_fixture.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_marking_table.h"
#include "g2m/layer/road_surface_plan.h"
#include "g2m/core/hash.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace g2m;
namespace {
constexpr std::int64_t m = 1000;
using Tags = std::vector<std::pair<std::string, std::string>>;
using K = MarkingSideKind;

std::string embedded_text() {
    const auto bytes = builtin_marking_table_de_bytes();
    return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}
Result<MarkingTable> load_text(const std::string& text) {
    return load_marking_table({reinterpret_cast<const std::byte*>(text.data()), text.size()});
}
std::string mutated(const std::string& from, const std::string& to) {
    auto text = embedded_text();
    const auto at = text.find(from);
    REQUIRE(at != std::string::npos);
    text.replace(at, from.size(), to);
    return text;
}
// the text of the row whose source begins with `source_head`, including its trailing ",\n" when it has one
std::string row_text(const std::string& text, const std::string& source_head) {
    const auto s = text.find(source_head);
    REQUIRE(s != std::string::npos);
    const auto b = text.rfind("    { \"left\"", s);
    REQUIRE(b != std::string::npos);
    auto e = text.find("}", s);
    REQUIRE(e != std::string::npos);
    ++e;
    if (text.compare(e, 2, ",\n") == 0) e += 2;
    return text.substr(b, e - b);
}
MarkingSide S(K k, bool f = false) { return MarkingSide{k, f}; }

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

struct Marked {
    ComponentProfile cp;
    ComponentMarkings mk;
};
// The markings of the component holding `way_id`, solved twice (determinism).
Marked markings_of(const RoadGraph& g, std::int64_t way_id, const MarkingTable& table = builtin_marking_table_de()) {
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), way_id)) {
            Marked r{solver.solve(i), {}};
            r.mk = solver.markings(plan.components[i], r.cp, table);
            CHECK(solver.markings(plan.components[i], r.cp, table) == r.mk);
            return r;
        }
    FAIL("no component holds the way");
    return {};
}
// every boundary's runs tile [0, round(length)] without gap or overlap, neighbours differ, every run has a row, open sides are none
void check_runs(const Marked& r) {
    for (const auto& bm : r.mk.boundaries) {
        double len = -1;
        for (const auto& p : r.cp.ways) if (p.way_id == bm.way_id) len = p.length_m;
        REQUIRE(len > 0);
        REQUIRE_FALSE(bm.runs.empty());
        CHECK(bm.runs.front().from_mm == 0);
        CHECK(bm.runs.back().to_mm == std::llround(len * 1000.0));
        for (std::size_t i = 0; i < bm.runs.size(); ++i) {
            const auto& x = bm.runs[i];
            CHECK(x.from_mm < x.to_mm);
            CHECK(x.row >= 0);
            if (x.left.kind == K::Open || x.right.kind == K::Open) CHECK(x.kind == MarkingKind::None);
            if (i > 0) { CHECK(bm.runs[i - 1].to_mm == x.from_mm); CHECK(bm.runs[i - 1].kind != x.kind); }
            // no sliver: a short unmarked piece between two runs of one kind (gore samples not joined)
            if (i > 0 && i + 1 < bm.runs.size() && x.kind == MarkingKind::None)
                CHECK((x.to_mm - x.from_mm >= 2000 || bm.runs[i - 1].kind != bm.runs[i + 1].kind));
        }
    }
}
} // namespace

TEST_CASE("M1 marking table: the embedded file equals data/road_rules/de_marking_table.json and loads", "[layer][marking][roads]") {
    std::ifstream in(std::string(G2M_SOURCE_DIR) + "/data/road_rules/de_marking_table.json", std::ios::binary);
    REQUIRE(in);
    const std::string file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(file == embedded_text());
    const auto& t = builtin_marking_table_de();
    CHECK(t.rows.size() == 9);
    CHECK(t.groups.size() == 2);
    CHECK(t.gore_hatch_min_m > 0);
    CHECK(t.content_sha256 == Sha256::of(builtin_marking_table_de_bytes()));
    CHECK(t.group("motorway_link").block_marking_m == 300);
    CHECK(t.group("tertiary").block_marking_m == 100);
    CHECK(t.group("residential").block_marking_m == t.default_group.block_marking_m);
    const auto again = load_text(embedded_text());
    REQUIRE(again);
    CHECK(*again == t);
}

TEST_CASE("M2 marking table: the loader rejects malformed tables and names an uncovered side pair", "[layer][marking][roads]") {
    CHECK_FALSE(load_text("not json"));
    CHECK_FALSE(load_text(mutated("g2m.marking_table/1", "g2m.marking_table/2")));
    CHECK_FALSE(load_text(mutated("\"country\": \"de\",", "\"country\": \"de\", \"colour\": 1,")));
    CHECK_FALSE(load_text(mutated("\"symmetric\": false,\n      \"source\": \"[D] design 2.6 last row: change=no",
                                  "\"symmetric\": false,\n      \"sauce\": \"[D] design 2.6 last row: change=no")));
    CHECK_FALSE(load_text(mutated("\"source\": \"[D] design 2.6 row 6", "\"source\": \"design 2.6 row 6")));
    CHECK_FALSE(load_text(mutated("\"marking\": \"centre\"", "\"marking\": \"dotted\"")));
    CHECK_FALSE(load_text(mutated("[\"primary\", \"primary_link\"", "[\"motorway\", \"primary_link\"")));   // a highway in two groups
    CHECK_FALSE(load_text(mutated("\"gore_hatch_min_m\": { \"value\": 2.2", "\"gore_hatch_min_m\": { \"value\": -1.0")));
    SECTION("duplicate row") {
        const auto text = embedded_text();
        const auto row = row_text(text, "\"source\": \"[D] design 2.6 row 6");
        const auto at = text.find(row);
        auto dup = text;
        dup.insert(at, row + ",\n");
        CHECK_FALSE(load_text(dup));
    }
    SECTION("coverage: a table without the lane-line row fails and names the pair") {
        auto text = embedded_text();
        const auto row = row_text(text, "\"source\": \"[D] design 2.6 row 1:");
        text.erase(text.find(row), row.size());
        const auto r = load_text(text);
        REQUIRE_FALSE(r);
        CHECK(r.error().message.find("(lane_through, lane_through)") != std::string::npos);
    }
    SECTION("coverage: a table without the edge row fails and names the pair") {
        auto text = embedded_text();
        const auto row = row_text(text, "\"source\": \"[D] design 2.6 row 6");
        const auto at = text.find(row);
        // the edge row is the last: drop it with the separator before it
        const auto sep = text.rfind(",\n", at);
        REQUIRE(sep != std::string::npos);
        text.erase(sep, at + row.size() - sep);
        const auto r = load_text(text);
        REQUIRE_FALSE(r);
        CHECK(r.error().message.find("no row covers the side pair") != std::string::npos);
        CHECK(r.error().message.find("outer") != std::string::npos);
    }
}

TEST_CASE("M3 marking table: one key per row decides by that row", "[layer][marking][roads]") {
    const auto& t = builtin_marking_table_de();
    struct Case { MarkingSide l, r; int row; MarkingKind marked, unmarked; };
    const std::vector<Case> cases = {
        {S(K::LaneThrough, true), S(K::LaneThrough, true), 0, MarkingKind::Solid, MarkingKind::Solid},
        {S(K::LaneThrough, true), S(K::LaneChangeEnd), 1, MarkingKind::SolidBroken, MarkingKind::SolidBroken},
        {S(K::LaneChangeEnd), S(K::LaneThrough, true), 2, MarkingKind::BrokenSolid, MarkingKind::BrokenSolid},
        {S(K::Open), S(K::LaneThrough), 3, MarkingKind::None, MarkingKind::None},
        {S(K::LaneChangeEnd), S(K::Gore), 4, MarkingKind::Solid, MarkingKind::None},   // ROADS C2 (ii): no gore edge line when unmarked
        {S(K::LaneChangeEnd), S(K::LaneThrough), 5, MarkingKind::Block, MarkingKind::Block},
        {S(K::LaneOpposite), S(K::LaneOpposite), 6, MarkingKind::Centre, MarkingKind::None},
        {S(K::LaneThrough), S(K::LaneThrough), 7, MarkingKind::Broken, MarkingKind::None},
        {S(K::Outer), S(K::LaneThrough), 8, MarkingKind::Solid, MarkingKind::None},
    };
    REQUIRE(cases.size() == t.rows.size());
    for (const auto& c : cases) {
        int row = -2;
        CHECK(t.classify(c.l, c.r, true, &row) == c.marked);
        CHECK(row == c.row);
        CHECK(t.classify(c.l, c.r, false) == c.unmarked);
    }
    // every valid pair has a row
    for (const auto& [l, r] : marking_valid_pairs()) CHECK(t.match(l, r) >= 0);
}

TEST_CASE("M4 marking table: change=no wins over the block marking; the row order decides (ROADS ruling 2)", "[layer][marking][roads]") {
    const auto& t = builtin_marking_table_de();
    CHECK(t.classify(S(K::LaneThrough, true), S(K::LaneChangeEnd, true), true) == MarkingKind::Solid);
    CHECK(t.classify(S(K::LaneThrough), S(K::LaneChangeEnd), true) == MarkingKind::Block);
    CHECK(t.classify(S(K::LaneChangeEnd), S(K::Gore), true) == MarkingKind::Solid);   // gore before block: a lane facing a gore is
    CHECK(t.classify(S(K::Open), S(K::LaneChangeEnd), true) == MarkingKind::None);    // no lane change; an open side stays open
    // reversed order: the block row ahead of the forbid rows hands the same key the block marking
    auto text = embedded_text();
    const auto block = row_text(text, "\"source\": \"[D] design 2.6 row 2");
    text.erase(text.find(block), block.size());
    text.insert(text.find("    { \"left\""), block);
    const auto rev = load_text(text);
    REQUIRE(rev);
    CHECK(rev->classify(S(K::LaneThrough, true), S(K::LaneChangeEnd, true), true) == MarkingKind::Block);
}

TEST_CASE("M5 marking table: a key and its mirror give the mirrored marking", "[layer][marking][roads]") {
    const auto& t = builtin_marking_table_de();
    const auto mirror = [](MarkingKind k) {
        return k == MarkingKind::SolidBroken ? MarkingKind::BrokenSolid : k == MarkingKind::BrokenSolid ? MarkingKind::SolidBroken : k;
    };
    for (const auto& [l, r] : marking_valid_pairs())
        for (const bool marked : {true, false}) CHECK(t.classify(r, l, marked) == mirror(t.classify(l, r, marked)));
}

namespace {
// a three-lane trunk forks into a two-lane trunk (10) and a one-lane link (12) at node 2 (test_road_lane_profile J1 shallow)
RoadGraph j1_fork() {
    return graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
}
// the interior boundaries of a way touching a counted lane, in order; boundary numbers count the uncounted bands too
std::vector<const BoundaryMarkings*> boundaries_of(const ComponentMarkings& mk, std::int64_t w) {
    std::vector<const BoundaryMarkings*> out;
    for (const auto& b : mk.boundaries) if (b.way_id == w) out.push_back(&b);
    return out;
}
} // namespace

TEST_CASE("M6 marking runs on a fork: lane lines, edges, the block marking within block_marking_m of the fork", "[layer][marking][roads]") {
    const auto r = markings_of(j1_fork(), 12);
    REQUIRE(r.cp.fallback == ProfileFallback::None);
    CHECK_FALSE(r.mk.fallback);
    check_runs(r);
    // the approach (11, 400 m, three lanes): left edge, lane line, the lane line toward the lane that goes to the link, right edge
    const auto b11 = boundaries_of(r.mk, 11);
    REQUIRE(b11.size() == 4);
    REQUIRE(b11[0]->runs.size() == 1); CHECK(b11[0]->runs[0].kind == MarkingKind::Solid);
    REQUIRE(b11[1]->runs.size() == 1); CHECK(b11[1]->runs[0].kind == MarkingKind::Broken);
    REQUIRE(b11[2]->runs.size() == 2);
    CHECK(b11[2]->runs[0].kind == MarkingKind::Broken);
    CHECK(b11[2]->runs[1].kind == MarkingKind::Block);
    const auto block_mm = static_cast<std::int64_t>(builtin_marking_table_de().group("trunk").block_marking_m) * 1000;
    CHECK(b11[2]->runs[1].from_mm == 400000 - block_mm);   // block_marking_m before the fork node
    CHECK(b11[2]->runs[1].right.kind == K::LaneChangeEnd);
    REQUIRE(b11[3]->runs.size() == 1); CHECK(b11[3]->runs[0].kind == MarkingKind::Solid);
    // the two continuing trunk lanes keep their lane line (both go to the same way, no block)
    const auto b10 = boundaries_of(r.mk, 10);
    REQUIRE(b10.size() == 3);
    REQUIRE(b10[1]->runs.size() == 1); CHECK(b10[1]->runs[0].kind == MarkingKind::Broken);
}

TEST_CASE("M7 marking runs on a fork: no edge before the lines diverge, a solid edge on both sides of the gore after", "[layer][marking][roads]") {
    const auto r = markings_of(j1_fork(), 12);
    // the trunk's right edge and the link's left edge face each other across the shared pavement, then the gore
    const auto b10 = boundaries_of(r.mk, 10);
    const auto b12 = boundaries_of(r.mk, 12);
    REQUIRE(b10.size() == 3);
    REQUIRE(b12.size() == 2);
    for (const auto* b : {b10[2], b12[0]}) {
        REQUIRE(b->runs.size() == 2);
        CHECK(b->runs[0].from_mm == 0);
        CHECK(b->runs[0].kind == MarkingKind::None);
        CHECK((b->runs[0].left.kind == K::Open || b->runs[0].right.kind == K::Open));
        CHECK(b->runs[1].kind == MarkingKind::Solid);
        CHECK((b->runs[1].left.kind == K::Gore || b->runs[1].right.kind == K::Gore));
    }
    // the divergence lies at the same station on both (one 1 m sample step)
    CHECK(std::llabs(b10[2]->runs[1].from_mm - b12[0]->runs[1].from_mm) <= 1000);
    REQUIRE(r.mk.gores.size() == 1);
    CHECK(r.mk.gores[0].node_id == 2);
    CHECK(r.mk.gores[0].secondary_way == 12);
    CHECK(r.mk.gores[0].widest_m >= builtin_marking_table_de().gore_hatch_min_m);
    CHECK(r.mk.gores[0].hatched);
    CHECK(r.mk.forbid_end == 0);
    // a table with a higher hatch threshold leaves the same gore unhatched, the runs unchanged
    auto text = embedded_text();
    const auto at = text.find("\"gore_hatch_min_m\": { \"value\": ");
    REQUIRE(at != std::string::npos);
    const auto v0 = text.find(':', text.find("\"value\"", at)) + 2;
    text.replace(v0, text.find(',', v0) - v0, "50.0");
    const auto high = load_text(text);
    REQUIRE(high);
    const auto r2 = markings_of(j1_fork(), 12, *high);
    REQUIRE(r2.mk.gores.size() == 1);
    CHECK_FALSE(r2.mk.gores[0].hatched);
    CHECK(r2.mk.boundaries == r.mk.boundaries);
}

TEST_CASE("M8 marking runs: change=no on the lane that leaves for the link wins over the block marking (ROADS ruling 2)", "[layer][marking][roads]") {
    auto g = j1_fork();
    for (auto& w : g.ways)
        if (w.osm_id == 11) { w.tags.push_back({"change:lanes", "yes|yes|no"}); std::sort(w.tags.begin(), w.tags.end()); }
    const auto r = markings_of(g, 12);
    check_runs(r);
    const auto b11 = boundaries_of(r.mk, 11);
    REQUIRE(b11.size() == 4);
    // only the right lane's tag forbids this boundary: broken on its left, solid on its right, over the whole way
    REQUIRE(b11[2]->runs.size() == 1);
    CHECK(b11[2]->runs[0].kind == MarkingKind::BrokenSolid);
    CHECK(b11[2]->runs[0].right.forbid);
    CHECK_FALSE(b11[2]->runs[0].left.forbid);
    CHECK(r.mk.forbid_end == 0);   // the lane does not end (it continues on the link): not a ruling-2 case
}

TEST_CASE("M9 gore start: the monotone opening from the nose, a pre-nose bulge is no gore (ROADS gore-start ruling)", "[layer][marking][roads]") {
    const double tol = 0.25;
    // node -> nose: 0.1 rising to a 0.6 bulge, back to 0.2, then opening to 3.0 at the nose
    const std::vector<double> g = {0.1, 0.3, 0.6, 0.4, 0.2, 0.5, 1.2, 2.1, 3.0};
    CHECK(gore_monotone_opening(g, tol) == 5);            // the last upcrossing (0.2 -> 0.5), not the first (0.1 -> 0.3)
    CHECK(gore_monotone_opening(std::vector<double>{0.1, 0.2, 0.3, 3.0}, tol) == 2);   // no bulge
    CHECK(gore_monotone_opening(std::vector<double>{0.5, 1.0, 3.0}, tol) == 0);        // open from the node
    CHECK(gore_monotone_opening(std::vector<double>{1.0, 0.2}, tol) == 2);             // the nose at tolerance: no gore
    CHECK(gore_monotone_opening(std::vector<double>{0.3, 0.25, 0.26}, tol) == 2);      // at tolerance ends the opening
    CHECK(gore_monotone_opening(std::vector<double>{}, tol) == 0);
    // the J1 fork opens monotonically: no pre-nose bulge, and M7's gore sides stand
    const auto r = markings_of(j1_fork(), 12);
    CHECK(r.mk.bulges.empty());
}

TEST_CASE("M10 shared edge stretches: the gore and open sides of a way come from the per-way lists (ROADS C2 ruling)", "[layer][marking][roads]") {
    // Recorded sabotage: with the `gore.clear()` of the shared branch in markings() removed, the component keeps its own gore
    // sides and "no gore without the list" fails; with open_side ignoring `shared` (`if (shared && false)`), "no open side without the list" fails.
    const RoadGraph g = j1_fork();   // the builder refers to the graph
    const auto b = RoadReferenceBuilder::make(g);
    REQUIRE(b);
    const auto plan = plan_road_surfaces(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const LaneProfileSolver solver(*b, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(),
                                   builtin_lane_profile_rules_de(), plan);
    const auto& table = builtin_marking_table_de();
    std::size_t ci = plan.components.size();
    for (std::size_t i = 0; i < plan.components.size(); ++i)
        if (std::binary_search(plan.components[i].ways.begin(), plan.components[i].ways.end(), std::int64_t{12})) ci = i;
    REQUIRE(ci < plan.components.size());
    const ComponentProfile cp = solver.solve(ci);
    const ComponentMarkings own = solver.markings(plan.components[ci], cp, table);
    REQUIRE_FALSE(own.gore_stretches.empty());
    REQUIRE_FALSE(own.open_stretches.empty());
    CHECK(std::is_sorted(own.gore_stretches.begin(), own.gore_stretches.end()));
    CHECK(std::is_sorted(own.open_stretches.begin(), own.open_stretches.end()));
    // the component's own lists as the shared lists: the same runs
    const auto& held = plan.components[ci].nodes;   // the component decides its own nodes' open intervals
    const WayEdgeStretches same{own.gore_stretches, own.open_stretches, held};
    const ComponentMarkings m_same = solver.markings(plan.components[ci], cp, table, &same);
    CHECK(m_same.boundaries == own.boundaries);
    CHECK(m_same.gore_stretches == own.gore_stretches);   // the component's own lists stay its own
    CHECK(m_same.open_stretches == own.open_stretches);
    const auto has_side = [](const ComponentMarkings& mk, K k) {
        for (const auto& bm : mk.boundaries)
            for (const auto& x : bm.runs) if (x.left.kind == k || x.right.kind == k) return true;
        return false;
    };
    REQUIRE(has_side(own, K::Gore));
    REQUIRE(has_side(own, K::Open));
    // no gore without the list: the component reads the per-way list, not its own landings
    const WayEdgeStretches no_gore{{}, own.open_stretches, held};
    const ComponentMarkings m_ng = solver.markings(plan.components[ci], cp, table, &no_gore);
    CHECK_FALSE(has_side(m_ng, K::Gore));
    CHECK(has_side(m_ng, K::Open));
    // no open side without the list
    const WayEdgeStretches no_open{own.gore_stretches, {}, held};
    const ComponentMarkings m_no = solver.markings(plan.components[ci], cp, table, &no_open);
    CHECK_FALSE(has_side(m_no, K::Open));
}

TEST_CASE("M-diag marking runs on the J1 fork", "[.][diag][marking]") {
    const auto g = graph_of({{1, {-400, 0}}, {2, {0, 0}}, {3, {600, 0}}, {4, {400, -32}}},
        {way(11, {1, 2}, oneway(3)), way(10, {2, 3}, oneway(2)), way(12, {2, 4}, oneway(1, "trunk_link"))});
    const auto r = markings_of(g, 12);
    for (const auto& p : r.cp.ways) std::printf("way %lld len %.3f\n", static_cast<long long>(p.way_id), p.length_m);
    for (const auto& bm : r.mk.boundaries)
        for (const auto& x : bm.runs)
            std::printf("PM %lld %u %lld %lld %s %d %s%s %s%s\n", static_cast<long long>(bm.way_id), static_cast<unsigned>(bm.boundary),
                        static_cast<long long>(x.from_mm), static_cast<long long>(x.to_mm), marking_kind_name(x.kind), x.row,
                        marking_side_kind_name(x.left.kind), x.left.forbid ? "+f" : "", marking_side_kind_name(x.right.kind),
                        x.right.forbid ? "+f" : "");
    for (const auto& ga : r.mk.gores) std::printf("PG %lld %lld %.3f %d\n", static_cast<long long>(ga.node_id),
                                                  static_cast<long long>(ga.secondary_way), ga.widest_m, ga.hatched ? 1 : 0);
}
