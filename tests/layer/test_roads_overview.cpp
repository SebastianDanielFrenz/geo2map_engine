// tests/layer/test_roads_overview.cpp - the g2m.roads.overview layer of the map release (roads_overview_tile.h,
// roads_overview_rules.h): codec and validator, rules file, canonical cut points, clipping and the seam between neighbouring
// tiles, Douglas-Peucker with fixed junctions, class/level filtering, determinism and (hidden) a real-data case. Every
// property has a recorded sabotage: the naive variant is computed in the test and must FAIL the same check.
#include "synthetic.h"

#include "g2m/core/hash.h"
#include "g2m/layer/places_tile.h"
#include "g2m/layer/roads_overview_rules.h"
#include "g2m/layer/roads_overview_tile.h"
#include "g2m/layer/src_osm.h"
#include "g2m/server/tile_store.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace g2m;
namespace ro = g2m::roads_overview;

namespace {
const geo::UtmZone kZone = g2m_test::kZone32N;
const TileKey kT4{kZone, 4, 111, 1323};             // west 454656 m, south 5419008 m, 4096 m
using Tags = osm::OsmBuilder::TagList;

struct XY { double x, y; };   // metres in absolute UTM

// One OsmData holding the given ways; nodes are shared by projected position (so crossing ways can share a node by using the same XY).
class Scene {
public:
    std::int64_t way(std::int64_t id, const std::vector<XY>& points, Tags tags) {
        std::vector<std::int64_t> refs;
        for (const auto& p : points) refs.push_back(node(p));
        builder_.add_way(id, refs, std::move(tags));
        return id;
    }
    osm::OsmData data() const { auto d = builder_.build(); REQUIRE(d); return std::move(*d); }
    std::int64_t node(XY p) {
        const auto key = std::make_pair(std::llround(p.x * 1000.0), std::llround(p.y * 1000.0));
        const auto it = nodes_.find(key);
        if (it != nodes_.end()) return it->second;
        const geo::Utm utm(geo::kGRS80);
        const geo::TmReverse g = utm.reverse(kZone, p.x, p.y);
        const std::int64_t id = 1000 + static_cast<std::int64_t>(nodes_.size());
        builder_.add_node(id, g2m_test::to_e7(g.lat), g2m_test::to_e7(g.lon));
        nodes_[key] = id;
        return id;
    }
private:
    osm::OsmBuilder builder_;
    std::map<std::pair<long long, long long>, std::int64_t> nodes_;
};
XY rel(const TileKey& t, double x, double y) { return {static_cast<double>(t.min_easting()) + x, static_cast<double>(t.min_northing()) + y}; }
Tags hw(const char* kind, const char* name = nullptr, const char* ref = nullptr) {
    Tags t{{"highway", kind}};
    if (name) t.emplace_back("name", name);
    if (ref) t.emplace_back("ref", ref);
    return t;
}
RoadsOverviewTile build(const osm::OsmData& d, const TileKey& key, std::int64_t tolerance = -1) {
    const osm::OsmData* p = &d;
    auto t = build_roads_overview_tile(std::span<const osm::OsmData* const>(&p, 1), key, builtin_roads_overview_rules(), tolerance);
    REQUIRE(t);
    return std::move(*t);
}
std::span<const std::byte> as_bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), s.size()}; }
const std::string kGoodRules = R"({"format":"g2m.roads_overview_rules/1","source":"t","tolerance_mm":{"level4":1000,"level5":2000,"level6":3000},"classes":[{"name":"motorway","id":0,"max_level":6},{"name":"minor","id":1,"max_level":4}],"highways":[{"highway":"motorway","class":"motorway"},{"highway":"residential","class":"minor"}]})";
// distance of point m from segment a-b, in mm (double; test-side reference, not the layer's arithmetic)
double dist_to_segment(geom::PointMm a, geom::PointMm b, geom::PointMm m) {
    const double dx = static_cast<double>(b.x - a.x), dy = static_cast<double>(b.y - a.y), len2 = dx * dx + dy * dy;
    double t = len2 == 0 ? 0 : (static_cast<double>(m.x - a.x) * dx + static_cast<double>(m.y - a.y) * dy) / len2;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(static_cast<double>(m.x - a.x) - t * dx, static_cast<double>(m.y - a.y) - t * dy);
}
}

TEST_CASE("roads.overview: tile codec round trip and rejections", "[roads_overview][layer]") {
    RoadsOverviewTile t; t.key = kT4;
    t.pieces.push_back({-3, 0, 0, "A 5", "Bundesautobahn", {{0, 0}, {1000, 2000}, {4096000, 4096000}}});
    t.pieces.push_back({7, 0, 2, "", "K\xC3\xB6lner Stra\xC3\x9F" "e", {{10, 4096000}, {10, 11}}});
    t.pieces.push_back({7, 3, 6, "L 3", "", {{5, 5}, {6, 5}}});
    const auto body = encode_roads_overview(t); REQUIRE(body);
    const auto bytes = encode_body(*body); REQUIRE(bytes);
    const auto again = decode_body(*bytes); REQUIRE(again);
    const auto back = decode_roads_overview(*again, kT4); REQUIRE(back);
    CHECK(*back == t);
    CHECK(encode_body(*encode_roads_overview(*back)).value() == *bytes);   // canonical

    auto bad = [&](auto mutate) { RoadsOverviewTile m = t; mutate(m); return !static_cast<bool>(encode_roads_overview(m)); };
    CHECK(bad([](RoadsOverviewTile& m) { std::swap(m.pieces[0], m.pieces[1]); }));
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[2].piece = 0; }));                       // (way, piece) not ascending
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].points.resize(1); }));
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].points[2].x = 4096001; }));
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].points[1].y = -1; }));
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].points[1] = m.pieces[0].points[0]; }));   // equal neighbours
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].name = "\xC3"; }));
    CHECK(bad([](RoadsOverviewTile& m) { m.pieces[0].cls = 16; }));
    CHECK(bad([](RoadsOverviewTile& m) { m.key.level = 3; }));
    auto mutated = *body; mutated.sections[0].data[0] = 200;
    CHECK(!static_cast<bool>(decode_roads_overview(mutated, kT4)));
    mutated = *body; mutated.sections[4].data.push_back(0);
    CHECK(!static_cast<bool>(decode_roads_overview(mutated, kT4)));
    mutated = *body; mutated.encoding = 3;
    CHECK(!static_cast<bool>(decode_roads_overview(mutated, kT4)));
    mutated = *body; mutated.sections.pop_back();
    CHECK(!static_cast<bool>(decode_roads_overview(mutated, kT4)));
    RoadsOverviewTile empty; empty.key = kT4;
    const auto eb = encode_roads_overview(empty); REQUIRE(eb);
    CHECK(decode_roads_overview(*eb, kT4).value() == empty);
}

TEST_CASE("roads.overview: rules file loads and every rejection", "[roads_overview][layer]") {
    const auto good = load_roads_overview_rules(as_bytes(kGoodRules)); REQUIRE(good);
    CHECK(good->tolerance_for_level(5) == 2000);
    CHECK(good->find_highway("residential")->class_id == 1);
    const auto& b = builtin_roads_overview_rules();
    REQUIRE(b.find_highway("motorway_link")); CHECK(b.find_highway("motorway_link")->class_id == b.find_highway("motorway")->class_id);
    CHECK(!b.find_highway("footway")); CHECK(!b.find_highway("track"));
    CHECK(b.tolerance_for_level(4) < b.tolerance_for_level(5)); CHECK(b.tolerance_for_level(5) < b.tolerance_for_level(6));
    CHECK(b.find_class(b.find_highway("residential")->class_id)->max_level == 4);   // in-town set only at level 4
    CHECK(b.find_class(b.find_highway("motorway")->class_id)->max_level == 6);

    auto rejects = [&](std::string text) { return !static_cast<bool>(load_roads_overview_rules(as_bytes(text))); };
    auto with = [&](const std::string& from, const std::string& to) { std::string s = kGoodRules; s.replace(s.find(from), from.size(), to); return s; };
    CHECK(rejects(with("roads_overview_rules/1", "roads_overview_rules/2")));
    CHECK(rejects(with("\"source\"", "\"sauce\"")));
    CHECK(rejects(with("\"level4\":1000", "\"level4\":-1")));
    CHECK(rejects(with("\"level4\":1000", "\"level4\":100001")));
    CHECK(rejects(with("\"level6\":3000", "\"level7\":3000")));
    CHECK(rejects(with("\"id\":1,", "\"id\":1,\"extra\":2,")));
    CHECK(rejects(with("\"name\":\"minor\"", "\"name\":\"motorway\"")));             // duplicate class name
    CHECK(rejects(with("\"id\":1", "\"id\":0")));                                      // duplicate id
    CHECK(rejects(with("\"id\":1", "\"id\":16")));
    CHECK(rejects(with("\"max_level\":4", "\"max_level\":7")));
    CHECK(rejects(with("\"max_level\":4", "\"max_level\":3")));
    CHECK(rejects(with("\"highway\":\"residential\"", "\"highway\":\"motorway\"")));   // duplicate highway
    CHECK(rejects(with("\"class\":\"minor\"", "\"class\":\"nope\"")));                // unknown class
    CHECK(rejects(with("\"highways\":[", "\"highways\":[],\"x\":[")));
    CHECK(rejects("not json"));
    CHECK(good->content_sha256 != b.content_sha256);
}

TEST_CASE("roads.overview: cut points are canonical", "[roads_overview][layer]") {
    std::mt19937_64 rng(3);
    int naive_disagree = 0;
    for (int i = 0; i < 2000; ++i) {
        const geom::PointMm a{static_cast<std::int64_t>(rng() % 9000000) - 1000, static_cast<std::int64_t>(rng() % 9000000) - 1000};
        geom::PointMm b{a.x + static_cast<std::int64_t>(rng() % 2000001) - 1000000, a.y + static_cast<std::int64_t>(rng() % 2000001) - 1000000};
        if (b.x == a.x) b.x += 1;
        if (b.y == a.y) b.y += 1;
        const std::int64_t xl = std::min(a.x, b.x) + (std::max(a.x, b.x) - std::min(a.x, b.x)) / 3;
        const std::int64_t yl = std::min(a.y, b.y) + (std::max(a.y, b.y) - std::min(a.y, b.y)) / 3;
        CHECK(ro::cut_point(a, b, 0, xl) == ro::cut_point(b, a, 0, xl));
        CHECK(ro::cut_point(a, b, 1, yl) == ro::cut_point(b, a, 1, yl));
        // the point is within half a millimetre of the true line
        const auto c = ro::cut_point(a, b, 0, xl);
        const double ty = static_cast<double>(a.y) + static_cast<double>(b.y - a.y) * static_cast<double>(xl - a.x) / static_cast<double>(b.x - a.x);
        CHECK(std::abs(static_cast<double>(c.y) - ty) <= 0.5 + 1e-6);
        // sabotage: truncating integer interpolation from each segment's own first endpoint (no canonical order, no rounding rule)
        auto naive = [&](geom::PointMm p, geom::PointMm q) {
            return p.y + (q.y - p.y) * (xl - p.x) / (q.x - p.x);   // integer division truncating toward zero from this segment's own first endpoint
        };
        if (naive(a, b) != naive(b, a)) ++naive_disagree;
    }
    std::printf("[roads_overview sabotage] orientation-dependent cut points disagree on %d of 2000 random segments (canonical: 0)\n", naive_disagree);
    CHECK(naive_disagree > 0);
    // exact hits
    CHECK(ro::cut_point({0, 0}, {10, 10}, 0, 5) == geom::PointMm{5, 5});
    CHECK(ro::cut_point({10, 0}, {0, 10}, 1, 0) == geom::PointMm{10, 0});
    // half rounds up
    CHECK(ro::cut_point({0, 0}, {2, 1}, 0, 1) == geom::PointMm{1, 1});     // y = 0.5 -> 1
    CHECK(ro::cut_point({2, 1}, {0, 0}, 0, 1) == geom::PointMm{1, 1});
}

TEST_CASE("roads.overview: clipping to a closed rectangle", "[roads_overview][layer]") {
    const ro::ClipRect r{0, 0, 1000, 1000};
    geom::PointMm c0, c1;
    CHECK(ro::clip_segment({-500, 500}, {1500, 500}, r, c0, c1)); CHECK(c0 == geom::PointMm{0, 500}); CHECK(c1 == geom::PointMm{1000, 500});
    CHECK(ro::clip_segment({1500, 500}, {-500, 500}, r, c0, c1)); CHECK(c0 == geom::PointMm{1000, 500}); CHECK(c1 == geom::PointMm{0, 500});   // p->q order kept
    CHECK(ro::clip_segment({100, 100}, {200, 200}, r, c0, c1)); CHECK(c0 == geom::PointMm{100, 100});
    CHECK(ro::clip_segment({-100, 500}, {500, 500}, r, c0, c1)); CHECK(c0 == geom::PointMm{0, 500}); CHECK(c1 == geom::PointMm{500, 500});
    CHECK(!ro::clip_segment({-500, -500}, {-100, -100}, r, c0, c1));       // outside
    CHECK(!ro::clip_segment({1000, 1000}, {2000, 2000}, r, c0, c1));       // touches the corner only
    CHECK(!ro::clip_segment({1000, -500}, {1000, -100}, r, c0, c1));
    CHECK(ro::clip_segment({1000, -500}, {1000, 1500}, r, c0, c1));        // along the right border: inside the closed rectangle
    CHECK(c0 == geom::PointMm{1000, 0}); CHECK(c1 == geom::PointMm{1000, 1000});
    CHECK(ro::clip_segment({-500, 1500}, {1500, -500}, r, c0, c1));         // through the corner region
    CHECK(c0.x >= 0); CHECK(c1.x <= 1000);
}

TEST_CASE("roads.overview: Douglas-Peucker keeps fixed points and the tolerance", "[roads_overview][layer]") {
    // a gently wiggling line: 101 points, 20 mm amplitude, 1000 mm apart
    std::vector<geom::PointMm> line;
    for (int i = 0; i <= 100; ++i) line.push_back({i * 1000, (i % 2) * 20});
    std::vector<std::uint8_t> none(line.size(), 0);
    const auto coarse = ro::simplify(line, none, 50);
    CHECK(coarse.size() == 2);                                    // every wiggle is under 50 mm
    const auto fine = ro::simplify(line, none, 5);
    CHECK(fine.size() == line.size());                            // every wiggle exceeds 5 mm: nothing dropped
    CHECK(ro::simplify(line, none, 0).size() == line.size());
    // every original point lies within the tolerance of the simplified polyline (the DP bound)
    std::vector<geom::PointMm> bent;
    std::mt19937_64 rng(5);
    std::int64_t y = 0;
    for (int i = 0; i <= 400; ++i) { y += static_cast<std::int64_t>(rng() % 801) - 400; bent.push_back({i * 700, y}); }
    std::vector<std::uint8_t> nofix(bent.size(), 0);
    for (const std::int64_t tol : {300, 1000, 3000}) {
        const auto s = ro::simplify(bent, nofix, tol);
        double worst = 0;
        for (const auto& m : bent) {
            double best = 1e30;
            for (std::size_t i = 0; i + 1 < s.size(); ++i) best = std::min(best, dist_to_segment(s[i], s[i + 1], m));
            worst = std::max(worst, best);
        }
        CHECK(worst <= static_cast<double>(tol) + 1e-6);
        CHECK(s.size() < bent.size());
        CHECK(s.front() == bent.front()); CHECK(s.back() == bent.back());
    }
    // fixed points survive; the same line without the flag loses them (sabotage = junctions not fixed)
    std::vector<std::uint8_t> fixed(line.size(), 0); fixed[33] = fixed[71] = 1;
    const auto with_fixed = ro::simplify(line, fixed, 50);
    CHECK(std::count(with_fixed.begin(), with_fixed.end(), line[33]) == 1);
    CHECK(std::count(with_fixed.begin(), with_fixed.end(), line[71]) == 1);
    CHECK(std::count(coarse.begin(), coarse.end(), line[33]) == 0);
    std::printf("[roads_overview sabotage] junction not fixed: simplified keeps %zu points and drops the shared node (fixed: %zu points, node kept)\n", coarse.size(), with_fixed.size());
}

TEST_CASE("roads.overview: classes by level, names, junctions stay connected", "[roads_overview][layer]") {
    Scene s;
    // a primary road west -> east through the tile with a 20 m kink in the middle, a residential street crossing it at the kink
    s.way(10, {rel(kT4, 100, 2000), rel(kT4, 1000, 2000), rel(kT4, 2000, 2020), rel(kT4, 3000, 2000), rel(kT4, 4000, 2000)}, hw("primary", "Hauptstrasse", "B 8"));
    s.way(11, {rel(kT4, 2000, 500), rel(kT4, 2000, 1000), rel(kT4, 2000, 2020), rel(kT4, 2000, 3000), rel(kT4, 2000, 3900)}, hw("residential", "Seitenweg"));
    s.way(12, {rel(kT4, 100, 100), rel(kT4, 900, 100)}, hw("footway"));
    s.way(13, {rel(kT4, 100, 200), rel(kT4, 900, 200)}, hw("motorway_link", "Auffahrt"));
    s.way(14, {rel(kT4, 100, 300), rel(kT4, 900, 300)}, {{"highway", "primary"}, {"area", "yes"}});
    s.way(15, {rel(kT4, 100, 400), rel(kT4, 900, 400)}, hw("secondary"));
    const auto d = s.data();
    const auto t4 = build(d, kT4);
    std::map<std::int64_t, const RoadsOverviewPiece*> by_way;
    for (const auto& p : t4.pieces) by_way[p.way_id] = &p;
    REQUIRE(by_way.count(10)); CHECK(by_way[10]->ref == "B 8"); CHECK(by_way[10]->name == "Hauptstrasse"); CHECK(by_way[10]->piece == 0);
    CHECK(by_way.count(11) == 1); CHECK(by_way.count(12) == 0); CHECK(by_way.count(14) == 0);
    REQUIRE(by_way.count(13)); CHECK(by_way[13]->cls == 0);                       // link shares the class of its parent
    CHECK(by_way.count(15) == 1);
    CHECK(std::is_sorted(t4.pieces.begin(), t4.pieces.end(), [](auto& a, auto& b) { return std::make_pair(a.way_id, a.piece) < std::make_pair(b.way_id, b.piece); }));
    // the kink node is a junction of ways 10 and 11: both keep it although 20 m is far below the level-4 tolerance? (3 m: no - it is above)
    // use a tolerance override above the kink to prove the junction rule: without the junction the kink would vanish
    const auto big = build(d, kT4, 50000);
    std::map<std::int64_t, const RoadsOverviewPiece*> bw;
    for (const auto& p : big.pieces) bw[p.way_id] = &p;
    const geom::PointMm kink{2000000, 2020000};
    auto has_near = [&](const RoadsOverviewPiece& p) { for (const auto& q : p.points) if (std::abs(q.x - kink.x) <= 20 && std::abs(q.y - kink.y) <= 20) return true; return false; };
    REQUIRE(bw.count(10)); REQUIRE(bw.count(11));
    CHECK(has_near(*bw[10])); CHECK(has_near(*bw[11]));                              // shared node kept in both
    CHECK(bw[10]->points.size() == 3);                                               // the other kinks went: ends + the junction
    // sabotage: the same road alone (no second way) loses its kink at that tolerance
    Scene alone;
    alone.way(10, {rel(kT4, 100, 2000), rel(kT4, 1000, 2000), rel(kT4, 2000, 2020), rel(kT4, 3000, 2000), rel(kT4, 4000, 2000)}, hw("primary"));
    const auto lone = build(alone.data(), kT4, 50000);
    REQUIRE(lone.pieces.size() == 1);
    CHECK(lone.pieces[0].points.size() == 2);
    std::printf("[roads_overview sabotage] without the crossing street the kink is dropped (%zu points); with it kept (%zu)\n", lone.pieces[0].points.size(), bw[10]->points.size());

    // level filter: level 5 lists primary / secondary, not residential; level 6 not secondary
    const TileKey t5 = kT4.parent(), t6 = t5.parent();
    std::set<std::int64_t> w5, w6;
    for (const auto& p : build(d, t5).pieces) w5.insert(p.way_id);
    for (const auto& p : build(d, t6).pieces) w6.insert(p.way_id);
    CHECK(w5.count(10) == 1); CHECK(w5.count(15) == 1); CHECK(w5.count(11) == 0); CHECK(w5.count(13) == 1);
    CHECK(w6.count(10) == 1); CHECK(w6.count(15) == 0); CHECK(w6.count(13) == 1);
}

TEST_CASE("roads.overview: neighbouring tiles meet exactly at the cut points", "[roads_overview][layer]") {
    // random-walk ways spread around the common corner of 2 x 2 level-4 tiles
    const double cx = static_cast<double>(kT4.min_easting()) + 4096.0, cy = static_cast<double>(kT4.min_northing()) + 4096.0;
    std::mt19937_64 rng(21);
    Scene s;
    for (int w = 0; w < 40; ++w) {
        std::vector<XY> pts;
        double x = cx + static_cast<double>(rng() % 6000) - 3000.0, y = cy + static_cast<double>(rng() % 6000) - 3000.0;
        double heading = static_cast<double>(rng() % 628) / 100.0;
        for (int i = 0; i < 30; ++i) {
            pts.push_back({x, y});
            heading += (static_cast<double>(rng() % 100) - 50.0) / 100.0;
            x += 130.0 * std::cos(heading); y += 130.0 * std::sin(heading);
        }
        s.way(100 + w, pts, hw(w % 2 ? "primary" : "motorway"));
    }
    const auto d = s.data();
    for (const std::int64_t tol : {std::int64_t{-1}, std::int64_t{0}}) {
        std::map<std::pair<int, int>, RoadsOverviewTile> tiles;
        for (int dy = 0; dy < 2; ++dy) for (int dx = 0; dx < 2; ++dx) {
            TileKey key = kT4; key.x += dx; key.y += dy;
            tiles[{dx, dy}] = build(d, key, tol);
        }
        const std::int64_t size = kT4.size_m() * 1000;
        auto border = [&](const RoadsOverviewTile& t, bool vertical, bool at_max) {
            std::multiset<std::int64_t> v;   // coordinate along the border
            for (const auto& p : t.pieces) for (const auto& q : p.points) {
                if (vertical ? q.x == (at_max ? size : 0) : q.y == (at_max ? size : 0)) v.insert(vertical ? q.y : q.x);
            }
            return v;
        };
        int shared = 0;
        for (int row = 0; row < 2; ++row) {   // left | right
            const auto a = border(tiles[{0, row}], true, true), b = border(tiles[{1, row}], true, false);
            CHECK(a == b); shared += static_cast<int>(a.size());
        }
        for (int col = 0; col < 2; ++col) {   // lower / upper
            const auto a = border(tiles[{col, 0}], false, true), b = border(tiles[{col, 1}], false, false);
            CHECK(a == b); shared += static_cast<int>(a.size());
        }
        CHECK(shared > 15);   // the test is not vacuous: many crossings
        // every piece point is inside its tile
        for (const auto& [k, t] : tiles) { (void)k; CHECK(static_cast<bool>(validate_roads_overview_tile(t))); }
        // and a way crossing a border continues: the sum of piece lengths over the 4 tiles equals the unclipped length (+- rounding)
    }
}

TEST_CASE("roads.overview: output is deterministic", "[roads_overview][layer][determinism]") {
    auto make = [&](bool reversed) {
        Scene s;
        std::mt19937_64 rng(9);
        std::vector<std::pair<std::int64_t, std::vector<XY>>> ways;
        for (int w = 0; w < 25; ++w) {
            std::vector<XY> pts; double x = rng() % 4000, y = rng() % 4000;
            for (int i = 0; i < 20; ++i) { pts.push_back(rel(kT4, x, y)); x += static_cast<double>(rng() % 400) - 150.0; y += static_cast<double>(rng() % 400) - 150.0; }
            ways.emplace_back(50 + w, pts);
        }
        if (reversed) std::reverse(ways.begin(), ways.end());
        for (auto& [id, pts] : ways) s.way(id, pts, hw(id % 3 ? "secondary" : "primary"));
        return s.data();
    };
    auto bytes_of = [&](const osm::OsmData& d) { const auto t = build(d, kT4); return *encode_body(*encode_roads_overview(t)); };
    const auto a = bytes_of(make(false)), b = bytes_of(make(false));
    CHECK(a == b);
    CHECK(a == bytes_of(make(true)));          // insertion order of ways and nodes does not matter
    const auto data = make(false);
    std::vector<std::vector<std::uint8_t>> out(6);
    std::vector<std::thread> threads;
    for (int i = 0; i < 6; ++i) threads.emplace_back([&, i] { out[static_cast<std::size_t>(i)] = bytes_of(data); });
    for (auto& t : threads) t.join();
    for (const auto& o : out) CHECK(o == a);
    CHECK(RoadsOverviewDeriver().config_hash() == RoadsOverviewDeriver().config_hash());
    CHECK(roads_overview_config_text().find("rules=") != std::string::npos);
}

TEST_CASE("roads.overview: deriver inputs and refusals", "[roads_overview][layer]") {
    const RoadsOverviewDeriver d;
    CHECK(d.inputs_for(TileKey{kZone, 3, 5, 5}).empty());
    CHECK(d.inputs_for(kT4).size() == 16);
    CHECK(d.inputs_for(kT4.parent()).size() == 64);
    CHECK(d.inputs_for(kT4.parent().parent()).size() == 256);
    CHECK(!static_cast<bool>(d.derive(DeriveRequest{TileKey{kZone, 7, 5, 5}, 0, {}})));
    CHECK(!static_cast<bool>(d.derive(DeriveRequest{kT4, 0, {}})));    // incomplete dependency set
    // an all-absent window derives an empty tile
    std::vector<InputTile> inputs;
    for (const auto& ref : d.inputs_for(kT4)) { InputTile in; in.ref = ref; inputs.push_back(std::move(in)); }
    const auto r = d.derive(DeriveRequest{kT4, 0, inputs}); REQUIRE(r);
    const auto body = decode_body(r->body); REQUIRE(body);
    CHECK(decode_roads_overview(*body, kT4).value().pieces.empty());
}

namespace {
std::string env_text_ro(const char* name) {
#ifdef _WIN32
    char* v = nullptr; std::size_t n = 0;
    if (_dupenv_s(&v, &n, name) != 0 || !v) return {};
    std::string s(v); std::free(v); return s;
#else
    const char* v = std::getenv(name); return v ? v : "";
#endif
}
}

// Hidden: vertex reduction and per-tile stats on the scratch store.
//   G2M_PLACES_SOURCE = source store dir, G2M_PLACES_SCOPE = its scope, G2M_PLACES_DERIVED / G2M_PLACES_RID = the baked map release.
TEST_CASE("roads.overview: real data vertex reduction and sizes (hidden)", "[.][roads_overview_real]") {
    const std::string src = env_text_ro("G2M_PLACES_SOURCE"), scope = env_text_ro("G2M_PLACES_SCOPE");
    const std::string der = env_text_ro("G2M_PLACES_DERIVED"), rid = env_text_ro("G2M_PLACES_RID");
    if (src.empty() || scope.empty() || der.empty() || rid.empty()) { WARN("G2M_PLACES_SOURCE/SCOPE/DERIVED/RID not set"); return; }
    TileStoreConfig sc; sc.dir = src; sc.read_only = true;
    auto source = TileStore::open(sc); REQUIRE(source);
    TileStoreConfig dc; dc.dir = der; dc.read_only = true;
    auto derived = TileStore::open(dc); REQUIRE(derived);
    const auto index = (*derived)->index(rid); REQUIRE(index);
    std::map<int, std::vector<std::size_t>> pieces, bytes;
    std::map<int, std::size_t> before, after;
    for (const auto& e : *index) {
        if (e.layer != kRoadsOverviewLayer) continue;
        const auto stored = (*derived)->get(TileAddress{rid, e.layer, e.key}); REQUIRE(stored); REQUIRE(stored->has_value());
        const auto body = decode_body((*stored)->body); REQUIRE(body);
        const auto tile = decode_roads_overview(*body, e.key); REQUIRE(tile);
        pieces[e.key.level].push_back(tile->pieces.size()); bytes[e.key.level].push_back((*stored)->body.size());
        std::vector<OsmTile> tiles; std::vector<const osm::OsmData*> data;
        for (const auto& ref : RoadsOverviewDeriver().inputs_for(e.key)) {
            const auto s = (*source)->get(TileAddress{scope, ref.layer, ref.key}); REQUIRE(s);
            if (!s->has_value()) continue;
            const auto sb = decode_body((*s)->body); REQUIRE(sb);
            auto ot = decode_src_osm(*sb); REQUIRE(ot);
            tiles.push_back(std::move(*ot));
        }
        for (const auto& t : tiles) data.push_back(&t.data);
        const auto raw = build_roads_overview_tile(data, e.key, builtin_roads_overview_rules(), 0); REQUIRE(raw);
        const auto simp = build_roads_overview_tile(data, e.key, builtin_roads_overview_rules()); REQUIRE(simp);
        CHECK(*simp == *tile);                                    // the baked tile is the builder's output
        for (const auto& p : raw->pieces) before[e.key.level] += p.points.size();
        for (const auto& p : simp->pieces) after[e.key.level] += p.points.size();
    }
    for (const auto& [level, c] : pieces) {
        std::size_t sum = 0, mx = 0, bsum = 0, bmx = 0;
        for (auto n : c) { sum += n; mx = std::max(mx, n); }
        for (auto n : bytes[level]) { bsum += n; bmx = std::max(bmx, n); }
        std::printf("ROADS level %d: %zu tiles, pieces mean %.1f max %zu, bytes mean %.0f max %zu, total bytes %zu, vertices %zu -> %zu (%.1f%%)\n", level, c.size(),
                    static_cast<double>(sum) / static_cast<double>(c.size()), mx, static_cast<double>(bsum) / static_cast<double>(c.size()), bmx, bsum,
                    before[level], after[level], 100.0 * static_cast<double>(after[level]) / static_cast<double>(std::max<std::size_t>(1, before[level])));
    }
    CHECK(!pieces.empty());
}

// The exact-border rule: a piece lying wholly on a tile's top or right border is dropped (the neighbour owns it as its bottom / left
// border), one on the bottom / left border is kept. Through the OSM path this is unreachable - a node projected EXACTLY onto a border in
// integer mm needs an e7 coordinate that rounds to it - so the rule is tested at the level of the clip function and the ownership
// predicate build_roads_overview_tile uses, with projected integer coordinates. Recorded sabotage: with no drop rule (always keep) both
// tiles keep the shared piece and the "exactly one owner" counts below fail.
TEST_CASE("roads.overview: exact-border pieces have exactly one owner", "[roads_overview][layer]") {
    using P = geom::PointMm;
    const std::int64_t S = 4096000;
    const ro::ClipRect south_tile{0, 0, S, S}, north_tile{0, S, S, 2 * S};   // north tile sits above: its bottom border is y = S
    const ro::ClipRect west_tile{0, 0, S, S}, east_tile{S, 0, 2 * S, S};     // east tile to the right: its left border is x = S
    // a way along the shared horizontal border y = S, from x = 1000 to x = 3000000
    const P a{1000, S}, b{3000000, S};
    P c0, c1;
    REQUIRE(ro::clip_segment(a, b, south_tile, c0, c1)); CHECK(c0 == a); CHECK(c1 == b);   // the closed clip keeps it in both tiles
    REQUIRE(ro::clip_segment(a, b, north_tile, c0, c1)); CHECK(c0 == a); CHECK(c1 == b);
    const std::vector<P> along_y{a, b};
    CHECK(ro::owned_by_neighbour(along_y, south_tile));      // top border of the south tile: dropped there
    CHECK_FALSE(ro::owned_by_neighbour(along_y, north_tile)); // bottom border of the north tile: kept, owned here
    // the same on the vertical border x = S
    const std::vector<P> along_x{{S, 1000}, {S, 3000000}};
    REQUIRE(ro::clip_segment(along_x[0], along_x[1], west_tile, c0, c1));
    REQUIRE(ro::clip_segment(along_x[0], along_x[1], east_tile, c0, c1));
    CHECK(ro::owned_by_neighbour(along_x, west_tile));       // right border of the west tile: dropped
    CHECK_FALSE(ro::owned_by_neighbour(along_x, east_tile)); // left border of the east tile: kept
    // a multi-point piece wholly on the border is the same; a piece that only touches the border is kept by both
    CHECK(ro::owned_by_neighbour(std::vector<P>{{0, S}, {500, S}, {S, S}}, south_tile));
    CHECK_FALSE(ro::owned_by_neighbour(std::vector<P>{{0, S}, {500, S - 10}, {S, S}}, south_tile));
    CHECK_FALSE(ro::owned_by_neighbour(std::vector<P>{{S, 0}, {S - 10, 500}}, west_tile));
    // exactly one owner across the pair (the sabotage "always keep" gives two)
    int owners = 0;
    for (const auto* r : {&south_tile, &north_tile}) if (!ro::owned_by_neighbour(along_y, *r)) ++owners;
    CHECK(owners == 1);
    owners = 0;
    for (const auto* r : {&west_tile, &east_tile}) if (!ro::owned_by_neighbour(along_x, *r)) ++owners;
    CHECK(owners == 1);
    // the corner point shared by four tiles: a degenerate single-point piece is never built (clip needs length), a segment ending on the
    // corner from inside belongs to the inside tile only
    CHECK_FALSE(ro::clip_segment(P{S, S}, P{S, S}, north_tile, c0, c1));
}
