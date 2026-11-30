#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_rules.h"
#include "g2m/core/hash.h"
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
using namespace g2m;
namespace {
RoadGraph graph(std::vector<geom::PointMm> points, bool closed = false) {
    RoadGraph g; RoadGraphWay w{10, 1, {}, {{"highway", "service"}}};
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto id = static_cast<std::int64_t>(i + 1); g.nodes.push_back({id, points[i]}); w.node_ids.push_back(id);
    }
    if (closed) w.node_ids.push_back(1);
    for (std::size_t i = 0; i + 1 < w.node_ids.size(); ++i)
        g.edges.push_back({10, static_cast<std::uint32_t>(i), w.node_ids[i], w.node_ids[i + 1]});
    g.ways.push_back(w); return g;
}
}
TEST_CASE("Complete road reference lines retain stable pair ids across coincident coordinates", "[layer][road_reference]") {
    const auto g = graph({{0, 0}, {0, 0}, {100000, 0}, {200000, 0}});
    const auto line = fit_road_reference(g, 10); REQUIRE(line); CHECK(line->coincident_pairs == 1);
    REQUIRE(line->segments.size() == 2); CHECK(line->segments[0].original_pair_index == 1);
    CHECK(line->segments[1].original_pair_index == 2); CHECK(std::fabs(line->length_m - 200) < 1e-8);
    const auto middle = line->at(150); REQUIRE(middle); CHECK(std::fabs(middle->x - 150) < 1e-8);
    CHECK_FALSE(line->at(-1)); CHECK_FALSE(line->at(201)); CHECK_FALSE(fit_road_reference(g, 99));
}
TEST_CASE("Road reference curves are G1 at shape points and respect class bounds", "[layer][road_reference]") {
    const auto g = graph({{0, 0}, {100000, 0}, {100000, 100000}});
    ReferenceFitLimits limits; limits.max_deviation_m = 30;
    const auto line = fit_road_reference(g, 10, limits); REQUIRE(line); REQUIRE(line->segments.size() == 2);
    const auto& a = line->segments[0].curve; const auto& b = line->segments[1].curve;
    const auto end = a.at(a.length), start = b.at(0); REQUIRE(end); REQUIRE(start);
    CHECK(std::fabs(end->x - start->x) < 1e-7); CHECK(std::fabs(end->y - start->y) < 1e-7);
    CHECK(std::fabs(end->heading - start->heading) < 1e-12);
    limits.min_radius_m = 500; CHECK_FALSE(fit_road_reference(g, 10, limits));
    limits.min_radius_m = 6; limits.max_deviation_m = 0.01; limits.max_bow_m = 0.01;
    CHECK_FALSE(fit_road_reference(g, 10, limits));
    limits.max_deviation_m = 20; limits.max_length_m = 1; CHECK_FALSE(fit_road_reference(g, 10, limits));
}
TEST_CASE("Rounded road corners retain class radius and G1 joins inside the original corridor", "[layer][road_reference]") {
    ReferenceFitLimits limits; limits.max_bow_m = 3;
    const auto line = fit_road_reference(graph({{0, 0}, {100000, 0}, {100000, 100000}}), 10, limits);
    REQUIRE(line); REQUIRE(line->segments.size() == 3);
    CHECK(line->segments[1].piece_index == 1); CHECK(line->segments[1].original_pair_index == 0);
    const auto& arc = line->segments[1].curve;
    CHECK(std::fabs(arc.curvature0 - 1.0 / 6) < 1e-12); CHECK(arc.curvature_rate == 0);
    for (std::size_t i = 1; i < line->segments.size(); ++i) {
        const auto& previous = line->segments[i - 1].curve;
        const auto end = previous.at(previous.length), start = line->segments[i].curve.at(0);
        REQUIRE(end); REQUIRE(start);
        CHECK(std::fabs(end->x - start->x) < 1e-8); CHECK(std::fabs(end->y - start->y) < 1e-8);
        CHECK(std::fabs(end->heading - start->heading) < 1e-12);
    }
    const auto middle = arc.at(arc.length / 2); REQUIRE(middle);
    CHECK(std::fabs(std::sqrt((middle->x - 100) * (middle->x - 100) + middle->y * middle->y) - 6 * (std::sqrt(2) - 1)) < 1e-8);
}
TEST_CASE("Closed road reference lines join tangents without inventing topology", "[layer][road_reference]") {
    const auto g = graph({{0, 0}, {100000, 0}, {100000, 100000}, {0, 100000}}, true);
    ReferenceFitLimits limits; limits.max_deviation_m = 50;
    const auto line = fit_road_reference(g, 10, limits); REQUIRE(line);
    const auto start = line->at(0), end = line->at(line->length_m); REQUIRE(start); REQUIRE(end);
    CHECK(std::fabs(start->x - end->x) < 1e-7); CHECK(std::fabs(start->y - end->y) < 1e-7);
    CHECK(std::fabs(start->heading - end->heading) < 1e-12);
    Fnv1a64 golden;
    for (const auto& s : line->segments)
        golden.u32(s.original_pair_index).f64(s.station_m).f64(s.curve.length).f64(s.curve.heading0)
            .f64(s.curve.curvature0).f64(s.curve.curvature_rate);
    CHECK(to_hex(golden.value()) == "a0edfbfd50facd4c");
    CHECK_FALSE(fit_road_reference(graph({{0, 0}, {0, 0}}), 10));
    CHECK_FALSE(fit_road_reference(graph({{0, 0}, {100000, 0}, {0, 0}}), 10));
}
TEST_CASE("Road references split at shared junction nodes instead of forcing a smooth turn", "[layer][road_reference]") {
    auto g = graph({{0, 0}, {100000, 0}, {100000, 100000}});
    g.nodes.push_back({4, {0, 100000}}); g.ways.push_back({20, 1, {2, 4}, {{"highway", "service"}}});
    g.edges.push_back({20, 0, 2, 4});
    const auto builder = RoadReferenceBuilder::make(g); REQUIRE(builder);
    const auto line = builder->fit(10); REQUIRE(line); REQUIRE(line->segments.size() == 2);
    CHECK_FALSE(line->segments[0].break_before); CHECK(line->segments[1].break_before);
    REQUIRE(line->anchors.size() == 3); CHECK(line->anchors[1].node_id == 2); CHECK(std::fabs(line->anchors[1].station_m - 100) < 1e-8);
    const auto a = line->segments[0].curve.at(100), b = line->segments[1].curve.at(0); REQUIRE(a); REQUIRE(b);
    CHECK(std::fabs(a->x - b->x) < 1e-8); CHECK(std::fabs(a->y - b->y) < 1e-8);
    CHECK(std::fabs(a->heading - b->heading) > 1); // junction surfaces own this transition
    CHECK(builder->fit(20));
    const auto stretches = builder->stretches(10); REQUIRE(stretches); REQUIRE(stretches->size() == 2);
    const auto fitted = builder->fit_stretches(10); REQUIRE(fitted); REQUIRE(fitted->size() == 2);
    CHECK((*fitted)[0].reference); CHECK((*fitted)[1].reference);
    CHECK_FALSE(builder->fit_stretch(10, {0, 2})); CHECK_FALSE(builder->fit_stretch(10, {0, 0}));
    auto bad = g; bad.ways[0].node_ids[0] = 999; CHECK_FALSE(RoadReferenceBuilder::make(bad));
}
TEST_CASE("A declined stretch does not hide independent valid geometry", "[layer][road_reference]") {
    auto g = graph({{0, 0}, {100000, 0}, {100000, 100000}, {200000, 100000}, {300000, 100000}});
    g.nodes.push_back({6, {100000, 200000}}); g.ways.push_back({20, 1, {3, 6}, {{"highway", "service"}}});
    g.edges.push_back({20, 0, 3, 6}); const auto builder = RoadReferenceBuilder::make(g); REQUIRE(builder);
    ReferenceFitLimits limits; limits.min_radius_m = 100;
    const auto parts = builder->fit_stretches(10, limits); REQUIRE(parts); REQUIRE(parts->size() == 2);
    CHECK_FALSE((*parts)[0].reference); CHECK((*parts)[1].reference); CHECK((*parts)[1].stretch.start_ref == 2);
    CHECK_FALSE(builder->fit(10, limits));
}
TEST_CASE("Curvature exceptions preserve corridors and expose the relaxed bound", "[layer][road_reference]") {
    const auto g = graph({{0, 0}, {100000, 0}, {100000, 100000}});
    ReferenceFitLimits limits; limits.min_radius_m = 100;
    CHECK_FALSE(fit_road_reference(g, 10, limits));
    limits.allow_curvature_exceptions = true;
    const auto line = fit_road_reference(g, 10, limits); REQUIRE(line);
    CHECK(line->curvature_exception); CHECK(line->requested_min_radius_m == 100);
    CHECK(line->fitted_min_radius_m >= 1); CHECK(line->fitted_min_radius_m < 100);
    for (const auto& segment : line->segments) {
        CHECK(std::fabs(segment.curve.curvature0) <= 1 / line->fitted_min_radius_m + 1e-10);
        CHECK(std::fabs(segment.curve.curvature0 + segment.curve.curvature_rate * segment.curve.length) <=
            1 / line->fitted_min_radius_m + 1e-10);
    }
    const auto start = line->at(0), end = line->at(line->length_m); REQUIRE(start); REQUIRE(end);
    CHECK(std::fabs(start->x) < 1e-8); CHECK(std::fabs(start->y) < 1e-8);
    CHECK(std::fabs(end->x - 100) < 1e-8); CHECK(std::fabs(end->y - 100) < 1e-8);
    const auto straight = fit_road_reference(graph({{0, 0}, {100000, 0}}), 10, limits); REQUIRE(straight);
    CHECK_FALSE(straight->curvature_exception); CHECK(straight->fitted_min_radius_m == 100);
    limits.max_length_m = 1; CHECK_FALSE(fit_road_reference(g, 10, limits));
    limits.max_length_m = 100000; limits.max_segments = 1; CHECK_FALSE(fit_road_reference(g, 10, limits));
    limits.min_radius_m = -1; CHECK_FALSE(fit_road_reference(g, 10, limits));
}

namespace {
// Two-sided Hausdorff distance (m) between a fitted line and the OSM polyline: every 0.1 m of each, measured against the other
// as a polyline (the curve through its own 0.1 m samples), so neither side is read only at its vertices.
double hausdorff_to_polyline(const RoadReferenceLine& line, const std::vector<geom::PointMm>& osm_mm) {
    std::vector<std::pair<double, double>> osm, fit;
    for (const auto& p : osm_mm) osm.push_back({p.x / 1000.0, p.y / 1000.0});
    for (double s = 0;; s += 0.1) {
        const auto q = line.at(std::min(s, line.length_m)); if (q) fit.push_back({q->x, q->y});
        if (s >= line.length_m) break;
    }
    const auto to = [](double x, double y, const std::vector<std::pair<double, double>>& poly) {
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
            const double ax = poly[i].first, ay = poly[i].second, dx = poly[i + 1].first - ax, dy = poly[i + 1].second - ay;
            const double n = dx * dx + dy * dy, t = n > 0 ? std::clamp(((x - ax) * dx + (y - ay) * dy) / n, 0.0, 1.0) : 0.0;
            best = std::min(best, std::hypot(x - (ax + t * dx), y - (ay + t * dy)));
        }
        return best;
    };
    const auto walk = [&](const std::vector<std::pair<double, double>>& from, const std::vector<std::pair<double, double>>& other) {
        double h = 0;
        for (std::size_t i = 0; i + 1 < from.size(); ++i) {
            const double dx = from[i + 1].first - from[i].first, dy = from[i + 1].second - from[i].second;
            const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / 0.1)));
            for (int k = 0; k <= n; ++k) h = std::max(h, to(from[i].first + dx * k / n, from[i].second + dy * k / n, other));
        }
        return h;
    };
    return std::max(walk(fit, osm), walk(osm, fit));
}
ReferenceFitLimits frame_limits() { return lane_profile_fit_limits(builtin_road_rules_de(), builtin_lane_profile_rules_de()); }
bool has_arc(const RoadReferenceLine& line) {
    return std::any_of(line.segments.begin(), line.segments.end(), [](const auto& s) { return s.piece_index == 1; });
}
}
// ROADS ruling X3t (2026-11-24; owner: the OSM line is the position reference, way 25458920): the lane-profile frame stays within
// frame_corridor_m (0.5 m, de_lane_graph.json) of the OSM polyline for every class, measured as a two-sided Hausdorff distance.
// Fixtures (class service, served tolerance 3 m): a straight way, a gentle and a sharp V at an interior vertex, an S-bend - for the
// last three the served fit leaves the corridor (the premise; 3.79 / 0.93 / 0.75 m, frame 0.017 / 0.464 / 0.001 m); a 100 deg
// corner on a 0.3 m segment no rounded corner can hold (fails, never relaxed); and the junction case (next test).
// ROADS ruling X3ts: OSM vertices may be smoothed (within half the corridor), the bound is then checked against the raw OSM segments.
// Recorded sabotages (2026-11-25): chord bound 6 x frame_corridor_m in fit_stretch -> S-bend h 0.750 (2 checks) and the junction
// test h1 2.506 fail; the corridor violation returning LimitExceeded instead of the rounded fallback -> the gentle V fit fails.
TEST_CASE("X3t frame: the lane-profile fit stays within the hard corridor of the OSM line", "[layer][road_reference][lane_profile]") {
    const double corridor = builtin_lane_profile_rules_de().frame_corridor_m;
    REQUIRE(corridor == 0.5);
    const auto frame = frame_limits();
    CHECK(frame.hard_corridor_m == corridor);
    auto served = frame; served.hard_corridor_m = 0;
    // premise: the served fit leaves the corridor (not for the straight line)
    struct Case { const char* name; std::vector<geom::PointMm> pts; bool rounded; bool premise; };
    const std::vector<Case> cases{
        {"straight", {{0, 0}, {200000, 0}, {400000, 0}}, false, false},
        {"gentle V", {{0, 0}, {200000, 0}, {400000, 30000}}, true, true},
        {"sharp V", {{0, 0}, {100000, 0}, {150000, 86603}}, true, true},
        {"S-bend", {{0, 0}, {200000, 0}, {400000, 6000}, {600000, 6000}}, true, true}};
    for (const auto& c : cases) {
        const auto g = graph(c.pts);
        const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
        const auto base = b->fit(10, served); REQUIRE(base);
        const auto hard = b->fit(10, frame);
        INFO(c.name);
        REQUIRE(hard);
        const double h_base = hausdorff_to_polyline(*base, c.pts), h = hausdorff_to_polyline(*hard, c.pts);
        CAPTURE(h_base, h);
        if (c.premise) CHECK(h_base > corridor);
        CHECK(h <= corridor + 1e-9);          // the frame holds it
        CHECK(has_arc(*hard) == c.rounded);   // the path taken: clothoid, or the rounded fallback
        CHECK_FALSE(hard->chord_bound_relaxed);
    }
    // a corner the minimum-radius (1 m) rounded corner cannot cut within the corridor fails, never relaxed (96.4 deg is the limit)
    const auto hairpin = graph({{0, 0}, {100000, 0}, {100052, 295}, {127490, 53653}});   // 100 deg on a 0.3 m segment
    const auto bh = RoadReferenceBuilder::make(hairpin); REQUIRE(bh);
    CHECK_FALSE(bh->fit(10, frame));
    CHECK(bh->fit(10, served));
}
// ROADS ruling X3t node rule: at an interior junction the AA1 heading stays only when the stretch holds the corridor with it; else
// the stretch breaks there (the served end heading, a corner) and takes the ordinary fit.
// Way 12 runs 2 -> 5 -> 7 -> 4, way 14 leaves at node 5. Recorded sabotage (2026-11-25): the junction attempt accepted without the
// corridor check (fit_with(bound, false)) keeps the bisector heading and rounds vertex 7 -> the no-arc check fails.
TEST_CASE("X3t frame: an interior junction whose smoothed heading leaves the corridor breaks", "[layer][road_reference][lane_profile]") {
    const double corridor = builtin_lane_profile_rules_de().frame_corridor_m;
    RoadGraph g;
    const std::vector<std::pair<std::int64_t, geom::PointMm>> nodes{
        {2, {0, 0}}, {4, {295106, -67302}}, {5, {100000, 0}}, {7, {200000, -36400}}, {9, {150000, 80000}}};
    for (const auto& [id, p] : nodes) g.nodes.push_back({id, p});
    g.ways.push_back({12, 1, {2, 5, 7, 4}, {{"highway", "service"}}});
    g.ways.push_back({14, 1, {5, 9}, {{"highway", "service"}}});
    for (std::uint32_t i = 0; i < 3; ++i) g.edges.push_back({12, i, g.ways[0].node_ids[i], g.ways[0].node_ids[i + 1]});
    g.edges.push_back({14, 0, 5, 9});
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto frame = frame_limits();
    auto aa1_only = frame; aa1_only.hard_corridor_m = 0;
    const auto sts = b->stretches(12); REQUIRE(sts); REQUIRE(sts->size() == 2);
    const std::vector<geom::PointMm> leg1{{0, 0}, {100000, 0}}, leg2{{100000, 0}, {200000, -36400}, {295106, -67302}};
    // the premise: with AA1 alone the second stretch leaves the corridor
    const auto smooth2 = b->fit_stretch(12, (*sts)[1], aa1_only); REQUIRE(smooth2);
    CHECK(hausdorff_to_polyline(*smooth2, leg2) > corridor);
    const auto line = b->fit(12, frame); REQUIRE(line);
    const auto s1 = b->fit_stretch(12, (*sts)[0], frame), s2 = b->fit_stretch(12, (*sts)[1], frame);
    REQUIRE(s1); REQUIRE(s2);
    const double h1 = hausdorff_to_polyline(*s1, leg1), h2 = hausdorff_to_polyline(*s2, leg2);
    CAPTURE(h1, h2);
    CHECK(h1 <= corridor + 1e-9);
    CHECK(h2 <= corridor + 1e-9);
    // broken at node 5: the stretch starts on its own segment heading and the 2 deg bend at vertex 7 fits as a clothoid; the
    // kept bisector heading (10 deg off that segment) would bow past the corridor and round the corner
    CHECK_FALSE(has_arc(*s2));
    REQUIRE(line->anchors.size() == 3);
    const double at5 = line->anchors[1].station_m;
    const auto in = line->at(at5 - 1e-4), out = line->at(at5 + 1e-4); REQUIRE(in); REQUIRE(out);
    CHECK(std::abs(std::remainder(in->heading - out->heading, 2 * 3.14159265358979323846)) > 0.01);   // the break is a corner
}
// ROADS ruling X3ts, addition 2: the corridor is checked against the raw OSM segments, not against the smoothed polyline. Fixture:
// the worst way of the region census run with the check against the smoothed line (a track, 15 vertices, coordinates relative,
// mm), the only kind of input found where the two checks differ in outcome (30000 random polylines never did, max 0.4996 m).
// The neighbours (first segment of each side way, tags as in OSM) are part of the fixture: without them the fit takes another
// shape (27 segments, h 0.021 m) and the two checks agree. Measured (2026-11-25): here 17 segments, h 0.2940 m (census 0.4816 m;
// its wider graph moves the fit). Recorded sabotage (fit_shape's hard path passing {nullptr, fail_on_violation}, i.e. the bound
// against the smoothed line): here 15 segments, h 0.5845 m = the census value, h <= corridor fails.
TEST_CASE("X3ts frame: the corridor is checked against the raw OSM line, not the smoothed one", "[layer][road_reference][lane_profile]") {
    const double corridor = builtin_lane_profile_rules_de().frame_corridor_m;
    const std::vector<geom::PointMm> pts{{0, 0}, {14768, 37373}, {19932, 61485}, {23495, 79994}, {31447, 117429}, {40159, 154102},
        {42629, 161211}, {62987, 231978}, {73995, 267867}, {75403, 276374}, {87652, 350404}, {100645, 446711}, {111262, 533095},
        {118605, 592728}, {127770, 654105}};
    // the way (tags as in OSM) and the first segment of every neighbour: junctions at vertices 3, 7 and 10, joins at both ends
    using Tags = std::vector<std::pair<std::string, std::string>>;
    const Tags way_tags{{"bicycle", "yes"}, {"foot", "yes"}, {"highway", "track"}, {"surface", "ground"}, {"tracktype", "grade3"}, {"width", "2.5"}};
    const Tags side{{"highway", "track"}, {"tracktype", "grade3"}};
    RoadGraph g;
    for (std::size_t i = 0; i < pts.size(); ++i) g.nodes.push_back({static_cast<std::int64_t>(i + 1), pts[i]});
    const std::vector<std::pair<std::int64_t, geom::PointMm>> far{{100, {-4543, -10741}}, {101, {-9760, 14794}}, {102, {6621, 84468}},
        {103, {67696, 38659}}, {104, {55473, 157202}}, {105, {131793, 247180}}, {106, {74906, 700163}}, {107, {149751, 633461}}};
    for (const auto& [id, p] : far) g.nodes.push_back({id, p});
    std::vector<std::int64_t> ids; for (std::size_t i = 0; i < pts.size(); ++i) ids.push_back(static_cast<std::int64_t>(i + 1));
    const std::vector<RoadGraphWay> ways{{10, 0, ids, way_tags}, {11, 0, {100, 1}, side}, {12, 0, {101, 1}, {{"highway", "path"}}},
        {13, 0, {102, 3}, side}, {14, 0, {3, 103}, side}, {15, 0, {104, 7}, side}, {16, 0, {105, 10}, side}, {17, 0, {106, 15, 107}, side}};
    for (const auto& w : ways) {
        g.ways.push_back(w);
        for (std::size_t i = 0; i + 1 < w.node_ids.size(); ++i) g.edges.push_back({w.osm_id, static_cast<std::uint32_t>(i), w.node_ids[i], w.node_ids[i + 1]});
    }
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto line = b->fit(10, frame_limits()); REQUIRE(line);
    const double h = hausdorff_to_polyline(*line, pts);
    CAPTURE(h);
    CHECK(h <= corridor + 1e-9);
    CHECK_FALSE(line->chord_bound_relaxed);
}
// ROADS order 2026-11-25 (join headings in the rounded fallback): at a degree-2 way-end join where OSM itself draws a kink, no
// transition onto the end segment fits inside the 0.5 m corridor even at the 1 m floor radius, so each frame keeps its break there
// and counts it. Way 20 runs east into node 2, way 21 leaves it at 135 deg: join heading 67.5 deg, 67.5 deg off each end segment
// (an arc of 1 m turning that far already sits r (1 - cos 67.5) = 0.62 m off the segment line).
TEST_CASE("Frame join headings: an OSM kink at the join keeps the break and counts it", "[layer][road_reference][lane_profile]") {
    const double corridor = builtin_lane_profile_rules_de().frame_corridor_m;
    RoadGraph g;
    g.nodes = {{1, {-100000, 0}}, {2, {0, 0}}, {3, {-70711, 70711}}};
    g.ways = {{20, 0, {1, 2}, {{"highway", "track"}}}, {21, 0, {2, 3}, {{"highway", "track"}}}};
    g.edges = {{20, 0, 1, 2}, {21, 0, 2, 3}};
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto f20 = b->fit(20, frame_limits()), f21 = b->fit(21, frame_limits()); REQUIRE(f20); REQUIRE(f21);
    CHECK(f20->join_heading_breaks == 1);
    CHECK(f21->join_heading_breaks == 1);
    CHECK(hausdorff_to_polyline(*f20, {{-100000, 0}, {0, 0}}) <= corridor + 1e-9);
    CHECK(hausdorff_to_polyline(*f21, {{0, 0}, {-70711, 70711}}) <= corridor + 1e-9);
    const auto e = f20->at(f20->length_m), s = f21->at(0.0); REQUIRE(e); REQUIRE(s);
    CHECK(std::hypot(e->x - s->x, e->y - s->y) <= 1e-6);
    CHECK(std::abs(std::remainder(e->heading - s->heading, 2 * 3.14159265358979323846)) > 2.0);   // the OSM kink, 135 deg
}

// ROADS ruling 2026-11-25 (join transitions): two straight tracks meeting at node 2 with an OSM turn of 2 x half_deg; the frame
// radius is raised to 20 km through ReferenceFitLimits::min_radius_m, so no transition reaches the class radius inside the
// corridor. Each side's break against the shared join heading (the bisector) is half_deg. At or below join_floor_break_deg
// (3 deg) the break stays, no arc, counted in join_small_breaks_kept (not join_heading_breaks), and the frame's heading break
// at node 2 is the OSM turn. Above it the largest-radius transition that fits is used down to the 1 m floor: no break, a
// radius below the class radius, inside the corridor.
TEST_CASE("Frame join headings: a small join break below the class radius is kept, a larger one takes floor arcs on both sides", "[layer][road_reference][lane_profile]") {
    const double corridor = builtin_lane_profile_rules_de().frame_corridor_m;
    const double floor_deg = builtin_lane_profile_rules_de().join_floor_break_deg;
    REQUIRE(floor_deg == 3.0);
    const double pi = 3.14159265358979323846;
    for (const double half_deg : {1.0, 1.7, 6.0}) {   // 1.7: each side below the floor, the join (3.4) above it
        const double a = 2 * half_deg * pi / 180.0;
        const std::int64_t x3 = static_cast<std::int64_t>(std::llround(100000 * std::cos(a))), y3 = static_cast<std::int64_t>(std::llround(100000 * std::sin(a)));
        RoadGraph g;
        g.nodes = {{1, {-100000, 0}}, {2, {0, 0}}, {3, {x3, y3}}};
        g.ways = {{20, 0, {1, 2}, {{"highway", "track"}}}, {21, 0, {2, 3}, {{"highway", "track"}}}};
        g.edges = {{20, 0, 1, 2}, {21, 0, 2, 3}};
        const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
        auto limits = frame_limits(); limits.min_radius_m = 20000;
        const auto f20 = b->fit(20, limits), f21 = b->fit(21, limits); REQUIRE(f20); REQUIRE(f21);
        const auto e = f20->at(f20->length_m), s = f21->at(0.0); REQUIRE(e); REQUIRE(s);
        const double brk = std::abs(std::remainder(e->heading - s->heading, 2 * pi));
        INFO("half_deg " << half_deg << ": break " << brk << " rad, kept " << f20->join_small_breaks_kept << "/" << f21->join_small_breaks_kept
             << ", transition r " << f20->join_end[1].transition_radius_m << " / " << f21->join_end[0].transition_radius_m);
        CHECK(std::hypot(e->x - s->x, e->y - s->y) <= 1e-6);
        CHECK(hausdorff_to_polyline(*f20, {{-100000, 0}, {0, 0}}) <= corridor + 1e-9);
        CHECK(hausdorff_to_polyline(*f21, {{0, 0}, {x3, y3}}) <= corridor + 1e-9);
        CHECK(f20->join_heading_breaks == 0);
        CHECK(f21->join_heading_breaks == 0);
        INFO("break_rad " << f20->join_end[1].break_rad << " " << f21->join_end[0].break_rad);
        CHECK(std::abs(f20->join_end[1].break_rad - half_deg * pi / 180.0) <= 1e-5);   // node 3 rounded to the mm
        CHECK(std::abs(f20->join_end[1].join_break_rad - a) <= 1e-5);   // the join's total break, the same on both sides
        CHECK(f20->join_end[1].join_break_rad == f21->join_end[0].join_break_rad);
        if (2 * half_deg <= floor_deg) {
            CHECK(f20->join_small_breaks_kept == 1);
            CHECK(f21->join_small_breaks_kept == 1);
            CHECK_FALSE(has_arc(*f20));
            CHECK_FALSE(has_arc(*f21));
            CHECK(std::abs(brk - a) <= 1e-5);   // the OSM turn
        } else {
            CHECK(f20->join_small_breaks_kept == 0);
            CHECK(f21->join_small_breaks_kept == 0);
            CHECK(brk <= 1e-6);
            CHECK(f20->join_end[1].transition_length_m > 0);
            CHECK(f20->join_end[1].transition_radius_m >= 1.0 - 1e-9);
            CHECK(f20->join_end[1].transition_radius_m < limits.min_radius_m);
            CHECK(f21->join_end[0].transition_length_m > 0);
            CHECK(f21->join_end[0].transition_radius_m >= 1.0 - 1e-9);
            // the certified bound covers the transition (R5 gate run: the roads.geom validator rejected the uncovered arc)
            for (const auto* f : {&*f20, &*f21}) {
                CHECK(f->curvature_exception);
                CHECK(f->fitted_min_radius_m < f->requested_min_radius_m);
                for (const auto& sg : f->segments) {
                    const auto& c = sg.curve;
                    CHECK(std::max(std::abs(c.curvature0), std::abs(c.curvature0 + c.curvature_rate * c.length)) <= 1 / f->fitted_min_radius_m + 1e-7);
                }
            }
        }
    }
}
// ROADS item 15 (corner_corridor_last_resort_m): a corner the 1 m fillet cannot cut inside the corridor (R(1/cos(turn/2)-1) > 0.5 m,
// i.e. a turn over 96.4 deg) is accepted by ONE last pass, after smoothing, radius halving and the chord relaxation all failed, when its
// fillet deviation is at most the key (0.75 m: turns up to 110.3 deg at R 1 m). Key 0 = today. An
// overlapping-corner way is not relaxed.
// Recorded sabotages (2026-11-30): the relaxation applied inside rounded() at the first attempt (also at the class radius) -> the
// "passing stays identical" scan fails at the first angle whose halving chain stops one step later (fitted radius moves).
namespace {
geom::PointMm corner_end(double turn_deg, double leg_m) {   // the second leg of a corner of the given turn, first leg 20 m east
    const double t = turn_deg * 3.14159265358979323846 / 180.0;
    return {static_cast<std::int64_t>(std::llround(20000 + leg_m * 1000.0 * std::cos(t))), static_cast<std::int64_t>(std::llround(leg_m * 1000.0 * std::sin(t)))};
}
ReferenceFitLimits frame_with_key(double key) { auto l = frame_limits(); l.corner_last_resort_m = key; return l; }
}
TEST_CASE("I15 corner last resort: a ~100 deg corner fails with the key at 0 and solves at 0.75", "[layer][road_reference][lane_profile]") {
    REQUIRE(builtin_lane_profile_rules_de().corner_corridor_last_resort_m == 0.75);
    REQUIRE(frame_limits().corner_last_resort_m == 0.75);
    const auto g = graph({{0, 0}, {20000, 0}, corner_end(100.0, 20.0)});
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    const auto off = b->fit(10, frame_with_key(0.0));
    REQUIRE_FALSE(off);
    CHECK(off.error().message == "road reference: rounded corner corridor");   // today's rejection, byte for byte
    const auto on = b->fit(10, frame_with_key(0.75)); REQUIRE(on);
    REQUIRE(on->relaxed_corners.size() == 1);
    const auto& rc = on->relaxed_corners[0];
    CHECK(rc.turn_deg == Catch::Approx(100.0).margin(0.01));
    CHECK(rc.deviation_m == Catch::Approx(1.0 / std::cos(50.0 * 3.14159265358979323846 / 180.0) - 1.0).margin(1e-6));
    CHECK(rc.deviation_m > 0.5); CHECK(rc.deviation_m <= 0.75);
    CHECK(on->fitted_min_radius_m == 1.0);   // R stays 1.00 m
    CHECK(rc.x_m == Catch::Approx(20.0).margin(1e-6)); CHECK(rc.y_m == Catch::Approx(0.0).margin(1e-6));
    // a corner needing more than the key is still rejected (hairpin-ish 125 deg: 1.17 m), and a hairpin never fits
    for (const double turn : {125.0, 170.0}) {
        const auto gw = graph({{0, 0}, {20000, 0}, corner_end(turn, 20.0)});
        const auto bw = RoadReferenceBuilder::make(gw); REQUIRE(bw);
        const auto r = bw->fit(10, frame_with_key(0.75));
        INFO(turn); REQUIRE_FALSE(r);
        CHECK(r.error().message == "road reference: rounded corner corridor");
    }
}
TEST_CASE("I15 corner last resort: a corner that passes today stays identical (the relaxation is the last resort)", "[layer][road_reference][lane_profile]") {
    int rescued_by_halving = 0, scanned = 0;
    for (double turn = 40.0; turn <= 96.0; turn += 1.0) {
        const auto g = graph({{0, 0}, {20000, 0}, corner_end(turn, 20.0)});
        const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
        const auto off = b->fit(10, frame_with_key(0.0)), on = b->fit(10, frame_with_key(0.75));
        INFO(turn);
        REQUIRE(static_cast<bool>(off) == static_cast<bool>(on));
        if (!off) continue;
        ++scanned;
        CHECK(on->relaxed_corners.empty());
        CHECK(on->fitted_min_radius_m == off->fitted_min_radius_m);
        CHECK(on->curvature_exception == off->curvature_exception);
        REQUIRE(on->segments.size() == off->segments.size());
        CHECK(on->length_m == off->length_m);
        for (std::size_t i = 0; i < on->segments.size(); ++i) {
            CHECK(on->segments[i].curve.length == off->segments[i].curve.length);
            CHECK(on->segments[i].curve.curvature0 == off->segments[i].curve.curvature0);
        }
        if (off->curvature_exception) ++rescued_by_halving;
    }
    CHECK(scanned >= 50);
    CHECK(rescued_by_halving >= 5);   // the scan covers corners that today's radius halving rescues - the ones a first-attempt relaxation would change
}
TEST_CASE("I15 corner last resort: overlapping rounded corners are not relaxed", "[layer][road_reference][lane_profile]") {
    // two 35 deg corners on a 0.065 m middle leg: the trims overlap at every radius, the deviation allowance does not matter
    const auto g = graph({{0, 0}, {20000, 0}, {20053, 37}, {20053 + 6840, 37 + 18794}});
    const auto b = RoadReferenceBuilder::make(g); REQUIRE(b);
    for (const double key : {0.0, 0.75}) {
        const auto r = b->fit(10, frame_with_key(key));
        INFO(key); REQUIRE_FALSE(r);
        CHECK(r.error().message == "road reference: overlapping rounded corners");
    }
}
