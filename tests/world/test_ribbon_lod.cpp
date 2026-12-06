// Ribbon LOD (item M): RoadRibbonOptions::lod_step / lod_drape_tolerance_m / lod_seam_band_m, the table loader (g2m.ribbon_lod/1) and the
// seam rule of LatticeDrape (edges within the band of a global tile grid line keep the finest tolerance).
//
// Recorded sabotages (2026-12-01; each makes the named tests fail, then reverted):
//   S1 lattice_drape.cpp near_tile_grid: always false (no seam rule)                  -> "adjacent tiles at different steps share their vertices", "the seam predicate ..."
//   S2 road_ribbons.cpp lod_tolerance: ignore lod_step (always drape_tolerance_m)     -> "a coarser step draws fewer triangles ..."
// (arm_lod_seam's wiring - the seam tolerance is the finest one - is not covered by a unit test; tools/ribbon_census --lod measures it on real tiles.)
//   S3 ribbon_lod.cpp: drop the ascending check                                       -> "the table loader rejects ..."
#include "road_mesh_test_data.h"

#include "world/lattice_drape.h"

#include "g2m/world/ribbon_lod.h"
#include "g2m/world/road_ribbons.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace {

using g2m::world::RibbonLodTable;
using g2m::world::RoadRibbonOptions;
using g2m::world::RoadRibbonTile;
using g2m::world::detail::DrapeVertex;
using g2m::world::detail::LatticeDrape;

// Gentle terrain: bends of a few cm per cell, so the 8 mm and 50 mm tolerances decide differently.
double gentle(double e, double n) { return 100.0 + 0.02 * std::sin(e * 0.9) * std::cos(n * 0.7) + 0.004 * (e - n) * 0.01; }

double exact_height(double e, double n) {
    const double c = std::floor(e - 0.5), r = std::floor(n - 0.5);
    const double tx = e - (c + 0.5), ty = n - (r + 0.5);
    const auto h = [&](double dc, double dr) { return gentle(c + dc + 0.5, r + dr + 0.5); };
    if (tx + ty <= 1.0) return h(0, 0) + tx * (h(1, 0) - h(0, 0)) + ty * (h(0, 1) - h(0, 0));
    return h(1, 1) + (1.0 - tx) * (h(0, 1) - h(1, 1)) + (1.0 - ty) * (h(1, 0) - h(1, 1));
}

RibbonLodTable table() {
    RibbonLodTable t;
    t.drape_tolerance_m = {0.02, 0.05};
    t.seam_band_m = 2.0;
    t.junction_cell_m = {2.0, 4.0};
    return t;
}

bool same_bytes(const RoadRibbonTile& a, const RoadRibbonTile& b) {
    return a.vertices.size() == b.vertices.size() && a.indices == b.indices &&
           (a.vertices.empty() || std::memcmp(a.vertices.data(), b.vertices.data(), a.vertices.size() * sizeof(g2m::world::RoadRibbonVertex)) == 0);
}

const std::vector<g2m_mesh_test::MeshCase>& cases() {
    static const auto c = g2m_mesh_test::mesh_cases();
    return c;
}

DrapeVertex dv(double x, double y) {
    DrapeVertex v;
    v.x = x;
    v.y = y;
    v.a = {x * 0.1, y * 0.1, 3.5, 0.0, 2.0, 1.0, 0.0, 0.0};
    return v;
}



g2m::Result<RibbonLodTable> load(const std::string& s) {
    return g2m::world::load_ribbon_lod(std::as_bytes(std::span<const char>(s.data(), s.size())));
}

} // namespace

TEST_CASE("Ribbon LOD: step 0 is bit-identical to a build without LOD", "[world][road_ribbons][ribbon_lod][long]") {
    for (const auto& c : cases()) {
        if (c.ground == 2) continue;
        INFO(c.name);
        const auto ground = [&](double e, double n) { return g2m_mesh_test::case_ground(c, e, n); };
        const g2m::world::RoadSeparation sep = c.separated ? g2m::world::RoadSeparation{} : g2m::world::RoadSeparation{2.5, 3.0, 0.0, false};
        const RoadRibbonTile plain = g2m::world::build_road_ribbons(c.tile, c.key, ground, c.lift, sep, RoadRibbonOptions{});
        RoadRibbonOptions o;
        g2m::world::apply_ribbon_lod(o, table(), 0);
        const RoadRibbonTile step0 = g2m::world::build_road_ribbons(c.tile, c.key, ground, c.lift, sep, o);
        CHECK(same_bytes(plain, step0));
    }
}

TEST_CASE("Ribbon LOD: a coarser step draws fewer triangles and never sinks below the terrain beyond its tolerance", "[world][road_ribbons][ribbon_lod][long]") {
    const auto t = table();
    std::size_t tri[3] = {0, 0, 0};
    for (const auto& c : cases()) {
        if (c.ground == 2 || c.separated || c.ground == 1) continue; // decks sit on their own heights, holes drop pieces
        const auto ground = [&](double e, double n) -> std::optional<double> { return gentle(e, n); };
        for (int step = 0; step < 3; ++step) {
            RoadRibbonOptions o;
            g2m::world::apply_ribbon_lod(o, t, step);
            const RoadRibbonTile m = g2m::world::build_road_ribbons(c.tile, c.key, ground, c.lift, {2.5, 3.0, 0.0, false}, o);
            tri[step] += m.indices.size() / 3;
            const double tol = step == 0 ? RoadRibbonOptions{}.drape_tolerance_m : t.drape_tolerance_m[static_cast<std::size_t>(step) - 1];
            const double ox = static_cast<double>(c.key.min_easting()), oy = static_cast<double>(c.key.min_northing());
            for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
                const auto& a = m.vertices[static_cast<std::size_t>(m.indices[i])];
                if (static_cast<int>(a.flags) & (16 | 32)) continue; // markings sit above the bed on purpose and keep their own tolerance
                const auto& b = m.vertices[static_cast<std::size_t>(m.indices[i + 1])];
                const auto& d = m.vertices[static_cast<std::size_t>(m.indices[i + 2])];
                for (const double u : {0.2, 0.5}) {
                    for (const double v : {0.15, 0.3}) {
                        const double w = 1 - u - v;
                        const double x = u * a.x + v * b.x + w * d.x, y = u * a.y + v * b.y + w * d.y, z = u * a.z + v * b.z + w * d.z;
                        // ribbon minus terrain, lift and the drape's own small raises (>= 0) removed: never below by more than the tolerance
                        const double dev = z - c.lift - exact_height(ox + x, oy + y);
                        CHECK(dev > -(tol + 2e-3));
                    }
                }
            }
        }
    }
    CHECK(tri[1] < tri[0]);
    CHECK(tri[2] < tri[1]);
}

TEST_CASE("Ribbon LOD: the seam predicate is a pure function of the box and the global grid", "[world][road_ribbons][ribbon_lod]") {
    constexpr double kGrid = 1024.0, kLine = 445.0 * kGrid + kGrid; // a grid line between two tiles
    const auto gt = [](double,double) -> std::optional<double> { return 0.0; };
    LatticeDrape west(gt, kLine - kGrid, 5421.0 * kGrid, 0.05), east(gt, kLine, 5421.0 * kGrid, 0.05);
    west.set_seam(0.008, 2.0, kGrid);
    east.set_seam(0.008, 2.0, kGrid);
    // The same absolute box seen from both tiles gives the same answer.
    for (const double abs_x0 : {kLine - 5.0, kLine - 2.4, kLine - 1.9, kLine - 0.5, kLine + 0.5, kLine + 1.9, kLine + 2.4, kLine + 5.0}) {
        const double abs_x1 = abs_x0 + 0.4;
        const bool w = west.near_tile_grid(abs_x0 - (kLine - kGrid), abs_x1 - (kLine - kGrid), 100, 110);
        const bool e = east.near_tile_grid(abs_x0 - kLine, abs_x1 - kLine, 100, 110);
        INFO(abs_x0);
        CHECK(w == e);
        CHECK(w == (abs_x1 >= kLine - 2.0 && abs_x0 <= kLine + 2.0));
    }
    // an edge that crosses the line is near whatever its ends; a box far from every line in x and y is not.
    CHECK(west.near_tile_grid(kGrid - 30, kGrid + 30, 100, 101));
    CHECK_FALSE(west.near_tile_grid(500, 510, 500, 510));
    // off: band 0
    LatticeDrape off(gt, kLine, 5421.0 * kGrid, 0.05);
    CHECK_FALSE(off.near_tile_grid(-0.5, 0.5, 100, 110));
}

TEST_CASE("Ribbon LOD: adjacent tiles at different steps share their vertices on the common edge", "[world][road_ribbons][ribbon_lod]") {
    constexpr double kGrid = 1024.0;
    const double oxa = 445.0 * kGrid, oxb = oxa + kGrid, oy = 5421.0 * kGrid, line = oxb;
    const g2m::world::RoadRibbonGround ground = [](double e, double n) -> std::optional<double> { return gentle(e, n); };
    // the shared edge crosses the grid line (a ribbon row end); one triangle on each side
    const double px = line - 0.3, py = oy + 100.0, qx = line + 0.2, qy = oy + 112.0;
    const auto run = [&](double band) {
        LatticeDrape a(ground, oxa, oy, 0.05);   // coarse tile
        LatticeDrape b(ground, oxb, oy, 0.008);  // fine tile
        a.set_seam(0.008, band, kGrid);
        RoadRibbonTile ma, mb;
        a.add(ma, dv(px - oxa, py - oy), dv(qx - oxa, qy - oy), dv(px - oxa - 6.0, py - oy + 7.0), 0.0);
        b.add(mb, dv(qx - oxb, qy - oy), dv(px - oxb, py - oy), dv(qx - oxb + 6.0, qy - oy - 5.0), 0.0);
        const auto on_edge = [&](const RoadRibbonTile& m, double ox) {
            std::vector<std::array<double, 3>> pts;
            for (const auto& v : m.vertices) {
                const double ax = ox + v.x, ay = oy + v.y;
                const double dx = qx - px, dy = qy - py, t = ((ax - px) * dx + (ay - py) * dy) / (dx * dx + dy * dy);
                const double dist = std::fabs((ax - px) * dy - (ay - py) * dx) / std::hypot(dx, dy);
                if (dist < 1e-4 && t > -1e-6 && t < 1 + 1e-6) pts.push_back({ax, ay, static_cast<double>(v.z)});
            }
            std::sort(pts.begin(), pts.end());
            pts.erase(std::unique(pts.begin(), pts.end(), [](const auto& l, const auto& r) { return std::fabs(l[0] - r[0]) < 1e-3 && std::fabs(l[1] - r[1]) < 1e-3; }), pts.end());
            return pts;
        };
        return std::pair{on_edge(ma, oxa), on_edge(mb, oxb)};
    };
    const auto [coarse_seam, fine] = run(2.0);
    REQUIRE(fine.size() > 2); // the fine tolerance cuts this edge on the terrain's bends
    REQUIRE(coarse_seam.size() == fine.size());
    for (std::size_t i = 0; i < fine.size(); ++i) {
        CHECK(std::fabs(coarse_seam[i][0] - fine[i][0]) < 1e-3);
        CHECK(std::fabs(coarse_seam[i][1] - fine[i][1]) < 1e-3);
        CHECK(std::fabs(coarse_seam[i][2] - fine[i][2]) < 1e-3); // no z step
    }
    // negative control: without the seam rule the coarse tile leaves the edge uncut (a T-junction against the fine tile)
    const auto [coarse_plain, fine2] = run(0.0);
    CHECK(coarse_plain.size() < fine2.size());
}

// Junction patch cells follow the step (junction LOD). Recorded sabotages (2026-12-06):
//   J1 road_ribbons.cpp cell_size: always 1                                  -> "coarser junction cells ..." (triangle count not lower on the plane)
//   J2 road_ribbons.cpp flat_cell: always true                               -> same test, gentle ground (a vertex off the terrain by more than the tolerance)
//   J3 road_ribbons.cpp coarse path: skip the 1 m fallback for a non-flat cell -> same test, gentle ground (patch area short of the step-0 area)
//   J4 road_ribbons.cpp strip clip: drop the column strip's y-range skip's bound by one cell -> step-0 identity test
TEST_CASE("Ribbon LOD: coarser junction cells keep the patch watertight and within the tolerance", "[world][road_ribbons][ribbon_lod]") {
    auto tile = g2m_test::junction_scene_tile();
    REQUIRE(static_cast<bool>(tile));
    const auto& key = g2m_test::kJunctionSceneTile;
    const double ox = static_cast<double>(key.min_easting()), oy = static_cast<double>(key.min_northing());
    const auto t = table();
    RibbonLodTable no_cells = t;
    no_cells.junction_cell_m.clear();
    // T-junctions: vertices lying in the interior of another triangle's edge (XY, 0.1 mm). A coarse cell next to 1 m cells
    // used to leave one at every lattice node of the shared line (a crack of up to the step's tolerance).
    const auto t_junctions = [](const RoadRibbonTile& m) {
        std::size_t n = 0;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3)
            for (int k = 0; k < 3; ++k) {
                const auto ia = m.indices[i + static_cast<std::size_t>(k)], ib = m.indices[i + static_cast<std::size_t>((k + 1) % 3)];
                const auto& a = m.vertices[static_cast<std::size_t>(ia)];
                const auto& b = m.vertices[static_cast<std::size_t>(ib)];
                const double dx = static_cast<double>(b.x) - a.x, dy = static_cast<double>(b.y) - a.y, l2 = dx * dx + dy * dy;
                if (l2 < 1e-12) continue;
                for (std::size_t w = 0; w < m.vertices.size(); ++w) {
                    if (static_cast<std::int32_t>(w) == ia || static_cast<std::int32_t>(w) == ib) continue;
                    const auto& p = m.vertices[w];
                    const double s = ((static_cast<double>(p.x) - a.x) * dx + (static_cast<double>(p.y) - a.y) * dy) / l2;
                    if (s <= 1e-4 || s >= 1 - 1e-4) continue;
                    if (std::fabs((static_cast<double>(p.x) - a.x) * dy - (static_cast<double>(p.y) - a.y) * dx) / std::sqrt(l2) < 1e-4) ++n;
                }
            }
        return n;
    };
    const auto area = [](const RoadRibbonTile& m) {
        double a = 0;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            const auto& p = m.vertices[static_cast<std::size_t>(m.indices[i])];
            const auto& q = m.vertices[static_cast<std::size_t>(m.indices[i + 1])];
            const auto& r = m.vertices[static_cast<std::size_t>(m.indices[i + 2])];
            a += 0.5 * std::fabs((static_cast<double>(q.x) - p.x) * (static_cast<double>(r.y) - p.y) - (static_cast<double>(r.x) - p.x) * (static_cast<double>(q.y) - p.y));
        }
        return a;
    };
    const auto plane = [](double e, double n) -> std::optional<double> { return 100.0 + 0.03 * (e - 466000.0) - 0.02 * (n - 5421000.0); };
    // bends of ~0.1 m per cell in alternating 5 m stripes: coarse cells in the calm stripes border rough 1 m cells
    const auto bumpy = [](double e, double n) { return 100.0 + (std::fmod(std::floor(e / 5.0), 2.0) == 0.0 ? 0.12 * std::sin(e * 1.3) * std::cos(n * 0.9) : 0.0); };
    const auto rolling = [&](double e, double n) -> std::optional<double> { return bumpy(e, n); };
    for (const bool flat_ground : {true, false}) {
        const g2m::world::RoadRibbonGround ground = flat_ground ? g2m::world::RoadRibbonGround(plane) : g2m::world::RoadRibbonGround(rolling);
        const auto height = [&](double e, double n) {
            if (flat_ground) return *plane(e, n);
            const double c = std::floor(e - 0.5), r = std::floor(n - 0.5), tx = e - (c + 0.5), ty = n - (r + 0.5);
            const auto h = [&](double dc, double dr) { return bumpy(c + dc + 0.5, r + dr + 0.5); };
            return tx + ty <= 1.0 ? h(0, 0) + tx * (h(1, 0) - h(0, 0)) + ty * (h(0, 1) - h(0, 0)) : h(1, 1) + (1.0 - tx) * (h(0, 1) - h(1, 1)) + (1.0 - ty) * (h(1, 0) - h(1, 1));
        };
        RoadRibbonOptions o0;
        g2m::world::apply_ribbon_lod(o0, t, 0);
        RoadRibbonTile step0, plain;
        g2m::world::add_junction_surfaces(step0, *tile, key, ground, 0.0, o0);
        g2m::world::add_junction_surfaces(plain, *tile, key, ground, 0.0, RoadRibbonOptions{});
        REQUIRE_FALSE(plain.indices.empty());
        CHECK(same_bytes(plain, step0)); // step 0: the table's cells change nothing
        const double lift = static_cast<double>(plain.vertices[0].z) - height(ox + plain.vertices[0].x, oy + plain.vertices[0].y); // the patch's own lift above the ground
        bool fewer = false;
        for (int step = 1; step <= 2; ++step) {
            INFO((flat_ground ? "plane" : "rolling") << " step " << step);
            RoadRibbonOptions with, without;
            g2m::world::apply_ribbon_lod(with, t, step);
            g2m::world::apply_ribbon_lod(without, no_cells, step);
            RoadRibbonTile coarse, fine;
            g2m::world::add_junction_surfaces(coarse, *tile, key, ground, 0.0, with);
            g2m::world::add_junction_surfaces(fine, *tile, key, ground, 0.0, without);
            REQUIRE_FALSE(coarse.indices.empty());
            CHECK(coarse.indices.size() <= fine.indices.size() + fine.indices.size() / 10); // a 2 m cell (8 boundary nodes, centre fan) is not smaller than its four 1 m cells; a 4 m cell is
            if (step == 2) fewer = fewer || coarse.indices.size() < fine.indices.size();
            // closure edge to edge: no more T-junctions than the 1 m patch of the same step (its outline against the ribbons aside)
            CHECK(t_junctions(coarse) <= t_junctions(fine));
            // watertight: the patch covers the same ground as the fine one (no gap along its outline or between pieces)
            CHECK(area(coarse) == Catch::Approx(area(fine)).epsilon(1e-6));
            // within the step's tolerance of the terrain at every vertex and at every triangle's centre
            const double tol = t.drape_tolerance_m[static_cast<std::size_t>(step) - 1];
            for (const auto& v : coarse.vertices) CHECK(std::fabs(static_cast<double>(v.z) - height(ox + v.x, oy + v.y) - lift) <= tol + 1e-3);
            for (std::size_t i = 0; i + 2 < coarse.indices.size(); i += 3) {
                double x = 0, y = 0, z = 0;
                for (int k = 0; k < 3; ++k) {
                    const auto& v = coarse.vertices[static_cast<std::size_t>(coarse.indices[i + static_cast<std::size_t>(k)])];
                    x += v.x / 3.0; y += v.y / 3.0; z += v.z / 3.0;
                }
                CHECK(std::fabs(z - height(ox + x, oy + y) - lift) <= tol + 1e-3);
            }
        }
        if (flat_ground) CHECK(fewer); // a plane is flat at any cell size: the cells must actually coarsen
    }
}

// Per-patch scratch reuse (item 7): the junction patches of one call share the cell vectors and the vertex table, so a patch built after
// others must equal the same patch built alone. Recorded sabotages (2026-12-06):
//   S1 road_ribbons.cpp PatchVertices::clear(): no-op                          -> "junction patches built together equal ..." (a later patch finds an earlier patch's vertex index)
//   S2 road_ribbons.cpp cell_body: do not clear sc.edged before filling it     -> same test at step 2 (stale nodes in a coarse cell)
TEST_CASE("Ribbon LOD: junction patches built together equal the same patches built alone", "[world][road_ribbons][ribbon_lod]") {
    auto tile = g2m_test::junction_scene_tile();
    REQUIRE(static_cast<bool>(tile));
    REQUIRE(tile->junctions.size() >= 2);
    const auto& key = g2m_test::kJunctionSceneTile;
    const auto plane = [](double e, double n) -> std::optional<double> { return exact_height(e, n) + 0.03 * (e - 466000.0) - 0.02 * (n - 5421000.0); };
    const g2m::world::RoadRibbonGround ground(plane);
    const auto t = table();
    for (int step = 0; step <= 2; ++step) {
        INFO("step " << step);
        RoadRibbonOptions o;
        g2m::world::apply_ribbon_lod(o, t, step);
        RoadRibbonTile together, alone;
        auto doubled = *tile; doubled.junctions.clear(); // each junction twice in a row: the second patch has the same vertex keys as the first
        for (const auto& j : tile->junctions) { doubled.junctions.push_back(j); doubled.junctions.push_back(j); }
        g2m::world::add_junction_surfaces(together, doubled, key, ground, 0.0, o);
        for (std::size_t i = 0; i < doubled.junctions.size(); ++i) {
            auto one = *tile;
            one.junctions = {doubled.junctions[i]};
            RoadRibbonTile part;
            g2m::world::add_junction_surfaces(part, one, key, ground, 0.0, o);
            const auto base = static_cast<std::int32_t>(alone.vertices.size());
            alone.vertices.insert(alone.vertices.end(), part.vertices.begin(), part.vertices.end());
            for (const auto idx : part.indices) alone.indices.push_back(idx + base);
        }
        REQUIRE_FALSE(together.indices.empty());
        CHECK(same_bytes(together, alone));
    }
}


TEST_CASE("Ribbon LOD: the table loader rejects what it should and applies a table", "[world][road_ribbons][ribbon_lod][io]") {
    const std::string ok = R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20,50],"seam_band_mm":2000})";
    const auto t = load(ok);
    REQUIRE(t);
    CHECK(t->steps() == 2);
    CHECK(t->drape_tolerance_m[0] == 0.02);
    CHECK(t->seam_band_m == 2.0);
    const auto bad = [&](const std::string& s) { return !load(s); };
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20,50],"seam_band_mm":2000,"extra":1})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/2","lod_drape_tolerance_mm":[20,50],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[50,20],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20,20],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[0,20],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[-5],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[0.02],"seam_band_mm":2000})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20],"seam_band_mm":0})"));
    CHECK(bad(R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20]})"));
    CHECK(bad("not json"));
    // junction cells: optional, one whole number of metres per step, non-decreasing, within [1, 64]
    const auto cells = [](const std::string& c) { return R"({"format":"g2m.ribbon_lod/1","lod_drape_tolerance_mm":[20,50],"lod_junction_cell_m":)" + c + R"(,"seam_band_mm":2000})"; };
    const auto with_cells = load(cells("[2,4]"));
    REQUIRE(with_cells);
    CHECK(with_cells->junction_cell_m == std::vector<double>{2.0, 4.0});
    CHECK(t->junction_cell_m.empty());
    CHECK(bad(cells("[2]")));       // one per step
    CHECK(bad(cells("[4,2]")));     // non-decreasing
    CHECK(bad(cells("[0,2]")));
    CHECK(bad(cells("[2,65]")));
    CHECK(bad(cells("[2.5,4]")));
    CHECK(bad(cells(R"("2")")));
    // apply
    RoadRibbonOptions o;
    g2m::world::apply_ribbon_lod(o, *t, 2);
    CHECK(o.lod_step == 2);
    CHECK(o.lod_drape_tolerance_m.size() == 2);
    CHECK_THROWS_AS(g2m::world::apply_ribbon_lod(o, *t, 3), std::invalid_argument);
    // a step beyond the list reaches the mesher as an error, not a silent fallback
    RoadRibbonOptions bad_step;
    bad_step.lod_step = 1;
    const g2m::RoadGeomTile empty_tile{};
    CHECK_THROWS_AS(g2m::world::build_road_ribbons(empty_tile, g2m::TileKey{}, [](double, double) { return std::optional<double>(0.0); }, 0.0, {}, bad_step),
                    std::invalid_argument);
    // the shipped file loads and is what the docs say
    const auto shipped = g2m::world::load_ribbon_lod_file(std::string(G2M_SOURCE_DIR) + "/data/ribbon_lod/ribbon_lod_default.json");
    REQUIRE(shipped);
    CHECK(shipped->steps() >= 1);
    CHECK(shipped->junction_cell_m.size() == shipped->steps());
}
