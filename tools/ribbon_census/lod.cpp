// tools/ribbon_census/lod.cpp - `g2m_ribbon_census ... --box E0 N0 E1 N1 --lod FILE [--lod-pairs 0|1]` (item M, ribbon LOD).
//
// For every level-2 tile with road geometry in the box and every LOD step of FILE (data/ribbon_lod/ribbon_lod_default.json, step 0 = the
// finest, RoadRibbonOptions::drape_tolerance_m): triangles, vertices, build time (one thread, after one untimed warm-up build), a buffer
// hash, and the deviation from the terrain surface (sample_height_exact) on a 0.5 m probe lattice over every triangle (terrain-above =
// terrain stands above the ribbon, i.e. pokes through; ribbon-above = the ribbon floats). With --lod-pairs 1 (default) every pair of
// edge-adjacent tiles that both have a mesh is also checked at every step combination: free edges (used by one triangle) of the two meshes
// near the shared grid line are matched where they are collinear and overlap; vertices of one mesh that fall inside an edge of the
// other ("unshared vertices", a T-junction) and the height difference there / at the edge ends are reported (m).
#include "g2m/core/geo/utm.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/world/height_sampler.h"
#include "g2m/world/ribbon_lod.h"
#include "g2m/world/road_ribbons.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/ticket.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <vector>

using namespace g2m;
using namespace g2m::world;
using Clock = std::chrono::steady_clock;

namespace {

struct HeightCache {
    TerrainService& svc;
    std::map<std::uint64_t, std::shared_ptr<const HeightTile>> tiles;
    const HeightTile* get(const TileKey& key) {
        auto it = tiles.find(key.packed());
        if (it == tiles.end()) {
            auto t = svc.height(key, Priority::Render);
            t.wait_for(std::chrono::minutes(5));
            it = tiles.emplace(key.packed(), t.value()).first;
        }
        return it->second.get();
    }
};

std::uint64_t hash_mesh(const RoadRibbonTile& m) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&](const void* p, std::size_t n) {
        const auto* b = static_cast<const unsigned char*>(p);
        for (std::size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
    };
    mix(m.vertices.data(), m.vertices.size() * sizeof(RoadRibbonVertex));
    mix(m.indices.data(), m.indices.size() * sizeof(std::int32_t));
    return h;
}

struct FreeEdge { double x0, y0, z0, x1, y1, z1; float flags = 0, lanes = 0, verge = 0; };

// Free edges (used by exactly one triangle, vertices identified by position at 1 mm) in absolute metres.
std::vector<FreeEdge> free_edges(const RoadRibbonTile& m, double ox, double oy) {
    using Q = std::tuple<long long, long long>;
    const auto q = [&](std::int32_t i) { const auto& v = m.vertices[static_cast<std::size_t>(i)]; return Q{std::llround((ox + v.x) * 1000.0), std::llround((oy + v.y) * 1000.0)}; };
    std::map<std::pair<Q, Q>, std::pair<int, std::pair<std::int32_t, std::int32_t>>> edges;
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3)
        for (int k = 0; k < 3; ++k) {
            const std::int32_t a = m.indices[t + static_cast<std::size_t>(k)], b = m.indices[t + static_cast<std::size_t>((k + 1) % 3)];
            Q qa = q(a), qb = q(b);
            if (qa == qb) continue;
            if (qb < qa) { std::swap(qa, qb); }
            auto& e = edges[{qa, qb}];
            ++e.first;
            e.second = {a, b};
        }
    std::vector<FreeEdge> out;
    for (const auto& [k, e] : edges)
        if (e.first == 1) {
            const auto& va = m.vertices[static_cast<std::size_t>(e.second.first)];
            const auto& vb = m.vertices[static_cast<std::size_t>(e.second.second)];
            out.push_back({ox + va.x, oy + va.y, double(va.z), ox + vb.x, oy + vb.y, double(vb.z), va.flags, va.lanes, va.verge});
        }
    return out;
}

// Seam check of two meshes that meet at a tile grid line: free edges (used by one triangle) of each mesh within `band` of the line that
// are of the same kind (flags, verge, lanes), collinear within 2 mm and overlap. For each such pair: `gap` = the largest height
// difference of the two edges along the overlap (every 0.1 m); `unshared` = end points of one edge that fall inside the other edge (a vertex
// the other side does not have, a T-junction) and `dz_unshared` the height difference of that vertex from the other edge there.
struct SeamResult { std::size_t matched = 0, unshared = 0; double gap = 0, dz_unshared = 0; };

void project(const FreeEdge& a, double px, double py, double& t, double& dist) {
    const double dx = a.x1 - a.x0, dy = a.y1 - a.y0, l2 = dx * dx + dy * dy;
    t = l2 > 0 ? ((px - a.x0) * dx + (py - a.y0) * dy) / l2 : 0;
    dist = std::fabs((px - a.x0) * dy - (py - a.y0) * dx) / std::sqrt(l2);
}

SeamResult seam(const std::vector<FreeEdge>& A, const std::vector<FreeEdge>& B, bool vertical_line, double line, double band) {
    SeamResult r;
    const auto near_line = [&](const FreeEdge& e) {
        const double lo = vertical_line ? std::min(e.x0, e.x1) : std::min(e.y0, e.y1), hi = vertical_line ? std::max(e.x0, e.x1) : std::max(e.y0, e.y1);
        return hi >= line - band && lo <= line + band;
    };
    std::vector<const FreeEdge*> fa, fb;
    for (const auto& e : A) if (near_line(e)) fa.push_back(&e);
    for (const auto& e : B) if (near_line(e)) fb.push_back(&e);
    constexpr double kOn = 2e-3, kEnd = 2e-3;
    for (const FreeEdge* a : fa) {
        const double la = std::hypot(a->x1 - a->x0, a->y1 - a->y0);
        if (la < 1e-6) continue;
        for (const FreeEdge* b : fb) {
            if (a->flags != b->flags || a->verge != b->verge || a->lanes != b->lanes) continue;
            double t0, d0, t1, d1;
            project(*a, b->x0, b->y0, t0, d0);
            project(*a, b->x1, b->y1, t1, d1);
            if (d0 > kOn || d1 > kOn) continue;
            const double lo = std::max(0.0, std::min(t0, t1)), hi = std::min(1.0, std::max(t0, t1));
            if ((hi - lo) * la < 1e-3) continue;
            ++r.matched;
            const auto za = [&](double t) { return a->z0 + (a->z1 - a->z0) * t; };
            const double lb = std::hypot(b->x1 - b->x0, b->y1 - b->y0);
            for (const auto& [px, py, pz] : {std::tuple{b->x0, b->y0, b->z0}, std::tuple{b->x1, b->y1, b->z1}}) {
                double t, d;
                project(*a, px, py, t, d);
                if (t * la > kEnd && (1 - t) * la > kEnd) { ++r.unshared; r.dz_unshared = std::max(r.dz_unshared, std::fabs(pz - za(t))); }
            }
            for (const auto& [px, py, pz] : {std::tuple{a->x0, a->y0, a->z0}, std::tuple{a->x1, a->y1, a->z1}}) {
                double t, d;
                project(*b, px, py, t, d);
                if (t * lb > kEnd && (1 - t) * lb > kEnd) { ++r.unshared; r.dz_unshared = std::max(r.dz_unshared, std::fabs(pz - (b->z0 + (b->z1 - b->z0) * t))); }
            }
            const int ns = std::max(1, static_cast<int>(std::ceil((hi - lo) * la / 0.1)));
            for (int k = 0; k <= ns; ++k) {
                const double t = lo + (hi - lo) * double(k) / double(ns);
                double tb, db;
                project(*b, a->x0 + (a->x1 - a->x0) * t, a->y0 + (a->y1 - a->y0) * t, tb, db);
                r.gap = std::max(r.gap, std::fabs(za(t) - (b->z0 + (b->z1 - b->z0) * std::clamp(tb, 0.0, 1.0))));
            }
        }
    }
    return r;
}

struct Built { RoadRibbonTile mesh; double ms = 0; };

const char* kind_of(const RoadRibbonVertex& v) {
    const int flags = static_cast<int>(v.flags);
    if (flags & (16 | 32)) return "paint";
    if (v.lanes == 0 && v.verge > 0.5f) return "jverge";
    if (v.lanes == 0) return "patch";
    return v.verge > 0.5f ? "verge" : "bed";
}
// Terrain-above statistics of one step and kind: probes within |d| <= 0.1 m of the terrain surface (a deck, ramp or tunnel at its own height is
// no drape error) and how many of them have the terrain above the ribbon by more than 1 / 2 / 5 cm; the maximum is over those probes.
struct Dev { std::size_t probes = 0, above1 = 0, above2 = 0, above5 = 0; double max_above = 0, max_below = 0; };

} // namespace

int run_lod(TerrainService& svc, const geo::UtmZone& zone, const double box[4], const std::string& lod_path, bool pairs) {
    auto table = load_ribbon_lod_file(lod_path);
    if (!table) { std::fprintf(stderr, "lod file: %s\n", table.error().message.c_str()); return 1; }
    HeightCache heights{svc, {}};
    const L0TileLookupFn lookup = [&](const TileKey& k) { return heights.get(k); };
    const RoadRibbonGround bilinear = [&](double e, double n) { return sample_height_bilinear(lookup, zone, 0, 0, e, n); };
    const auto k0 = tile_key_at(zone, 2, box[0], box[1]), k1 = tile_key_at(zone, 2, box[2], box[3]);
    if (!k0 || !k1) return 1;
    const int steps = static_cast<int>(table->steps()) + 1;
    std::printf("lod steps: 0 (finest, %.1f mm)", RoadRibbonOptions{}.drape_tolerance_m * 1000);
    for (const double t : table->drape_tolerance_m) std::printf(", %.1f mm", t * 1000);
    std::printf("; seam band %.1f m\n", table->seam_band_m);
    std::map<std::pair<int, int>, std::vector<std::vector<Built>>> dummy;
    struct TileData { TileKey key; std::vector<Built> by_step; std::vector<std::vector<FreeEdge>> edges; };
    std::map<std::pair<int, int>, TileData> data;
    std::vector<std::size_t> tri_total(static_cast<std::size_t>(steps), 0), vert_total(static_cast<std::size_t>(steps), 0);
    std::vector<double> ms_total(static_cast<std::size_t>(steps), 0), ms_max(static_cast<std::size_t>(steps), 0);
    std::vector<std::map<std::string, Dev>> dev(static_cast<std::size_t>(steps));
    std::size_t tiles = 0;
    for (std::int32_t ty = k0->y; ty <= k1->y; ++ty)
        for (std::int32_t tx = k0->x; tx <= k1->x; ++tx) {
            TileKey key = *k0;
            key.x = tx;
            key.y = ty;
            auto geo = svc.road_geom(key, Priority::Render);
            geo.wait_for(std::chrono::minutes(30));
            const auto geometry = geo.value();
            if (!geometry || geometry->entries.empty()) continue;
            for (double e = double(key.min_easting()) - 4; e < double(key.min_easting()) + 1030; e += 128)
                for (double n = double(key.min_northing()) - 4; n < double(key.min_northing()) + 1030; n += 128) (void)bilinear(e, n);
            TileData td;
            td.key = key;
            const double ox = double(key.min_easting()), oy = double(key.min_northing());
            RoadRibbonTile warm = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, RoadRibbonOptions{}); // untimed warm-up
            (void)warm;
            RoadRibbonTile def = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, RoadRibbonOptions{});
            std::printf("HASH %d,%d %016llx v %zu i %zu\n", key.x, key.y, static_cast<unsigned long long>(hash_mesh(def)), def.vertices.size(), def.indices.size()); // same line as the pre-LOD census, for the byte comparison
            for (int s = 0; s < steps; ++s) {
                RoadRibbonOptions opt;
                apply_ribbon_lod(opt, *table, s);
                const auto t0 = Clock::now();
                Built b;
                b.mesh = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, opt);
                b.ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
                const auto su = static_cast<std::size_t>(s);
                tri_total[su] += b.mesh.indices.size() / 3;
                vert_total[su] += b.mesh.vertices.size();
                ms_total[su] += b.ms;
                ms_max[su] = std::max(ms_max[su], b.ms);
                if (s == 0 && hash_mesh(b.mesh) != hash_mesh(def)) std::printf("!! step 0 differs from the default options on tile %d,%d\n", key.x, key.y);
                // deviation from the terrain surface on a 0.5 m probe lattice over every triangle
                for (std::size_t t = 0; t + 2 < b.mesh.indices.size(); t += 3) {
                    const RoadRibbonVertex* v[3] = {&b.mesh.vertices[std::size_t(b.mesh.indices[t])], &b.mesh.vertices[std::size_t(b.mesh.indices[t + 1])], &b.mesh.vertices[std::size_t(b.mesh.indices[t + 2])]};
                    if (int(v[0]->flags) & (16 | 32)) continue; // markings sit above the bed on purpose
                    double longest = 0;
                    for (int a = 0; a < 3; ++a) longest = std::max(longest, std::hypot(double(v[a]->x) - v[(a + 1) % 3]->x, double(v[a]->y) - v[(a + 1) % 3]->y));
                    const int n = std::max(1, int(std::ceil(longest / 0.5)));
                    for (int i = 0; i <= n; ++i)
                        for (int j = 0; i + j <= n; ++j) {
                            const double b1 = double(i) / n, b2 = double(j) / n, b0 = 1 - b1 - b2;
                            const double x = b0 * v[0]->x + b1 * v[1]->x + b2 * v[2]->x, y = b0 * v[0]->y + b1 * v[1]->y + b2 * v[2]->y;
                            const double z = b0 * v[0]->z + b1 * v[1]->z + b2 * v[2]->z;
                            const auto terrain = sample_height_exact(lookup, zone, 0, 0, ox + x, oy + y);
                            if (!terrain) continue;
                            const double d = *terrain - z;
                            if (std::fabs(d) > 0.1) continue; // a deck, ramp or tunnel at its own height, not the drape
                            Dev& dv = dev[su][kind_of(*v[0])];
                            ++dv.probes;
                            dv.above1 += d > 0.01;
                            dv.above2 += d > 0.02;
                            dv.above5 += d > 0.05;
                            dv.max_above = std::max(dv.max_above, d);
                            dv.max_below = std::max(dv.max_below, -d);
                        }
                }
                td.edges.push_back(pairs ? free_edges(b.mesh, ox, oy) : std::vector<FreeEdge>{});
                td.by_step.push_back(std::move(b));
            }
            ++tiles;
            data[{key.x, key.y}] = std::move(td);
        }
    std::printf("tiles with roads: %zu\n", tiles);
    std::printf("step  tol_mm  triangles   vertices   build_ms(sum)  mean  max\n");
    for (int s = 0; s < steps; ++s) {
        const auto su = static_cast<std::size_t>(s);
        const double tol = s == 0 ? RoadRibbonOptions{}.drape_tolerance_m : table->drape_tolerance_m[su - 1];
        std::printf("%4d %7.1f %10zu %10zu %12.0f %8.1f %6.1f\n", s, tol * 1000, tri_total[su], vert_total[su], ms_total[su], tiles ? ms_total[su] / double(tiles) : 0, ms_max[su]);
    }
    std::printf("terrain vs ribbon on probes within 10 cm of the surface (0.5 m lattice over every non-paint triangle): step kind probes terrain>1cm terrain>2cm terrain>5cm max_terrain_above_m max_ribbon_above_m\n");
    for (int s = 0; s < steps; ++s)
        for (const auto& [kind, d] : dev[static_cast<std::size_t>(s)])
            std::printf("%4d %-7s %10zu %9zu %9zu %9zu %10.4f %10.4f\n", s, kind.c_str(), d.probes, d.above1, d.above2, d.above5, d.max_above, d.max_below);
    if (!pairs) return 0;
    std::printf("seams between edge-adjacent tiles (same-kind free edges within the band of the shared grid line, collinear and overlapping): sa|sb  tile_pairs  edge_pairs  unshared_vertices  max_gap_m  max_dz_at_unshared_vertex_m\n");
    for (int sa = 0; sa < steps; ++sa)
        for (int sb = 0; sb < steps; ++sb) {
            std::size_t npairs = 0, matched = 0, unshared = 0;
            double gap = 0, dzu = 0;
            for (const auto& [k, A] : data)
                for (const auto& d : {std::pair<int, int>{1, 0}, std::pair<int, int>{0, 1}}) {
                    const auto it = data.find({k.first + d.first, k.second + d.second});
                    if (it == data.end()) continue;
                    const bool vertical = d.first == 1;
                    const double line = vertical ? double((k.first + 1) * 1024) : double((k.second + 1) * 1024);
                    const auto r = seam(A.edges[std::size_t(sa)], it->second.edges[std::size_t(sb)], vertical, line, table->seam_band_m);
                    ++npairs;
                    matched += r.matched;
                    unshared += r.unshared;
                    gap = std::max(gap, r.gap);
                    dzu = std::max(dzu, r.dz_unshared);
                }
            std::printf("   %d|%d %6zu %10zu %10zu %12.6f %12.6f\n", sa, sb, npairs, matched, unshared, gap, dzu);
        }
    return 0;
}
