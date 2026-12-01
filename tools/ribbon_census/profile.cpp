// tools/ribbon_census/profile.cpp - `g2m_ribbon_census ... --box E0 N0 E1 N1 --profile LODFILE` (item P, ribbon profiling).
//
// Where one tile's time goes between "roads.geom tile in the store" and "ribbon mesh buffers ready", per stage (stage_timer.h; the
// timers are opt-in and compute nothing: buffers are byte-identical with and without them, checked here by hashing a sink-off and a
// sink-on build). Per level-2 tile with road geometry, ONE thread:
//   road_geom ticket   svc.road_geom wait (store read + decode when the derived store holds the tile; a derive when it does not) with the
//                      sink installed, so "road_geom.decode" is split out of it
//   cold build         step 0 with an empty height cache: the DEM fetch / decode of the height tiles shows up as "height.fetch"
//   warm builds        steps 0 and the last LOD step: one sink-off build (wall time without any timer) and one sink-on build (stages)
// Output: per step, mean / max over the tiles of every stage's exclusive ms ("ribbons.*" are flat siblings; "drape.*" are inclusive
// of the callers' stages and listed separately), the call counts, and the sink-off total.
#include "g2m/core/geo/utm.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/stage_timer.h"
#include "g2m/world/height_sampler.h"
#include "g2m/world/ribbon_lod.h"
#include "g2m/world/road_ribbons.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/ticket.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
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
            const StageTimer timer("height.fetch");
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

struct Acc {
    std::vector<double> ms;
    std::uint64_t calls = 0;
    void add(double v, std::uint64_t c) { ms.push_back(v); calls += c; }
    double mean() const { double s = 0; for (double v : ms) s += v; return ms.empty() ? 0 : s / static_cast<double>(ms.size()); }
    double max() const { double m = 0; for (double v : ms) m = std::max(m, v); return m; }
};

using Table = std::map<std::string, Acc>;

void fold(Table& table, const StageSink& sink, std::size_t tile_index) {
    const auto all = sink.entries();
    for (const auto& e : all) {
        const double ms = static_cast<double>(StageSink::exclusive_ns(all, e)) / 1e6;
        Acc& a = table[e.name];
        while (a.ms.size() < tile_index) a.ms.push_back(0);   // a stage a tile never ran counts as 0 for the mean
        a.add(ms, e.calls);
    }
}

void print_table(const char* title, const Table& table, std::size_t tiles) {
    std::printf("%s (%zu tiles; exclusive ms; mean over all tiles / max; calls per tile)\n", title, tiles);
    for (const auto& [name, a] : table) {
        double sum = 0;
        for (double v : a.ms) sum += v;
        std::printf("   %-34s mean %9.2f  max %9.2f  calls/tile %12.0f\n", name.c_str(), sum / static_cast<double>(std::max<std::size_t>(tiles, 1)), a.max(),
                    static_cast<double>(a.calls) / static_cast<double>(std::max<std::size_t>(tiles, 1)));
    }
}

} // namespace

int run_profile(TerrainService& svc, const geo::UtmZone& zone, const double box[4], const std::string& lod_path) {
    auto table = load_ribbon_lod_file(lod_path);
    if (!table) { std::fprintf(stderr, "lod file: %s\n", table.error().message.c_str()); return 1; }
    HeightCache heights{svc, {}};
    const L0TileLookupFn lookup = [&](const TileKey& k) { return heights.get(k); };
    const RoadRibbonGround bilinear = [&](double e, double n) { return sample_height_bilinear(lookup, zone, 0, 0, e, n); };
    const auto k0 = tile_key_at(zone, 2, box[0], box[1]), k1 = tile_key_at(zone, 2, box[2], box[3]);
    if (!k0 || !k1) return 1;
    const int last_step = static_cast<int>(table->steps());
    const int step_list[2] = {0, last_step};
    StageSink sink;
    Table ticket_t, cold_t, warm_t[2];
    Acc off_ms[2], cold_total;
    std::size_t tiles = 0;
    for (std::int32_t ty = k0->y; ty <= k1->y; ++ty)
        for (std::int32_t tx = k0->x; tx <= k1->x; ++tx) {
            TileKey key = *k0;
            key.x = tx;
            key.y = ty;
            sink.clear();
            set_stage_sink(&sink);
            const auto t0 = Clock::now();
            auto geo = svc.road_geom(key, Priority::Render);
            geo.wait_for(std::chrono::minutes(30));
            const double ticket_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            set_stage_sink(nullptr);
            const auto geometry = geo.value();
            if (!geometry || geometry->entries.empty()) continue;
            StageSink tsink;   // the ticket's stages (decode) plus its own wall time
            for (const auto& e : sink.entries()) tsink.add(e.name.c_str(), e.ns);
            tsink.add("road_geom.ticket_wall", static_cast<std::uint64_t>(ticket_ms * 1e6));
            fold(ticket_t, tsink, tiles);
            // cold build, step 0: the height tiles come from the service
            heights.tiles.clear();
            RoadRibbonOptions opt0;
            apply_ribbon_lod(opt0, *table, 0);
            sink.clear();
            set_stage_sink(&sink);
            const auto c0 = Clock::now();
            const RoadRibbonTile cold = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, opt0);
            const double cold_ms = std::chrono::duration<double, std::milli>(Clock::now() - c0).count();
            set_stage_sink(nullptr);
            cold_total.add(cold_ms, 1);
            fold(cold_t, sink, tiles);
            for (int si = 0; si < 2; ++si) {
                RoadRibbonOptions opt;
                apply_ribbon_lod(opt, *table, step_list[si]);
                const auto w0 = Clock::now();
                const RoadRibbonTile off = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, opt);   // sink off, heights warm
                off_ms[si].add(std::chrono::duration<double, std::milli>(Clock::now() - w0).count(), 1);
                sink.clear();
                set_stage_sink(&sink);
                const RoadRibbonTile on = build_road_ribbons(*geometry, key, bilinear, 0.0, {}, opt);
                set_stage_sink(nullptr);
                if (hash_mesh(off) != hash_mesh(on)) std::printf("!! tile %d,%d step %d: buffers differ with the sink installed\n", key.x, key.y, step_list[si]);
                if (si == 0 && hash_mesh(off) != hash_mesh(cold)) std::printf("!! tile %d,%d: cold and warm step 0 differ\n", key.x, key.y);
                fold(warm_t[si], sink, tiles);
            }
            ++tiles;
            std::printf("tile %d,%d  ticket %.1f ms  cold %.1f ms  warm step0 %.1f ms  step%d %.1f ms\n", key.x, key.y, ticket_ms, cold_ms, off_ms[0].ms.back(), last_step, off_ms[1].ms.back());
        }
    std::printf("profile: %zu tiles, 1 thread, steps 0 and %d\n", tiles, last_step);
    print_table("road_geom ticket (store read + decode; cold request)", ticket_t, tiles);
    print_table("cold build, step 0 (height tiles fetched on demand)", cold_t, tiles);
    std::printf("   cold wall: mean %.2f max %.2f ms\n", cold_total.mean(), cold_total.max());
    for (int si = 0; si < 2; ++si) {
        std::printf("--- warm step %d: sink-off wall mean %.2f max %.2f ms\n", step_list[si], off_ms[si].mean(), off_ms[si].max());
        print_table("warm build stages", warm_t[si], tiles);
    }
    return 0;
}
