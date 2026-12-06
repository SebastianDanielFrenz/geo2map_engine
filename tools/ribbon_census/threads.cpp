// tools/ribbon_census/threads.cpp - `g2m_ribbon_census ... --box E0 N0 E1 N1 [--extra-box ...] --profile LODFILE --threads 1,2,3,6`
// (item 4: why do ribbon builds slow each other inside ONE process?).
//
// What is shared, exactly (as a game's terrain streamer shares it): ONE TerrainService (its height-tile memory cache, ticket map,
// derived store / sqlite handle, worker pool), the decoded road geometry of each tile (const, shared_ptr), the LOD table, and the
// process heap. What is per worker thread: the build itself (build_road_ribbons allocates its own lattice windows and vectors), the
// bilinear ground sampler and its HeightCache (a map of shared_ptr<const HeightTile> filled from svc.height() tickets, i.e. memory-cache
// hits after the priming pass). With --share-heights the HeightCache is ONE map behind a mutex instead (the "shared height cache"
// suspect). Workers pull tiles from one atomic queue index.
// Per N: a sink-off run (wall time and thread CPU cycles per tile, buffers hashed against the serial reference), then a sink-on run
// with one StageSink per thread (set_thread_stage_sink), merged at the end. Allocation counts per tile come from counting global
// operator new while a build runs (thread_local counters, only while counting is on).
#include "g2m/core/geo/utm.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/stage_timer.h"
#include "g2m/world/height_sampler.h"
#include "g2m/world/ribbon_lod.h"
#include "g2m/world/road_paint.h"
#include "g2m/world/road_ribbons.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/ticket.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <malloc.h>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

using namespace g2m;
using namespace g2m::world;
using Clock = std::chrono::steady_clock;

// ---- allocation counting (global operator new of this executable; counts only while g_count_allocs) -----------------------------
namespace {
std::atomic<bool> g_count_allocs{false};
thread_local std::uint64_t t_allocs = 0, t_alloc_bytes = 0;
inline void note_alloc(std::size_t n) noexcept {
    if (g_count_allocs.load(std::memory_order_relaxed)) { ++t_allocs; t_alloc_bytes += n; }
}
} // namespace

void* operator new(std::size_t n) {
    note_alloc(n);
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void* operator new(std::size_t n, std::align_val_t a) {
    note_alloc(n);
#ifdef _WIN32
    if (void* p = _aligned_malloc(n ? n : 1, static_cast<std::size_t>(a))) return p;
#else
    if (void* p = std::aligned_alloc(static_cast<std::size_t>(a), (n + static_cast<std::size_t>(a) - 1) / static_cast<std::size_t>(a) * static_cast<std::size_t>(a))) return p;
#endif
    throw std::bad_alloc();
}
void* operator new[](std::size_t n, std::align_val_t a) { return operator new(n, a); }
#ifdef _WIN32
void operator delete(void* p, std::align_val_t) noexcept { _aligned_free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { _aligned_free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { _aligned_free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { _aligned_free(p); }
#else
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
#endif

namespace {

std::uint64_t thread_cycles() {
#ifdef _WIN32
    ULONG64 c = 0;
    QueryThreadCycleTime(GetCurrentThread(), &c);
    return c;
#else
    return 0;
#endif
}

// One map of height tiles, optionally shared between threads behind a mutex.
struct SharedHeights {
    TerrainService& svc;
    bool shared = false;
    std::mutex mu;
    std::map<std::uint64_t, std::shared_ptr<const HeightTile>> tiles;   // used when shared
    const HeightTile* get_shared(const TileKey& key) {
        const StageTimer wait("heights.lock_wait");   // timed only with a sink
        std::lock_guard lock(mu);
        auto it = tiles.find(key.packed());
        if (it == tiles.end()) {
            auto t = svc.height(key, Priority::Render);
            t.wait_for(std::chrono::minutes(5));
            it = tiles.emplace(key.packed(), t.value()).first;
        }
        return it->second.get();
    }
};

struct LocalHeights {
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

// G2M_CENSUS_PAINT=1: the timed/counted/hashed work is build_road_paint on the (untimed) ribbon tile instead of the ribbon build.
// getenv is deprecated under the MSVC CRT (C4996, warnings are errors); same pattern as trimsteps.cpp g2m_getenv().
bool paint_mode() {
    static const bool on = [] {
#ifdef _MSC_VER
        char* p = nullptr; std::size_t n = 0;
        const bool set = _dupenv_s(&p, &n, "G2M_CENSUS_PAINT") == 0 && p != nullptr;
        std::free(p);
        return set;
#else
        return std::getenv("G2M_CENSUS_PAINT") != nullptr;
#endif
    }();
    return on;
}
std::uint64_t paint_hash(const RoadRibbonTile& ribbon) { return hash_mesh(g2m::world::build_road_paint(ribbon).mesh); }

struct Job {
    TileKey key;
    std::shared_ptr<const RoadGeomTile> geom;
    std::uint64_t ref_hash = 0;
};

struct TileResult {
    double wall_ms = 0, mcycles = 0, allocs = 0, alloc_mb = 0;
    bool same = true;
};

struct Run {
    std::vector<TileResult> res;   // per job
    double total_ms = 0;
    std::vector<StageSink::Entry> stages;   // merged (sink-on runs)
};

Run run_n(TerrainService& svc, const geo::UtmZone& zone, const RibbonLodTable& table, int step, const std::vector<Job>& jobs, int n,
          bool share_heights, bool sink_on) {
    RoadRibbonOptions opt;
    apply_ribbon_lod(opt, table, step);
    Run run;
    run.res.resize(jobs.size());
    std::atomic<std::size_t> next{0};
    SharedHeights shared{svc, share_heights, {}, {}};
    std::vector<StageSink> sinks(static_cast<std::size_t>(n));
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    std::vector<std::thread> workers;
    for (int w = 0; w < n; ++w)
        workers.emplace_back([&, w] {
            if (sink_on) { set_thread_stage_sink(&sinks[static_cast<std::size_t>(w)]); g2m::detail::t_alloc_counter = &t_allocs; }
            LocalHeights local{svc, {}};
            const L0TileLookupFn lookup = [&](const TileKey& k) { return share_heights ? shared.get_shared(k) : local.get(k); };
            const RoadRibbonGround ground = [&](double e, double nn) { return sample_height_bilinear(lookup, zone, 0, 0, e, nn); };
            ready.fetch_add(1);
            while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
            for (;;) {
                const std::size_t i = next.fetch_add(1);
                if (i >= jobs.size()) break;
                RoadRibbonTile base_tile;
                if (paint_mode()) base_tile = build_road_ribbons(*jobs[i].geom, jobs[i].key, ground, 0.0, {}, opt);
                t_allocs = 0;
                t_alloc_bytes = 0;
                g_count_allocs.store(true, std::memory_order_relaxed);
                const std::uint64_t c0 = thread_cycles();
                const auto t0 = Clock::now();
                const RoadRibbonTile tile = paint_mode() ? g2m::world::build_road_paint(base_tile).mesh : build_road_ribbons(*jobs[i].geom, jobs[i].key, ground, 0.0, {}, opt);
                const auto t1 = Clock::now();
                const std::uint64_t c1 = thread_cycles();
                g_count_allocs.store(false, std::memory_order_relaxed);
                TileResult& r = run.res[i];
                r.wall_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
                r.mcycles = static_cast<double>(c1 - c0) / 1e6;
                r.allocs = static_cast<double>(t_allocs);
                r.alloc_mb = static_cast<double>(t_alloc_bytes) / 1048576.0;
                r.same = jobs[i].ref_hash == hash_mesh(tile);
            }
            set_thread_stage_sink(nullptr);
        });
    while (ready.load() < n) std::this_thread::yield();
    const auto t0 = Clock::now();
    go.store(true, std::memory_order_release);
    for (auto& t : workers) t.join();
    run.total_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    if (sink_on) {
        StageSink merged;
        for (auto& s : sinks)
            for (const auto& e : s.entries())
                for (std::uint64_t c = 0; c < 1; ++c) {
                    // add once with the summed ns, then fix the call count by re-adding zero-ns calls
                    merged.add(e.name.c_str(), e.ns, e.allocs);
                    for (std::uint64_t k = 1; k < e.calls; ++k) merged.add(e.name.c_str(), 0);
                }
        run.stages = merged.entries();
    }
    return run;
}

double mean_of(const Run& r, double TileResult::*f) {
    double s = 0;
    for (const auto& x : r.res) s += x.*f;
    return r.res.empty() ? 0 : s / static_cast<double>(r.res.size());
}
double max_of(const Run& r, double TileResult::*f) {
    double m = 0;
    for (const auto& x : r.res) m = std::max(m, x.*f);
    return m;
}

} // namespace

int run_threads(TerrainService& svc, const geo::UtmZone& zone, const std::vector<std::array<double, 4>>& boxes, const std::string& lod_path,
                const std::vector<int>& thread_counts, bool share_heights, int step, int reps) {
    auto table = load_ribbon_lod_file(lod_path);
    if (!table) { std::fprintf(stderr, "lod file: %s\n", table.error().message.c_str()); return 1; }
    std::vector<Job> jobs;
    std::map<std::uint64_t, bool> seen;
    for (const auto& b : boxes) {
        const auto k0 = tile_key_at(zone, 2, b[0], b[1]), k1 = tile_key_at(zone, 2, b[2], b[3]);
        if (!k0 || !k1) return 1;
        for (std::int32_t ty = k0->y; ty <= k1->y; ++ty)
            for (std::int32_t tx = k0->x; tx <= k1->x; ++tx) {
                TileKey key = *k0;
                key.x = tx;
                key.y = ty;
                if (!seen.emplace(key.packed(), true).second) continue;
                auto geo = svc.road_geom(key, Priority::Render);
                geo.wait_for(std::chrono::minutes(30));
                const auto g = geo.value();
                if (!g || g->entries.empty()) continue;
                jobs.push_back(Job{key, g, 0});
            }
    }
    std::printf("threads census: %zu tiles, step %d, %s heights, reps %d\n", jobs.size(), step, share_heights ? "SHARED-mutex" : "per-thread", reps);
    // Serial reference (also primes the service's height memory cache): hash per tile.
    {
        RoadRibbonOptions opt;
        apply_ribbon_lod(opt, *table, step);
        LocalHeights local{svc, {}};
        const L0TileLookupFn lookup = [&](const TileKey& k) { return local.get(k); };
        const RoadRibbonGround ground = [&](double e, double nn) { return sample_height_bilinear(lookup, zone, 0, 0, e, nn); };
        for (auto& j : jobs) { j.ref_hash = paint_mode() ? paint_hash(build_road_ribbons(*j.geom, j.key, ground, 0.0, {}, opt)) : hash_mesh(build_road_ribbons(*j.geom, j.key, ground, 0.0, {}, opt)); std::printf("REFHASH step %d %d,%d %016llx\n", step, static_cast<int>(j.key.x), static_cast<int>(j.key.y), static_cast<unsigned long long>(j.ref_hash)); }
    }
    double base_total = 0, base_mean = 0;
    std::map<int, Run> sink_runs;
    for (const int n : thread_counts) {
        Run best;
        bool have = false;
        for (int r = 0; r < reps; ++r) {
            Run cur = run_n(svc, zone, *table, step, jobs, n, share_heights, false);
            std::size_t diff = 0;
            for (const auto& x : cur.res) diff += x.same ? 0 : 1;
            std::printf("  N=%d rep %d: total %.0f ms  per tile wall mean %.1f max %.1f ms  Mcycles mean %.0f  allocs/tile %.0f (%.1f MB)  buffers %s\n", n, r, cur.total_ms,
                        mean_of(cur, &TileResult::wall_ms), max_of(cur, &TileResult::wall_ms), mean_of(cur, &TileResult::mcycles), mean_of(cur, &TileResult::allocs),
                        mean_of(cur, &TileResult::alloc_mb), diff == 0 ? "identical" : "DIFFER");
            if (!have || cur.total_ms < best.total_ms) { best = std::move(cur); have = true; }
        }
        if (n == thread_counts.front()) { base_total = best.total_ms; base_mean = mean_of(best, &TileResult::wall_ms); }
        std::printf("N=%d best: total %.0f ms  speed-up %.2fx  per-tile wall mean %.1f (x%.2f vs N=%d) max %.1f ms\n", n, best.total_ms,
                    base_total / best.total_ms, mean_of(best, &TileResult::wall_ms), mean_of(best, &TileResult::wall_ms) / base_mean, thread_counts.front(),
                    max_of(best, &TileResult::wall_ms));
        sink_runs[n] = run_n(svc, zone, *table, step, jobs, n, share_heights, true);
    }
    // Stage table per N: exclusive ms per tile (sum over tiles / tiles); sink-on runs.
    std::printf("stages, exclusive ms per tile (sink on; drape.* inclusive of their callers):\n   %-30s", "stage");
    for (const int n : thread_counts) std::printf(" N=%-8d", n);
    std::printf("\n");
    std::map<std::string, bool> names;
    for (auto& [n, r] : sink_runs) for (const auto& e : r.stages) names[e.name] = true;
    for (const auto& [name, _] : names) {
        std::printf("   %-30s", name.c_str());
        for (const int n : thread_counts) {
            const auto& all = sink_runs[n].stages;
            double ms = 0;
            for (const auto& e : all) if (e.name == name) ms = static_cast<double>(StageSink::exclusive_ns(all, e)) / 1e6;
            std::printf(" %10.2f", ms / static_cast<double>(jobs.size()));
        }
        std::printf("\n");
    }
    std::printf("allocations per tile by stage (exclusive; drape.* inclusive of their callers):\n");
    for (const auto& [name, _] : names) {
        std::printf("   %-30s", name.c_str());
        for (const int n : thread_counts) {
            const auto& all = sink_runs[n].stages;
            double a = 0;
            for (const auto& e : all) if (e.name == name) a = static_cast<double>(StageSink::exclusive_allocs(all, e));
            std::printf(" %10.0f", a / static_cast<double>(jobs.size()));
        }
        std::printf("\n");
    }
    std::printf("   %-30s", "(sink-on total wall ms)");
    for (const int n : thread_counts) std::printf(" %10.0f", sink_runs[n].total_ms);
    std::printf("\n");
    return 0;
}
