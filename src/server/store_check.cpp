// src/server/store_check.cpp - see g2m/server/store_check.h.

#include "g2m/server/store_check.h"

#include "g2m/layer/layer_id.h"
#include "g2m/server/tile_store.h"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_set>
#include <utility>

namespace g2m {

namespace {
TileKey ancestor_at(TileKey cur, int level) {
    while (cur.level < level) cur = cur.parent();
    return cur;
}
} // namespace

// Every level-2 (1024 m) tile a Coverage lists, in no particular order
// (release.h's own ZoneCoverage/CoverageRun fields are public exactly so
// callers like this one can walk them directly).
Result<std::vector<TileKey>> coverage_level2_tiles(const Coverage& cov) {
    if (cov.global) {
        return make_error(ErrorCode::InvalidArgument, "cannot enumerate a global coverage");
    }
    std::vector<TileKey> out;
    for (const ZoneCoverage& zc : cov.zones) {
        for (const CoverageRun& run : zc.runs) {
            for (std::int32_t x = run.x0; x <= run.x1; ++x) {
                TileKey k;
                k.zone = zc.zone;
                k.level = kRawTileLevel;
                k.x = x;
                k.y = run.y;
                out.push_back(k);
            }
        }
    }
    return out;
}

// Every level-`level` tile touched by `l2_tiles` (a layer's covered
// level-2 set): for level < kRawTileLevel, every descendant; for
// level == kRawTileLevel, the tiles themselves; for level > kRawTileLevel,
// the distinct ancestors - matching Coverage::covers()'s own "any
// descendant/ancestor L2 tile is covered" rule (release.h), so this is
// exactly the set Server::tile() would answer Ok for at `level`.
std::vector<TileKey> coverage_targets_at_level(const std::vector<TileKey>& l2_tiles, int level) {
    if (level == kRawTileLevel) return l2_tiles;
    if (level > kRawTileLevel) {
        std::set<TileKey> ancestors;
        for (const TileKey& t2 : l2_tiles) ancestors.insert(ancestor_at(t2, level));
        return std::vector<TileKey>(ancestors.begin(), ancestors.end());
    }
    // level < kRawTileLevel: expand each L2 tile down (kRawTileLevel - level)
    // steps of 4 children each. Disjoint L2 tiles have disjoint descendants,
    // so no dedup is needed.
    const int steps = kRawTileLevel - level;
    std::vector<TileKey> cur = l2_tiles;
    for (int s = 0; s < steps; ++s) {
        std::vector<TileKey> next;
        next.reserve(cur.size() * 4);
        for (const TileKey& k : cur) {
            next.push_back(k.child(0, 0));
            next.push_back(k.child(1, 0));
            next.push_back(k.child(0, 1));
            next.push_back(k.child(1, 1));
        }
        cur = std::move(next);
    }
    return cur;
}


Result<StoreCheckReport> check_release_store(TileStore& derived, const ReleaseManifest& manifest,
                                             const std::vector<std::string>& layers, int min_level, int max_level) {
    StoreCheckReport report;
    report.rid_hex = to_hex(manifest.rid);
    Result<std::vector<TileIndexEntry>> index = derived.index(report.rid_hex);
    if (!index) return index.error();
    std::map<std::pair<std::string, int>, std::unordered_set<std::uint64_t>> rows;
    for (const TileIndexEntry& e : *index) rows[{e.layer, e.key.level}].insert(e.key.packed());
    for (const std::string& layer : layers) {
        const ReleaseLayer* rl = manifest.find_layer(layer);
        if (rl == nullptr) return make_error(ErrorCode::InvalidArgument, "check-store: the release has no layer '" + layer + "'");
        Result<std::vector<TileKey>> l2 = coverage_level2_tiles(rl->coverage);
        if (!l2) return make_error(l2.error().code, "check-store: layer " + layer + ": " + l2.error().message);
        for (int level = min_level; level <= max_level; ++level) {
            if (!has_level(rl->desc.levels, level)) continue;
            StoreCheckLevel lv;
            lv.layer = layer;
            lv.level = level;
            const std::vector<TileKey> targets = coverage_targets_at_level(*l2, level);
            lv.expected = targets.size();
            const auto it = rows.find({layer, level});
            const std::size_t have = it == rows.end() ? 0 : it->second.size();
            if (it != rows.end())
                for (const TileKey& t : targets)
                    if (it->second.count(t.packed()) != 0) ++lv.present;
            lv.extra = have > lv.present ? have - lv.present : 0;
            report.levels.push_back(lv);
        }
    }
    return report;
}

} // namespace g2m
