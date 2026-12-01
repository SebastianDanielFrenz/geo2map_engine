// g2m/server/store_check.h - is a derived store fully baked for a release? (g2m_tiler `check-store`, and
// TerrainService::check_release_complete for a game's start check; docs/pipeline/terrain.md "Pre-bake rule").
//
// For each (layer, level) of the release's coverage the check lists the tiles the coverage names and asks the store's
// index whether a row exists under the release's scope: `present` counts expected tiles that HAVE a row (not just
// rows - a stray row elsewhere cannot hide a hole), `extra` counts rows of that (layer, level) that the coverage does
// not name. One pass over the scope's index; the bodies are never read.
#pragma once

#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/release.h"

#include <cstdint>
#include <string>
#include <vector>

namespace g2m {

class TileStore;

struct StoreCheckLevel {
    std::string layer;
    int level = 0;
    std::uint64_t expected = 0; // tiles of the release's coverage at this level
    std::uint64_t present = 0;  // of those, the tiles that have a row under the release's scope
    std::uint64_t extra = 0;    // rows at this (layer, level) that the coverage does not name
    std::uint64_t missing() const { return expected > present ? expected - present : 0; }
};

struct StoreCheckReport {
    std::string rid_hex;
    std::vector<StoreCheckLevel> levels;
    bool complete() const {
        for (const StoreCheckLevel& l : levels)
            if (l.missing() != 0) return false;
        return true;
    }
};

// Layers named in `layers` must be in the manifest and have a non-global coverage; levels are limited to
// [min_level, max_level] and to the layer's own levels.
Result<StoreCheckReport> check_release_store(TileStore& derived, const ReleaseManifest& manifest,
                                             const std::vector<std::string>& layers, int min_level, int max_level);

// Every level-2 (1024 m) tile a Coverage lists, in no particular order; a global coverage is an error.
Result<std::vector<TileKey>> coverage_level2_tiles(const Coverage& cov);
// Every level-`level` tile touched by `l2_tiles`: descendants below level 2, the tiles themselves at 2, the distinct
// ancestors above - exactly the set Server::tile() answers Ok for at `level`.
std::vector<TileKey> coverage_targets_at_level(const std::vector<TileKey>& l2_tiles, int level);

} // namespace g2m
