// g2m/import/osm_index_tiles.h - stage 2 of the OSM index (docs/formats/osm_index.md "Stage 2"): one g2m.src.osm tile
// built from one or several opened index directories, without ever holding the extract in memory.
//
// A tile is a pure function of (the index/indices' pinned PBF bytes, tile key, halo): S_tile is the subset of the
// extract(s) the S_region contract (import/osm.h) names for that one tile - the nodes inside the dilated box, the ways
// touching it with all their refs, the relations reaching any of them transitively - and clip_osm(S_tile, key) is then
// byte-identical to clip_osm(S_full, key). Build order, worker count and which other tiles exist cannot matter.
//
// Several indices (extracts of nominally one planet) merge exactly like merge_osm_data: nodes and ways of the earlier
// extract win; of a relation present in several, the longer member list wins, a tie the earlier one.
#pragma once

#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/import/osm.h"
#include "g2m/import/osm_index.h"
#include "g2m/import/sink.h"
#include "g2m/layer/osm_clip.h"

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

namespace g2m::import {

struct OsmIndexTileStats {
    std::uint64_t cells_read = 0;
    std::uint64_t nodes_in = 0;       // nodes inside the dilated box
    std::uint64_t ways_candidates = 0;
    std::uint64_t ways_in = 0;        // ways touching the box
    std::uint64_t relations_in = 0;
};

// S_tile for `key`. `readers` are in priority order (earlier wins); they must all index extracts of the same planet.
Result<osm::OsmData> osm_index_tile_set(std::span<OsmIndexReader* const> readers, const TileKey& key, std::uint32_t halo_m = kDefaultOsmHaloM,
                                         OsmIndexTileStats* stats = nullptr);

// clip_osm(S_tile, key): the tile exactly as the whole-extract path produces it.
Result<OsmTile> osm_index_clip(std::span<OsmIndexReader* const> readers, const TileKey& key, std::uint32_t halo_m = kDefaultOsmHaloM,
                                OsmIndexTileStats* stats = nullptr);

struct OsmIndexImportOptions {
    unsigned jobs = 0;                              // 0 = hardware concurrency
    std::uint64_t node_cache_bytes = 256ull << 20;  // TOTAL, split over the `jobs` reader sets and the indexes
};

// Builds the tiles of `keys` (in this order) and puts every non-empty one into `sink` as layer g2m.src.osm; a key whose
// clip is empty is counted in tiles_empty and not written (the caller records its tombstone). The sink sees the same
// calls whatever `jobs` is.
Result<OsmImportReport> import_osm_from_index(std::span<const std::shared_ptr<const OsmIndex>> indices, std::span<const TileKey> keys,
                                               ITileSink& sink, const OsmIndexImportOptions& options = {});

} // namespace g2m::import
