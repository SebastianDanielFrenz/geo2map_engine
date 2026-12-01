// g2m/import/carry.h - carrying unchanged derived rows across a release id change, and checking a derived store
// for completeness (g2m_tiler `carry` / `check-store`; docs/pipeline/terrain.md "Carrying rows across a release
// id change").
//
// A release id covers every layer's version and config hash, the classifier tables and the source snapshot, so
// any change to ONE layer (or an opt-in layer that is switched on) moves EVERY derived row to a new scope even
// though most bodies would be re-derived byte for byte. carry_layers() re-scopes the rows that provably would be:
// for each row of an older scope it recomputes what the layer's deriver would resolve as inputs under the target
// release and carries the row only when all of these hold - never "probably":
//   1. the layer is on the carry-eligible list (carry.cpp: layers that read only raw source layers or other
//      carried layers, with a single discovery stage and no additional inputs; the roads layers are not on it);
//   2. the layer's version and config hash in the OLD manifest equal the target release's;
//   3. the row's header layer_version equals that version and its rid is the old release id;
//   4. the target release's coverage of the layer covers the tile;
//   5. the sorted input body hashes the target would resolve (raw layers: the source store at the source scope;
//      derived layers: the target scope, counting rows planned in this very call) equal header.inputs exactly.
//      An input that is inside coverage but not present in the target scope is "unknown", not "absent": skip.
// A carried row keeps its body (the same content-addressed row, reference count + 1) and gets its header
// re-encoded with the new rid; everything else in the header is untouched. All rows of a call go in one SQLite
// transaction. dry_run plans and reports without writing.
//
// The OLD config hashes come from the old release's manifest (write_release_manifest_file, kept as
// <derived dir>/releases/<rid hex>.json by bake and TerrainService since this change); a store written before
// that has none, and then nothing can be verified - the caller supplies a manifest or nothing is carried.
#pragma once

#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/release.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace g2m {
class TileStore;
}

namespace g2m::import {

struct CarryOptions {
    // The bake layer list that defines the TARGET release (the same value as `g2m_tiler bake --layers`); its
    // opt-in flags decide the target release id.
    std::vector<std::string> release_layers;
    bool lane_surfaces = true;
    // Layers to carry, in any order (they are processed in dependency order). Default: both eligible layers.
    std::vector<std::string> carry_layers = {"g2m.elev.base", "g2m.terrain.height"};
    bool dry_run = false;
};

struct CarryLayerReport {
    std::string layer;
    std::uint64_t rows_old = 0;      // rows the layer has under the old scope
    std::uint64_t carried = 0;       // rows carried (dry run: rows that would be)
    std::uint64_t already_there = 0; // rows the target scope already holds with the same body
    // Non-empty: the whole layer was skipped (nothing was examined row by row), e.g. "config hash differs".
    std::string layer_skipped;
    // Per-row skip reasons -> rows (stable strings, see carry.cpp).
    std::map<std::string, std::uint64_t> skipped;
};

struct CarryReport {
    std::string old_rid_hex;
    std::string new_rid_hex;
    bool dry_run = false;
    std::vector<CarryLayerReport> layers;
    // The transaction's own counts (a row can only be skipped here when another writer changed the store between
    // planning and applying).
    std::uint64_t applied = 0;
    std::uint64_t apply_skipped = 0;
    // Things that did not stop the carry but matter: e.g. the target manifest file could not be written, which makes
    // the next carry from the new scope impossible. g2m_tiler prints them and exits non-zero with --strict.
    std::vector<std::string> warnings;
};

Result<CarryReport> carry_layers(TileStore& sources, TileStore& derived, const std::string& source_scope,
                                 const ReleaseManifest& old_manifest, const CarryOptions& options);

struct StoreCheckLevel {
    std::string layer;
    int level = 0;
    std::uint64_t expected = 0; // tiles of the release's coverage at this level
    std::uint64_t present = 0;  // rows under the release's scope at this level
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

// Rows present per (layer, level) of `manifest`'s scope in `derived` against what its coverage lists - a client
// calls this at start so a half-baked store is reported instead of silently derived into. Layers named in
// `layers` must be in the manifest and have a non-global coverage; levels are limited to [min_level, max_level]
// and to the layer's own levels. Reads the index only (no bodies).
Result<StoreCheckReport> check_store(TileStore& derived, const ReleaseManifest& manifest,
                                     const std::vector<std::string>& layers, int min_level, int max_level);

} // namespace g2m::import
