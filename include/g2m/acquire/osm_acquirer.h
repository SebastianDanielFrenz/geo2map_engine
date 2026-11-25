// g2m/acquire/osm_acquirer.h - the OSM acquirer (docs/pipeline/acquisition.md, increment 7): a level-2 key of the raw
// layer g2m.src.osm is built on demand from one Geofabrik regional extract (or two, at an extract border).
//
//   key -> halo box (key + halo_m) -> extract(s): the smallest extract whose polygon contains the halo box; at a border
//       the smallest extracts that together cover it -> dated file `<name>-<epoch>.osm.pbf` (never `-latest`), chunked
//       range downloads with If-Match, size and published .md5 checked, SHA-256 pinned -> origin store (a file, never
//       held in memory) -> stage 1: a derived on-disk index of the file (g2m/import/osm_index.h, built once per file,
//       memory bounded whatever the file size) -> stage 2: the key and its ring (halo_m / tile size tiles around it that
//       the same extract set serves) are built from the index -> raw tiles pinned in the source store, one ledger row per
//       built tile (data, or a tombstone for an empty tile). A tile that was never requested has no row.
//
// One epoch for the whole world (plan 7.2): every extract is the same dated snapshot (the latest 1 January, or an
// explicit epoch). A dated file that disappears or changes is "remote changed" and freezes the source (plan 5.5).
//
// Everything that leaves the machine goes through the IFetcher given at construction (tests use a double; no network
// in any test). acquire() calls are serialised (one download at a time); status() may be read from any thread while
// acquire() runs (the progress line of the client, plan 7.3).
#pragma once

#include "g2m/acquire/mapterhorn.h"   // AcquireOutcome
#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/server/acquisition_config.h"
#include "g2m/server/acquisition_store.h"
#include "g2m/server/fetcher.h"
#include "g2m/server/tile_store.h"

#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {

// One entry of Geofabrik's index-v1.json: its id, the "-latest" PBF URL and the outer rings of its polygon (lon, lat).
// Holes (a polygon's later rings) are kept: a key inside a hole is not served by that extract.
struct OsmExtract {
    std::string id;                    // e.g. "hessen"
    std::string name;
    std::string pbf_url;               // ".../hessen-latest.osm.pbf"
    std::vector<std::vector<std::pair<double, double>>> rings;   // (lon, lat) per outer ring
    std::vector<std::vector<std::pair<double, double>>> holes;   // (lon, lat) per hole (a polygon's later rings)
    double min_lon = 0, min_lat = 0, max_lon = 0, max_lat = 0;
    double area_deg2 = 0;              // outer rings' areas minus the holes', degrees^2 (a size order, nothing more)
};

// Entries without a pbf URL or a polygon are skipped; ascending id.
Result<std::vector<OsmExtract>> parse_geofabrik_index(std::span<const std::uint8_t> json_bytes);

// "<...>/hessen-latest.osm.pbf" + "260101" -> "<...>/hessen-260101.osm.pbf". Empty if the URL has no "-latest.osm.pbf".
std::string dated_pbf_url(const OsmExtract& extract, std::string_view epoch);
// The "epoch_rule" latest_january_first for a unix time: "YY0101" of its UTC year.
std::string osm_epoch_for(std::int64_t unix_seconds);

struct OsmAcquirerConfig {
    AcquisitionLimits limits;
    AcquisitionSource source;          // id "osm", kind osm_extract (halo_m, index_url, raw_layer)
    std::string scope;                 // source-store scope the raw tiles go into
    std::string layer;                 // "g2m.src.osm"
    std::uint32_t layer_version = 1;
    std::string epoch;                 // "YYMMDD"; empty = osm_epoch_for(now at create)
    std::filesystem::path work_dir;    // where a download lives until it is moved into the origin store
    unsigned import_jobs = 1;          // tile-build worker threads (the output does not depend on it)
    // The pins this world started with, by extract id (pin source ids are "osm:<extract id>"): a file whose SHA-256
    // differs freezes the source.
    std::map<std::string, SourcePin> expected_pins;
};

// What the client's progress line shows (plan 7.3): "Downloading map data for <extract>: bytes_done of bytes_total",
// then "Indexing <extract>: <detail>" (detail = nodes | sorting nodes | ways | sorting ways | relations | sorting
// relations), then (Ready) "Building roads: tiles_done of tiles_total" for the requested key and its ring.
struct OsmStatus {
    enum class Phase : std::uint8_t { Idle = 0, Downloading = 1, Indexing = 2, Frozen = 3, Failed = 4, Ready = 5 };
    Phase phase = Phase::Idle;
    std::string extract_id;
    std::string detail;                // Indexing: the stage
    std::uint64_t bytes_done = 0, bytes_total = 0;
    std::uint64_t tiles_done = 0, tiles_total = 0;
    std::string message;               // Frozen: the reason; after a failure: the last error
};

class OsmAcquirer {
public:
    // Fetches and stores index-v1.json as an origin blob (one request). A source frozen earlier starts frozen.
    static Result<std::unique_ptr<OsmAcquirer>> create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                       OsmAcquirerConfig config, std::int64_t now);
    ~OsmAcquirer();

    // Builds the key and its ring (every tile within ceil(halo_m / tile size) tiles that the same extract set serves and
    // that has no ledger row yet), downloading and indexing the extract(s) first when needed. Tombstone (NoData): no
    // extract covers the key's halo anywhere, or the extract has no OSM data there. An index over the disk budget
    // (index_disk_budget_bytes) deletes the least recently used other index; one alone over it fails (LimitExceeded)
    // and leaves no partial index.
    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now);

    // A world was opened / an interest point set at `key`: with limits osm.background_build = 1 the extract set of the key
    // is downloaded and indexed on a background thread (stage 1 only: no ledger row, no tile). The job takes one step
    // (a download, an index build) at a time and yields to a waiting acquire() before each step; a step in progress is
    // not cancelled. Status: phase Indexing with detail "background: <stage>". Without the limit: a no-op. A newer call
    // replaces a pending (not yet started) one.
    void set_interest_point(const TileKey& key, std::int64_t now);
    // Blocks until the background job has nothing pending or running (tests, orderly shutdown).
    void wait_background();

    // The extract ids acquire() would use for `key`, smallest first; empty if none covers it. No request.
    std::vector<std::string> extracts_for(const TileKey& key) const;

    bool frozen() const;
    const std::string& frozen_reason() const;
    OsmStatus status() const;
    AcquireStats stats() const;
    const std::string& epoch() const;

private:
    struct Impl;
    explicit OsmAcquirer(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m
