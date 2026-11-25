// g2m/acquire/mapterhorn.h - the Mapterhorn acquirer (docs/pipeline/acquisition.md, increment 4): a level-2 key of the
// raw layer g2m.src.elev.mapterhorn is built on demand from byte ranges of a pinned PMTiles archive.
//
//   key -> lon/lat box (+ sampling margin) -> archive (smallest regional one covering it, else the planet file)
//       -> Web Mercator tiles at min(limits zoom cap, archive max zoom) -> PMTiles ids -> merged range reads
//       -> origin blobs (the stored WebP bytes) -> WebP decode -> TerrariumDem -> 1 m cell-registered UTM tile
//       -> src.elev body -> raw tile pinned in the source store.
//
// Everything that leaves the machine goes through the IFetcher given at construction (tests use a double; no network in
// any test). Every range read carries If-Match with the pinned ETag; "remote changed" (412, 200 to a range request,
// ETag or size differing) freezes the source: no further key is acquired from it, acquired tiles stay (plan 5.5).
#pragma once

#include "g2m/acquire/pmtiles.h"
#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/server/acquisition_config.h"
#include "g2m/server/acquisition_store.h"
#include "g2m/server/fetcher.h"
#include "g2m/server/tile_store.h"

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace g2m {

// One entry of Mapterhorn's download_urls.json.
struct MapterhornArchive {
    std::string name;
    std::string url;
    std::string md5sum;
    std::uint64_t size = 0;
    double min_lon = 0, min_lat = 0, max_lon = 0, max_lat = 0;
    int min_zoom = 0, max_zoom = 0;
    friend bool operator==(const MapterhornArchive&, const MapterhornArchive&) = default;
};

struct MapterhornIndex {
    std::string version;
    std::vector<MapterhornArchive> archives;   // in file order
};

Result<MapterhornIndex> parse_mapterhorn_index(std::span<const std::uint8_t> json_bytes);

// The archive for a lon/lat box and a zoom cap: among archives that contain the box and have min_zoom <= cap, the one
// with the deepest usable zoom min(cap, max_zoom), ties broken by smaller file size then name. nullptr if none.
const MapterhornArchive* choose_mapterhorn_archive(const MapterhornIndex& index, double min_lon, double min_lat,
                                                   double max_lon, double max_lat, int zoom_cap);

// The lon/lat box of a level-2 key grown by `margin_m` on every side (corners and edge midpoints are projected).
struct LonLatBox { double min_lon, min_lat, max_lon, max_lat; };
Result<LonLatBox> key_lonlat_box(const TileKey& key, double margin_m);

struct MapterhornConfig {
    AcquisitionLimits limits;
    AcquisitionSource source;        // id "mapterhorn", kind pmtiles
    std::string scope;               // source-store scope the raw tiles go into
    std::string layer;               // "g2m.src.elev.mapterhorn"
    std::uint32_t layer_version = 1;
    // The pins this world started with, by archive name (from AcquisitionStore::world_pins, pin source ids are
    // "mapterhorn:<archive name>"): an archive whose identity differs, or whose ETag/size differ, freezes the source.
    std::map<std::string, SourcePin> expected_pins;
    double sampling_margin_m = 8.0;  // box margin so bilinear sampling at the key's edge has all four pixels
};

enum class AcquireOutcome : std::uint8_t {
    Imported = 0,        // acquired now
    AlreadyPresent = 1,  // the ledger already has this key
    NoData = 2,          // definitive: the archive has no tile there (tombstone written)
    Frozen = 3,          // the source is frozen (remote changed): nothing acquired
};

struct AcquireStats {
    std::uint64_t requests = 0;      // HTTP requests made by this acquirer (index, attribution and range reads)
    std::uint64_t bytes = 0;         // response body bytes
};

class MapterhornAcquirer {
public:
    // Fetches and stores download_urls.json and attribution.json as origin blobs (two requests).
    static Result<std::unique_ptr<MapterhornAcquirer>> create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                              MapterhornConfig config, std::int64_t now);
    ~MapterhornAcquirer();

    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now);

    bool frozen() const;
    const std::string& frozen_reason() const;
    AcquireStats stats() const;
    // What acquire() is doing now, readable from any thread: `busy` while a key is read, and the tile ranges of that
    // key (total known from the archive's directories before the first tile byte moves).
    struct Status {
        bool busy = false;
        std::uint64_t bytes_done = 0, bytes_total = 0;
    };
    Status status() const;
    // The pin of the archive used by the last acquire() (empty before the first).
    const std::vector<SourcePin>& pins() const;

private:
    struct Impl;
    explicit MapterhornAcquirer(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m
