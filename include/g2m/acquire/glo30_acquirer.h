// g2m/acquire/glo30_acquirer.h - the Copernicus DEM GLO-30 fallback acquirer (docs/pipeline/acquisition.md, increment 8b).
//
// A level-2 key of the raw layer g2m.src.elev.glo30 is built on demand from byte ranges of the public AWS COGs
// (https://copernicus-dem-30m.s3.amazonaws.com, no account):
//
//   key -> lon/lat box (+ margin) -> the 1 degree tiles it touches (up to four) -> range reads of each COG (header first,
//       then the 1024 x 1024 deflate blocks the key needs) -> origin blobs (the exact ranges) -> GeographicDem
//       -> 1 m cell-registered UTM tile -> src.elev body -> raw tile pinned in the source store.
//
// It is a FALLBACK: it acquires a key only where Mapterhorn's ledger row is a tombstone (or Mapterhorn is frozen), and a
// tile is built from GLO-30 alone, never mixed with Mapterhorn samples. Its ledger row records which source served and
// the resolution difference (native cell size against the 1 m lattice). Everything that leaves the machine goes through
// the IFetcher given at construction. Every range read carries If-Match with the pinned ETag of that COG; "remote
// changed" freezes the source like Mapterhorn's.
#pragma once

#include "g2m/acquire/mapterhorn.h"   // AcquireOutcome, LonLatBox, key_lonlat_box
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

struct Glo30Config {
    AcquisitionLimits limits;
    AcquisitionSource source;          // id "glo30", kind cog_dem, fallback_for "mapterhorn"
    std::string scope;                 // source-store scope the raw tiles go into
    std::string layer;                 // "g2m.src.elev.glo30"
    std::uint32_t layer_version = 1;
    // The pins this world started with, by tile name ("glo30:<name>" pin source ids): a COG whose identity differs
    // freezes the source.
    std::map<std::string, SourcePin> expected_pins;
    double sampling_margin_m = 40.0;   // box margin so bilinear sampling at the key's edge has all four posts (1 post ~ 20-31 m)
    std::uint64_t read_align_bytes = 65536;   // every range read starts and ends on this grid (and the first read is this long)
};

// The COG object name of the 1 degree tile whose south-west post is (lat_deg, lon_deg), e.g.
// "Copernicus_DSM_COG_10_N50_00_E008_00_DEM".
std::string glo30_tile_name(int lat_deg, int lon_deg);

class Glo30Acquirer {
public:
    static Result<std::unique_ptr<Glo30Acquirer>> create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                         Glo30Config config, std::int64_t now);
    ~Glo30Acquirer();

    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now);

    bool frozen() const;
    const std::string& frozen_reason() const;
    AcquireStats stats() const;
    struct Status {
        bool busy = false;
        std::uint64_t bytes_done = 0;
    };
    Status status() const;

private:
    struct Impl;
    explicit Glo30Acquirer(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m
