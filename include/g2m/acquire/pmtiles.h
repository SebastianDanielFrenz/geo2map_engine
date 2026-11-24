// g2m/acquire/pmtiles.h - a PMTiles v3 reader over byte ranges (docs/pipeline/acquisition.md, increment 3).
//
// The C++ counterpart of tools/extract_mapterhorn_pmtiles.py (the reference it is cross-checked against): the same
// header, directory, varint and Hilbert-id rules, the same safety limits (now data: PmtilesLimits in
// g2m/server/acquisition_config.h). It reads only what a request needs: one read for header + root directory (+
// metadata), one range per leaf directory not yet cached, one range per merged group of wanted tiles.
//
// Identity: identity_sha256() = SHA-256 over the 127 header bytes, the root directory bytes and the metadata bytes
// exactly as stored (compressed). They change whenever the archive is rebuilt, and they are tiny, so a pin can be
// computed from the first reads alone (plan 5.3).
//
// Thread safety: locate()/read_tiles() may be called concurrently; the decoded-directory cache is behind a mutex.
// Errors are values. A source that reports the remote file changed (IRangeSource) surfaces as the source's own error.
#pragma once

#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/server/acquisition_config.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace g2m {

// Random-access read of one remote (or local) file. read() returns bytes [offset, offset + length), fewer only when
// the file ends inside the range, empty when offset is at or past the end.
class IRangeSource {
public:
    virtual ~IRangeSource() = default;
    virtual Result<std::vector<std::uint8_t>> read(std::uint64_t offset, std::uint64_t length) = 0;
    // The file size once known (after the first read), else -1.
    virtual std::int64_t total_size() const = 0;
};

struct PmtilesHeader {
    std::uint64_t root_offset = 0, root_length = 0;
    std::uint64_t metadata_offset = 0, metadata_length = 0;
    std::uint64_t leaf_offset = 0, leaf_length = 0;
    std::uint64_t tile_offset = 0, tile_length = 0;
    std::uint64_t addressed_tiles = 0, tile_entries = 0, tile_contents = 0;
    bool clustered = false;
    std::uint8_t internal_compression = 0;   // 1 none, 2 gzip
    std::uint8_t tile_compression = 0;       // 1 none, 2 gzip
    std::uint8_t tile_type = 0;              // 4 = WebP
    std::uint8_t min_zoom = 0, max_zoom = 0;
    friend bool operator==(const PmtilesHeader&, const PmtilesHeader&) = default;
};

struct PmtilesEntry {
    std::uint64_t tile_id = 0;
    std::uint64_t offset = 0;      // into the tile section, or into the leaf section when run_length == 0
    std::uint64_t length = 0;
    std::uint64_t run_length = 0;  // 0: this entry points at a leaf directory
    friend bool operator==(const PmtilesEntry&, const PmtilesEntry&) = default;
};

// Where one tile's bytes are, as absolute file offsets.
struct PmtilesTileRef {
    std::uint64_t file_offset = 0;
    std::uint64_t length = 0;      // stored (possibly gzip) length
    friend bool operator==(const PmtilesTileRef&, const PmtilesTileRef&) = default;
};

// Hilbert tile ids (PMTiles v3 spec); z in 0..31.
Result<std::uint64_t> pmtiles_zxy_to_tile_id(unsigned z, std::uint32_t x, std::uint32_t y);
struct Zxy { unsigned z = 0; std::uint32_t x = 0, y = 0; };
Result<Zxy> pmtiles_tile_id_to_zxy(std::uint64_t tile_id);

// A directory as stored: varint count, delta ids, run lengths, lengths, offsets ("0" = contiguous). `max_entries`
// bounds the count. Rejects everything the Python reference rejects (non-canonical varints, unsorted ids, zero
// lengths, overlapping runs, trailing bytes).
Result<std::vector<PmtilesEntry>> decode_pmtiles_directory(std::span<const std::uint8_t> raw, std::uint64_t max_entries);

struct ReadPlanParams {
    std::int64_t range_merge_gap_bytes = 65536;   // ranges closer than this are fetched as one
    std::int64_t max_range_bytes = 16 << 20;      // one range request is never larger
    // Called with (0, total) once the ranges are planned (their lengths are known from the directories, before any
    // tile byte is fetched) and with (done, total) after every range read; total counts the planned range bytes.
    std::function<void(std::uint64_t done, std::uint64_t total)> on_progress;
};

struct PmtilesReadStats {
    std::uint64_t directory_reads = 0;            // leaf directory range reads (cache misses)
    std::uint64_t directory_cache_hits = 0;
    std::uint64_t tile_range_reads = 0;
    std::uint64_t tile_range_bytes = 0;
};

class PmtilesReader {
public:
    // Reads header, root directory and metadata (one or two reads) and validates them.
    static Result<std::unique_ptr<PmtilesReader>> open(IRangeSource& source, const PmtilesLimits& limits,
                                                       std::uint64_t directory_cache_bytes);
    ~PmtilesReader();

    const PmtilesHeader& header() const;
    const std::string& metadata_json() const;            // decompressed
    const Sha256::Digest& identity_sha256() const;
    const std::vector<PmtilesEntry>& root_entries() const;

    // nullopt: the archive has no tile for this id (a definitive "no data here" for this pin).
    Result<std::optional<PmtilesTileRef>> locate(std::uint64_t tile_id);
    // A leaf directory by its entry (cached); test and cross-check use.
    Result<std::vector<PmtilesEntry>> leaf_entries(std::uint64_t offset, std::uint64_t length);

    // Decompressed tile bytes per id, nullopt where the archive has none. Wanted tiles are sorted by file offset and
    // merged into as few ranges as the plan parameters allow; identical tiles (runs) are read once.
    Result<std::vector<std::optional<std::vector<std::uint8_t>>>> read_tiles(std::span<const std::uint64_t> tile_ids,
                                                                              const ReadPlanParams& plan);

    PmtilesReadStats stats() const;

private:
    struct Impl;
    explicit PmtilesReader(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

// gzip (RFC 1952) inflate with an output cap; the stream must end exactly at the input's end.
Result<std::vector<std::uint8_t>> gunzip_bounded(std::span<const std::uint8_t> data, std::uint64_t max_output);

} // namespace g2m
