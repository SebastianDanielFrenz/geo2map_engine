// g2m/import/osm_index.h - the on-disk, tile-addressable index of one OSM extract file (docs/formats/osm_index.md,
// docs/pipeline/acquisition.md "OSM index"; ROADS ruling 2026-11-25).
//
//  Stage 1  build_osm_index(): one streaming pass over the PBF into sorted fixed-record files in a directory; memory is
//           bounded by OsmIndexOptions (decode buffers + spill buffers + one sorted partition + the node cache), never by
//           the extract size. Deterministic: the files are the same bytes for any chunk sizes.
//  Stage 2  OsmIndexReader: random access to that directory (node by id, the nodes of a cell, ...).
//
// The index is DERIVED data (a pure function of the PBF bytes and the format version); it can be deleted and rebuilt.
#pragma once

#include "g2m/core/result.h"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace g2m::import {

inline constexpr const char* kOsmIndexFormat = "g2m.osm_index/1";
inline constexpr std::int32_t kOsmCellE7 = 100000;   // the cell grid: 0.01 degree

// One node of nodes_by_id.tbl / nodes_by_cell.tbl (16 bytes, little endian on disk).
struct OsmIndexNode {
    std::int64_t id = 0;
    std::int32_t lat_e7 = 0;
    std::int32_t lon_e7 = 0;
    friend bool operator==(const OsmIndexNode&, const OsmIndexNode&) = default;
};

// The cell of a position: (floor(lat_e7 / 100000) + 9000) << 16 | (floor(lon_e7 / 100000) + 18000).
std::uint32_t osm_index_cell(std::int32_t lat_e7, std::int32_t lon_e7);

struct OsmIndexOptions {
    std::uint64_t spill_buffer_bytes = 256ull << 20;   // partition spill buffers, all partitions together
    std::uint64_t node_cache_bytes = 256ull << 20;     // node page cache (way pass)
    std::uint64_t sort_chunk_bytes = 512ull << 20;     // one partition sorted in memory at a time
    // Called now and then with the stage ("nodes", "sorting nodes", ...) and how many entities / records were done.
    std::function<void(const std::string& stage, std::uint64_t done)> progress;
};

struct OsmIndexCounts {
    std::uint64_t nodes = 0;
    std::uint64_t tagged_nodes = 0;
    std::uint64_t ways = 0;
    std::uint64_t ways_incomplete = 0;   // ways with a node ref the PBF does not contain: dropped (never in a tile)
    std::uint64_t long_ways = 0;         // ways with a segment longer than kOsmLongSegmentCells: always candidates
    std::uint64_t relations = 0;
};

inline constexpr std::int64_t kOsmLongSegmentCells = 64;   // a segment spanning more cells than this makes its way a "long way"

// The cells a way's polyline passes through (segments sampled every quarter cell in exact integer arithmetic, both
// end cells always included), ascending and distinct. `long_way` is set when a segment spans more than
// kOsmLongSegmentCells cells in latitude or longitude (the way is then also listed in long_ways.tbl). A way of one
// node lists that node's cell. Exposed for tests.
void osm_index_way_cells(std::span<const OsmIndexNode> points, std::vector<std::uint32_t>& cells, bool& long_way);

// A way / relation as stored (tags are key/value pairs in file order).
using OsmIndexTags = std::vector<std::pair<std::string, std::string>>;
struct OsmIndexWay {
    std::int64_t id = 0;
    std::vector<std::int64_t> refs;
    OsmIndexTags tags;
};
enum class OsmIndexMemberType : std::uint8_t { Node = 0, Way = 1, Relation = 2 };
struct OsmIndexMember {
    OsmIndexMemberType type = OsmIndexMemberType::Node;
    std::int64_t ref = 0;
    std::string role;
};
struct OsmIndexRelation {
    std::int64_t id = 0;
    std::vector<OsmIndexMember> members;
    OsmIndexTags tags;
};

// Builds the index of `pbf` into `dir` (which must not exist or must be an unfinished build: it is replaced). The
// directory appears complete: files are written under `<dir>.building` and renamed after index.json is written.
// Errors: Malformed ("PBF not sorted") when the nodes are not strictly increasing by id, Io, LimitExceeded when one
// latitude band alone does not fit sort_chunk_bytes.
Result<OsmIndexCounts> build_osm_index(const std::string& pbf, const std::filesystem::path& dir, const OsmIndexOptions& options = {});

// An opened (validated) index directory; shareable between threads (everything in it is immutable). Readers do the I/O.
class OsmIndex {
public:
    // Checks index.json (format, file list, byte sizes) and every file header. `verify_hashes` also re-hashes the files.
    static Result<std::shared_ptr<const OsmIndex>> open(const std::filesystem::path& dir, bool verify_hashes = false);

    const std::filesystem::path& dir() const { return dir_; }
    const OsmIndexCounts& counts() const { return counts_; }
    const std::string& pbf_sha256() const { return pbf_sha256_; }
    // cells.dir (in memory: one entry per non-empty cell).
    struct CellEntry {
        std::uint32_t cell = 0;
        std::uint32_t count = 0;
        std::uint64_t first = 0;
    };
    const std::vector<CellEntry>& cells() const { return cells_; }               // cells.dir: cells with nodes
    const std::vector<CellEntry>& way_cells() const { return way_cells_; }      // way_cells.dir: cells with ways
    std::uint64_t total_bytes() const { return total_bytes_; }

    static constexpr std::uint64_t kPageRecords = 1024;

private:
    friend class OsmIndexReader;
    std::filesystem::path dir_;
    OsmIndexCounts counts_;
    std::string pbf_sha256_;
    // The sparse directories of the id-sorted 16-byte-record tables: the key of the first record of every page.
    struct TableMeta {
        std::uint64_t count = 0;
        std::vector<std::int64_t> firsts;
    };
    enum Table { NodesById = 0, TaggedDir, WaysDir, RelsDir, RelMembers, kTables };
    TableMeta tables_[kTables];
    std::vector<CellEntry> cells_;
    std::vector<CellEntry> way_cells_;
    std::uint64_t total_bytes_ = 0;
};

// Random access to one index; NOT thread safe (own file handles and cache): one per worker.
class OsmIndexReader {
public:
    OsmIndexReader(std::shared_ptr<const OsmIndex> index, std::uint64_t node_cache_bytes);
    ~OsmIndexReader();
    OsmIndexReader(const OsmIndexReader&) = delete;
    OsmIndexReader& operator=(const OsmIndexReader&) = delete;

    Result<std::optional<OsmIndexNode>> find_node(std::int64_t id);
    // Appends the nodes of `cell` (ascending id); a cell without nodes appends nothing.
    Result<void> nodes_in_cell(std::uint32_t cell, std::vector<OsmIndexNode>& out);
    // Tags of a tagged node (key/value pairs); empty when the node has none.
    Result<OsmIndexTags> node_tags(std::int64_t id);

    // Ways. A way is addressed by the byte offset of its record in ways.dat (the way_by_cell / long_ways entries).
    Result<OsmIndexWay> way_at(std::uint64_t offset);
    Result<std::optional<std::uint64_t>> way_offset(std::int64_t id);
    // Appends the offsets of the ways listed in `cell` (ascending) / of every long way.
    Result<void> way_offsets_in_cell(std::uint32_t cell, std::vector<std::uint64_t>& out);
    Result<void> long_way_offsets(std::vector<std::uint64_t>& out);

    // Relations.
    Result<std::optional<OsmIndexRelation>> find_relation(std::int64_t id);
    // Appends the ids (ascending) of the relations that have (type, ref) as a member.
    Result<void> relations_with_member(OsmIndexMemberType type, std::int64_t ref, std::vector<std::int64_t>& out);

    std::uint64_t cache_hits() const;
    std::uint64_t cache_misses() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m::import
