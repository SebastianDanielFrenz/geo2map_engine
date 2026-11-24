// src/import/osm_index.cpp - see g2m/import/osm_index.h and docs/formats/osm_index.md.
//
// Layout of this file: small binary file helpers; the external (partition) sort; stage 1 (build_osm_index); the opened
// index (OsmIndex) and its reader (OsmIndexReader). No exceptions are thrown across the API: errors are Results.
#include "g2m/import/osm_index.h"

#include "g2m/core/hash.h"
#include "g2m/decode/osm/pbf_reader.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstring>
#include <list>
#include <map>
#include <unordered_map>

namespace g2m::import {
namespace {

namespace fs = std::filesystem;
using namespace g2m::decode::osm;

static_assert(std::endian::native == std::endian::little, "the index files are little endian and written by memcpy");
static_assert(sizeof(OsmIndexNode) == 16);

constexpr std::uint64_t kHeaderBytes = 32;
constexpr std::uint32_t kVersion = 1;
constexpr std::uint32_t kBands = 18001;   // lat cells 0..18000

constexpr char kMagicNodesById[8] = {'G', '2', 'M', 'N', 'I', 'D', '0', '1'};
constexpr char kMagicNodesByCell[8] = {'G', '2', 'M', 'N', 'C', 'L', '0', '1'};
constexpr char kMagicCells[8] = {'G', '2', 'M', 'C', 'D', 'R', '0', '1'};
constexpr char kMagicTagDir[8] = {'G', '2', 'M', 'T', 'N', 'D', '0', '1'};
constexpr char kMagicTagDat[8] = {'G', '2', 'M', 'T', 'N', 'T', '0', '1'};

constexpr const char* kNodesById = "nodes_by_id.tbl";
constexpr const char* kNodesByCell = "nodes_by_cell.tbl";
constexpr const char* kCellsDir = "cells.dir";
constexpr const char* kTagDir = "tagged_nodes.dir";
constexpr const char* kTagDat = "tagged_nodes.dat";

std::int64_t floor_div(std::int64_t a, std::int64_t b) {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

Error io_error(const std::string& what, const fs::path& p) { return make_error(ErrorCode::Io, "osm index: " + what + ": " + p.string()); }

// ---- binary files -----------------------------------------------------------------------------------------------

int seek64(FILE* f, std::uint64_t off) {
#if defined(_WIN32)
    return _fseeki64(f, static_cast<long long>(off), SEEK_SET);
#else
    return fseeko(f, static_cast<off_t>(off), SEEK_SET);
#endif
}

FILE* open_file(const fs::path& p, bool write) {
#if defined(_WIN32)
    FILE* f = nullptr;
    if (_wfopen_s(&f, p.c_str(), write ? L"wb" : L"rb") != 0) return nullptr;
    return f;
#else
    return std::fopen(p.c_str(), write ? "wb" : "rb");
#endif
}

class OutFile {
public:
    OutFile() = default;
    OutFile(const OutFile&) = delete;
    OutFile& operator=(const OutFile&) = delete;
    ~OutFile() {
        if (f_ != nullptr) std::fclose(f_);
    }
    Result<void> open(const fs::path& p) {
        path_ = p;
        f_ = open_file(p, true);
        if (f_ == nullptr) return io_error("cannot create", p);
        std::setvbuf(f_, nullptr, _IOFBF, 1u << 20);
        return {};
    }
    Result<void> write(const void* data, std::size_t n) {
        if (n == 0) return {};
        if (std::fwrite(data, 1, n, f_) != n) return io_error("write failed", path_);
        pos_ += n;
        return {};
    }
    Result<void> patch(std::uint64_t off, const void* data, std::size_t n) {
        if (std::fflush(f_) != 0 || seek64(f_, off) != 0) return io_error("seek failed", path_);
        if (std::fwrite(data, 1, n, f_) != n) return io_error("patch failed", path_);
        if (std::fflush(f_) != 0 || seek64(f_, pos_) != 0) return io_error("seek failed", path_);
        return {};
    }
    std::uint64_t pos() const { return pos_; }
    Result<void> close() {
        if (f_ == nullptr) return {};
        const int rc = std::fclose(f_);
        f_ = nullptr;
        if (rc != 0) return io_error("close failed", path_);
        return {};
    }

private:
    FILE* f_ = nullptr;
    fs::path path_;
    std::uint64_t pos_ = 0;
};

class InFile {
public:
    InFile() = default;
    InFile(const InFile&) = delete;
    InFile& operator=(const InFile&) = delete;
    ~InFile() {
        if (f_ != nullptr) std::fclose(f_);
    }
    Result<void> open(const fs::path& p) {
        path_ = p;
        f_ = open_file(p, false);
        if (f_ == nullptr) return io_error("cannot open", p);
        return {};
    }
    bool is_open() const { return f_ != nullptr; }
    Result<void> read_at(std::uint64_t off, void* dst, std::size_t n) {
        if (n == 0) return {};
        if (seek64(f_, off) != 0) return io_error("seek failed", path_);
        if (std::fread(dst, 1, n, f_) != n) return make_error(ErrorCode::Truncated, "osm index: short read: " + path_.string());
        return {};
    }

private:
    FILE* f_ = nullptr;
    fs::path path_;
};

struct FileHeader {
    char magic[8];
    std::uint32_t version;
    std::uint32_t record_size;
    std::uint64_t count;
    std::uint8_t reserved[8];
};
static_assert(sizeof(FileHeader) == kHeaderBytes);

Result<void> write_header(OutFile& f, const char (&magic)[8], std::uint32_t record_size) {
    FileHeader h{};
    std::memcpy(h.magic, magic, 8);
    h.version = kVersion;
    h.record_size = record_size;
    return f.write(&h, sizeof h);
}

Result<void> finish_file(OutFile& f, std::uint64_t count) {
    if (auto r = f.patch(16, &count, sizeof count); !r) return r;
    return f.close();
}

Result<FileHeader> read_header(InFile& f, const char (&magic)[8], std::uint32_t record_size, const fs::path& p) {
    FileHeader h{};
    if (auto r = f.read_at(0, &h, sizeof h); !r) return r.error();
    if (std::memcmp(h.magic, magic, 8) != 0) return make_error(ErrorCode::BadMagic, "osm index: wrong magic: " + p.string());
    if (h.version != kVersion) return make_error(ErrorCode::Unsupported, "osm index: unsupported version: " + p.string());
    if (h.record_size != record_size) return make_error(ErrorCode::Malformed, "osm index: wrong record size: " + p.string());
    return h;
}

Result<std::string> sha256_file(const fs::path& p) {
    InFile in;
    if (auto r = in.open(p); !r) return r.error();
    std::error_code ec;
    const std::uint64_t size = fs::file_size(p, ec);
    if (ec) return io_error("cannot stat", p);
    Sha256 h;
    std::vector<std::uint8_t> buf(1u << 20);
    for (std::uint64_t off = 0; off < size;) {
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(buf.size(), size - off));
        if (auto r = in.read_at(off, buf.data(), n); !r) return r.error();
        h.update(buf.data(), n);
        off += n;
    }
    const auto d = h.finish();
    return to_hex(std::span<const std::uint8_t>(d.data(), d.size()));
}

// ---- external sort by cell --------------------------------------------------------------------------------------
//
// `in` holds `count` raw records of T starting at byte `in_offset`. Records are partitioned by latitude band (the high
// 16 bits of the cell, ranges chosen from an exact histogram so each partition fits `chunk_records`), each partition is
// sorted in memory and handed to `sink` in ascending order. Output order is the total order (cell, then `less`), so it
// does not depend on the chunk size. T must be trivially copyable.
template <class T, class CellFn, class LessFn, class Sink>
Result<void> external_sort(const fs::path& in, std::uint64_t in_offset, std::uint64_t count, const fs::path& tmp_prefix,
                           std::uint64_t chunk_bytes, std::uint64_t spill_bytes, CellFn cell_of, LessFn less, Sink sink) {
    if (count == 0) return {};
    const std::uint64_t chunk_records = std::max<std::uint64_t>(1, chunk_bytes / sizeof(T));
    InFile src;
    if (auto r = src.open(in); !r) return r.error();
    constexpr std::size_t kBatch = 1u << 16;
    std::vector<T> batch(kBatch);
    // 1. histogram per band
    std::vector<std::uint64_t> hist(kBands, 0);
    for (std::uint64_t i = 0; i < count; i += kBatch) {
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(kBatch, count - i));
        if (auto r = src.read_at(in_offset + i * sizeof(T), batch.data(), n * sizeof(T)); !r) return r.error();
        for (std::size_t k = 0; k < n; ++k) ++hist[cell_of(batch[k]) >> 16];
    }
    // 2. partitions = runs of bands
    std::vector<std::uint32_t> part_of_band(kBands, 0);
    std::vector<std::uint64_t> part_records;
    std::uint64_t cur = 0;
    for (std::uint32_t b = 0; b < kBands; ++b) {
        if (hist[b] == 0) continue;
        if (hist[b] > chunk_records)
            return make_error(ErrorCode::LimitExceeded, "osm index: one latitude band holds " + std::to_string(hist[b]) +
                                                            " records, more than the sort chunk (" + std::to_string(chunk_records) + ")");
        if (part_records.empty() || cur + hist[b] > chunk_records) {
            part_records.push_back(0);
            cur = 0;
        }
        part_of_band[b] = static_cast<std::uint32_t>(part_records.size() - 1);
        part_records.back() += hist[b];
        cur += hist[b];
    }
    const std::size_t parts = part_records.size();
    if (parts > 200) return make_error(ErrorCode::LimitExceeded, "osm index: more than 200 sort partitions (raise the sort chunk size)");
    // 3. route
    std::vector<fs::path> files(parts);
    std::vector<OutFile> outs(parts);
    std::vector<std::vector<T>> bufs(parts);
    const std::size_t buf_records = static_cast<std::size_t>(std::max<std::uint64_t>(64, spill_bytes / sizeof(T) / parts));
    const auto cleanup = [&]() {
        for (auto& o : outs) (void)o.close();
        std::error_code ec;
        for (const auto& f : files) fs::remove(f, ec);
    };
    for (std::size_t p = 0; p < parts; ++p) {
        files[p] = fs::path(tmp_prefix.string() + "." + std::to_string(p));
        if (auto r = outs[p].open(files[p]); !r) { cleanup(); return r.error(); }
        bufs[p].reserve(buf_records);
    }
    const auto flush = [&](std::size_t p) -> Result<void> {
        auto r = outs[p].write(bufs[p].data(), bufs[p].size() * sizeof(T));
        bufs[p].clear();
        return r;
    };
    for (std::uint64_t i = 0; i < count; i += kBatch) {
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(kBatch, count - i));
        if (auto r = src.read_at(in_offset + i * sizeof(T), batch.data(), n * sizeof(T)); !r) { cleanup(); return r.error(); }
        for (std::size_t k = 0; k < n; ++k) {
            const std::size_t p = part_of_band[cell_of(batch[k]) >> 16];
            bufs[p].push_back(batch[k]);
            if (bufs[p].size() >= buf_records)
                if (auto r = flush(p); !r) { cleanup(); return r.error(); }
        }
    }
    for (std::size_t p = 0; p < parts; ++p) {
        if (auto r = flush(p); !r) { cleanup(); return r.error(); }
        if (auto r = outs[p].close(); !r) { cleanup(); return r.error(); }
        std::vector<T>().swap(bufs[p]);
    }
    // 4. sort each partition in memory, hand it on
    std::vector<T> part;
    for (std::size_t p = 0; p < parts; ++p) {
        part.resize(static_cast<std::size_t>(part_records[p]));
        InFile pin;
        if (auto r = pin.open(files[p]); !r) { cleanup(); return r.error(); }
        if (auto r = pin.read_at(0, part.data(), part.size() * sizeof(T)); !r) { cleanup(); return r.error(); }
        std::sort(part.begin(), part.end(), [&](const T& a, const T& b) {
            const std::uint32_t ca = cell_of(a), cb = cell_of(b);
            return ca != cb ? ca < cb : less(a, b);
        });
        if (auto r = sink(part.data(), part.size()); !r) { cleanup(); return r.error(); }
        std::error_code ec;
        fs::remove(files[p], ec);
    }
    return {};
}

// ---- stage 1: nodes -----------------------------------------------------------------------------------------------

void put_u32(std::string& s, std::uint32_t v) { s.append(reinterpret_cast<const char*>(&v), 4); }

class NodePass final : public PbfHandler {
public:
    NodePass(OutFile& by_id, OutFile& tag_dat, OutFile& tag_dir, const OsmIndexOptions& opt)
        : by_id_(by_id), tag_dat_(tag_dat), tag_dir_(tag_dir), opt_(opt) {}

    void on_node(const OsmNode& n) override {
        if (!err_.empty()) return;
        if (nodes_ > 0 && n.id <= last_id_) {
            sorted_ = false;
            err_ = "PBF not sorted";
            return;
        }
        last_id_ = n.id;
        OsmIndexNode rec{n.id, n.lat_1e7, n.lon_1e7};
        if (auto r = by_id_.write(&rec, sizeof rec); !r) { err_ = r.error().message; return; }
        ++nodes_;
        if (!n.tags.empty()) {
            std::string blob;
            put_u32(blob, static_cast<std::uint32_t>(n.tags.size()));
            for (const auto& t : n.tags) {
                put_u32(blob, static_cast<std::uint32_t>(t.key.size()));
                blob += t.key;
                put_u32(blob, static_cast<std::uint32_t>(t.value.size()));
                blob += t.value;
            }
            const std::int64_t id = n.id;
            const std::uint64_t off = tag_dat_.pos();
            if (auto r = tag_dir_.write(&id, 8); !r) { err_ = r.error().message; return; }
            if (auto r = tag_dir_.write(&off, 8); !r) { err_ = r.error().message; return; }
            if (auto r = tag_dat_.write(blob.data(), blob.size()); !r) { err_ = r.error().message; return; }
            ++tagged_;
        }
        if (opt_.progress && (nodes_ & 0xFFFFF) == 0) opt_.progress("nodes", nodes_);
    }
    const std::string& error() const { return err_; }
    bool sorted() const { return sorted_; }
    std::uint64_t nodes() const { return nodes_; }
    std::uint64_t tagged() const { return tagged_; }

private:
    OutFile& by_id_;
    OutFile& tag_dat_;
    OutFile& tag_dir_;
    const OsmIndexOptions& opt_;
    std::int64_t last_id_ = 0;
    std::uint64_t nodes_ = 0, tagged_ = 0;
    bool sorted_ = true;
    std::string err_;
};

Result<void> stage_nodes(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& opt, OsmIndexCounts& counts) {
    OutFile by_id, tag_dat, tag_dir;
    if (auto r = by_id.open(dir / kNodesById); !r) return r;
    if (auto r = tag_dat.open(dir / kTagDat); !r) return r;
    if (auto r = tag_dir.open(dir / kTagDir); !r) return r;
    if (auto r = write_header(by_id, kMagicNodesById, 16); !r) return r;
    if (auto r = write_header(tag_dat, kMagicTagDat, 1); !r) return r;
    if (auto r = write_header(tag_dir, kMagicTagDir, 16); !r) return r;
    NodePass pass(by_id, tag_dat, tag_dir, opt);
    try {
        read_pbf(pbf, pass, nullptr, PbfEntities::Nodes);
    } catch (const std::exception& e) {
        return make_error(ErrorCode::Io, std::string("osm index: reading the PBF: ") + e.what());
    }
    if (!pass.sorted()) return make_error(ErrorCode::Malformed, "osm index: PBF not sorted");
    if (!pass.error().empty()) return make_error(ErrorCode::Io, "osm index: " + pass.error());
    counts.nodes = pass.nodes();
    counts.tagged_nodes = pass.tagged();
    if (auto r = finish_file(by_id, counts.nodes); !r) return r;
    if (auto r = finish_file(tag_dir, counts.tagged_nodes); !r) return r;
    if (auto r = finish_file(tag_dat, tag_dat.pos() - kHeaderBytes); !r) return r;

    // nodes_by_cell.tbl + cells.dir: external sort of nodes_by_id by (cell, id)
    if (opt.progress) opt.progress("sorting nodes", counts.nodes);
    OutFile by_cell, cells;
    if (auto r = by_cell.open(dir / kNodesByCell); !r) return r;
    if (auto r = cells.open(dir / kCellsDir); !r) return r;
    if (auto r = write_header(by_cell, kMagicNodesByCell, 16); !r) return r;
    if (auto r = write_header(cells, kMagicCells, 16); !r) return r;
    std::uint64_t written = 0, cell_count = 0;
    std::uint32_t cur_cell = 0;
    std::uint64_t run_first = 0, run_len = 0;
    const auto close_run = [&]() -> Result<void> {
        if (run_len == 0) return {};
        const std::uint32_t c = cur_cell, n = static_cast<std::uint32_t>(run_len);
        ++cell_count;
        if (auto r = cells.write(&c, 4); !r) return r;
        if (auto r = cells.write(&n, 4); !r) return r;
        return cells.write(&run_first, 8);
    };
    const auto cell_of = [](const OsmIndexNode& n) { return osm_index_cell(n.lat_e7, n.lon_e7); };
    const auto less = [](const OsmIndexNode& a, const OsmIndexNode& b) { return a.id < b.id; };
    auto sorted = external_sort<OsmIndexNode>(
        dir / kNodesById, kHeaderBytes, counts.nodes, dir / "nodes.part", opt.sort_chunk_bytes, opt.spill_buffer_bytes, cell_of, less,
        [&](const OsmIndexNode* recs, std::size_t n) -> Result<void> {
            for (std::size_t i = 0; i < n; ++i) {
                const std::uint32_t c = cell_of(recs[i]);
                if (run_len == 0 || c != cur_cell) {
                    if (auto r = close_run(); !r) return r;
                    cur_cell = c;
                    run_first = written + i;
                    run_len = 0;
                }
                ++run_len;
            }
            if (auto r = by_cell.write(recs, n * sizeof(OsmIndexNode)); !r) return r;
            written += n;
            return {};
        });
    if (!sorted) return sorted;
    if (auto r = close_run(); !r) return r;
    if (auto r = finish_file(by_cell, written); !r) return r;
    return finish_file(cells, cell_count);
}

constexpr const char* kFiles[] = {kNodesById, kNodesByCell, kCellsDir, kTagDir, kTagDat};

Result<void> write_manifest(const fs::path& dir, const std::string& pbf_sha, std::uint64_t pbf_size, const OsmIndexCounts& c) {
    nlohmann::json j;
    j["format"] = kOsmIndexFormat;
    j["pbf_sha256"] = pbf_sha;
    j["pbf_size"] = pbf_size;
    j["cell_e7"] = kOsmCellE7;
    j["counts"] = {{"nodes", c.nodes}, {"tagged_nodes", c.tagged_nodes}, {"ways", c.ways}, {"relations", c.relations}};
    nlohmann::json files = nlohmann::json::object();
    for (const char* name : kFiles) {
        std::error_code ec;
        const std::uint64_t size = fs::file_size(dir / name, ec);
        if (ec) return io_error("cannot stat", dir / name);
        auto h = sha256_file(dir / name);
        if (!h) return h.error();
        files[name] = {{"bytes", size}, {"sha256", *h}};
    }
    j["files"] = files;
    OutFile out;
    if (auto r = out.open(dir / "index.json"); !r) return r;
    const std::string text = j.dump(2) + "\n";
    if (auto r = out.write(text.data(), text.size()); !r) return r;
    return out.close();
}

Result<std::pair<std::string, std::uint64_t>> hash_pbf(const std::string& pbf) {
    auto h = sha256_file(pbf);
    if (!h) return h.error();
    std::error_code ec;
    const std::uint64_t size = fs::file_size(pbf, ec);
    if (ec) return io_error("cannot stat", pbf);
    return std::make_pair(*h, size);
}

} // namespace

std::uint32_t osm_index_cell(std::int32_t lat_e7, std::int32_t lon_e7) {
    const std::int64_t la = floor_div(lat_e7, kOsmCellE7) + 9000;
    const std::int64_t lo = floor_div(lon_e7, kOsmCellE7) + 18000;
    return (static_cast<std::uint32_t>(la) << 16) | static_cast<std::uint32_t>(lo);
}

Result<OsmIndexCounts> build_osm_index(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& options) {
    const fs::path work = fs::path(dir.string() + ".building");
    std::error_code ec;
    fs::remove_all(work, ec);
    fs::create_directories(work, ec);
    if (ec) return io_error("cannot create", work);
    OsmIndexCounts counts;
    auto fail = [&](const Error& e) -> Result<OsmIndexCounts> {
        std::error_code ec2;
        fs::remove_all(work, ec2);
        return e;
    };
    if (auto r = stage_nodes(pbf, work, options, counts); !r) return fail(r.error());
    auto ph = hash_pbf(pbf);
    if (!ph) return fail(ph.error());
    if (auto r = write_manifest(work, ph->first, ph->second, counts); !r) return fail(r.error());
    fs::remove_all(dir, ec);
    fs::rename(work, dir, ec);
    if (ec) return fail(io_error("cannot rename into place", dir));
    return counts;
}

// ---- the opened index ---------------------------------------------------------------------------------------------

Result<std::shared_ptr<const OsmIndex>> OsmIndex::open(const fs::path& dir, bool verify_hashes) {
    InFile mf;
    if (auto r = mf.open(dir / "index.json"); !r) return r.error();
    std::error_code ec;
    const std::uint64_t msize = fs::file_size(dir / "index.json", ec);
    if (ec) return io_error("cannot stat", dir / "index.json");
    std::string text(static_cast<std::size_t>(msize), '\0');
    if (auto r = mf.read_at(0, text.data(), text.size()); !r) return r.error();
    const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
    if (j.is_discarded() || !j.is_object()) return make_error(ErrorCode::Malformed, "osm index: index.json is not valid JSON");
    if (!j.contains("format") || !j["format"].is_string() || j["format"].get<std::string>() != kOsmIndexFormat)
        return make_error(ErrorCode::Unsupported, "osm index: unsupported format");
    if (!j.contains("files") || !j["files"].is_object() || !j.contains("counts") || !j.contains("pbf_sha256"))
        return make_error(ErrorCode::Malformed, "osm index: index.json misses files, counts or pbf_sha256");
    auto idx = std::make_shared<OsmIndex>();
    idx->dir_ = dir;
    idx->pbf_sha256_ = j["pbf_sha256"].get<std::string>();
    const auto& c = j["counts"];
    idx->counts_.nodes = c.value("nodes", std::uint64_t{0});
    idx->counts_.tagged_nodes = c.value("tagged_nodes", std::uint64_t{0});
    idx->counts_.ways = c.value("ways", std::uint64_t{0});
    idx->counts_.relations = c.value("relations", std::uint64_t{0});
    for (const char* name : kFiles) {
        if (!j["files"].contains(name)) return make_error(ErrorCode::Malformed, std::string("osm index: index.json lacks ") + name);
        const std::uint64_t want = j["files"][name].value("bytes", std::uint64_t{0});
        const std::uint64_t have = fs::file_size(dir / name, ec);
        if (ec || have != want) return make_error(ErrorCode::Malformed, std::string("osm index: size mismatch: ") + name);
        idx->total_bytes_ += have;
        if (verify_hashes) {
            auto h = sha256_file(dir / name);
            if (!h) return h.error();
            if (*h != j["files"][name].value("sha256", std::string())) return make_error(ErrorCode::HashMismatch, std::string("osm index: hash mismatch: ") + name);
        }
    }
    // headers and the sizes they imply
    struct Spec { const char* name; const char (*magic)[8]; std::uint32_t rs; std::uint64_t count; };
    const Spec specs[] = {{kNodesById, &kMagicNodesById, 16, idx->counts_.nodes},
                          {kNodesByCell, &kMagicNodesByCell, 16, idx->counts_.nodes},
                          {kTagDir, &kMagicTagDir, 16, idx->counts_.tagged_nodes}};
    for (const Spec& s : specs) {
        InFile f;
        if (auto r = f.open(dir / s.name); !r) return r.error();
        auto h = read_header(f, *s.magic, s.rs, dir / s.name);
        if (!h) return h.error();
        if (h->count != s.count || fs::file_size(dir / s.name, ec) != kHeaderBytes + s.count * s.rs)
            return make_error(ErrorCode::Malformed, std::string("osm index: count or size mismatch: ") + s.name);
    }
    // cells.dir in memory
    {
        InFile f;
        if (auto r = f.open(dir / kCellsDir); !r) return r.error();
        auto h = read_header(f, kMagicCells, 16, dir / kCellsDir);
        if (!h) return h.error();
        if (fs::file_size(dir / kCellsDir, ec) != kHeaderBytes + h->count * 16) return make_error(ErrorCode::Malformed, "osm index: cells.dir size mismatch");
        idx->cells_.resize(static_cast<std::size_t>(h->count));
        if (h->count > 0)
            if (auto r = f.read_at(kHeaderBytes, idx->cells_.data(), idx->cells_.size() * sizeof(CellEntry)); !r) return r.error();
        for (std::size_t i = 1; i < idx->cells_.size(); ++i)
            if (idx->cells_[i].cell <= idx->cells_[i - 1].cell) return make_error(ErrorCode::Malformed, "osm index: cells.dir not sorted");
    }
    // the sparse directory of nodes_by_id
    {
        InFile f;
        if (auto r = f.open(dir / kNodesById); !r) return r.error();
        for (std::uint64_t p = 0; p * kPageRecords < idx->counts_.nodes; ++p) {
            std::int64_t id = 0;
            if (auto r = f.read_at(kHeaderBytes + p * kPageRecords * 16, &id, 8); !r) return r.error();
            idx->page_first_ids_.push_back(id);
        }
    }
    return std::shared_ptr<const OsmIndex>(idx);
}

// ---- the reader ---------------------------------------------------------------------------------------------------

struct OsmIndexReader::Impl {
    std::shared_ptr<const OsmIndex> index;
    InFile by_id, by_cell, tag_dir, tag_dat;
    bool opened = false;
    std::uint64_t capacity_pages = 4;
    std::uint64_t hits = 0, misses = 0;
    // LRU of node pages
    struct Page {
        std::uint64_t no;
        std::vector<OsmIndexNode> recs;
    };
    std::list<Page> lru;
    std::unordered_map<std::uint64_t, std::list<Page>::iterator> map;

    Result<void> ensure_open() {
        if (opened) return {};
        const fs::path& d = index->dir();
        if (auto r = by_id.open(d / kNodesById); !r) return r;
        if (auto r = by_cell.open(d / kNodesByCell); !r) return r;
        if (auto r = tag_dir.open(d / kTagDir); !r) return r;
        if (auto r = tag_dat.open(d / kTagDat); !r) return r;
        opened = true;
        return {};
    }

    Result<const std::vector<OsmIndexNode>*> page(std::uint64_t no) {
        const auto it = map.find(no);
        if (it != map.end()) {
            ++hits;
            lru.splice(lru.begin(), lru, it->second);
            return &lru.front().recs;
        }
        ++misses;
        const std::uint64_t total = index->counts().nodes;
        const std::uint64_t first = no * OsmIndex::kPageRecords;
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(OsmIndex::kPageRecords, total - first));
        Page p;
        p.no = no;
        p.recs.resize(n);
        if (auto r = by_id.read_at(kHeaderBytes + first * 16, p.recs.data(), n * 16); !r) return r.error();
        lru.push_front(std::move(p));
        map[no] = lru.begin();
        while (lru.size() > capacity_pages) {
            map.erase(lru.back().no);
            lru.pop_back();
        }
        return &lru.front().recs;
    }
};

OsmIndexReader::OsmIndexReader(std::shared_ptr<const OsmIndex> index, std::uint64_t node_cache_bytes) : impl_(std::make_unique<Impl>()) {
    impl_->index = std::move(index);
    impl_->capacity_pages = std::max<std::uint64_t>(4, node_cache_bytes / (OsmIndex::kPageRecords * 16));
}
OsmIndexReader::~OsmIndexReader() = default;

std::uint64_t OsmIndexReader::cache_hits() const { return impl_->hits; }
std::uint64_t OsmIndexReader::cache_misses() const { return impl_->misses; }

Result<std::optional<OsmIndexNode>> OsmIndexReader::find_node(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    const auto& firsts = impl_->index->node_page_first_ids();
    if (firsts.empty() || id < firsts.front()) return std::optional<OsmIndexNode>{};
    const std::uint64_t no = static_cast<std::uint64_t>(std::upper_bound(firsts.begin(), firsts.end(), id) - firsts.begin()) - 1;
    auto pg = impl_->page(no);
    if (!pg) return pg.error();
    const auto& recs = **pg;
    const auto it = std::lower_bound(recs.begin(), recs.end(), id, [](const OsmIndexNode& a, std::int64_t v) { return a.id < v; });
    if (it == recs.end() || it->id != id) return std::optional<OsmIndexNode>{};
    return std::optional<OsmIndexNode>(*it);
}

Result<void> OsmIndexReader::nodes_in_cell(std::uint32_t cell, std::vector<OsmIndexNode>& out) {
    if (auto r = impl_->ensure_open(); !r) return r;
    const auto& cells = impl_->index->cells();
    const auto it = std::lower_bound(cells.begin(), cells.end(), cell, [](const OsmIndex::CellEntry& e, std::uint32_t c) { return e.cell < c; });
    if (it == cells.end() || it->cell != cell) return {};
    const std::size_t at = out.size();
    out.resize(at + it->count);
    return impl_->by_cell.read_at(kHeaderBytes + it->first * 16, out.data() + at, static_cast<std::size_t>(it->count) * 16);
}

Result<std::vector<std::pair<std::string, std::string>>> OsmIndexReader::node_tags(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    // binary search of tagged_nodes.dir on disk (16 B entries, ~log2(n) reads; the caller asks only for nodes it keeps)
    const std::uint64_t count = impl_->index->counts().tagged_nodes;
    std::uint64_t lo = 0, hi = count;
    while (lo < hi) {
        const std::uint64_t mid = lo + (hi - lo) / 2;
        std::int64_t key = 0;
        if (auto r = impl_->tag_dir.read_at(kHeaderBytes + mid * 16, &key, 8); !r) return r.error();
        if (key < id) lo = mid + 1;
        else hi = mid;
    }
    std::vector<std::pair<std::string, std::string>> tags;
    if (lo >= count) return tags;
    std::int64_t key = 0;
    std::uint64_t off = 0;
    if (auto r = impl_->tag_dir.read_at(kHeaderBytes + lo * 16, &key, 8); !r) return r.error();
    if (key != id) return tags;
    if (auto r = impl_->tag_dir.read_at(kHeaderBytes + lo * 16 + 8, &off, 8); !r) return r.error();
    std::uint32_t n = 0;
    if (auto r = impl_->tag_dat.read_at(off, &n, 4); !r) return r.error();
    off += 4;
    const auto read_str = [&](std::string& s) -> Result<void> {
        std::uint32_t len = 0;
        if (auto r = impl_->tag_dat.read_at(off, &len, 4); !r) return r;
        off += 4;
        if (len > (1u << 20)) return make_error(ErrorCode::Malformed, "osm index: tag string too long");
        s.resize(len);
        if (auto r = impl_->tag_dat.read_at(off, s.data(), len); !r) return r;
        off += len;
        return {};
    };
    for (std::uint32_t i = 0; i < n; ++i) {
        std::string k, v;
        if (auto r = read_str(k); !r) return r.error();
        if (auto r = read_str(v); !r) return r.error();
        tags.emplace_back(std::move(k), std::move(v));
    }
    return tags;
}

} // namespace g2m::import
