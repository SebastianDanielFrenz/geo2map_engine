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
#include <optional>
#include <span>
#include <string>
#include <vector>
#include <unordered_map>

namespace g2m::import {
namespace {

namespace fs = std::filesystem;

// The text of the exception being handled. Windows clang-cl ASan moves a catch parameter away from the slot the MSVC EH runtime
// writes (CLAUDE.md "Windows ASan caveat"), so an `e.what()` in a handler crashes in the asan leg only; this one function is
// excluded from the instrumentation and the handlers catch by type (`...`).
#if defined(__clang__)
__attribute__((no_sanitize("address")))
#endif
std::string current_exception_text() {
    try {
        throw;
    } catch (const std::exception& e) {
        return e.what();
    } catch (...) {
        return "unknown exception";
    }
}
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

// ---- more file names and magics (8.3) ---------------------------------------------------------------------------------

constexpr char kMagicWays[8] = {'G', '2', 'M', 'W', 'A', 'Y', '0', '1'};
constexpr char kMagicWaysDir[8] = {'G', '2', 'M', 'W', 'D', 'R', '0', '1'};
constexpr char kMagicWayCell[8] = {'G', '2', 'M', 'W', 'C', 'L', '0', '1'};
constexpr char kMagicWayCellDir[8] = {'G', '2', 'M', 'W', 'C', 'D', '0', '1'};
constexpr char kMagicLongWays[8] = {'G', '2', 'M', 'L', 'W', 'Y', '0', '1'};
constexpr char kMagicRels[8] = {'G', '2', 'M', 'R', 'E', 'L', '0', '1'};
constexpr char kMagicRelsDir[8] = {'G', '2', 'M', 'R', 'D', 'R', '0', '1'};
constexpr char kMagicRelMembers[8] = {'G', '2', 'M', 'R', 'M', 'B', '0', '1'};

constexpr const char* kWaysDat = "ways.dat";
constexpr const char* kWaysDir = "ways.dir";
constexpr const char* kWayByCell = "way_by_cell.tbl";
constexpr const char* kWayCellsDir = "way_cells.dir";
constexpr const char* kLongWays = "long_ways.tbl";
constexpr const char* kRelsDat = "rels.dat";
constexpr const char* kRelsDir = "rels.dir";
constexpr const char* kRelMembers = "rel_members.tbl";

constexpr const char* kFiles[] = {kNodesById, kNodesByCell, kCellsDir, kTagDir, kTagDat, kWaysDat, kWaysDir,
                                  kWayByCell, kWayCellsDir, kLongWays, kRelsDat, kRelsDir, kRelMembers};

// ---- small codecs -----------------------------------------------------------------------------------------------

void put_u32(std::string& s, std::uint32_t v) { s.append(reinterpret_cast<const char*>(&v), 4); }

void put_varint(std::string& s, std::uint64_t v) {
    while (v >= 0x80) {
        s.push_back(static_cast<char>((v & 0x7F) | 0x80));
        v >>= 7;
    }
    s.push_back(static_cast<char>(v));
}
std::uint64_t zigzag(std::int64_t v) { return (static_cast<std::uint64_t>(v) << 1) ^ static_cast<std::uint64_t>(v >> 63); }
std::int64_t unzigzag(std::uint64_t v) { return static_cast<std::int64_t>(v >> 1) ^ -static_cast<std::int64_t>(v & 1); }

struct Cursor {
    const std::uint8_t* p;
    const std::uint8_t* end;
    bool bad = false;
    std::uint32_t u32() {
        std::uint32_t v = 0;
        if (end - p < 4) { bad = true; return 0; }
        std::memcpy(&v, p, 4);
        p += 4;
        return v;
    }
    std::uint64_t u64() {
        std::uint64_t v = 0;
        if (end - p < 8) { bad = true; return 0; }
        std::memcpy(&v, p, 8);
        p += 8;
        return v;
    }
    std::uint8_t u8() {
        if (p >= end) { bad = true; return 0; }
        return *p++;
    }
    std::uint64_t varint() {
        std::uint64_t v = 0;
        for (int shift = 0; shift < 70; shift += 7) {
            if (p >= end) { bad = true; return 0; }
            const std::uint8_t b = *p++;
            v |= static_cast<std::uint64_t>(b & 0x7F) << shift;
            if ((b & 0x80) == 0) return v;
        }
        bad = true;
        return 0;
    }
    std::string str() {
        const std::uint32_t n = u32();
        if (bad || static_cast<std::size_t>(end - p) < n) { bad = true; return {}; }
        std::string s(reinterpret_cast<const char*>(p), n);
        p += n;
        return s;
    }
};

void put_tag_list(std::string& blob, const std::vector<Tag>& tags) {
    put_u32(blob, static_cast<std::uint32_t>(tags.size()));
    for (const auto& t : tags) {
        put_u32(blob, static_cast<std::uint32_t>(t.key.size()));
        blob += t.key;
        put_u32(blob, static_cast<std::uint32_t>(t.value.size()));
        blob += t.value;
    }
}

OsmIndexTags get_tag_list(Cursor& c) {
    OsmIndexTags tags;
    const std::uint32_t n = c.u32();
    for (std::uint32_t i = 0; i < n && !c.bad; ++i) {
        std::string k = c.str();
        std::string v = c.str();
        tags.emplace_back(std::move(k), std::move(v));
    }
    return tags;
}

// A framed record of ways.dat / rels.dat: u32 length, then the payload.
Result<std::vector<std::uint8_t>> read_framed(InFile& f, std::uint64_t off) {
    std::uint32_t len = 0;
    if (auto r = f.read_at(off, &len, 4); !r) return r.error();
    if (len > (1u << 30)) return make_error(ErrorCode::Malformed, "osm index: record too long");
    std::vector<std::uint8_t> buf(len);
    if (auto r = f.read_at(off + 4, buf.data(), len); !r) return r.error();
    return buf;
}

// ---- sorted 16-byte tables with a sparse in-memory directory ------------------------------------------------------

struct Rec16 {
    std::int64_t key;
    std::uint64_t val;
};
static_assert(sizeof(Rec16) == 16);

class PageCache {
public:
    explicit PageCache(std::uint64_t capacity_pages) : cap_(std::max<std::uint64_t>(4, capacity_pages)) {}
    const std::vector<Rec16>* find(std::uint64_t k) {
        const auto it = map_.find(k);
        if (it == map_.end()) { ++misses; return nullptr; }
        ++hits;
        lru_.splice(lru_.begin(), lru_, it->second);
        return &lru_.front().recs;
    }
    const std::vector<Rec16>* put(std::uint64_t k, std::vector<Rec16>&& recs) {
        lru_.push_front(Entry{k, std::move(recs)});
        map_[k] = lru_.begin();
        const std::vector<Rec16>* out = &lru_.front().recs;
        while (lru_.size() > cap_) {
            map_.erase(lru_.back().key);
            lru_.pop_back();
        }
        return out;
    }
    std::uint64_t hits = 0, misses = 0;

private:
    struct Entry {
        std::uint64_t key;
        std::vector<Rec16> recs;
    };
    std::uint64_t cap_;
    std::list<Entry> lru_;
    std::unordered_map<std::uint64_t, std::list<Entry>::iterator> map_;
};

// The keys of the first record of every page, read straight from the file.
Result<std::vector<std::int64_t>> read_page_firsts(const fs::path& path, std::uint64_t count) {
    InFile f;
    if (auto r = f.open(path); !r) return r.error();
    std::vector<std::int64_t> firsts;
    for (std::uint64_t p = 0; p * OsmIndex::kPageRecords < count; ++p) {
        std::int64_t k = 0;
        if (auto r = f.read_at(kHeaderBytes + p * OsmIndex::kPageRecords * 16, &k, 8); !r) return r.error();
        firsts.push_back(k);
    }
    return firsts;
}

class Table16 {
public:
    Table16(std::uint32_t id, const fs::path& path, std::uint64_t count, const std::vector<std::int64_t>& firsts)
        : id_(id), path_(path), count_(count), firsts_(&firsts) {}
    Result<void> open() { return f_.open(path_); }
    std::uint64_t count() const { return count_; }

    Result<const std::vector<Rec16>*> page(PageCache& cache, std::uint64_t no) {
        const std::uint64_t ck = (static_cast<std::uint64_t>(id_) << 48) | no;
        if (const auto* hit = cache.find(ck)) return hit;
        const std::uint64_t first = no * OsmIndex::kPageRecords;
        const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(OsmIndex::kPageRecords, count_ - first));
        std::vector<Rec16> recs(n);
        if (auto r = f_.read_at(kHeaderBytes + first * 16, recs.data(), n * 16); !r) return r.error();
        return cache.put(ck, std::move(recs));
    }

    // Index of the first record whose key is >= `key` (count() if none).
    Result<std::uint64_t> lower_bound(PageCache& cache, std::int64_t key) {
        if (count_ == 0) return std::uint64_t{0};
        const auto& fr = *firsts_;
        const std::uint64_t p = static_cast<std::uint64_t>(std::lower_bound(fr.begin(), fr.end(), key) - fr.begin());
        for (std::uint64_t no = p > 0 ? p - 1 : 0; no * OsmIndex::kPageRecords < count_; ++no) {
            auto pg = page(cache, no);
            if (!pg) return pg.error();
            const auto& recs = **pg;
            const auto it = std::lower_bound(recs.begin(), recs.end(), key, [](const Rec16& a, std::int64_t v) { return a.key < v; });
            if (it != recs.end()) return no * OsmIndex::kPageRecords + static_cast<std::uint64_t>(it - recs.begin());
        }
        return count_;
    }

    Result<Rec16> at(PageCache& cache, std::uint64_t idx) {
        auto pg = page(cache, idx / OsmIndex::kPageRecords);
        if (!pg) return pg.error();
        return (**pg)[static_cast<std::size_t>(idx % OsmIndex::kPageRecords)];
    }

    // The record with exactly this key.
    Result<std::optional<Rec16>> find(PageCache& cache, std::int64_t key) {
        auto idx = lower_bound(cache, key);
        if (!idx) return idx.error();
        if (*idx >= count_) return std::optional<Rec16>{};
        auto r = at(cache, *idx);
        if (!r) return r.error();
        if (r->key != key) return std::optional<Rec16>{};
        return std::optional<Rec16>(*r);
    }

private:
    std::uint32_t id_;
    fs::path path_;
    std::uint64_t count_;
    const std::vector<std::int64_t>* firsts_;
    InFile f_;
};

OsmIndexNode node_of(const Rec16& r) {
    OsmIndexNode n;
    n.id = r.key;
    n.lat_e7 = static_cast<std::int32_t>(static_cast<std::uint32_t>(r.val & 0xFFFFFFFFu));
    n.lon_e7 = static_cast<std::int32_t>(static_cast<std::uint32_t>(r.val >> 32));
    return n;
}

// ---- way cells ----------------------------------------------------------------------------------------------------

struct WayCell {
    std::uint32_t cell;
    std::uint32_t reserved;
    std::uint64_t offset;
};
static_assert(sizeof(WayCell) == 16);

std::int64_t abs64(std::int64_t v) { return v < 0 ? -v : v; }

// ---- stage 1: nodes -----------------------------------------------------------------------------------------------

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
            put_tag_list(blob, n.tags);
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

// Writes the records of an external sort to `data` and the run-length directory of their cells to `dir_file`.
class CellRunWriter {
public:
    explicit CellRunWriter(OutFile& dir_file) : dir_(dir_file) {}
    Result<void> add_cell(std::uint32_t cell) {
        if (len_ == 0 || cell != cur_) {
            if (auto r = close(); !r) return r;
            cur_ = cell;
            first_ = written_;
            len_ = 0;
        }
        ++len_;
        ++written_;
        return {};
    }
    Result<void> close() {
        if (len_ == 0) return {};
        const std::uint32_t c = cur_, n = static_cast<std::uint32_t>(len_);
        ++cells_;
        if (auto r = dir_.write(&c, 4); !r) return r;
        if (auto r = dir_.write(&n, 4); !r) return r;
        len_ = 0;
        return dir_.write(&first_, 8);
    }
    std::uint64_t written() const { return written_; }
    std::uint64_t cells() const { return cells_; }

private:
    OutFile& dir_;
    std::uint32_t cur_ = 0;
    std::uint64_t first_ = 0, len_ = 0, written_ = 0, cells_ = 0;
};

Result<void> stage_nodes(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& opt, OsmIndexCounts& counts) {
    {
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
        } catch (...) {
            return make_error(ErrorCode::Io, std::string("osm index: reading the PBF: ") + current_exception_text());
        }
        if (!pass.sorted()) return make_error(ErrorCode::Malformed, "osm index: PBF not sorted");
        if (!pass.error().empty()) return make_error(ErrorCode::Io, "osm index: " + pass.error());
        counts.nodes = pass.nodes();
        counts.tagged_nodes = pass.tagged();
        if (auto r = finish_file(by_id, counts.nodes); !r) return r;
        if (auto r = finish_file(tag_dir, counts.tagged_nodes); !r) return r;
        if (auto r = finish_file(tag_dat, tag_dat.pos() - kHeaderBytes); !r) return r;
    }
    // nodes_by_cell.tbl + cells.dir: external sort of nodes_by_id by (cell, id)
    if (opt.progress) opt.progress("sorting nodes", counts.nodes);
    OutFile by_cell, cells;
    if (auto r = by_cell.open(dir / kNodesByCell); !r) return r;
    if (auto r = cells.open(dir / kCellsDir); !r) return r;
    if (auto r = write_header(by_cell, kMagicNodesByCell, 16); !r) return r;
    if (auto r = write_header(cells, kMagicCells, 16); !r) return r;
    CellRunWriter runs(cells);
    const auto cell_of = [](const OsmIndexNode& n) { return osm_index_cell(n.lat_e7, n.lon_e7); };
    const auto less = [](const OsmIndexNode& a, const OsmIndexNode& b) { return a.id < b.id; };
    auto sorted = external_sort<OsmIndexNode>(
        dir / kNodesById, kHeaderBytes, counts.nodes, dir / "nodes.part", opt.sort_chunk_bytes, opt.spill_buffer_bytes, cell_of, less,
        [&](const OsmIndexNode* recs, std::size_t n) -> Result<void> {
            for (std::size_t i = 0; i < n; ++i)
                if (auto r = runs.add_cell(cell_of(recs[i])); !r) return r;
            return by_cell.write(recs, n * sizeof(OsmIndexNode));
        });
    if (!sorted) return sorted;
    if (auto r = runs.close(); !r) return r;
    if (auto r = finish_file(by_cell, runs.written()); !r) return r;
    return finish_file(cells, runs.cells());
}

// ---- stage 1: ways ------------------------------------------------------------------------------------------------

class WayPass final : public PbfHandler {
public:
    WayPass(Table16& nodes, PageCache& cache, OutFile& dat, OutFile& dir, OutFile& cells_tmp, OutFile& long_tbl, const OsmIndexOptions& opt)
        : nodes_(nodes), cache_(cache), dat_(dat), dir_(dir), cells_tmp_(cells_tmp), long_(long_tbl), opt_(opt) {}

    void on_way(const OsmWay& w) override {
        if (!err_.empty()) return;
        if (seen_ && w.id <= last_id_) {
            err_ = "PBF not sorted (ways)";
            sorted_ = false;
            return;
        }
        seen_ = true;
        last_id_ = w.id;
        if (w.node_refs.empty()) return;   // no geometry: never includable
        pts_.clear();
        for (const std::int64_t ref : w.node_refs) {
            auto n = nodes_.find(cache_, ref);
            if (!n) { err_ = n.error().message; return; }
            if (!n->has_value()) {
                ++incomplete_;
                return;
            }
            pts_.push_back(node_of(**n));
        }
        std::string blob;
        std::string body;
        body.append(reinterpret_cast<const char*>(&w.id), 8);
        put_u32(body, static_cast<std::uint32_t>(w.node_refs.size()));
        std::int64_t prev = 0;
        for (const std::int64_t ref : w.node_refs) {
            put_varint(body, zigzag(ref - prev));
            prev = ref;
        }
        put_tag_list(body, w.tags);
        put_u32(blob, static_cast<std::uint32_t>(body.size()));
        blob += body;
        const std::uint64_t off = dat_.pos();
        if (auto r = dat_.write(blob.data(), blob.size()); !r) { err_ = r.error().message; return; }
        const std::int64_t id = w.id;
        if (auto r = dir_.write(&id, 8); !r) { err_ = r.error().message; return; }
        if (auto r = dir_.write(&off, 8); !r) { err_ = r.error().message; return; }
        bool long_way = false;
        osm_index_way_cells(pts_, cells_, long_way);
        for (const std::uint32_t c : cells_) {
            const WayCell wc{c, 0, off};
            if (auto r = cells_tmp_.write(&wc, sizeof wc); !r) { err_ = r.error().message; return; }
            ++cell_records_;
        }
        if (long_way) {
            if (auto r = long_.write(&off, 8); !r) { err_ = r.error().message; return; }
            ++long_ways_;
        }
        ++ways_;
        if (opt_.progress && (ways_ & 0x3FFFF) == 0) opt_.progress("ways", ways_);
    }
    const std::string& error() const { return err_; }
    bool sorted() const { return sorted_; }
    std::uint64_t ways() const { return ways_; }
    std::uint64_t incomplete() const { return incomplete_; }
    std::uint64_t long_ways() const { return long_ways_; }
    std::uint64_t cell_records() const { return cell_records_; }

private:
    Table16& nodes_;
    PageCache& cache_;
    OutFile& dat_;
    OutFile& dir_;
    OutFile& cells_tmp_;
    OutFile& long_;
    const OsmIndexOptions& opt_;
    std::vector<OsmIndexNode> pts_;
    std::vector<std::uint32_t> cells_;
    std::int64_t last_id_ = 0;
    bool seen_ = false, sorted_ = true;
    std::uint64_t ways_ = 0, incomplete_ = 0, long_ways_ = 0, cell_records_ = 0;
    std::string err_;
};

Result<void> stage_ways(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& opt, OsmIndexCounts& counts) {
    auto firsts = read_page_firsts(dir / kNodesById, counts.nodes);
    if (!firsts) return firsts.error();
    Table16 nodes(0, dir / kNodesById, counts.nodes, *firsts);
    if (auto r = nodes.open(); !r) return r;
    PageCache cache(opt.node_cache_bytes / (OsmIndex::kPageRecords * 16));
    std::uint64_t cell_records = 0;
    {
        OutFile dat, wdir, tmp, long_tbl;
        if (auto r = dat.open(dir / kWaysDat); !r) return r;
        if (auto r = wdir.open(dir / kWaysDir); !r) return r;
        if (auto r = tmp.open(dir / "way_cells.tmp"); !r) return r;
        if (auto r = long_tbl.open(dir / kLongWays); !r) return r;
        if (auto r = write_header(dat, kMagicWays, 1); !r) return r;
        if (auto r = write_header(wdir, kMagicWaysDir, 16); !r) return r;
        if (auto r = write_header(long_tbl, kMagicLongWays, 8); !r) return r;
        WayPass pass(nodes, cache, dat, wdir, tmp, long_tbl, opt);
        try {
            read_pbf(pbf, pass, nullptr, PbfEntities::Ways);
        } catch (...) {
            return make_error(ErrorCode::Io, std::string("osm index: reading the PBF (ways): ") + current_exception_text());
        }
        if (!pass.sorted()) return make_error(ErrorCode::Malformed, "osm index: PBF not sorted (ways)");
        if (!pass.error().empty()) return make_error(ErrorCode::Io, "osm index: " + pass.error());
        counts.ways = pass.ways();
        counts.ways_incomplete = pass.incomplete();
        counts.long_ways = pass.long_ways();
        cell_records = pass.cell_records();
        if (auto r = finish_file(dat, dat.pos() - kHeaderBytes); !r) return r;
        if (auto r = finish_file(wdir, counts.ways); !r) return r;
        if (auto r = finish_file(long_tbl, counts.long_ways); !r) return r;
        if (auto r = tmp.close(); !r) return r;
    }
    if (opt.progress) opt.progress("sorting ways", counts.ways);
    OutFile by_cell, cells;
    if (auto r = by_cell.open(dir / kWayByCell); !r) return r;
    if (auto r = cells.open(dir / kWayCellsDir); !r) return r;
    if (auto r = write_header(by_cell, kMagicWayCell, 16); !r) return r;
    if (auto r = write_header(cells, kMagicWayCellDir, 16); !r) return r;
    CellRunWriter runs(cells);
    const auto cell_of = [](const WayCell& w) { return w.cell; };
    const auto less = [](const WayCell& a, const WayCell& b) { return a.offset < b.offset; };
    auto sorted = external_sort<WayCell>(
        dir / "way_cells.tmp", 0, cell_records, dir / "way_cells.part", opt.sort_chunk_bytes, opt.spill_buffer_bytes, cell_of, less,
        [&](const WayCell* recs, std::size_t n) -> Result<void> {
            for (std::size_t i = 0; i < n; ++i)
                if (auto r = runs.add_cell(recs[i].cell); !r) return r;
            return by_cell.write(recs, n * sizeof(WayCell));
        });
    if (!sorted) return sorted;
    std::error_code ec;
    fs::remove(dir / "way_cells.tmp", ec);
    if (auto r = runs.close(); !r) return r;
    if (auto r = finish_file(by_cell, runs.written()); !r) return r;
    return finish_file(cells, runs.cells());
}

// ---- stage 1: relations -------------------------------------------------------------------------------------------

std::int64_t member_key(OsmMemberType t, std::int64_t ref) { return (ref << 2) | static_cast<std::int64_t>(t); }
std::uint32_t member_cell(const Rec16& r) {   // "cell" of the generic sort = the band only
    const std::uint64_t band = std::min<std::uint64_t>(static_cast<std::uint64_t>(r.key) >> 22, 18000);
    return static_cast<std::uint32_t>(band) << 16;   // monotone in the key; the sort's `less` orders within a band
}

class RelPass final : public PbfHandler {
public:
    RelPass(OutFile& dat, OutFile& dir, OutFile& members_tmp, const OsmIndexOptions& opt)
        : dat_(dat), dir_(dir), members_(members_tmp), opt_(opt) {}

    void on_relation(const OsmRelation& r) override {
        if (!err_.empty()) return;
        if (rels_ > 0 && r.id <= last_id_) {
            err_ = "PBF not sorted (relations)";
            sorted_ = false;
            return;
        }
        last_id_ = r.id;
        std::string body;
        body.append(reinterpret_cast<const char*>(&r.id), 8);
        put_u32(body, static_cast<std::uint32_t>(r.members.size()));
        for (const auto& m : r.members) {
            if (m.ref < 0) { err_ = "negative member id in a relation"; return; }
            body.push_back(static_cast<char>(m.type));
            body.append(reinterpret_cast<const char*>(&m.ref), 8);
            put_u32(body, static_cast<std::uint32_t>(m.role.size()));
            body += m.role;
        }
        put_tag_list(body, r.tags);
        std::string blob;
        put_u32(blob, static_cast<std::uint32_t>(body.size()));
        blob += body;
        const std::uint64_t off = dat_.pos();
        if (auto w = dat_.write(blob.data(), blob.size()); !w) { err_ = w.error().message; return; }
        const std::int64_t id = r.id;
        if (auto w = dir_.write(&id, 8); !w) { err_ = w.error().message; return; }
        if (auto w = dir_.write(&off, 8); !w) { err_ = w.error().message; return; }
        for (const auto& m : r.members) {
            const Rec16 rec{member_key(m.type, m.ref), static_cast<std::uint64_t>(r.id)};
            if (auto w = members_.write(&rec, sizeof rec); !w) { err_ = w.error().message; return; }
            ++member_records_;
        }
        ++rels_;
        if (opt_.progress && (rels_ & 0xFFFF) == 0) opt_.progress("relations", rels_);
    }
    const std::string& error() const { return err_; }
    bool sorted() const { return sorted_; }
    std::uint64_t relations() const { return rels_; }
    std::uint64_t member_records() const { return member_records_; }

private:
    OutFile& dat_;
    OutFile& dir_;
    OutFile& members_;
    const OsmIndexOptions& opt_;
    std::int64_t last_id_ = 0;
    std::uint64_t rels_ = 0, member_records_ = 0;
    bool sorted_ = true;
    std::string err_;
};

Result<void> stage_relations(const std::string& pbf, const fs::path& dir, const OsmIndexOptions& opt, OsmIndexCounts& counts) {
    std::uint64_t member_records = 0;
    {
        OutFile dat, rdir, tmp;
        if (auto r = dat.open(dir / kRelsDat); !r) return r;
        if (auto r = rdir.open(dir / kRelsDir); !r) return r;
        if (auto r = tmp.open(dir / "rel_members.tmp"); !r) return r;
        if (auto r = write_header(dat, kMagicRels, 1); !r) return r;
        if (auto r = write_header(rdir, kMagicRelsDir, 16); !r) return r;
        RelPass pass(dat, rdir, tmp, opt);
        try {
            read_pbf(pbf, pass, nullptr, PbfEntities::Relations);
        } catch (...) {
            return make_error(ErrorCode::Io, std::string("osm index: reading the PBF (relations): ") + current_exception_text());
        }
        if (!pass.sorted()) return make_error(ErrorCode::Malformed, "osm index: PBF not sorted (relations)");
        if (!pass.error().empty()) return make_error(ErrorCode::Malformed, "osm index: " + pass.error());
        counts.relations = pass.relations();
        member_records = pass.member_records();
        if (auto r = finish_file(dat, dat.pos() - kHeaderBytes); !r) return r;
        if (auto r = finish_file(rdir, counts.relations); !r) return r;
        if (auto r = tmp.close(); !r) return r;
    }
    if (opt.progress) opt.progress("sorting relations", counts.relations);
    OutFile members;
    if (auto r = members.open(dir / kRelMembers); !r) return r;
    if (auto r = write_header(members, kMagicRelMembers, 16); !r) return r;
    std::uint64_t written = 0;
    bool have_last = false;
    Rec16 last{};
    const auto less = [](const Rec16& a, const Rec16& b) { return a.key != b.key ? a.key < b.key : a.val < b.val; };
    auto sorted = external_sort<Rec16>(
        dir / "rel_members.tmp", 0, member_records, dir / "rel_members.part", opt.sort_chunk_bytes, opt.spill_buffer_bytes, member_cell, less,
        [&](const Rec16* recs, std::size_t n) -> Result<void> {
            for (std::size_t i = 0; i < n; ++i) {
                if (have_last && recs[i].key == last.key && recs[i].val == last.val) continue;   // a member listed twice
                last = recs[i];
                have_last = true;
                if (auto r = members.write(&recs[i], sizeof(Rec16)); !r) return r;
                ++written;
            }
            return {};
        });
    if (!sorted) return sorted;
    std::error_code ec;
    fs::remove(dir / "rel_members.tmp", ec);
    return finish_file(members, written);
}

Result<void> write_manifest(const fs::path& dir, const std::string& pbf_sha, std::uint64_t pbf_size, const OsmIndexCounts& c) {
    nlohmann::json j;
    j["format"] = kOsmIndexFormat;
    j["pbf_sha256"] = pbf_sha;
    j["pbf_size"] = pbf_size;
    j["cell_e7"] = kOsmCellE7;
    j["counts"] = {{"nodes", c.nodes},   {"tagged_nodes", c.tagged_nodes}, {"ways", c.ways}, {"ways_incomplete", c.ways_incomplete},
                   {"long_ways", c.long_ways}, {"relations", c.relations}};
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

void osm_index_way_cells(std::span<const OsmIndexNode> pts, std::vector<std::uint32_t>& cells, bool& long_way) {
    cells.clear();
    long_way = false;
    if (pts.empty()) return;
    cells.push_back(osm_index_cell(pts[0].lat_e7, pts[0].lon_e7));
    for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
        const OsmIndexNode& a = pts[k];
        const OsmIndexNode& b = pts[k + 1];
        const std::int64_t span_lat = abs64(floor_div(b.lat_e7, kOsmCellE7) - floor_div(a.lat_e7, kOsmCellE7));
        const std::int64_t span_lon = abs64(floor_div(b.lon_e7, kOsmCellE7) - floor_div(a.lon_e7, kOsmCellE7));
        const std::int64_t m = std::max(span_lat, span_lon);
        cells.push_back(osm_index_cell(b.lat_e7, b.lon_e7));
        if (m > kOsmLongSegmentCells) {
            long_way = true;
            continue;
        }
        const std::int64_t steps = 4 * m;
        for (std::int64_t i = 1; i < steps; ++i) {
            const std::int64_t lat = a.lat_e7 + floor_div((static_cast<std::int64_t>(b.lat_e7) - a.lat_e7) * i, steps);
            const std::int64_t lon = a.lon_e7 + floor_div((static_cast<std::int64_t>(b.lon_e7) - a.lon_e7) * i, steps);
            cells.push_back(osm_index_cell(static_cast<std::int32_t>(lat), static_cast<std::int32_t>(lon)));
        }
    }
    std::sort(cells.begin(), cells.end());
    cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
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
    if (auto r = stage_ways(pbf, work, options, counts); !r) return fail(r.error());
    if (auto r = stage_relations(pbf, work, options, counts); !r) return fail(r.error());
    auto ph = hash_pbf(pbf);
    if (!ph) return fail(ph.error());
    if (auto r = write_manifest(work, ph->first, ph->second, counts); !r) return fail(r.error());
    fs::remove_all(dir, ec);
    fs::rename(work, dir, ec);
    if (ec) return fail(io_error("cannot rename into place", dir));
    return counts;
}

// ---- the opened index ---------------------------------------------------------------------------------------------

namespace {

struct Spec {
    const char* name;
    const char (*magic)[8];
    std::uint32_t record_size;
};

}  // namespace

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
    idx->counts_.ways_incomplete = c.value("ways_incomplete", std::uint64_t{0});
    idx->counts_.long_ways = c.value("long_ways", std::uint64_t{0});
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
    // headers, counts and the sizes they imply; the sparse directory of every id-sorted table
    struct TableSpec { Spec s; Table which; std::uint64_t count; bool count_from_header; };
    const TableSpec tables[] = {{{kNodesById, &kMagicNodesById, 16}, NodesById, idx->counts_.nodes, false},
                                {{kTagDir, &kMagicTagDir, 16}, TaggedDir, idx->counts_.tagged_nodes, false},
                                {{kWaysDir, &kMagicWaysDir, 16}, WaysDir, idx->counts_.ways, false},
                                {{kRelsDir, &kMagicRelsDir, 16}, RelsDir, idx->counts_.relations, false},
                                {{kRelMembers, &kMagicRelMembers, 16}, RelMembers, 0, true}};
    for (const TableSpec& t : tables) {
        InFile f;
        if (auto r = f.open(dir / t.s.name); !r) return r.error();
        auto h = read_header(f, *t.s.magic, t.s.record_size, dir / t.s.name);
        if (!h) return h.error();
        const std::uint64_t count = t.count_from_header ? h->count : t.count;
        if (h->count != count || fs::file_size(dir / t.s.name, ec) != kHeaderBytes + count * t.s.record_size)
            return make_error(ErrorCode::Malformed, std::string("osm index: count or size mismatch: ") + t.s.name);
        idx->tables_[t.which].count = count;
        auto firsts = read_page_firsts(dir / t.s.name, count);
        if (!firsts) return firsts.error();
        idx->tables_[t.which].firsts = std::move(*firsts);
    }
    const Spec others[] = {{kNodesByCell, &kMagicNodesByCell, 16}, {kWayByCell, &kMagicWayCell, 16}, {kLongWays, &kMagicLongWays, 8}};
    for (const Spec& s : others) {
        InFile f;
        if (auto r = f.open(dir / s.name); !r) return r.error();
        auto h = read_header(f, *s.magic, s.record_size, dir / s.name);
        if (!h) return h.error();
        if (fs::file_size(dir / s.name, ec) != kHeaderBytes + h->count * s.record_size) return make_error(ErrorCode::Malformed, std::string("osm index: size mismatch: ") + s.name);
        if (s.name == std::string(kNodesByCell) && h->count != idx->counts_.nodes) return make_error(ErrorCode::Malformed, "osm index: nodes_by_cell count mismatch");
        if (s.name == std::string(kLongWays) && h->count != idx->counts_.long_ways) return make_error(ErrorCode::Malformed, "osm index: long_ways count mismatch");
    }
    const auto load_cells = [&](const char* name, const char (&magic)[8], std::vector<CellEntry>& out) -> Result<void> {
        InFile f;
        if (auto r = f.open(dir / name); !r) return r;
        auto h = read_header(f, magic, 16, dir / name);
        if (!h) return h.error();
        if (fs::file_size(dir / name, ec) != kHeaderBytes + h->count * 16) return make_error(ErrorCode::Malformed, std::string("osm index: size mismatch: ") + name);
        out.resize(static_cast<std::size_t>(h->count));
        if (h->count > 0)
            if (auto r = f.read_at(kHeaderBytes, out.data(), out.size() * sizeof(CellEntry)); !r) return r;
        for (std::size_t i = 1; i < out.size(); ++i)
            if (out[i].cell <= out[i - 1].cell) return make_error(ErrorCode::Malformed, std::string("osm index: not sorted: ") + name);
        return {};
    };
    if (auto r = load_cells(kCellsDir, kMagicCells, idx->cells_); !r) return r.error();
    if (auto r = load_cells(kWayCellsDir, kMagicWayCellDir, idx->way_cells_); !r) return r.error();
    return std::shared_ptr<const OsmIndex>(idx);
}

// ---- the reader ---------------------------------------------------------------------------------------------------

struct OsmIndexReader::Impl {
    std::shared_ptr<const OsmIndex> index;
    PageCache cache;
    Table16 nodes, tagged, ways, rels, members;
    InFile by_cell, tag_dat, ways_dat, way_by_cell, long_ways, rels_dat;
    bool opened = false;

    Impl(std::shared_ptr<const OsmIndex> ix, std::uint64_t cache_bytes)
        : index(std::move(ix)),
          cache(cache_bytes / (OsmIndex::kPageRecords * 16)),
          nodes(0, index->dir() / kNodesById, index->tables_[OsmIndex::NodesById].count, index->tables_[OsmIndex::NodesById].firsts),
          tagged(1, index->dir() / kTagDir, index->tables_[OsmIndex::TaggedDir].count, index->tables_[OsmIndex::TaggedDir].firsts),
          ways(2, index->dir() / kWaysDir, index->tables_[OsmIndex::WaysDir].count, index->tables_[OsmIndex::WaysDir].firsts),
          rels(3, index->dir() / kRelsDir, index->tables_[OsmIndex::RelsDir].count, index->tables_[OsmIndex::RelsDir].firsts),
          members(4, index->dir() / kRelMembers, index->tables_[OsmIndex::RelMembers].count, index->tables_[OsmIndex::RelMembers].firsts) {}

    Result<void> ensure_open() {
        if (opened) return {};
        const fs::path& d = index->dir();
        for (Table16* t : {&nodes, &tagged, &ways, &rels, &members})
            if (auto r = t->open(); !r) return r;
        if (auto r = by_cell.open(d / kNodesByCell); !r) return r;
        if (auto r = tag_dat.open(d / kTagDat); !r) return r;
        if (auto r = ways_dat.open(d / kWaysDat); !r) return r;
        if (auto r = way_by_cell.open(d / kWayByCell); !r) return r;
        if (auto r = long_ways.open(d / kLongWays); !r) return r;
        if (auto r = rels_dat.open(d / kRelsDat); !r) return r;
        opened = true;
        return {};
    }
};

OsmIndexReader::OsmIndexReader(std::shared_ptr<const OsmIndex> index, std::uint64_t node_cache_bytes)
    : impl_(std::make_unique<Impl>(std::move(index), node_cache_bytes)) {}
OsmIndexReader::~OsmIndexReader() = default;

std::uint64_t OsmIndexReader::cache_hits() const { return impl_->cache.hits; }
std::uint64_t OsmIndexReader::cache_misses() const { return impl_->cache.misses; }

Result<std::optional<OsmIndexNode>> OsmIndexReader::find_node(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    auto rec = impl_->nodes.find(impl_->cache, id);
    if (!rec) return rec.error();
    if (!rec->has_value()) return std::optional<OsmIndexNode>{};
    return std::optional<OsmIndexNode>(node_of(**rec));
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

Result<OsmIndexTags> OsmIndexReader::node_tags(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    auto rec = impl_->tagged.find(impl_->cache, id);
    if (!rec) return rec.error();
    OsmIndexTags tags;
    if (!rec->has_value()) return tags;
    // tagged_nodes.dat is unframed: read the count, then each string by its length.
    std::uint64_t off = (**rec).val;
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

Result<OsmIndexWay> OsmIndexReader::way_at(std::uint64_t offset) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    auto buf = read_framed(impl_->ways_dat, offset);
    if (!buf) return buf.error();
    Cursor c{buf->data(), buf->data() + buf->size()};
    OsmIndexWay w;
    w.id = static_cast<std::int64_t>(c.u64());
    const std::uint32_t n = c.u32();
    if (c.bad || n > buf->size()) return make_error(ErrorCode::Malformed, "osm index: bad way record");
    w.refs.reserve(n);
    std::int64_t prev = 0;
    for (std::uint32_t i = 0; i < n && !c.bad; ++i) {
        prev += unzigzag(c.varint());
        w.refs.push_back(prev);
    }
    w.tags = get_tag_list(c);
    if (c.bad) return make_error(ErrorCode::Malformed, "osm index: bad way record");
    return w;
}

Result<std::optional<std::uint64_t>> OsmIndexReader::way_offset(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    auto rec = impl_->ways.find(impl_->cache, id);
    if (!rec) return rec.error();
    if (!rec->has_value()) return std::optional<std::uint64_t>{};
    return std::optional<std::uint64_t>((**rec).val);
}

Result<void> OsmIndexReader::way_offsets_in_cell(std::uint32_t cell, std::vector<std::uint64_t>& out) {
    if (auto r = impl_->ensure_open(); !r) return r;
    const auto& cells = impl_->index->way_cells();
    const auto it = std::lower_bound(cells.begin(), cells.end(), cell, [](const OsmIndex::CellEntry& e, std::uint32_t c) { return e.cell < c; });
    if (it == cells.end() || it->cell != cell) return {};
    std::vector<WayCell> recs(it->count);
    if (auto r = impl_->way_by_cell.read_at(kHeaderBytes + it->first * sizeof(WayCell), recs.data(), recs.size() * sizeof(WayCell)); !r) return r;
    for (const WayCell& w : recs) out.push_back(w.offset);
    return {};
}

Result<void> OsmIndexReader::long_way_offsets(std::vector<std::uint64_t>& out) {
    if (auto r = impl_->ensure_open(); !r) return r;
    const std::size_t n = static_cast<std::size_t>(impl_->index->counts().long_ways);
    const std::size_t at = out.size();
    out.resize(at + n);
    return impl_->long_ways.read_at(kHeaderBytes, out.data() + at, n * 8);
}

Result<std::optional<OsmIndexRelation>> OsmIndexReader::find_relation(std::int64_t id) {
    if (auto r = impl_->ensure_open(); !r) return r.error();
    auto rec = impl_->rels.find(impl_->cache, id);
    if (!rec) return rec.error();
    if (!rec->has_value()) return std::optional<OsmIndexRelation>{};
    auto buf = read_framed(impl_->rels_dat, (**rec).val);
    if (!buf) return buf.error();
    Cursor c{buf->data(), buf->data() + buf->size()};
    OsmIndexRelation rel;
    rel.id = static_cast<std::int64_t>(c.u64());
    const std::uint32_t n = c.u32();
    if (c.bad || n > buf->size()) return make_error(ErrorCode::Malformed, "osm index: bad relation record");
    for (std::uint32_t i = 0; i < n && !c.bad; ++i) {
        OsmIndexMember m;
        const std::uint8_t t = c.u8();
        if (t > 2) return make_error(ErrorCode::Malformed, "osm index: bad member type");
        m.type = static_cast<OsmIndexMemberType>(t);
        m.ref = static_cast<std::int64_t>(c.u64());
        m.role = c.str();
        rel.members.push_back(std::move(m));
    }
    rel.tags = get_tag_list(c);
    if (c.bad) return make_error(ErrorCode::Malformed, "osm index: bad relation record");
    return std::optional<OsmIndexRelation>(std::move(rel));
}

Result<void> OsmIndexReader::relations_with_member(OsmIndexMemberType type, std::int64_t ref, std::vector<std::int64_t>& out) {
    if (auto r = impl_->ensure_open(); !r) return r;
    const std::int64_t key = (ref << 2) | static_cast<std::int64_t>(type);
    auto idx = impl_->members.lower_bound(impl_->cache, key);
    if (!idx) return idx.error();
    for (std::uint64_t i = *idx; i < impl_->members.count(); ++i) {
        auto rec = impl_->members.at(impl_->cache, i);
        if (!rec) return rec.error();
        if (rec->key != key) break;
        out.push_back(static_cast<std::int64_t>(rec->val));
    }
    return {};
}

} // namespace g2m::import
