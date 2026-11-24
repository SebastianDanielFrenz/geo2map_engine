#include "g2m/acquire/pmtiles.h"

#include <libdeflate.h>

#include <algorithm>
#include <cstring>
#include <list>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>

namespace g2m {
namespace {

constexpr std::size_t kHeaderSize = 127;
constexpr std::uint64_t kRootWindow = 16384;   // the PMTiles spec keeps header + root directory inside this
constexpr std::uint64_t kMaxVarint = ~std::uint64_t{0};

Error malformed(std::string m) { return make_error(ErrorCode::Malformed, "pmtiles: " + std::move(m)); }

std::uint64_t u64le(const std::uint8_t* p) {
    std::uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
    return v;
}

Result<std::uint64_t> read_varint(std::span<const std::uint8_t> data, std::size_t& pos) {
    std::uint64_t value = 0;
    for (int index = 0; index < 10; ++index) {
        if (pos >= data.size()) return malformed("truncated directory varint");
        const std::uint8_t byte = data[pos++];
        const std::uint64_t payload = byte & 0x7F;
        if (index == 9 && payload > 1) return malformed("directory varint exceeds uint64");
        value |= payload << (7 * index);
        if (byte < 0x80) {
            if (index > 0 && payload == 0) return malformed("non-canonical directory varint");
            return value;
        }
    }
    return malformed("directory varint exceeds 10 bytes");
}

// Section sanity as in the Python reference's _check_section.
Result<void> check_section(std::uint64_t offset, std::uint64_t length, std::uint64_t archive_size, const char* name, bool optional) {
    if (length == 0) {
        if (optional) return {};
        return malformed(std::string(name) + " section is empty");
    }
    if (offset < kHeaderSize) return malformed(std::string(name) + " section overlaps the header");
    if (offset > archive_size || length > archive_size - offset) return malformed(std::string(name) + " section extends beyond archive");
    return {};
}

Result<PmtilesHeader> parse_header(std::span<const std::uint8_t> h, std::uint64_t archive_size, const PmtilesLimits& limits) {
    if (h.size() < kHeaderSize) return make_error(ErrorCode::Truncated, "pmtiles: header must be 127 bytes");
    if (std::memcmp(h.data(), "PMTiles", 7) != 0) return make_error(ErrorCode::BadMagic, "pmtiles: bad magic");
    if (h[7] != 3) return make_error(ErrorCode::Unsupported, "pmtiles: version " + std::to_string(h[7]) + " is unsupported; expected v3");
    PmtilesHeader out;
    out.root_offset = u64le(&h[8]);       out.root_length = u64le(&h[16]);
    out.metadata_offset = u64le(&h[24]);  out.metadata_length = u64le(&h[32]);
    out.leaf_offset = u64le(&h[40]);      out.leaf_length = u64le(&h[48]);
    out.tile_offset = u64le(&h[56]);      out.tile_length = u64le(&h[64]);
    out.addressed_tiles = u64le(&h[72]);  out.tile_entries = u64le(&h[80]);  out.tile_contents = u64le(&h[88]);
    if (h[96] > 1) return malformed("invalid clustered flag");
    out.clustered = h[96] == 1;
    out.internal_compression = h[97];
    out.tile_compression = h[98];
    out.tile_type = h[99];
    out.min_zoom = h[100];
    out.max_zoom = h[101];
    // bounding box and centre are not needed by acquisition
    if (out.tile_type != 4) return make_error(ErrorCode::Unsupported, "pmtiles: tile type " + std::to_string(out.tile_type) + " is not WebP (4)");
    if (out.internal_compression != 1 && out.internal_compression != 2)
        return make_error(ErrorCode::Unsupported, "pmtiles: unsupported internal compression " + std::to_string(out.internal_compression));
    if (out.tile_compression != 1 && out.tile_compression != 2)
        return make_error(ErrorCode::Unsupported, "pmtiles: unsupported tile compression " + std::to_string(out.tile_compression));
    if (out.min_zoom > out.max_zoom) return malformed("header minimum zoom exceeds maximum zoom");
    if (out.max_zoom > 31) return malformed("header zoom exceeds uint64 TileID range");
    if (archive_size == 0 || archive_size > static_cast<std::uint64_t>(limits.max_archive_bytes))
        return make_error(ErrorCode::LimitExceeded, "pmtiles: archive size " + std::to_string(archive_size) + " is outside 1.." + std::to_string(limits.max_archive_bytes));
    if (auto r = check_section(out.root_offset, out.root_length, archive_size, "root directory", false); !r) return r.error();
    if (out.root_offset < kHeaderSize || out.root_length > kRootWindow || out.root_offset > kRootWindow - out.root_length)
        return malformed("root directory must be contained in archive bytes 127..16383");
    if (out.root_length > static_cast<std::uint64_t>(limits.max_root_bytes)) return malformed("root directory exceeds the 16 KiB limit");
    if (auto r = check_section(out.metadata_offset, out.metadata_length, archive_size, "metadata", false); !r) return r.error();
    if (auto r = check_section(out.leaf_offset, out.leaf_length, archive_size, "leaf directories", true); !r) return r.error();
    if (auto r = check_section(out.tile_offset, out.tile_length, archive_size, "tile data", true); !r) return r.error();
    struct Sec { std::uint64_t a, b; const char* name; };
    std::vector<Sec> secs;
    for (const Sec& s : {Sec{out.root_offset, out.root_offset + out.root_length, "root"},
                         Sec{out.metadata_offset, out.metadata_offset + out.metadata_length, "metadata"},
                         Sec{out.leaf_offset, out.leaf_offset + out.leaf_length, "leaf"},
                         Sec{out.tile_offset, out.tile_offset + out.tile_length, "tile data"}})
        if (s.b > s.a) secs.push_back(s);
    std::sort(secs.begin(), secs.end(), [](const Sec& x, const Sec& y) { return x.a < y.a; });
    for (std::size_t i = 1; i < secs.size(); ++i)
        if (secs[i].a < secs[i - 1].b) return malformed(std::string("sections overlap: ") + secs[i - 1].name + " and " + secs[i].name);
    return out;
}

Result<std::vector<std::uint8_t>> inflate_section(std::span<const std::uint8_t> data, std::uint8_t compression, std::uint64_t maximum, const char* what) {
    if (compression == 1) {
        if (data.size() > maximum) return make_error(ErrorCode::LimitExceeded, std::string("pmtiles: ") + what + " exceeds " + std::to_string(maximum) + " byte limit");
        return std::vector<std::uint8_t>(data.begin(), data.end());
    }
    auto r = gunzip_bounded(data, maximum);
    if (!r) return make_error(r.error().code, std::string("pmtiles: ") + what + ": " + r.error().message);
    return r;
}

// Entry bounds as in the Python reference's _directory().
Result<void> check_entries(const std::vector<PmtilesEntry>& entries, const PmtilesHeader& h, bool is_root) {
    for (const PmtilesEntry& e : entries) {
        const std::uint64_t bound = e.run_length == 0 ? h.leaf_length : h.tile_length;
        if (e.offset > bound || e.length > bound - e.offset) return malformed(std::string(is_root ? "root" : "leaf") + " entry points outside its section");
        if (is_root && e.run_length == 0 && h.leaf_length == 0) return malformed("root references a leaf directory but archive has no leaf section");
        if (e.run_length != 0 && e.tile_id + (e.run_length - 1) < e.tile_id) return malformed("tile run overflows uint64 TileID");
    }
    return {};
}

const PmtilesEntry* find_entry(const std::vector<PmtilesEntry>& entries, std::uint64_t tile_id) {
    if (entries.empty()) return nullptr;
    std::size_t lo = 0, hi = entries.size();   // first entry with id > tile_id
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (entries[mid].tile_id <= tile_id) lo = mid + 1; else hi = mid;
    }
    if (lo == 0) return nullptr;
    const PmtilesEntry& e = entries[lo - 1];
    if (e.run_length == 0 || tile_id - e.tile_id < e.run_length) return &e;
    return nullptr;
}

} // namespace

// ---- Hilbert ids ---------------------------------------------------------------------------------------------

namespace {
void rotate(std::int64_t n, std::int64_t& x, std::int64_t& y, std::int64_t rx, std::int64_t ry) {
    if (ry == 0) {
        if (rx != 0) { x = n - 1 - x; y = n - 1 - y; }
        std::swap(x, y);
    }
}
} // namespace

Result<std::uint64_t> pmtiles_zxy_to_tile_id(unsigned z, std::uint32_t x, std::uint32_t y) {
    if (z > 31 || (std::uint64_t{x} >> z) != 0 || (std::uint64_t{y} >> z) != 0)
        return make_error(ErrorCode::InvalidArgument, "pmtiles: invalid XYZ coordinate " + std::to_string(z) + "/" + std::to_string(x) + "/" + std::to_string(y));
    std::uint64_t result = ((std::uint64_t{1} << (2 * z)) - 1) / 3;
    std::int64_t tx = x, ty = y;
    for (int a = static_cast<int>(z) - 1; a >= 0; --a) {
        const std::int64_t scale = std::int64_t{1} << a;
        const std::int64_t rx = tx & scale, ry = ty & scale;
        result += static_cast<std::uint64_t>((3 * rx) ^ ry) << a;
        rotate(scale, tx, ty, rx, ry);
    }
    return result;
}

Result<Zxy> pmtiles_tile_id_to_zxy(std::uint64_t tile_id) {
    unsigned z = 0;
    std::uint64_t acc = 0;
    while (z <= 31 && tile_id >= acc + (std::uint64_t{1} << (2 * z))) {
        acc += std::uint64_t{1} << (2 * z);
        ++z;
    }
    if (z > 31) return make_error(ErrorCode::InvalidArgument, "pmtiles: TileID zoom exceeds the PMTiles v3 uint64 range");
    std::uint64_t position = tile_id - acc;
    std::int64_t x = 0, y = 0;
    for (std::int64_t scale = 1; scale < (std::int64_t{1} << z); scale <<= 1) {
        const std::int64_t rx = static_cast<std::int64_t>(position / 2) & scale;
        const std::int64_t ry = static_cast<std::int64_t>(position ^ static_cast<std::uint64_t>(rx)) & scale;
        rotate(scale, x, y, rx, ry);
        x += rx;
        y += ry;
        position >>= 1;
    }
    return Zxy{z, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y)};
}

// ---- gzip ----------------------------------------------------------------------------------------------------

Result<std::vector<std::uint8_t>> gunzip_bounded(std::span<const std::uint8_t> data, std::uint64_t max_output) {
    libdeflate_decompressor* d = libdeflate_alloc_decompressor();
    if (!d) return make_error(ErrorCode::Io, "gzip: out of memory");
    std::vector<std::uint8_t> out;
    std::size_t cap = std::min<std::uint64_t>(std::max<std::uint64_t>(data.size() * 4, 4096), max_output + 1);
    Result<std::vector<std::uint8_t>> result = make_error(ErrorCode::Malformed, "gzip: invalid data");
    for (;;) {
        out.assign(cap, 0);
        std::size_t in_used = 0, out_used = 0;
        const libdeflate_result rc = libdeflate_gzip_decompress_ex(d, data.data(), data.size(), out.data(), out.size(), &in_used, &out_used);
        if (rc == LIBDEFLATE_SUCCESS) {
            if (out_used > max_output) { result = make_error(ErrorCode::LimitExceeded, "gzip: decompressed data exceeds " + std::to_string(max_output) + " byte limit"); break; }
            if (in_used != data.size()) { result = make_error(ErrorCode::Malformed, "gzip: trailing data after the gzip stream"); break; }
            out.resize(out_used);
            result = std::move(out);
            break;
        }
        if (rc == LIBDEFLATE_INSUFFICIENT_SPACE) {
            if (cap > max_output) { result = make_error(ErrorCode::LimitExceeded, "gzip: decompressed data exceeds " + std::to_string(max_output) + " byte limit"); break; }
            cap = static_cast<std::size_t>(std::min<std::uint64_t>(std::uint64_t{cap} * 4, max_output + 1));
            continue;
        }
        result = make_error(rc == LIBDEFLATE_SHORT_OUTPUT ? ErrorCode::Truncated : ErrorCode::Malformed, "gzip: invalid or truncated data");
        break;
    }
    libdeflate_free_decompressor(d);
    return result;
}

// ---- directories ---------------------------------------------------------------------------------------------

Result<std::vector<PmtilesEntry>> decode_pmtiles_directory(std::span<const std::uint8_t> raw, std::uint64_t max_entries) {
    std::size_t pos = 0;
    auto count_r = read_varint(raw, pos);
    if (!count_r) return count_r.error();
    const std::uint64_t count = *count_r;
    if (count == 0 || count > max_entries) return malformed("directory decoded-entry budget exceeded (count " + std::to_string(count) + ")");
    // Every entry needs at least four varint bytes, so a count the data cannot hold is rejected before allocating.
    if (count > raw.size()) return make_error(ErrorCode::Truncated, "pmtiles: directory is shorter than its entry count");
    std::vector<PmtilesEntry> entries(static_cast<std::size_t>(count));
    std::uint64_t last_id = 0;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        auto delta = read_varint(raw, pos);
        if (!delta) return delta.error();
        if (*delta > kMaxVarint - last_id) return malformed("directory TileID delta overflows uint64");
        last_id += *delta;
        if (i > 0 && last_id <= entries[i - 1].tile_id) return malformed("directory TileIDs are not strictly increasing");
        entries[i].tile_id = last_id;
    }
    for (auto& e : entries) {
        auto v = read_varint(raw, pos);
        if (!v) return v.error();
        e.run_length = *v;
    }
    for (auto& e : entries) {
        auto v = read_varint(raw, pos);
        if (!v) return v.error();
        if (*v == 0) return malformed("directory entry length must be positive");
        e.length = *v;
    }
    for (std::size_t i = 0; i < entries.size(); ++i) {
        auto v = read_varint(raw, pos);
        if (!v) return v.error();
        if (i > 0 && *v == 0) {
            entries[i].offset = entries[i - 1].offset + entries[i - 1].length;
        } else {
            if (*v == 0) return malformed("first directory offset cannot use the contiguous marker");
            entries[i].offset = *v - 1;
        }
    }
    for (std::size_t i = 0; i < entries.size(); ++i) {
        if (entries[i].run_length != 0 && i + 1 < entries.size() && entries[i].tile_id + entries[i].run_length > entries[i + 1].tile_id)
            return malformed("directory tile runs overlap the next TileID");
    }
    if (pos != raw.size()) return malformed("directory has trailing bytes");
    return entries;
}

// ---- reader --------------------------------------------------------------------------------------------------

struct PmtilesReader::Impl {
    IRangeSource* source = nullptr;
    PmtilesLimits limits;
    std::uint64_t cache_cap = 0;
    PmtilesHeader header;
    std::string metadata;
    Sha256::Digest identity{};
    std::vector<PmtilesEntry> root;

    mutable std::mutex mu;   // guards the cache and the counters below
    struct CacheEntry {
        std::shared_ptr<const std::vector<PmtilesEntry>> entries;
        std::uint64_t bytes = 0;
        std::list<std::pair<std::uint64_t, std::uint64_t>>::iterator lru;
    };
    std::map<std::pair<std::uint64_t, std::uint64_t>, CacheEntry> cache;
    std::list<std::pair<std::uint64_t, std::uint64_t>> lru;   // front = most recent
    std::uint64_t cache_bytes = 0;
    PmtilesReadStats stats;

    Result<std::shared_ptr<const std::vector<PmtilesEntry>>> leaf(std::uint64_t offset, std::uint64_t length) {
        const auto key = std::make_pair(offset, length);
        {
            std::lock_guard lock(mu);
            if (const auto it = cache.find(key); it != cache.end()) {
                lru.splice(lru.begin(), lru, it->second.lru);
                ++stats.directory_cache_hits;
                return it->second.entries;
            }
        }
        if (length > static_cast<std::uint64_t>(limits.max_leaf_directory_bytes))
            return make_error(ErrorCode::LimitExceeded, "pmtiles: leaf directory exceeds " + std::to_string(limits.max_leaf_directory_bytes) + " byte limit");
        auto raw = source->read(header.leaf_offset + offset, length);
        if (!raw) return raw.error();
        if (raw->size() != length) return make_error(ErrorCode::Truncated, "pmtiles: truncated leaf directory");
        auto inflated = inflate_section(*raw, header.internal_compression, static_cast<std::uint64_t>(limits.max_directory_bytes), "leaf directory");
        if (!inflated) return inflated.error();
        auto entries = decode_pmtiles_directory(*inflated, static_cast<std::uint64_t>(limits.max_directory_entries));
        if (!entries) return entries.error();
        if (auto ok = check_entries(*entries, header, false); !ok) return ok.error();
        const std::uint64_t bytes = entries->size() * sizeof(PmtilesEntry) + 64;
        auto shared = std::make_shared<const std::vector<PmtilesEntry>>(std::move(*entries));
        std::lock_guard lock(mu);
        ++stats.directory_reads;
        if (cache.find(key) == cache.end() && bytes <= cache_cap) {
            while (cache_bytes + bytes > cache_cap && !lru.empty()) {
                const auto victim = lru.back();
                cache_bytes -= cache[victim].bytes;
                cache.erase(victim);
                lru.pop_back();
            }
            lru.push_front(key);
            cache.emplace(key, CacheEntry{shared, bytes, lru.begin()});
            cache_bytes += bytes;
        }
        return shared;
    }
};

PmtilesReader::PmtilesReader(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
PmtilesReader::~PmtilesReader() = default;

const PmtilesHeader& PmtilesReader::header() const { return impl_->header; }
const std::string& PmtilesReader::metadata_json() const { return impl_->metadata; }
const Sha256::Digest& PmtilesReader::identity_sha256() const { return impl_->identity; }
const std::vector<PmtilesEntry>& PmtilesReader::root_entries() const { return impl_->root; }
PmtilesReadStats PmtilesReader::stats() const {
    std::lock_guard lock(impl_->mu);
    return impl_->stats;
}

Result<std::unique_ptr<PmtilesReader>> PmtilesReader::open(IRangeSource& source, const PmtilesLimits& limits, std::uint64_t directory_cache_bytes) {
    auto first = source.read(0, kRootWindow);
    if (!first) return first.error();
    if (first->size() < kHeaderSize) return make_error(ErrorCode::Truncated, "pmtiles: file is shorter than the 127-byte header");
    const std::int64_t known = source.total_size();
    const std::uint64_t archive_size = known >= 0 ? static_cast<std::uint64_t>(known) : first->size();
    auto header = parse_header(*first, archive_size, limits);
    if (!header) return header.error();

    auto impl = std::make_unique<Impl>();
    impl->source = &source;
    impl->limits = limits;
    impl->cache_cap = directory_cache_bytes;
    impl->header = *header;
    const PmtilesHeader& h = impl->header;

    if (h.root_offset + h.root_length > first->size()) return make_error(ErrorCode::Truncated, "pmtiles: truncated root directory");
    const std::span<const std::uint8_t> root_raw(first->data() + h.root_offset, static_cast<std::size_t>(h.root_length));
    std::vector<std::uint8_t> meta_raw;
    if (h.metadata_length > static_cast<std::uint64_t>(limits.max_directory_bytes))
        return make_error(ErrorCode::LimitExceeded, "pmtiles: metadata exceeds " + std::to_string(limits.max_directory_bytes) + " byte limit");
    if (h.metadata_offset + h.metadata_length <= first->size()) {
        meta_raw.assign(first->begin() + static_cast<std::ptrdiff_t>(h.metadata_offset), first->begin() + static_cast<std::ptrdiff_t>(h.metadata_offset + h.metadata_length));
    } else {
        auto m = source.read(h.metadata_offset, h.metadata_length);
        if (!m) return m.error();
        if (m->size() != h.metadata_length) return make_error(ErrorCode::Truncated, "pmtiles: truncated metadata");
        meta_raw = std::move(*m);
    }

    Sha256 sha;
    sha.update(first->data(), kHeaderSize);
    sha.update(root_raw.data(), root_raw.size());
    sha.update(meta_raw.data(), meta_raw.size());
    impl->identity = sha.finish();

    auto root_dir = inflate_section(root_raw, h.internal_compression, static_cast<std::uint64_t>(limits.max_directory_bytes), "root directory");
    if (!root_dir) return root_dir.error();
    auto root = decode_pmtiles_directory(*root_dir, static_cast<std::uint64_t>(limits.max_directory_entries));
    if (!root) return root.error();
    if (auto ok = check_entries(*root, h, true); !ok) return ok.error();
    impl->root = std::move(*root);

    auto meta = inflate_section(meta_raw, h.internal_compression, static_cast<std::uint64_t>(limits.max_directory_bytes), "metadata");
    if (!meta) return meta.error();
    impl->metadata.assign(meta->begin(), meta->end());
    const auto parsed = nlohmann::json::parse(impl->metadata, nullptr, /*allow_exceptions=*/false);
    if (parsed.is_discarded() || !parsed.is_object()) return malformed("metadata must be a JSON object");
    return std::unique_ptr<PmtilesReader>(new PmtilesReader(std::move(impl)));
}

Result<std::vector<PmtilesEntry>> PmtilesReader::leaf_entries(std::uint64_t offset, std::uint64_t length) {
    auto l = impl_->leaf(offset, length);
    if (!l) return l.error();
    return **l;
}

Result<std::optional<PmtilesTileRef>> PmtilesReader::locate(std::uint64_t tile_id) {
    const PmtilesEntry* entry = find_entry(impl_->root, tile_id);
    std::shared_ptr<const std::vector<PmtilesEntry>> held;   // keeps the directory the entry points into alive
    for (int level = 1;; ++level) {
        if (!entry) return std::optional<PmtilesTileRef>{};
        if (entry->run_length != 0)
            return std::optional<PmtilesTileRef>{PmtilesTileRef{impl_->header.tile_offset + entry->offset, entry->length}};
        if (level > impl_->limits.max_leaf_depth)
            return make_error(ErrorCode::LimitExceeded, "pmtiles: leaf directory recursion exceeds " + std::to_string(impl_->limits.max_leaf_depth));
        auto leaf = impl_->leaf(entry->offset, entry->length);
        if (!leaf) return leaf.error();
        held = std::move(*leaf);
        entry = find_entry(*held, tile_id);
    }
}

Result<std::vector<std::optional<std::vector<std::uint8_t>>>> PmtilesReader::read_tiles(std::span<const std::uint64_t> tile_ids, const ReadPlanParams& plan) {
    std::vector<std::optional<PmtilesTileRef>> refs(tile_ids.size());
    std::vector<PmtilesTileRef> unique;
    for (std::size_t i = 0; i < tile_ids.size(); ++i) {
        auto ref = locate(tile_ids[i]);
        if (!ref) return ref.error();
        refs[i] = *ref;
        if (*ref) {
            if (ref->value().length > static_cast<std::uint64_t>(impl_->limits.max_tile_bytes))
                return make_error(ErrorCode::LimitExceeded, "pmtiles: compressed tile blob exceeds " + std::to_string(impl_->limits.max_tile_bytes) + " byte limit");
            unique.push_back(ref->value());
        }
    }
    std::sort(unique.begin(), unique.end(), [](const auto& a, const auto& b) { return a.file_offset != b.file_offset ? a.file_offset < b.file_offset : a.length < b.length; });
    unique.erase(std::unique(unique.begin(), unique.end()), unique.end());

    // Merge into ranges; keep each range's covered refs.
    struct Group { std::uint64_t first = 0, last = 0; std::vector<PmtilesTileRef> members; };
    std::vector<Group> groups;
    const std::uint64_t gap = static_cast<std::uint64_t>(std::max<std::int64_t>(plan.range_merge_gap_bytes, 0));
    const std::uint64_t max_range = static_cast<std::uint64_t>(std::max<std::int64_t>(plan.max_range_bytes, 1));
    for (const auto& r : unique) {
        const std::uint64_t end = r.file_offset + r.length;
        if (!groups.empty()) {
            Group& g = groups.back();
            const std::uint64_t new_last = std::max(g.last, end);
            if (r.file_offset <= g.last + gap && new_last - g.first <= max_range) {
                g.last = new_last;
                g.members.push_back(r);
                continue;
            }
        }
        groups.push_back(Group{r.file_offset, end, {r}});
    }

    std::uint64_t planned_total = 0, planned_done = 0;
    for (const Group& g : groups) planned_total += g.last - g.first;
    if (plan.on_progress) plan.on_progress(0, planned_total);
    std::map<std::pair<std::uint64_t, std::uint64_t>, std::vector<std::uint8_t>> decoded;
    for (const Group& g : groups) {
        // A single tile larger than max_range is read as its own range; the source enforces its own cap.
        auto bytes = impl_->source->read(g.first, g.last - g.first);
        if (!bytes) return bytes.error();
        if (bytes->size() != g.last - g.first) return make_error(ErrorCode::Truncated, "pmtiles: truncated tile data");
        {
            std::lock_guard lock(impl_->mu);
            ++impl_->stats.tile_range_reads;
            impl_->stats.tile_range_bytes += bytes->size();
        }
        planned_done += bytes->size();
        if (plan.on_progress) plan.on_progress(planned_done, planned_total);
        for (const auto& m : g.members) {
            const std::span<const std::uint8_t> stored(bytes->data() + (m.file_offset - g.first), static_cast<std::size_t>(m.length));
            auto tile = inflate_section(stored, impl_->header.tile_compression, static_cast<std::uint64_t>(impl_->limits.max_tile_bytes), "WebP tile");
            if (!tile) return tile.error();
            if (tile->size() < 12 || std::memcmp(tile->data(), "RIFF", 4) != 0 || std::memcmp(tile->data() + 8, "WEBP", 4) != 0)
                return malformed("tile payload does not have a WebP RIFF signature");
            decoded.emplace(std::make_pair(m.file_offset, m.length), std::move(*tile));
        }
    }
    std::vector<std::optional<std::vector<std::uint8_t>>> out(tile_ids.size());
    for (std::size_t i = 0; i < refs.size(); ++i)
        if (refs[i]) out[i] = decoded.at({refs[i]->file_offset, refs[i]->length});
    return out;
}

} // namespace g2m
