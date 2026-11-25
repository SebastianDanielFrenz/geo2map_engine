#include "g2m/acquire/mapterhorn.h"

#include <atomic>

#include "g2m/acquire/range_source.h"
#include "g2m/acquire/webp_decode.h"
#include "g2m/core/det_math.h"
#include "g2m/core/geo/utm.h"
#include "g2m/core/raster.h"
#include "g2m/decode/terrarium_dem.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/tile_container.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>

namespace g2m {
namespace {

using json = nlohmann::json;

bool is_remote_changed(const Error& e) {
    return e.code == ErrorCode::HashMismatch && e.message.rfind("remote changed", 0) == 0;
}

constexpr double kPi = det::kPi;

} // namespace

Result<MapterhornIndex> parse_mapterhorn_index(std::span<const std::uint8_t> bytes) {
    const json j = json::parse(bytes.begin(), bytes.end(), nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("items") || !j["items"].is_array())
        return make_error(ErrorCode::Malformed, "mapterhorn index: not an object with an items array");
    MapterhornIndex out;
    out.version = j.value("version", std::string());
    for (const auto& e : j["items"]) {
        if (!e.is_object()) return make_error(ErrorCode::Malformed, "mapterhorn index: item is not an object");
        MapterhornArchive a;
        const auto text = [&](const char* k, std::string& dst) {
            if (!e.contains(k) || !e[k].is_string()) return false;
            dst = e[k].get<std::string>();
            return true;
        };
        const auto num = [&](const char* k, double& dst) {
            if (!e.contains(k) || !e[k].is_number()) return false;
            dst = e[k].get<double>();
            return true;
        };
        double size = 0, minz = 0, maxz = 0;
        if (!text("name", a.name) || !text("url", a.url) || !num("size", size) || !num("min_lon", a.min_lon) ||
            !num("min_lat", a.min_lat) || !num("max_lon", a.max_lon) || !num("max_lat", a.max_lat) ||
            !num("min_zoom", minz) || !num("max_zoom", maxz))
            return make_error(ErrorCode::Malformed, "mapterhorn index: an item lacks a required key");
        text("md5sum", a.md5sum);
        if (size < 0 || minz < 0 || maxz < minz || maxz > 30 || (a.url.rfind("https://", 0) != 0 && a.url.rfind("http://", 0) != 0))
            return make_error(ErrorCode::Malformed, "mapterhorn index: item '" + a.name + "' out of range");
        a.size = static_cast<std::uint64_t>(size);
        a.min_zoom = static_cast<int>(minz);
        a.max_zoom = static_cast<int>(maxz);
        out.archives.push_back(std::move(a));
    }
    if (out.archives.empty()) return make_error(ErrorCode::Malformed, "mapterhorn index: no archives");
    return out;
}

const MapterhornArchive* choose_mapterhorn_archive(const MapterhornIndex& index, double min_lon, double min_lat,
                                                   double max_lon, double max_lat, int zoom_cap) {
    const MapterhornArchive* best = nullptr;
    int best_zoom = -1;
    for (const auto& a : index.archives) {
        if (a.min_zoom > zoom_cap) continue;
        if (min_lon < a.min_lon || max_lon > a.max_lon || min_lat < a.min_lat || max_lat > a.max_lat) continue;
        const int z = std::min(zoom_cap, a.max_zoom);
        if (!best || z > best_zoom || (z == best_zoom && (a.size < best->size || (a.size == best->size && a.name < best->name)))) {
            best = &a;
            best_zoom = z;
        }
    }
    return best;
}

Result<LonLatBox> key_lonlat_box(const TileKey& key, double margin_m) {
    if (!key.valid()) return make_error(ErrorCode::InvalidArgument, "mapterhorn: invalid key");
    const geo::Utm utm;
    const double e0 = static_cast<double>(key.min_easting()) - margin_m;
    const double n0 = static_cast<double>(key.min_northing()) - margin_m;
    const double size = static_cast<double>(key.size_m()) + 2 * margin_m;
    LonLatBox b{1e9, 1e9, -1e9, -1e9};
    for (int i = 0; i <= 2; ++i)
        for (int k = 0; k <= 2; ++k) {
            const auto ll = utm.reverse(key.zone, e0 + size * i / 2.0, n0 + size * k / 2.0);
            b.min_lon = std::min(b.min_lon, ll.lon);
            b.max_lon = std::max(b.max_lon, ll.lon);
            b.min_lat = std::min(b.min_lat, ll.lat);
            b.max_lat = std::max(b.max_lat, ll.lat);
        }
    return b;
}

struct MapterhornAcquirer::Impl {
    IFetcher& fetcher;
    AcquisitionStore& store;
    TileStore& raw;
    MapterhornConfig cfg;
    SourceLimits lim;
    MapterhornIndex index;
    std::string index_version;

    struct Open {
        std::unique_ptr<FetcherRangeSource> range;
        std::unique_ptr<PmtilesReader> reader;
        SourcePin pin;
    };
    std::map<std::string, Open> open;
    std::vector<SourcePin> pin_list;
    bool frozen = false;
    std::string reason;
    std::uint64_t index_requests = 0, index_bytes = 0;
    std::mutex mu;

    Impl(IFetcher& f, AcquisitionStore& s, TileStore& r, MapterhornConfig c)
        : fetcher(f), store(s), raw(r), cfg(std::move(c)), lim(cfg.limits.for_source(cfg.source.id)) {}

    Result<std::vector<std::uint8_t>> fetch_whole(const std::string& url, std::int64_t now, const char* what) {
        FetchRequest req(url);
        req.user_agent = cfg.limits.user_agent_header();
        req.timeout_s = static_cast<std::uint32_t>(lim.request_timeout_s);
        req.max_body_bytes = static_cast<std::uint64_t>(lim.max_range_bytes) * 4;
        ++index_requests;
        auto r = fetcher.fetch(req);
        if (!r) return r.error();
        index_bytes += r->body.size();
        if (r->http_status != 200) return make_error(ErrorCode::Io, std::string(what) + ": HTTP " + std::to_string(r->http_status));
        auto h = store.put_origin(r->body, now);
        if (!h) return h.error();
        if (auto rf = store.record_fetch(cfg.source.id, url, *h, r->etag, r->http_status, now); !rf) return rf.error();
        // The index and the attribution catalogue are small and name what a world was built from (the credits read the
        // latter): pinned, so the eviction cap never removes them.
        if (auto pr = store.pin_origin(*h); !pr) return pr.error();
        return std::move(r->body);
    }

    Result<Open*> open_archive(const MapterhornArchive& a, std::int64_t now) {
        if (auto it = open.find(a.name); it != open.end()) return &it->second;
        Open o;
        RangeSourceConfig rc;
        rc.url = a.url;
        rc.user_agent = cfg.limits.user_agent_header();
        rc.timeout_s = static_cast<std::uint32_t>(lim.request_timeout_s);
        rc.max_range_bytes = static_cast<std::uint64_t>(lim.max_range_bytes);
        const auto expected = cfg.expected_pins.find(a.name);
        if (expected != cfg.expected_pins.end()) {
            // The world started with this archive: its validators are sent from the very first read, so a replaced
            // archive answers 412 instead of being learned as the new truth.
            const json d = json::parse(expected->second.detail, nullptr, false);
            if (d.is_object() && d.contains("etag") && d["etag"].is_string()) rc.pinned_etag = d["etag"].get<std::string>();
            if (d.is_object() && d.contains("size") && d["size"].is_number_integer()) rc.pinned_size = d["size"].get<std::int64_t>();
        }
        o.range = std::make_unique<FetcherRangeSource>(fetcher, rc);
        auto reader = PmtilesReader::open(*o.range, cfg.limits.pmtiles, static_cast<std::uint64_t>(lim.directory_cache_bytes));
        if (!reader) return reader.error();
        o.reader = std::move(*reader);
        if (expected != cfg.expected_pins.end() && expected->second.identity != o.reader->identity_sha256())
            return make_error(ErrorCode::HashMismatch, "remote changed: archive '" + a.name + "' no longer has the identity this world pinned");
        const PmtilesHeader& h = o.reader->header();
        if (h.tile_type != 4) return make_error(ErrorCode::Unsupported, "mapterhorn: archive '" + a.name + "' is not WebP");
        json detail;
        detail["name"] = a.name;
        detail["url"] = a.url;
        detail["etag"] = o.range->etag();
        detail["size"] = o.range->total_size();
        detail["md5sum"] = a.md5sum;
        detail["index_version"] = index.version;
        detail["min_zoom"] = h.min_zoom;
        detail["max_zoom"] = h.max_zoom;
        auto pin = store.put_source_pin(cfg.source.id + ":" + a.name, o.reader->identity_sha256(), detail.dump(), now);
        if (!pin) return pin.error();
        o.pin = *pin;
        pin_list.push_back(o.pin);
        return &open.emplace(a.name, std::move(o)).first->second;
    }

    // Freezing is remembered in the acquisition store, so a restart does not forget it (plan 5.5).
    Result<AcquireOutcome> freeze(const Error& e, std::int64_t pin_id, std::int64_t now) {
        frozen = true;
        reason = e.message;
        json detail;
        detail["reason"] = e.message;
        auto ev = store.record_source_event(cfg.source.id, pin_id, "frozen", detail.dump(), now);
        if (!ev) return ev.error();
        return AcquireOutcome::Frozen;
    }

    static void xyz_range(double min_lon, double min_lat, double max_lon, double max_lat, int z, std::int64_t& x0,
                          std::int64_t& x1, std::int64_t& y0, std::int64_t& y1) {
        const double world = static_cast<double>(std::int64_t{1} << z);
        const auto fx = [&](double lon) { return (lon + 180.0) / 360.0 * world; };
        const auto fy = [&](double lat) {
            return (1.0 - det::asinh(det::tan(lat * kPi / 180.0)) / kPi) * 0.5 * world;
        };
        const std::int64_t last = (std::int64_t{1} << z) - 1;
        x0 = std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor(fx(min_lon))), 0, last);
        x1 = std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor(fx(max_lon))), 0, last);
        y0 = std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor(fy(max_lat))), 0, last);
        y1 = std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor(fy(min_lat))), 0, last);
    }

    std::atomic<bool> busy{false};
    std::atomic<std::uint64_t> bytes_done{0}, bytes_total{0};

    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now) {
        struct BusyGuard {
            Impl& im;
            explicit BusyGuard(Impl& i) : im(i) { im.bytes_done = 0; im.bytes_total = 0; im.busy = true; }
            ~BusyGuard() { im.busy = false; }
        } guard(*this);
        return acquire_key(key, now);
    }

    Result<AcquireOutcome> acquire_key(const TileKey& key, std::int64_t now) {
        if (auto have = store.find_ledger(cfg.source.id, key.packed()); !have) return have.error();
        else if (*have) return AcquireOutcome::AlreadyPresent;
        if (frozen) return AcquireOutcome::Frozen;

        auto box = key_lonlat_box(key, cfg.sampling_margin_m);
        if (!box) return box.error();
        const MapterhornArchive* arch = choose_mapterhorn_archive(index, box->min_lon, box->min_lat, box->max_lon, box->max_lat,
                                                                  cfg.source.max_zoom);
        if (!arch) return make_error(ErrorCode::NotFound, "mapterhorn: no archive covers the key");
        auto opened = open_archive(*arch, now);
        if (!opened) {
            if (is_remote_changed(opened.error())) return freeze(opened.error(), 0, now);
            return opened.error();
        }
        Open& o = **opened;
        const int zoom = std::min(cfg.source.max_zoom, static_cast<int>(o.reader->header().max_zoom));
        if (zoom < o.reader->header().min_zoom) return make_error(ErrorCode::NotFound, "mapterhorn: archive has no usable zoom");
        std::int64_t x0, x1, y0, y1;
        xyz_range(box->min_lon, box->min_lat, box->max_lon, box->max_lat, zoom, x0, x1, y0, y1);
        const std::int64_t count = (x1 - x0 + 1) * (y1 - y0 + 1);
        if (count <= 0 || count > 64) return make_error(ErrorCode::LimitExceeded, "mapterhorn: key needs " + std::to_string(count) + " tiles");

        std::vector<std::uint64_t> ids;
        std::vector<std::pair<std::int64_t, std::int64_t>> xy;
        for (std::int64_t y = y0; y <= y1; ++y)
            for (std::int64_t x = x0; x <= x1; ++x) {
                auto id = pmtiles_zxy_to_tile_id(static_cast<unsigned>(zoom), static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
                if (!id) return id.error();
                ids.push_back(*id);
                xy.emplace_back(x, y);
            }
        ReadPlanParams plan;
        plan.range_merge_gap_bytes = lim.range_merge_gap_bytes;
        plan.max_range_bytes = lim.max_range_bytes;
        plan.on_progress = [this](std::uint64_t done, std::uint64_t total) {
            bytes_done = done;
            bytes_total = total;
        };
        auto tiles = o.reader->read_tiles(ids, plan);
        if (!tiles) {
            if (is_remote_changed(tiles.error())) return freeze(tiles.error(), o.pin.id, now);
            return tiles.error();
        }

        LedgerRequest req;
        req.source_id = cfg.source.id;
        req.raw_key = key.packed();
        req.pin_id = o.pin.id;
        req.created_at = now;

        std::vector<decode::TerrariumTile> dem_tiles;
        std::vector<std::vector<std::uint8_t>> blobs_bytes;
        int tile_size = 0;
        for (std::size_t i = 0; i < tiles->size(); ++i) {
            if (!(*tiles)[i]) continue;
            auto img = decode_webp_rgba(*(*tiles)[i]);
            if (!img) return img.error();
            if (img->width != img->height) return make_error(ErrorCode::Malformed, "mapterhorn: non-square tile");
            if (tile_size == 0) tile_size = img->width;
            if (img->width != tile_size) return make_error(ErrorCode::Malformed, "mapterhorn: tiles of different sizes");
            decode::TerrariumTile t;
            t.z = zoom;
            t.x = static_cast<int>(xy[i].first);
            t.y = static_cast<int>(xy[i].second);
            t.rgba = std::move(img->rgba);
            dem_tiles.push_back(std::move(t));
            blobs_bytes.push_back(std::move(*(*tiles)[i]));
        }
        const auto tombstone = [&](const char* why) -> Result<AcquireOutcome> {
            req.kind = AcquisitionKind::Tombstone;
            req.reason = std::string(why) + " (archive " + arch->name + ", zoom " + std::to_string(zoom) + ")";
            auto r = store.append_ledger(req, {});
            if (!r) return r.error();
            return AcquireOutcome::NoData;
        };
        if (dem_tiles.empty()) return tombstone("the archive has no tile for this key");

        std::vector<AcquisitionStore::Blob> blobs;
        for (const auto& b : blobs_bytes) blobs.push_back({b});

        const decode::TerrariumSourceBounds bounds{zoom, static_cast<int>(x0), static_cast<int>(x1), static_cast<int>(y0), static_cast<int>(y1)};
        ElevTile elev;
        try {
            const std::size_t limit = static_cast<std::size_t>(count) * static_cast<std::size_t>(tile_size) * static_cast<std::size_t>(tile_size) * 4;
            const decode::TerrariumDem dem(std::move(dem_tiles), bounds, limit, tile_size);
            const auto georef = tile_georef(key, 1024, SampleRegistration::Cell, RowOrder::NorthToSouth);
            if (!georef) return make_error(ErrorCode::InvalidArgument, "mapterhorn: key has no georef");
            elev = dem.reproject(*georef);
        } catch (const std::exception& ex) {
            return make_error(ErrorCode::Malformed, std::string("mapterhorn: ") + ex.what());
        }
        std::size_t valid = 0;
        for (auto h : elev.heights.data()) valid += h != kHeightNoData;
        if (valid == 0) return tombstone("every sample of the key is NoData");

        auto body = encode_src_elev(elev);
        if (!body) return body.error();
        auto encoded = encode_body(*body);
        if (!encoded) return encoded.error();

        std::vector<ContentHash> inputs;
        for (const auto& b : blobs_bytes)
            inputs.push_back(Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(b.data()), b.size())));
        inputs.push_back(o.pin.identity);
        std::sort(inputs.begin(), inputs.end());
        inputs.erase(std::unique(inputs.begin(), inputs.end()), inputs.end());
        TileHeader header;
        header.layer = cfg.layer;
        header.key = key;
        header.layer_version = cfg.layer_version;
        header.datum = VerticalDatum::Unspecified;
        header.inputs = std::move(inputs);

        const TileAddress address{cfg.scope, cfg.layer, key};
        auto done = store.commit_acquisition(req, blobs, now, [&](const LedgerEntry&) -> Result<void> {
            return raw.put(address, header, *encoded, true);
        });
        if (!done) return done.error();
        return AcquireOutcome::Imported;
    }
};

MapterhornAcquirer::MapterhornAcquirer(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
MapterhornAcquirer::~MapterhornAcquirer() = default;

Result<std::unique_ptr<MapterhornAcquirer>> MapterhornAcquirer::create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                                       MapterhornConfig config, std::int64_t now) {
    if (config.source.kind != AcquisitionSourceKind::Pmtiles || config.layer.empty() || config.scope.empty())
        return make_error(ErrorCode::InvalidArgument, "mapterhorn: config needs a pmtiles source, a scope and a layer");
    auto impl = std::make_unique<Impl>(fetcher, store, raw, std::move(config));
    {
        // A source frozen before (this run or an earlier one) stays frozen: no request at all, ledger answers still work.
        auto events = impl->store.source_events(impl->cfg.source.id);
        if (!events) return events.error();
        for (const auto& e : *events)
            if (e.kind == "frozen") {
                impl->frozen = true;
                impl->reason = e.detail;
                return std::unique_ptr<MapterhornAcquirer>(new MapterhornAcquirer(std::move(impl)));
            }
    }
    auto idx = impl->fetch_whole(impl->cfg.source.index_url, now, "download_urls.json");
    if (!idx) return idx.error();
    auto parsed = parse_mapterhorn_index(*idx);
    if (!parsed) return parsed.error();
    impl->index = std::move(*parsed);
    if (!impl->cfg.source.attribution_url.empty()) {
        auto att = impl->fetch_whole(impl->cfg.source.attribution_url, now, "attribution.json");
        if (!att) return att.error();
    }
    return std::unique_ptr<MapterhornAcquirer>(new MapterhornAcquirer(std::move(impl)));
}

Result<AcquireOutcome> MapterhornAcquirer::acquire(const TileKey& key, std::int64_t now) {
    std::lock_guard lock(impl_->mu);
    return impl_->acquire(key, now);
}
bool MapterhornAcquirer::frozen() const { return impl_->frozen; }
const std::string& MapterhornAcquirer::frozen_reason() const { return impl_->reason; }
const std::vector<SourcePin>& MapterhornAcquirer::pins() const { return impl_->pin_list; }
MapterhornAcquirer::Status MapterhornAcquirer::status() const {
    return Status{impl_->busy.load(), impl_->bytes_done.load(), impl_->bytes_total.load()};
}
AcquireStats MapterhornAcquirer::stats() const {
    AcquireStats s{impl_->index_requests, impl_->index_bytes};
    for (const auto& [name, o] : impl_->open) {
        const auto rs = o.range->stats();
        s.requests += rs.requests;
        s.bytes += rs.bytes;
    }
    return s;
}

} // namespace g2m
