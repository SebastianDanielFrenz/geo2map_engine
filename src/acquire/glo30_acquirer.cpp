#include "g2m/acquire/glo30_acquirer.h"

#include "g2m/acquire/range_source.h"
#include "g2m/core/det_math.h"
#include "g2m/core/geo/utm.h"
#include "g2m/core/hash.h"
#include "g2m/core/raster.h"
#include "g2m/decode/byte_source.h"
#include "g2m/decode/geographic_dem.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/tile_container.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <optional>

namespace g2m {
namespace {

using json = nlohmann::json;

bool is_remote_changed(const Error& e) {
    return e.code == ErrorCode::HashMismatch && e.message.rfind("remote changed", 0) == 0;
}

// Longitude spacing of a GLO-30 tile as a multiple of 1 arc second, by the latitude band of its nearer-to-equator edge
// (the bucket's readme.html table: 0-50 1x, 50-60 1.5x, 60-70 2x, 70-80 3x, 80-85 5x, 85-90 10x).
double lon_spacing_factor(int lat_deg) {
    const int edge = lat_deg >= 0 ? lat_deg : -(lat_deg + 1);
    if (edge < 50) return 1.0;
    if (edge < 60) return 1.5;
    if (edge < 70) return 2.0;
    if (edge < 80) return 3.0;
    if (edge < 85) return 5.0;
    return 10.0;
}

// A COG read through aligned range reads with a cache of everything fetched; the distinct ranges are what the ledger row
// records as its origin blobs. A failed range read throws DecodeError (the decoder's channel) and keeps the Error.
class RangeBytes final : public decode::IByteSource {
public:
    RangeBytes(FetcherRangeSource& range, std::uint64_t total, std::uint64_t align, std::uint64_t max_range, std::atomic<std::uint64_t>& progress)
        : range_(range), total_(total), align_(align), max_range_(std::max(max_range, align)), progress_(progress) {}

    std::uint64_t size() const override { return total_; }

    void read(std::uint64_t offset, std::uint64_t len, std::vector<std::byte>& out) const override {
        if (offset > total_ || len > total_ - offset) throw decode::DecodeError("glo30: read past the end of the file");
        out.resize(static_cast<std::size_t>(len));
        std::uint64_t pos = offset;
        const std::uint64_t end = offset + len;
        while (pos < end) {
            auto it = chunks_.upper_bound(pos);
            if (it != chunks_.begin()) {
                auto prev = std::prev(it);
                if (pos < prev->first + prev->second.size()) {
                    const std::uint64_t n = std::min<std::uint64_t>(end, prev->first + prev->second.size()) - pos;
                    std::memcpy(out.data() + (pos - offset), prev->second.data() + (pos - prev->first), static_cast<std::size_t>(n));
                    pos += n;
                    continue;
                }
            }
            const std::uint64_t gap_end = it == chunks_.end() ? total_ : it->first;
            const std::uint64_t a = pos / align_ * align_;
            std::uint64_t b = (std::min(end, gap_end) + align_ - 1) / align_ * align_;
            b = std::min({b, gap_end, a + max_range_});
            fetch(a, b);
        }
    }

    void fetch(std::uint64_t a, std::uint64_t b) const {
        auto r = range_.read(a, b - a);
        if (!r) {
            failure_ = r.error();
            throw decode::DecodeError("glo30: " + r.error().message);
        }
        if (r->size() != b - a) {
            failure_ = Error{ErrorCode::Malformed, "glo30: short range read (" + std::to_string(r->size()) + " of " + std::to_string(b - a) + " bytes)"};
            throw decode::DecodeError(failure_->message);
        }
        progress_ += r->size();
        chunks_[a] = std::move(*r);
    }
    void seed(std::vector<std::uint8_t> first) const { chunks_[0] = std::move(first); }

    const std::map<std::uint64_t, std::vector<std::uint8_t>>& chunks() const { return chunks_; }
    const std::optional<Error>& failure() const { return failure_; }

private:
    FetcherRangeSource& range_;
    std::uint64_t total_, align_, max_range_;
    std::atomic<std::uint64_t>& progress_;
    mutable std::map<std::uint64_t, std::vector<std::uint8_t>> chunks_;
    mutable std::optional<Error> failure_;
};

} // namespace

std::string glo30_tile_name(int lat_deg, int lon_deg) {
    char buf[96];
    std::snprintf(buf, sizeof buf, "Copernicus_DSM_COG_10_%c%02d_00_%c%03d_00_DEM", lat_deg >= 0 ? 'N' : 'S', std::abs(lat_deg),
                  lon_deg >= 0 ? 'E' : 'W', std::abs(lon_deg));
    return buf;
}

struct Glo30Acquirer::Impl {
    IFetcher& fetcher;
    AcquisitionStore& store;
    TileStore& raw;
    Glo30Config cfg;
    SourceLimits lim;
    std::map<std::string, SourcePin> pins;   // by tile name: the world's pins, plus every COG opened by this process
    bool frozen = false;
    std::string reason;
    std::uint64_t requests = 0, bytes = 0;
    std::mutex mu;
    std::atomic<bool> busy{false};
    std::atomic<std::uint64_t> bytes_done{0};

    Impl(IFetcher& f, AcquisitionStore& s, TileStore& r, Glo30Config c)
        : fetcher(f), store(s), raw(r), cfg(std::move(c)), lim(cfg.limits.for_source(cfg.source.id)) { pins = cfg.expected_pins; }

    Result<AcquireOutcome> freeze(const Error& e, std::int64_t now) {
        frozen = true;
        reason = e.message;
        json detail;
        detail["reason"] = e.message;
        auto ev = store.record_source_event(cfg.source.id, 0, "frozen", detail.dump(), now);
        if (!ev) return ev.error();
        return AcquireOutcome::Frozen;
    }

    std::string url_of(const std::string& name) const { return cfg.source.index_url + "/" + name + "/" + name + ".tif"; }

    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now) {
        struct BusyGuard {
            Impl& im;
            explicit BusyGuard(Impl& i) : im(i) { im.bytes_done = 0; im.busy = true; }
            ~BusyGuard() { im.busy = false; }
        } guard(*this);
        return acquire_key(key, now);
    }

    struct Cog {
        std::string name, url;
        int lat = 0, lon = 0;
        std::unique_ptr<FetcherRangeSource> range;
        std::shared_ptr<RangeBytes> bytes;
        SourcePin pin;
    };

    Result<AcquireOutcome> acquire_key(const TileKey& key, std::int64_t now) {
        if (auto have = store.find_ledger(cfg.source.id, key.packed()); !have) return have.error();
        else if (*have) return AcquireOutcome::AlreadyPresent;
        if (frozen) return AcquireOutcome::Frozen;

        // The fallback condition: only where the primary source answered with a tombstone, or is frozen without a row.
        std::string why;
        {
            auto primary = store.find_ledger(cfg.source.fallback_for, key.packed());
            if (!primary) return primary.error();
            if (*primary) {
                if ((*primary)->kind != AcquisitionKind::Tombstone)
                    return make_error(ErrorCode::InvalidArgument, "glo30: " + cfg.source.fallback_for + " has data for this key; GLO-30 is a fallback only");
                why = cfg.source.fallback_for + " tombstone: " + (*primary)->reason;
            } else {
                auto events = store.source_events(cfg.source.fallback_for);
                if (!events) return events.error();
                bool primary_frozen = false;
                for (const auto& e : *events) primary_frozen = primary_frozen || e.kind == "frozen";
                if (!primary_frozen)
                    return make_error(ErrorCode::InvalidArgument, "glo30: " + cfg.source.fallback_for + " has not answered for this key yet");
                why = cfg.source.fallback_for + " frozen";
            }
        }

        auto box = key_lonlat_box(key, cfg.sampling_margin_m);
        if (!box) return box.error();
        const int lat0 = static_cast<int>(std::floor(box->min_lat)), lat1 = static_cast<int>(std::floor(box->max_lat));
        const int lon0 = static_cast<int>(std::floor(box->min_lon)), lon1 = static_cast<int>(std::floor(box->max_lon));
        if (lat0 < -90 || lat1 > 89 || lon0 < -180 || lon1 > 179)
            return make_error(ErrorCode::InvalidArgument, "glo30: key outside the 1 degree tile grid");

        std::vector<Cog> cogs;
        std::vector<std::string> missing;
        std::vector<std::shared_ptr<decode::IByteSource>> sources;
        for (int la = lat1; la >= lat0; --la)          // north to south, west to east: the order of overlap resolution
            for (int lo = lon0; lo <= lon1; ++lo) {
                Cog c;
                c.name = glo30_tile_name(la, lo);
                c.url = url_of(c.name);
                c.lat = la;
                c.lon = lo;
                RangeSourceConfig rc;
                rc.url = c.url;
                rc.user_agent = cfg.limits.user_agent_header();
                rc.timeout_s = static_cast<std::uint32_t>(lim.request_timeout_s);
                rc.max_range_bytes = static_cast<std::uint64_t>(lim.max_range_bytes);
                const auto expected = pins.find(c.name);
                if (expected != pins.end()) {
                    const json d = json::parse(expected->second.detail, nullptr, false);
                    if (d.is_object() && d.contains("etag") && d["etag"].is_string()) rc.pinned_etag = d["etag"].get<std::string>();
                    if (d.is_object() && d.contains("size") && d["size"].is_number_integer()) rc.pinned_size = d["size"].get<std::int64_t>();
                }
                c.range = std::make_unique<FetcherRangeSource>(fetcher, rc);
                auto first = c.range->read(0, cfg.read_align_bytes);
                if (!first) {
                    ++requests;
                    if (first.error().code == ErrorCode::NotFound) { missing.push_back(c.name); continue; }   // ocean / unreleased
                    if (is_remote_changed(first.error())) return freeze(first.error(), now);
                    return first.error();
                }
                const std::int64_t total = c.range->total_size();
                if (total <= 0 || first->empty()) return make_error(ErrorCode::Malformed, "glo30: " + c.name + " answered no bytes");
                if (static_cast<std::int64_t>(first->size()) != std::min<std::int64_t>(total, static_cast<std::int64_t>(cfg.read_align_bytes)))
                    return make_error(ErrorCode::Malformed, "glo30: " + c.name + " short first read");
                json detail;
                detail["name"] = c.name;
                detail["url"] = c.url;
                detail["etag"] = c.range->etag();
                detail["size"] = total;
                Sha256 h;
                h.update(c.url).update("\n").update(c.range->etag()).update("\n").update(std::to_string(total));
                const auto identity = h.finish();
                if (expected != pins.end() && expected->second.identity != identity)
                    return freeze(Error{ErrorCode::HashMismatch, "remote changed: " + c.name + " no longer has the identity this world pinned"}, now);
                auto pin = store.put_source_pin(cfg.source.id + ":" + c.name, identity, detail.dump(), now);
                if (!pin) return pin.error();
                c.pin = *pin;
                pins[c.name] = *pin;
                c.bytes = std::make_shared<RangeBytes>(*c.range, static_cast<std::uint64_t>(total), cfg.read_align_bytes,
                                                       static_cast<std::uint64_t>(lim.max_range_bytes), bytes_done);
                c.bytes->seed(std::move(*first));
                bytes_done += c.bytes->chunks().begin()->second.size();
                sources.push_back(c.bytes);
                cogs.push_back(std::move(c));
            }

        LedgerRequest req;
        req.source_id = cfg.source.id;
        req.raw_key = key.packed();
        req.pin_id = cogs.empty() ? 0 : cogs.front().pin.id;
        req.created_at = now;
        const auto tombstone = [&](const std::string& text) -> Result<AcquireOutcome> {
            req.kind = AcquisitionKind::Tombstone;
            req.reason = text;
            auto r = store.append_ledger(req, {});
            if (!r) return r.error();
            return AcquireOutcome::NoData;
        };
        if (cogs.empty()) {
            // The row needs a pin: the bucket itself (its base URL) stands in for the objects that do not exist.
            json detail;
            detail["url"] = cfg.source.index_url;
            detail["missing"] = missing;
            auto pin = store.put_source_pin(cfg.source.id + ":bucket", Sha256::of(std::string_view(cfg.source.index_url)), detail.dump(), now);
            if (!pin) return pin.error();
            req.pin_id = pin->id;
            return tombstone("no GLO-30 tile covers this key (ocean or not released)");
        }

        ElevTile elev;
        try {
            decode::GeographicDem dem(sources);
            const auto georef = tile_georef(key, 1024, SampleRegistration::Cell, RowOrder::NorthToSouth);
            if (!georef) return make_error(ErrorCode::InvalidArgument, "glo30: key has no georef");
            elev = dem.reproject(*georef);
        } catch (const std::exception& ex) {
            for (const auto& c : cogs) {
                if (!c.bytes->failure()) continue;
                if (is_remote_changed(*c.bytes->failure())) return freeze(*c.bytes->failure(), now);
                return *c.bytes->failure();
            }
            return make_error(ErrorCode::Malformed, std::string("glo30: ") + ex.what());
        }
        std::size_t valid = 0;
        for (auto h : elev.heights.data()) valid += h != kHeightNoData;
        if (valid == 0) return tombstone("every sample of the key is NoData in GLO-30");

        auto body = encode_src_elev(elev);
        if (!body) return body.error();
        auto encoded = encode_body(*body);
        if (!encoded) return encoded.error();

        std::vector<AcquisitionStore::Blob> blobs;
        std::vector<ContentHash> inputs;
        json tiles = json::array();
        for (const auto& c : cogs) {
            tiles.push_back(c.name);
            for (const auto& [off, data] : c.bytes->chunks()) {
                blobs.push_back({data});
                inputs.push_back(Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(data.data()), data.size())));
            }
            inputs.push_back(c.pin.identity);
        }
        std::sort(inputs.begin(), inputs.end());
        inputs.erase(std::unique(inputs.begin(), inputs.end()), inputs.end());

        // The row says who served and how coarse the source is against the 1 m lattice the raw tile is sampled on.
        const double lat_mid = (box->min_lat + box->max_lat) / 2.0;
        const double post_ns_m = 111320.0 / 3600.0;   // 1 arc second of latitude
        const double post_ew_m = post_ns_m * lon_spacing_factor(cogs.front().lat) * det::cos(lat_mid * det::kPi / 180.0);
        json row;
        row["served_by"] = cfg.source.id;
        row["fallback_for"] = cfg.source.fallback_for;
        row["fallback_because"] = why;
        row["tiles"] = tiles;
        row["native_post_m"] = {{"north_south", std::round(post_ns_m * 10) / 10}, {"east_west", std::round(post_ew_m * 10) / 10}};
        row["lattice_m"] = 1;
        row["resampling"] = "bilinear";
        row["vertical_datum"] = "EGM2008";
        row["surface"] = "DSM";
        req.reason = row.dump();

        TileHeader header;
        header.layer = cfg.layer;
        header.key = key;
        header.layer_version = cfg.layer_version;
        header.datum = VerticalDatum::EGM2008;
        header.inputs = std::move(inputs);

        const TileAddress address{cfg.scope, cfg.layer, key};
        auto done = store.commit_acquisition(req, blobs, now, [&](const LedgerEntry&) -> Result<void> {
            return raw.put(address, header, *encoded, true);
        });
        if (!done) return done.error();
        for (const auto& c : cogs) {
            const auto rs = c.range->stats();
            requests += rs.requests;
            bytes += rs.bytes;
        }
        return AcquireOutcome::Imported;
    }
};

Glo30Acquirer::Glo30Acquirer(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Glo30Acquirer::~Glo30Acquirer() = default;

Result<std::unique_ptr<Glo30Acquirer>> Glo30Acquirer::create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                             Glo30Config config, std::int64_t) {
    if (config.source.kind != AcquisitionSourceKind::CogDem || config.source.fallback_for.empty() || config.layer.empty() || config.scope.empty())
        return make_error(ErrorCode::InvalidArgument, "glo30: config needs a cog_dem source with fallback_for, a scope and a layer");
    if (config.read_align_bytes == 0) return make_error(ErrorCode::InvalidArgument, "glo30: read_align_bytes must be > 0");
    auto impl = std::make_unique<Impl>(fetcher, store, raw, std::move(config));
    auto events = impl->store.source_events(impl->cfg.source.id);
    if (!events) return events.error();
    for (const auto& e : *events)
        if (e.kind == "frozen") {   // a source frozen before stays frozen: no request at all, ledger answers still work
            impl->frozen = true;
            impl->reason = e.detail;
        }
    return std::unique_ptr<Glo30Acquirer>(new Glo30Acquirer(std::move(impl)));
}

Result<AcquireOutcome> Glo30Acquirer::acquire(const TileKey& key, std::int64_t now) {
    std::lock_guard lock(impl_->mu);
    return impl_->acquire(key, now);
}
bool Glo30Acquirer::frozen() const { return impl_->frozen; }
const std::string& Glo30Acquirer::frozen_reason() const { return impl_->reason; }
AcquireStats Glo30Acquirer::stats() const { return AcquireStats{impl_->requests, impl_->bytes}; }
Glo30Acquirer::Status Glo30Acquirer::status() const { return Status{impl_->busy.load(), impl_->bytes_done.load()}; }

} // namespace g2m
