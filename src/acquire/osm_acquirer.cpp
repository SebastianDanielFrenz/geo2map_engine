#include "g2m/acquire/osm_acquirer.h"

#include "g2m/acquire/md5.h"
#include "g2m/acquire/range_source.h"
#include "g2m/core/geo/utm.h"
#include "g2m/core/geom/ring_set.h"
#include "g2m/core/hash.h"
#include "g2m/import/osm.h"
#include "g2m/import/osm_index.h"
#include "g2m/import/osm_index_tiles.h"
#include "g2m/import/sink.h"
#include "g2m/layer/region.h"
#include "g2m/layer/tile_container.h"
#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <thread>
#include <ctime>
#include <fstream>
#include <mutex>
#include <set>
#include <optional>

namespace g2m {

namespace {

using json = nlohmann::json;

bool is_remote_changed(const Error& e) {
    return e.code == ErrorCode::HashMismatch && e.message.rfind("remote changed", 0) == 0;
}

std::string hex_of(const Sha256::Digest& d) { return to_hex(std::span<const std::uint8_t>(d.data(), d.size())); }

std::optional<Sha256::Digest> digest_from_hex(const std::string& s) {
    if (s.size() != 64) return std::nullopt;
    Sha256::Digest d{};
    for (std::size_t i = 0; i < 32; ++i) {
        const auto hv = [](char c) -> int {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            return -1;
        };
        const int a = hv(s[2 * i]), b = hv(s[2 * i + 1]);
        if (a < 0 || b < 0) return std::nullopt;
        d[i] = static_cast<std::uint8_t>(a * 16 + b);
    }
    return d;
}

double ring_area(const std::vector<std::pair<double, double>>& ring) {
    double a = 0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const auto& p = ring[i];
        const auto& q = ring[(i + 1) % ring.size()];
        a += p.first * q.second - q.first * p.second;
    }
    return std::fabs(a) / 2.0;
}

Error err(ErrorCode c, std::string m) { return Error{c, std::move(m)}; }

std::int64_t zone_code(const geo::UtmZone& z) { return z.zone * 2 + (z.hemisphere == geo::Hemisphere::South ? 1 : 0); }

} // namespace

// ---- index ------------------------------------------------------------------------------------------------------

Result<std::vector<OsmExtract>> parse_geofabrik_index(std::span<const std::uint8_t> bytes) {
    const char* b = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(b, b + bytes.size(), nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("features") || !j["features"].is_array())
        return make_error(ErrorCode::Malformed, "osm index: not a GeoJSON feature collection");
    std::vector<OsmExtract> out;
    for (const auto& f : j["features"]) {
        if (!f.is_object() || !f.contains("properties") || !f["properties"].is_object() || !f.contains("geometry") ||
            !f["geometry"].is_object())
            continue;
        const auto& p = f["properties"];
        if (!p.contains("id") || !p["id"].is_string() || !p.contains("urls") || !p["urls"].is_object() ||
            !p["urls"].contains("pbf") || !p["urls"]["pbf"].is_string())
            continue;
        OsmExtract e;
        e.id = p["id"].get<std::string>();
        e.name = p.value("name", e.id);
        e.pbf_url = p["urls"]["pbf"].get<std::string>();
        const auto& g = f["geometry"];
        if (!g.contains("type") || !g["type"].is_string() || !g.contains("coordinates") || !g["coordinates"].is_array()) continue;
        const auto read_ring = [](const json& pts) {
            std::vector<std::pair<double, double>> ring;
            if (!pts.is_array()) return ring;
            for (const auto& pt : pts)
                if (pt.is_array() && pt.size() >= 2 && pt[0].is_number() && pt[1].is_number())
                    ring.emplace_back(pt[0].get<double>(), pt[1].get<double>());
            if (ring.size() > 1 && ring.front() == ring.back()) ring.pop_back();   // implicitly closed
            return ring;
        };
        const auto add_polygon = [&](const json& poly) {
            if (!poly.is_array() || poly.empty()) return;
            auto outer = read_ring(poly[0]);
            if (outer.size() < 3) return;
            e.rings.push_back(std::move(outer));
            for (std::size_t h = 1; h < poly.size(); ++h) {
                auto hole = read_ring(poly[h]);
                if (hole.size() >= 3) e.holes.push_back(std::move(hole));
            }
        };
        if (g["type"] == "Polygon") add_polygon(g["coordinates"]);
        else if (g["type"] == "MultiPolygon")
            for (const auto& poly : g["coordinates"]) add_polygon(poly);
        if (e.rings.empty()) continue;
        e.min_lon = e.min_lat = 1e9;
        e.max_lon = e.max_lat = -1e9;
        for (const auto& h : e.holes) e.area_deg2 -= ring_area(h);
        for (const auto& r : e.rings) {
            e.area_deg2 += ring_area(r);
            for (const auto& [lon, lat] : r) {
                e.min_lon = std::min(e.min_lon, lon); e.max_lon = std::max(e.max_lon, lon);
                e.min_lat = std::min(e.min_lat, lat); e.max_lat = std::max(e.max_lat, lat);
            }
        }
        out.push_back(std::move(e));
    }
    std::sort(out.begin(), out.end(), [](const OsmExtract& a, const OsmExtract& b) { return a.id < b.id; });
    return out;
}

std::string dated_pbf_url(const OsmExtract& e, std::string_view epoch) {
    const std::string_view tail = "-latest.osm.pbf";
    const std::string& u = e.pbf_url;
    if (u.size() <= tail.size() || u.compare(u.size() - tail.size(), tail.size(), tail) != 0) return {};
    return u.substr(0, u.size() - tail.size()) + "-" + std::string(epoch) + ".osm.pbf";
}

std::string osm_epoch_for(std::int64_t t) {
    // Days since 1970-01-01 -> civil year (Howard Hinnant's algorithm), UTC.
    std::int64_t z = t / 86400 + 719468;
    if (t < 0 && t % 86400 != 0) z -= 1;
    const std::int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const std::int64_t doe = z - era * 146097;
    const std::int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    std::int64_t y = yoe + era * 400;
    const std::int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const std::int64_t mp = (5 * doy + 2) / 153;
    const std::int64_t m = mp < 10 ? mp + 3 : mp - 9;
    if (m <= 2) y += 1;
    char buf[16];
    std::snprintf(buf, sizeof buf, "%02d0101", static_cast<int>(y % 100));
    return buf;
}

// ---- acquirer ---------------------------------------------------------------------------------------------------

// True on the background thread: status details get the "background: " prefix and its downloads can be abandoned at shutdown.
thread_local bool t_background = false;

struct OsmAcquirer::Impl {
    IFetcher& fetcher;
    AcquisitionStore& store;
    TileStore& raw;
    OsmAcquirerConfig cfg;
    SourceLimits lim;
    std::vector<OsmExtract> extracts;
    OriginHash index_hash{};
    std::string index_error;             // set when the epoch's index copy is damaged and the remote differs: nothing is acquired
    bool index_pinned = false;           // the index came from the epoch's recorded copy, not from the network
    std::string epoch;
    bool frozen = false;
    std::string reason;
    std::uint64_t requests = 0, bytes = 0;
    std::mutex mu;                       // serialises acquire() and every step of the background job
    std::atomic<int> waiting{0};         // acquire() calls waiting for `mu`: the background job yields to them
    std::set<std::string> waiting_ids;   // extract ids those calls need (under state_mu): their indexes are never evicted by the background job
    // Background download + stage 1 (osm.background_build, OsmAcquirer::set_interest_point).
    std::mutex bg_mu;
    std::condition_variable bg_cv;
    std::thread bg_thread;
    std::optional<std::pair<TileKey, std::int64_t>> bg_pending;
    bool bg_busy = false;
    bool bg_stop = false;
    std::atomic<bool> bg_stopping{false};
    mutable std::mutex state_mu;         // status, frozen flag, stats
    OsmStatus status;
    // extract index -> zone code -> projected polygon (UTM millimetres)
    mutable std::mutex ring_mu;
    mutable std::map<std::pair<std::size_t, std::int64_t>, geom::RingSet> ring_cache;
    geo::Utm utm;

    Impl(IFetcher& f, AcquisitionStore& s, TileStore& r, OsmAcquirerConfig c)
        : fetcher(f), store(s), raw(r), cfg(std::move(c)), lim(cfg.limits.for_source(cfg.source.id)) {}

    void set_status(const std::function<void(OsmStatus&)>& fn) {
        std::lock_guard lock(state_mu);
        fn(status);
    }

    const geom::RingSet& rings_for(std::size_t i, const geo::UtmZone& zone) const {
        std::lock_guard lock(ring_mu);
        const auto k = std::make_pair(i, zone_code(zone));
        if (auto it = ring_cache.find(k); it != ring_cache.end()) return it->second;
        geom::RingSet rs;
        for (const auto& ring : extracts[i].rings) {
            geom::Ring r;
            r.reserve(ring.size());
            for (const auto& [lon, lat] : ring) {
                const auto f = utm.forward(zone, lat, lon);
                r.push_back(geom::PointMm{std::llround(f.easting * 1000.0), std::llround(f.northing * 1000.0)});
            }
            rs.outers.push_back(std::move(r));
        }
        for (const auto& ring : extracts[i].holes) {
            geom::Ring r;
            r.reserve(ring.size());
            for (const auto& [lon, lat] : ring) {
                const auto f = utm.forward(zone, lat, lon);
                r.push_back(geom::PointMm{std::llround(f.easting * 1000.0), std::llround(f.northing * 1000.0)});
            }
            rs.inners.push_back(std::move(r));
        }
        rs.bbox = geom::bounding_box(rs);
        return ring_cache.emplace(k, std::move(rs)).first->second;
    }

    // The halo box of a key in UTM millimetres.
    geom::BoxMm halo_box(const TileKey& key) const {
        const std::int64_t h = cfg.source.halo_m;
        return geom::BoxMm{(key.min_easting() - h) * 1000, (key.min_northing() - h) * 1000,
                           (key.min_easting() + key.size_m() + h) * 1000, (key.min_northing() + key.size_m() + h) * 1000};
    }

    bool box_overlaps(const geom::BoxMm& a, const geom::BoxMm& b) const { return a.w <= b.e && b.w <= a.e && a.s <= b.n && b.s <= a.n; }

    // Indices of the extracts serving `key`: the smallest one whose polygon contains the halo box; at a border the
    // smallest extracts that together cover every sample point of the halo box that any extract covers. Deterministic
    // (ties by id, which is the vector order). Empty if nothing covers any sample point.
    std::vector<std::size_t> choose_set(const TileKey& key) const {
        const geom::BoxMm box = halo_box(key);
        std::vector<std::size_t> candidates;
        for (std::size_t i = 0; i < extracts.size(); ++i) {
            const auto& rs = rings_for(i, key.zone);
            if (!rs.bbox.valid() || !box_overlaps(rs.bbox, box)) continue;
            candidates.push_back(i);
        }
        if (candidates.empty()) return {};
        const auto by_area = [&](std::size_t a, std::size_t b) {
            if (extracts[a].area_deg2 != extracts[b].area_deg2) return extracts[a].area_deg2 < extracts[b].area_deg2;
            return a < b;
        };
        std::sort(candidates.begin(), candidates.end(), by_area);
        for (const std::size_t i : candidates)
            if (geom::classify_square(rings_for(i, key.zone), box, 0.0) == geom::TileRelation::Interior) return {i};
        // A border: greedy cover of a 5x5 grid of sample points.
        std::vector<geom::PointMm> pts;
        for (int a = 0; a < 5; ++a)
            for (int b = 0; b < 5; ++b)
                pts.push_back(geom::PointMm{box.w + (box.e - box.w) * a / 4, box.s + (box.n - box.s) * b / 4});
        std::vector<bool> covered(pts.size(), false);
        std::vector<std::size_t> chosen;
        for (const std::size_t i : candidates) {
            const auto& rs = rings_for(i, key.zone);
            bool adds = false;
            std::vector<std::size_t> hit;
            for (std::size_t p = 0; p < pts.size(); ++p)
                if (!covered[p] && geom::contains(rs, pts[p])) { adds = true; hit.push_back(p); }
            if (!adds) continue;
            for (const auto p : hit) covered[p] = true;
            chosen.push_back(i);
        }
        std::sort(chosen.begin(), chosen.end());
        return chosen;
    }

    // ---- small fetches -----------------------------------------------------------------------------------------
    Result<std::vector<std::uint8_t>> fetch_small(const std::string& url, std::uint64_t max_bytes, std::int64_t now, bool store_blob) {
        FetchRequest req(url);
        req.user_agent = cfg.limits.user_agent_header();
        req.timeout_s = static_cast<std::uint32_t>(lim.request_timeout_s);
        req.max_body_bytes = max_bytes;
        auto r = fetcher.fetch(req);
        {
            std::lock_guard lock(state_mu);
            ++requests;
            if (r) bytes += r->body.size();
        }
        if (!r) return r.error();
        if (r->http_status == 404) return make_error(ErrorCode::NotFound, url + ": HTTP 404");
        if (r->http_status == 429 || r->http_status >= 500) return make_error(ErrorCode::Busy, url + ": HTTP " + std::to_string(r->http_status));
        if (r->http_status != 200) return make_error(ErrorCode::Io, url + ": HTTP " + std::to_string(r->http_status));
        if (store_blob) {
            auto h = store.put_origin(r->body, now);
            if (!h) return h.error();
            index_hash = *h;
            if (auto rf = store.record_fetch(cfg.source.id, url, *h, r->etag, r->http_status, now); !rf) return rf.error();
        }
        return std::move(r->body);
    }

    Result<AcquireOutcome> freeze(const Error& e, std::int64_t pin_id, std::int64_t now) {
        {
            std::lock_guard lock(state_mu);
            frozen = true;
            reason = e.message;
            status.phase = OsmStatus::Phase::Frozen;
            status.message = e.message;
        }
        json detail;
        detail["reason"] = e.message;
        auto ev = store.record_source_event(cfg.source.id, pin_id, "frozen", detail.dump(), now);
        if (!ev) return ev.error();
        return AcquireOutcome::Frozen;
    }

    // ---- download ----------------------------------------------------------------------------------------------
    struct Downloaded {
        OriginHash hash{};
        SourcePin pin;
        std::filesystem::path path;      // a readable file with the PBF's bytes
        bool temp = false;               // path is a temp copy of an inline blob: delete after use
    };

    Result<Downloaded> existing_download(std::size_t index, std::int64_t now) {
        auto events = store.source_events(cfg.source.id);
        if (!events) return events.error();
        const std::string kind = "downloaded:" + extracts[index].id + ":" + epoch;
        for (const auto& e : *events) {
            if (e.kind != kind) continue;
            const json d = json::parse(e.detail, nullptr, false);
            if (!d.is_object() || !d.contains("sha256") || !d["sha256"].is_string()) continue;
            const auto h = digest_from_hex(d["sha256"].get<std::string>());
            if (!h) continue;
            auto p = store.origin_file_path(*h);
            if (!p) return p.error();
            Downloaded dl;
            dl.hash = *h;
            // The PBF reader decides the format by the file name, so the file is exposed as <name>.osm.pbf in the work
            // directory: a hard link to the store's blob (copy where links are not possible), removed after the import.
            std::error_code ec;
            std::filesystem::create_directories(cfg.work_dir, ec);
            dl.path = cfg.work_dir / ("osm-" + extracts[index].id + "-" + epoch + ".osm.pbf");
            std::filesystem::remove(dl.path, ec);
            if (*p) {
                std::filesystem::create_hard_link(**p, dl.path, ec);
                if (ec) {
                    ec.clear();
                    std::filesystem::copy_file(**p, dl.path, std::filesystem::copy_options::overwrite_existing, ec);
                    if (ec) return make_error(ErrorCode::Io, "osm: cannot expose " + (*p)->string() + " as " + dl.path.string());
                }
            } else {
                auto bytes_opt = store.get_origin(*h);
                if (!bytes_opt) return bytes_opt.error();
                if (!*bytes_opt) continue;   // evicted: download again
                std::ofstream f(dl.path, std::ios::binary | std::ios::trunc);
                f.write(reinterpret_cast<const char*>((*bytes_opt)->data()), static_cast<std::streamsize>((*bytes_opt)->size()));
                if (!f) return make_error(ErrorCode::Io, "osm: cannot write " + dl.path.string());
            }
            dl.temp = true;
            auto pin = store.put_source_pin("osm:" + extracts[index].id, *h, e.detail, now);
            if (!pin) return pin.error();
            dl.pin = *pin;
            return dl;
        }
        return make_error(ErrorCode::NotFound, "osm: extract not downloaded");
    }

    Result<Downloaded> download(std::size_t index, std::int64_t now) {
        const OsmExtract& e = extracts[index];
        if (auto have = existing_download(index, now); have) return have;
        else if (have.error().code != ErrorCode::NotFound) return have.error();

        const std::string url = dated_pbf_url(e, epoch);
        if (url.empty()) return make_error(ErrorCode::Malformed, "osm: extract '" + e.id + "' has no -latest.osm.pbf URL");
        set_status([&](OsmStatus& s) { s.phase = OsmStatus::Phase::Downloading; s.extract_id = e.id; s.bytes_done = 0; s.bytes_total = 0; s.message.clear(); });

        // The published checksum first: a missing dated file fails here, before a byte of the big file moves.
        auto md5_text = fetch_small(url + ".md5", 4096, now, false);
        if (!md5_text) return md5_text.error();
        const std::string md5_str(md5_text->begin(), md5_text->end());
        std::string md5_expected;
        for (const char c : md5_str) {
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') break;
            md5_expected += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        if (md5_expected.size() != 32) return make_error(ErrorCode::Malformed, url + ".md5: not an MD5 checksum");

        RangeSourceConfig rc;
        rc.url = url;
        rc.user_agent = cfg.limits.user_agent_header();
        rc.timeout_s = static_cast<std::uint32_t>(lim.request_timeout_s);
        rc.max_range_bytes = static_cast<std::uint64_t>(lim.max_range_bytes);
        FetcherRangeSource range(fetcher, rc);

        std::error_code ec;
        std::filesystem::create_directories(cfg.work_dir, ec);
        const auto part = cfg.work_dir / ("osm-" + e.id + "-" + epoch + ".part");
        Sha256 sha;
        Md5 md5;
        std::uint64_t done = 0, total = 0;
        std::optional<Error> failed;
        {
            std::ofstream out(part, std::ios::binary | std::ios::trunc);
            if (!out) return make_error(ErrorCode::Io, "osm: cannot write " + part.string());
            const std::uint64_t chunk = static_cast<std::uint64_t>(lim.max_range_bytes);
            while (total == 0 || done < total) {
                if (t_background && bg_stopping.load()) { failed = err(ErrorCode::Busy, "osm: background download abandoned at shutdown"); break; }
                const std::uint64_t want = total == 0 ? chunk : std::min(chunk, total - done);
                auto piece = range.read(done, want);
                if (!piece) { failed = piece.error(); break; }
                if (total == 0) {
                    total = static_cast<std::uint64_t>(std::max<std::int64_t>(range.total_size(), 0));
                    if (total == 0) { failed = err(ErrorCode::Malformed, url + ": empty file"); break; }
                    if (total > static_cast<std::uint64_t>(lim.max_file_bytes)) {
                        failed = err(ErrorCode::LimitExceeded, "osm: " + url + " is " + std::to_string(total) + " bytes, above max_file_bytes " + std::to_string(lim.max_file_bytes));
                        break;
                    }
                    set_status([&](OsmStatus& s) { s.bytes_total = total; });
                }
                if (piece->empty()) { failed = err(ErrorCode::Malformed, url + ": the server returned no bytes before the end"); break; }
                sha.update(piece->data(), piece->size());
                md5.update(piece->data(), piece->size());
                out.write(reinterpret_cast<const char*>(piece->data()), static_cast<std::streamsize>(piece->size()));
                done += piece->size();
                set_status([&](OsmStatus& s) { s.bytes_done = done; });
            }
            out.flush();
            if (!failed && !out) failed = Error{ErrorCode::Io, "osm: short write " + part.string()};
        }
        {
            const auto rs = range.stats();
            std::lock_guard lock(state_mu);
            requests += rs.requests;
            bytes += rs.bytes;
        }
        if (!failed && done != total)
            failed = Error{ErrorCode::Malformed, url + ": downloaded " + std::to_string(done) + " of " + std::to_string(total) + " bytes"};
        if (failed) {
            std::filesystem::remove(part, ec);
            return *failed;
        }
        const std::string md5_actual = md5_hex(md5.finish());
        if (md5_actual != md5_expected) {
            std::filesystem::remove(part, ec);
            return make_error(ErrorCode::HashMismatch, "osm: " + url + " does not match its published md5 (" + md5_actual + " vs " + md5_expected + ")");
        }
        const OriginHash identity = sha.finish();
        auto expected = cfg.expected_pins.find(e.id);
        if (expected != cfg.expected_pins.end() && expected->second.identity != identity) {
            std::filesystem::remove(part, ec);
            return make_error(ErrorCode::HashMismatch, "remote changed: extract '" + e.id + "' no longer has the SHA-256 this world pinned");
        }
        auto stored = store.put_origin_file(part, now);
        if (!stored) return stored.error();
        if (*stored != identity) return make_error(ErrorCode::HashMismatch, "osm: stored blob hash differs from the streamed hash");
        if (auto rf = store.record_fetch(cfg.source.id, url, *stored, range.etag(), 200, now); !rf) return rf.error();
        json detail;
        detail["url"] = url;
        detail["extract"] = e.id;
        detail["epoch"] = epoch;
        detail["size"] = total;
        detail["etag"] = range.etag();
        detail["md5"] = md5_actual;
        detail["sha256"] = hex_of(identity);
        const std::string detail_text = detail.dump();
        auto pin = store.put_source_pin("osm:" + e.id, identity, detail_text, now);
        if (!pin) return pin.error();
        auto ev = store.record_source_event(cfg.source.id, pin->id, "downloaded:" + e.id + ":" + epoch, detail_text, now);
        if (!ev) return ev.error();
        return existing_download(index, now);
    }

    // ---- index (stage 1) and tiles (stage 2) ----------------------------------------------------------------------
    std::filesystem::path index_root() const { return cfg.work_dir / "osm_index"; }

    static std::uint64_t dir_bytes(const std::filesystem::path& d) {
        std::uint64_t n = 0;
        std::error_code ec;
        for (auto it = std::filesystem::recursive_directory_iterator(d, ec); !ec && it != std::filesystem::recursive_directory_iterator(); it.increment(ec))
            if (it->is_regular_file(ec)) n += static_cast<std::uint64_t>(it->file_size(ec));
        return n;
    }

    // The opened index of one downloaded file: reused when it exists and validates, else built (stage 1). `in_use` holds
    // the hashes of the files of this acquire: their indexes are never evicted. Disk: over index_disk_budget_bytes the
    // least recently used other index goes first; an index that cannot fit alone is refused before and verified after
    // the build, and never left behind.
    Result<std::shared_ptr<const import::OsmIndex>> ensure_index(const std::string& extract_id, const Downloaded& d, const std::set<std::string>& in_use_in) {
        namespace fs = std::filesystem;
        std::error_code ec;
        std::set<std::string> in_use = in_use_in;
        if (t_background) {   // never evict the index of an extract a request is waiting on
            std::set<std::string> ids;
            {
                std::lock_guard lock(state_mu);
                ids = waiting_ids;
            }
            if (!ids.empty())
                if (auto events = store.source_events(cfg.source.id); events)
                    for (const auto& e : *events) {
                        for (const auto& id : ids)
                            if (e.kind == "downloaded:" + id + ":" + epoch) {
                                const json dj = json::parse(e.detail, nullptr, false);
                                if (dj.is_object() && dj.contains("sha256") && dj["sha256"].is_string()) in_use.insert(dj["sha256"].get<std::string>());
                            }
                    }
        }
        fs::create_directories(index_root(), ec);
        const fs::path dir = index_root() / hex_of(d.hash);
        if (fs::exists(dir / "index.json", ec)) {
            auto opened = import::OsmIndex::open(dir, false);
            if (opened) {
                fs::last_write_time(dir / "index.json", fs::file_time_type::clock::now(), ec);   // most recently used
                return *opened;
            }
            fs::remove_all(dir, ec);   // damaged: derived data, rebuilt
        }
        const std::uint64_t pbf_bytes = static_cast<std::uint64_t>(fs::file_size(d.path, ec));
        const std::uint64_t budget = lim.index_disk_budget_bytes > 0 ? static_cast<std::uint64_t>(lim.index_disk_budget_bytes) : 0;
        if (budget != 0) {
            struct Entry { fs::path dir; fs::file_time_type used; std::uint64_t bytes; };
            std::vector<Entry> others;
            std::uint64_t others_bytes = 0;
            for (auto it = fs::directory_iterator(index_root(), ec); !ec && it != fs::directory_iterator(); it.increment(ec)) {
                if (!it->is_directory(ec) || it->path() == dir || it->path().extension() == ".building") continue;
                const auto used = fs::last_write_time(it->path() / "index.json", ec);
                Entry e{it->path(), ec ? fs::file_time_type::min() : used, dir_bytes(it->path())};
                ec.clear();
                others_bytes += e.bytes;
                others.push_back(std::move(e));
            }
            std::sort(others.begin(), others.end(), [](const Entry& x, const Entry& y) { return x.used != y.used ? x.used < y.used : x.dir < y.dir; });
            const std::uint64_t need = 5 * pbf_bytes;   // the measured index is ~5.5x its PBF (docs/formats/osm_index.md)
            for (const Entry& e : others) {
                if (others_bytes + need <= budget) break;
                if (in_use.count(e.dir.filename().string())) continue;
                fs::remove_all(e.dir, ec);
                others_bytes -= e.bytes;
            }
            if (others_bytes + need > budget)
                return make_error(ErrorCode::LimitExceeded, "osm: the index of " + extract_id + " needs about " + std::to_string(need) + " bytes, above index_disk_budget_bytes " +
                                                                std::to_string(budget) + " (others in use hold " + std::to_string(others_bytes) + ")");
        }
        import::OsmIndexOptions io;
        if (lim.index_spill_buffer_bytes > 0) io.spill_buffer_bytes = static_cast<std::uint64_t>(lim.index_spill_buffer_bytes);
        if (lim.index_node_cache_bytes > 0) io.node_cache_bytes = static_cast<std::uint64_t>(lim.index_node_cache_bytes);
        if (lim.index_sort_chunk_bytes > 0) io.sort_chunk_bytes = static_cast<std::uint64_t>(lim.index_sort_chunk_bytes);
        const std::string prefix = t_background ? "background: " : "";
        io.progress = [&, prefix](const std::string& stage, std::uint64_t) { set_status([&](OsmStatus& st) { st.detail = prefix + stage; }); };
        set_status([&](OsmStatus& st) { st.phase = OsmStatus::Phase::Indexing; st.extract_id = extract_id; st.detail = prefix + "nodes"; });
        auto built = import::build_osm_index(d.path.string(), dir, io);
        if (!built) return built.error();
        if (budget != 0 && dir_bytes(dir) > budget) {
            const std::uint64_t got = dir_bytes(dir);
            fs::remove_all(dir, ec);
            return make_error(ErrorCode::LimitExceeded, "osm: the index of " + extract_id + " is " + std::to_string(got) + " bytes, above index_disk_budget_bytes " + std::to_string(budget) +
                                                            "; it was deleted");
        }
        return import::OsmIndex::open(dir, false);
    }

    // The tiles acquire() builds: the key and its ring (Chebyshev distance <= ceil(halo_m / tile size)) that exactly this
    // extract set serves and that have no ledger row yet, ascending packed key.
    Result<std::vector<TileKey>> ring_group(const std::vector<std::size_t>& set, const TileKey& key) {
        std::vector<TileKey> out;
        const std::int32_t ring = static_cast<std::int32_t>((cfg.source.halo_m + key.size_m() - 1) / key.size_m());
        for (std::int32_t dy = -ring; dy <= ring; ++dy)
            for (std::int32_t dx = -ring; dx <= ring; ++dx) {
                TileKey tk = key;
                tk.x = key.x + dx;
                tk.y = key.y + dy;
                if (dx == 0 && dy == 0) { out.push_back(tk); continue; }
                if (!tk.valid() || choose_set(tk) != set) continue;
                auto led = store.find_ledger(cfg.source.id, tk.packed());
                if (!led) return led.error();
                if (!*led) out.push_back(tk);
            }
        std::sort(out.begin(), out.end(), [](const TileKey& l, const TileKey& r) { return l.packed() < r.packed(); });
        return out;
    }

    Result<AcquireOutcome> acquire(const TileKey& key, std::int64_t now) {
        if (key.level != 2) return make_error(ErrorCode::InvalidArgument, "osm: only level-2 keys are acquired");
        if (!index_error.empty()) return make_error(ErrorCode::HashMismatch, index_error);
        auto led = store.find_ledger(cfg.source.id, key.packed());
        if (!led) return led.error();
        if (*led) return AcquireOutcome::AlreadyPresent;
        {
            std::lock_guard lock(state_mu);
            if (frozen) return AcquireOutcome::Frozen;
        }

        const auto set = choose_set(key);
        const auto index_pin = store.put_source_pin("osm:index", index_hash, json{{"url", cfg.source.index_url}, {"extracts", extracts.size()}}.dump(), now);
        if (!index_pin) return index_pin.error();
        if (set.empty()) {
            LedgerRequest req;
            req.source_id = cfg.source.id;
            req.raw_key = key.packed();
            req.pin_id = index_pin->id;
            req.kind = AcquisitionKind::Tombstone;
            req.reason = "no extract of the index covers this key";
            req.created_at = now;
            auto r = store.append_ledger(req, {});
            if (!r) return r.error();
            return AcquireOutcome::NoData;
        }

        std::vector<Downloaded> files;
        const auto cleanup = [&] {
            std::error_code ec;
            for (const auto& f : files)
                if (f.temp) std::filesystem::remove(f.path, ec);
        };
        for (const std::size_t i : set) {
            auto d = download(i, now);
            if (!d) {
                cleanup();
                if (is_remote_changed(d.error())) return freeze(d.error(), 0, now);
                set_status([&](OsmStatus& s) { s.phase = OsmStatus::Phase::Idle; s.message = d.error().message; });
                return d.error();
            }
            files.push_back(std::move(*d));
        }

        std::vector<OriginHash> origins;
        for (const auto& f : files) origins.push_back(f.hash);
        std::sort(origins.begin(), origins.end());
        origins.erase(std::unique(origins.begin(), origins.end()), origins.end());
        std::string pbf_name;
        for (std::size_t n = 0; n < files.size(); ++n) pbf_name += (n ? "+" : "") + extracts[set[n]].id + "-" + epoch + ".osm.pbf";

        // Stage 1: one derived index per file (built once, reused by every later key of the extract).
        std::vector<std::shared_ptr<const import::OsmIndex>> indices;
        {
            std::set<std::string> in_use;
            for (const auto& f : files) in_use.insert(hex_of(f.hash));
            for (std::size_t n = 0; n < files.size(); ++n) {
                auto ix = ensure_index(extracts[set[n]].id, files[n], in_use);
                if (!ix) {
                    cleanup();
                    set_status([&](OsmStatus& st) { st.phase = OsmStatus::Phase::Idle; st.message = ix.error().message; });
                    return ix.error();
                }
                indices.push_back(*ix);
            }
        }

        // Stage 2: the key and its ring from the index.
        auto group = ring_group(set, key);
        if (!group) { cleanup(); return group.error(); }
        set_status([&](OsmStatus& st) {
            st.phase = OsmStatus::Phase::Ready;
            st.extract_id = extracts[set[0]].id;
            st.detail.clear();
            st.tiles_total = group->size();
            st.tiles_done = 0;
        });
        import::MemorySink sink;
        {
            import::OsmIndexImportOptions opt;
            opt.jobs = cfg.import_jobs;
            if (lim.index_node_cache_bytes > 0) opt.node_cache_bytes = static_cast<std::uint64_t>(lim.index_node_cache_bytes);
            auto rep = import::import_osm_from_index(indices, *group, sink, opt);
            if (!rep) { cleanup(); set_status([&](OsmStatus& st) { st.phase = OsmStatus::Phase::Idle; st.message = rep.error().message; }); return rep.error(); }
        }
        std::map<std::uint64_t, const import::MemorySink::Entry*> produced;
        const auto entries = sink.entries();
        for (const auto& [id, entry] : entries)
            if (id.first == cfg.layer) produced[id.second.packed()] = &entry;
        std::uint64_t done = 0;
        bool self_has_data = false;
        for (const TileKey& tk : *group) {
            LedgerRequest req;
            req.source_id = cfg.source.id;
            req.raw_key = tk.packed();
            req.pin_id = files[0].pin.id;
            req.created_at = now;
            const auto it = produced.find(tk.packed());
            if (it == produced.end()) {
                req.kind = AcquisitionKind::Tombstone;
                req.reason = "the extract has no OSM data in this tile (" + pbf_name + ")";
                auto r = store.append_ledger(req, {});
                if (!r) { cleanup(); return r.error(); }
            } else {
                req.kind = AcquisitionKind::Data;
                auto r = store.append_ledger(req, origins);
                if (!r) { cleanup(); return r.error(); }
                auto put = raw.put(TileAddress{cfg.scope, cfg.layer, tk}, it->second->header, it->second->body, true);
                if (!put) { cleanup(); return put.error(); }
                if (tk == key) self_has_data = true;
            }
            ++done;
            set_status([&](OsmStatus& st) { st.tiles_done = done; });
        }
        cleanup();
        set_status([&](OsmStatus& st) { st.phase = OsmStatus::Phase::Ready; st.message.clear(); });
        return self_has_data ? AcquireOutcome::Imported : AcquireOutcome::NoData;
    }

    // ---- background download + stage 1 ------------------------------------------------------------------------
    // One step (a download, an index build) at a time under `mu`; before each step the job yields to any waiting
    // acquire() (a step in progress is not cancelled). It writes no ledger row and no tile: only the pinned PBF (pin and
    // "downloaded" event, the origin store) and the derived index.
    void bg_run(const TileKey& key, std::int64_t now) {
        t_background = true;
        if (!index_error.empty()) return;
        const auto set = choose_set(key);
        std::set<std::string> in_use;
        for (const std::size_t i : set) {
            while (waiting.load() > 0 && !bg_stopping.load()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
            if (bg_stopping.load()) return;
            std::lock_guard lock(mu);
            {
                std::lock_guard sl(state_mu);
                if (frozen) return;
            }
            auto d = download(i, now);
            if (!d) {
                if (is_remote_changed(d.error())) (void)freeze(d.error(), 0, now);
                else set_status([&](OsmStatus& s) { s.phase = OsmStatus::Phase::Idle; s.message = d.error().message; s.detail.clear(); });
                return;
            }
            in_use.insert(hex_of(d->hash));
            auto ix = ensure_index(extracts[i].id, *d, in_use);
            std::error_code ec;
            if (d->temp) std::filesystem::remove(d->path, ec);
            if (!ix) {
                set_status([&](OsmStatus& s) { s.phase = OsmStatus::Phase::Idle; s.message = ix.error().message; s.detail.clear(); });
                return;
            }
            set_status([&](OsmStatus& s) {
                if (s.detail.rfind("background: ", 0) == 0 || s.phase == OsmStatus::Phase::Downloading) { s.phase = OsmStatus::Phase::Idle; s.detail.clear(); s.message.clear(); }
            });
        }
    }

    void bg_loop() {
        std::unique_lock lock(bg_mu);
        for (;;) {
            bg_cv.wait(lock, [&] { return bg_stop || bg_pending.has_value(); });
            if (bg_stop) return;
            const auto job = *bg_pending;
            bg_pending.reset();
            bg_busy = true;
            lock.unlock();
            bg_run(job.first, job.second);
            lock.lock();
            bg_busy = false;
            bg_cv.notify_all();
        }
    }

    void set_interest_point(const TileKey& key, std::int64_t now) {
        if (lim.background_build == 0 || key.level != 2) return;
        std::lock_guard lock(bg_mu);
        bg_pending = std::make_pair(key, now);
        if (!bg_thread.joinable()) bg_thread = std::thread([this] { bg_loop(); });
        bg_cv.notify_all();
    }

    void wait_background() {
        std::unique_lock lock(bg_mu);
        bg_cv.wait(lock, [&] { return !bg_pending.has_value() && !bg_busy; });
    }

    void stop_background() {
        {
            std::lock_guard lock(bg_mu);
            bg_stop = true;
            bg_stopping = true;
            bg_cv.notify_all();
        }
        if (bg_thread.joinable()) bg_thread.join();
    }
};

OsmAcquirer::OsmAcquirer(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
OsmAcquirer::~OsmAcquirer() {
    if (impl_) impl_->stop_background();
}

Result<std::unique_ptr<OsmAcquirer>> OsmAcquirer::create(IFetcher& fetcher, AcquisitionStore& store, TileStore& raw,
                                                         OsmAcquirerConfig config, std::int64_t now) {
    if (config.source.kind != AcquisitionSourceKind::OsmExtract || config.layer.empty() || config.scope.empty() || config.work_dir.empty())
        return make_error(ErrorCode::InvalidArgument, "osm: config needs an osm_extract source, a scope, a layer and a work_dir");
    auto impl = std::make_unique<Impl>(fetcher, store, raw, std::move(config));
    impl->epoch = impl->cfg.epoch.empty() ? osm_epoch_for(now) : impl->cfg.epoch;
    {
        auto events = impl->store.source_events(impl->cfg.source.id);
        if (!events) return events.error();
        for (const auto& e : *events)
            if (e.kind == "frozen") {
                impl->frozen = true;
                impl->reason = e.detail;
                impl->status.phase = OsmStatus::Phase::Frozen;
                impl->status.message = e.detail;
            }
    }
    if (!impl->frozen) {   // a frozen source makes no request at all
        // The index of an epoch is pinned: the first create of the epoch fetches it and records `index:<epoch>` (its
        // hash); every later create of the same epoch reads that copy and makes no request. A different remote index
        // is ignored until the next epoch (it is not served data, so nothing freezes).
        std::optional<std::vector<std::uint8_t>> bytes;
        std::optional<OriginHash> pinned_hash;   // recorded for this epoch but its blob is missing
        {
            auto events = impl->store.source_events(impl->cfg.source.id);
            if (!events) return events.error();
            for (const auto& e : *events) {
                if (e.kind != "index:" + impl->epoch) continue;
                const auto d = json::parse(e.detail, nullptr, false);
                if (d.is_discarded() || !d.is_object() || !d.contains("sha256") || !d["sha256"].is_string()) continue;
                const auto dg = digest_from_hex(d["sha256"].get<std::string>());
                if (!dg) continue;
                auto blob = impl->store.get_origin(*dg);
                if (!blob) return blob.error();
                if (!blob->has_value()) {   // the pinned copy is gone: refetch below and compare with this hash
                    pinned_hash = *dg;
                    break;
                }
                impl->index_hash = *dg;
                bytes = std::move(**blob);
                impl->index_pinned = true;
                break;
            }
        }
        if (!bytes) {
            auto idx = impl->fetch_small(impl->cfg.source.index_url, static_cast<std::uint64_t>(impl->lim.max_range_bytes) * 8, now, true);
            if (!idx) return idx.error();
            if (pinned_hash) {
                // The epoch's copy is missing (store damage): the refetched index is used only when it is the pinned one.
                if (impl->index_hash != *pinned_hash) {
                    impl->index_error = "osm: the index of epoch " + impl->epoch + " is missing from the store and the remote index differs (pinned " +
                                        hex_of(*pinned_hash) + ", remote " + hex_of(impl->index_hash) + "); nothing is acquired";
                    std::lock_guard lock(impl->state_mu);
                    impl->status.phase = OsmStatus::Phase::Failed;
                    impl->status.message = impl->index_error;
                }
            } else {
                json detail;
                detail["url"] = impl->cfg.source.index_url;
                detail["sha256"] = hex_of(impl->index_hash);
                auto ev = impl->store.record_source_event(impl->cfg.source.id, 0, "index:" + impl->epoch, detail.dump(), now);
                if (!ev) return ev.error();
            }
            bytes = std::move(*idx);
        }
        if (impl->index_error.empty()) {
            // The index blob is a pinned origin blob: the eviction cap never removes it while the epoch is live.
            if (auto pr = impl->store.pin_origin(impl->index_hash); !pr) return pr.error();
            auto parsed = parse_geofabrik_index(*bytes);
            if (!parsed) return parsed.error();
            impl->extracts = std::move(*parsed);
        }
    }
    return std::unique_ptr<OsmAcquirer>(new OsmAcquirer(std::move(impl)));
}

Result<AcquireOutcome> OsmAcquirer::acquire(const TileKey& key, std::int64_t now) {
    // A request takes priority over the background job: it announces itself (the job yields before its next step) and
    // the indexes of the extracts it needs are never evicted by the job.
    impl_->waiting.fetch_add(1);
    {
        std::lock_guard sl(impl_->state_mu);
        impl_->waiting_ids.clear();
    }
    if (key.level == 2) {
        std::set<std::string> ids;
        for (const auto i : impl_->choose_set(key)) ids.insert(impl_->extracts[i].id);
        std::lock_guard sl(impl_->state_mu);
        impl_->waiting_ids = std::move(ids);
    }
    std::lock_guard lock(impl_->mu);
    impl_->waiting.fetch_sub(1);
    auto r = impl_->acquire(key, now);
    {
        std::lock_guard sl(impl_->state_mu);
        impl_->waiting_ids.clear();
    }
    return r;
}

void OsmAcquirer::set_interest_point(const TileKey& key, std::int64_t now) { impl_->set_interest_point(key, now); }
void OsmAcquirer::wait_background() { impl_->wait_background(); }

std::vector<std::string> OsmAcquirer::extracts_for(const TileKey& key) const {
    std::vector<std::string> out;
    for (const auto i : impl_->choose_set(key)) out.push_back(impl_->extracts[i].id);
    return out;
}

bool OsmAcquirer::frozen() const {
    std::lock_guard lock(impl_->state_mu);
    return impl_->frozen;
}
const std::string& OsmAcquirer::frozen_reason() const { return impl_->reason; }
OsmStatus OsmAcquirer::status() const {
    std::lock_guard lock(impl_->state_mu);
    return impl_->status;
}
AcquireStats OsmAcquirer::stats() const {
    std::lock_guard lock(impl_->state_mu);
    return AcquireStats{impl_->requests, impl_->bytes};
}
const std::string& OsmAcquirer::epoch() const { return impl_->epoch; }

} // namespace g2m
