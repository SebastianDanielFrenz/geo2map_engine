// g2m_acquire_smoke - ONE manual live run of the Mapterhorn acquirer (docs/pipeline/acquisition.md "Live smoke run").
//
//   g2m_acquire_smoke --i-understand-this-uses-the-network --out DIR --limits data/acquisition/limits.json
//       [--index-url U] [--attribution-url U]
//       [--max-total-bytes 52428800] [--max-requests-per-s 2] [--keys N]
//       [--local-store DIR --local-scope S --local-layer L]  keys are taken from that store (level 2), heights compared
//       [--lon L --lat B]                                    else N keys around this point
//   --source osm [--lon L --lat B] [--epoch YYMMDD] [--index-url U]   the OSM acquirer: ONE key at that point (default
//       Bremen) = one whole Geofabrik extract; use a small extract and a cap that fits it (e.g. --max-total-bytes 157286400)
//   --source glo30 [--lon L --lat B] [--keys N] [--local-store ...]   the GLO-30 fallback: the primary's tombstone is
//       written into the SCRATCH store by this tool (a stand-in: Mapterhorn answers a tombstone only offshore), then the
//       keys are acquired from the real COGs; with --local-store the heights are compared with that layer (DGM1).
//
// Not a test: it makes real requests. It refuses to start without --i-understand-this-uses-the-network. The default
// User-Agent has an empty contact (the operator's contact belongs in a local overlay, never in this tool or the repo).
#include "g2m/acquire/glo30_acquirer.h"
#include "g2m/acquire/mapterhorn.h"
#include "g2m/acquire/osm_acquirer.h"
#include "g2m/core/geo/utm.h"
#include "g2m/http/http_fetcher.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/tile_container.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>

#if defined(_WIN32)
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#endif

using namespace g2m;

namespace {

// Peak resident set (working set) of this process in bytes; 0 where unsupported.
std::uint64_t peak_rss_bytes() {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof pmc)) return static_cast<std::uint64_t>(pmc.PeakWorkingSetSize);
#endif
    return 0;
}

// IFetcher wrapper: a hard total-bytes cap and a minimum spacing between requests.
class Limited final : public IFetcher {
public:
    Limited(IFetcher& inner, std::uint64_t cap, double per_s) : inner_(inner), cap_(cap), gap_(1.0 / per_s) {}
    Result<FetchResponse> fetch(const FetchRequest& request) override {
        if (bytes_ >= cap_) return make_error(ErrorCode::LimitExceeded, "smoke run: total byte cap reached");
        const auto now = std::chrono::steady_clock::now();
        if (requests_ > 0 && std::chrono::duration<double>(now - last_) < gap_)
            std::this_thread::sleep_for(gap_ - (now - last_));
        FetchRequest r = request;
        const std::uint64_t remaining = cap_ - bytes_;
        if (r.max_body_bytes == 0 || r.max_body_bytes > remaining) r.max_body_bytes = remaining;
        last_ = std::chrono::steady_clock::now();
        ++requests_;
        auto resp = inner_.fetch(r);
        if (resp) bytes_ += resp->body.size();
        return resp;
    }
    std::uint64_t requests() const { return requests_; }
    std::uint64_t bytes() const { return bytes_; }

private:
    IFetcher& inner_;
    std::uint64_t cap_;
    std::chrono::duration<double> gap_;
    std::uint64_t requests_ = 0, bytes_ = 0;
    std::chrono::steady_clock::time_point last_{};
};

std::vector<std::byte> read_file(const std::string& p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream o;
    o << f.rdbuf();
    const std::string s = o.str();
    return {reinterpret_cast<const std::byte*>(s.data()), reinterpret_cast<const std::byte*>(s.data()) + s.size()};
}

ElevTile load_elev(TileStore& st, const TileAddress& a, bool& ok) {
    ok = false;
    auto t = st.get(a);
    if (!t || !*t) return {};
    auto body = decode_body((*t)->body);
    if (!body) return {};
    auto e = decode_src_elev(*body);
    if (!e) return {};
    ok = true;
    return std::move(*e);
}

} // namespace

int main(int argc, char** argv) {
    std::map<std::string, std::string> a;
    bool understood = false;
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        if (k == "--i-understand-this-uses-the-network") { understood = true; continue; }
        if (k.rfind("--", 0) != 0 || i + 1 >= argc) { std::fprintf(stderr, "bad argument %s\n", k.c_str()); return 2; }
        a[k.substr(2)] = argv[++i];
    }
    if (!understood || !a.count("out") || !a.count("limits")) {
        std::fprintf(stderr, "usage: g2m_acquire_smoke --i-understand-this-uses-the-network --out DIR --limits FILE [options], see the header of main.cpp\n");
        return 2;
    }
    const auto get = [&](const char* k, const std::string& d) { return a.count(k) ? a[k] : d; };
    const std::uint64_t cap = std::stoull(get("max-total-bytes", "52428800"));
    const double rate = std::stod(get("max-requests-per-s", "2"));
    const int want_keys = std::stoi(get("keys", "4"));

    auto lim = load_acquisition_limits(read_file(a["limits"]));
    if (!lim) { std::fprintf(stderr, "limits: %s\n", lim.error().message.c_str()); return 1; }
    http::HttpFetcherConfig hc;
    hc.user_agent = lim->user_agent_header();   // contact empty unless the operator's overlay set it
    hc.tls_ca_bundle_path = lim->tls_ca_bundle_path;
    auto inner = http::make_http_fetcher(hc);
    if (!inner) { std::fprintf(stderr, "fetcher: %s\n", inner.error().message.c_str()); return 1; }
    Limited fetcher(**inner, cap, rate);

    const std::filesystem::path out = a["out"];
    AcquisitionStoreConfig sc;
    sc.dir = out / "acq";
    sc.inline_max_bytes = lim->origin_inline_max_bytes;
    auto store = AcquisitionStore::open(sc);
    if (!store) { std::fprintf(stderr, "acq store: %s\n", store.error().message.c_str()); return 1; }
    TileStoreConfig tc;
    tc.dir = out / "raw";
    auto raw = TileStore::open(tc);
    if (!raw) { std::fprintf(stderr, "raw store: %s\n", raw.error().message.c_str()); return 1; }

    if (get("source", "mapterhorn") == "osm") {
        OsmAcquirerConfig oc;
        oc.limits = *lim;
        oc.source.id = "osm";
        oc.source.kind = AcquisitionSourceKind::OsmExtract;
        oc.source.index_url = get("index-url", "https://download.geofabrik.de/index-v1.json");
        oc.source.coverage = "global";
        oc.source.halo_m = 2000;
        oc.source.epoch_rule = "latest_january_first";
        oc.source.raw_layer = "g2m.src.osm";
        oc.scope = "smoke";
        oc.layer = "g2m.src.osm";
        oc.epoch = get("epoch", "");
        oc.work_dir = out / "work";
        oc.import_jobs = 4;
        const double lon = std::stod(get("lon", "8.81")), lat = std::stod(get("lat", "53.08"));
        const auto zone = geo::utm_standard_zone(lat, lon);
        if (!zone) { std::fprintf(stderr, "point outside UTM\n"); return 1; }
        const geo::Utm utm;
        const auto f = utm.forward(*zone, lat, lon);
        const TileKey key{*zone, 2, static_cast<std::int32_t>(std::floor(f.easting / 1024.0)), static_cast<std::int32_t>(std::floor(f.northing / 1024.0))};
        const auto now = static_cast<std::int64_t>(std::time(nullptr));
        const auto t0 = std::chrono::steady_clock::now();
        auto acq = OsmAcquirer::create(fetcher, **store, **raw, oc, now);
        if (!acq) { std::fprintf(stderr, "create: %s\n", acq.error().message.c_str()); return 1; }
        std::printf("epoch %s, extracts for the key:", (*acq)->epoch().c_str());
        for (const auto& id : (*acq)->extracts_for(key)) std::printf(" %s", id.c_str());
        std::printf("\n");
        auto r = (*acq)->acquire(key, now);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (!r) std::printf("ERROR %s\n", r.error().message.c_str());
        else std::printf("key %llu (x %d y %d): outcome %d\n", static_cast<unsigned long long>(key.packed()), key.x, key.y, static_cast<int>(*r));
        const auto st = (*acq)->status();
        std::printf("tiles %llu of %llu, bytes %llu of %llu\n", static_cast<unsigned long long>(st.tiles_done), static_cast<unsigned long long>(st.tiles_total),
                    static_cast<unsigned long long>(st.bytes_done), static_cast<unsigned long long>(st.bytes_total));
        std::printf("requests %llu, bytes %llu, time %.1f s\n", static_cast<unsigned long long>(fetcher.requests()),
                    static_cast<unsigned long long>(fetcher.bytes()), secs);
        auto ev = (*store)->source_events("osm");
        if (ev)
            for (const auto& e : *ev) std::printf("event %s %s\n", e.kind.c_str(), e.detail.c_str());
        auto led = (*store)->ledger(0, 10000000);
        if (led) {
            std::size_t data = 0, tomb = 0;
            for (const auto& e : *led) (e.kind == AcquisitionKind::Data ? data : tomb)++;
            std::printf("ledger: %zu data tiles, %zu tombstones\n", data, tomb);
        }
        std::printf("frozen: %s\n", (*acq)->frozen() ? "yes" : "no");
        const std::uint64_t rss = peak_rss_bytes();
        std::printf("peak RSS %.0f MB\n", static_cast<double>(rss) / 1048576.0);
        const std::int64_t warn = lim->for_source("osm").import_peak_rss_warn_bytes;
        if (warn > 0 && rss > static_cast<std::uint64_t>(warn))
            std::printf("WARNING: peak RSS above import_peak_rss_warn_bytes (%lld)\n", static_cast<long long>(warn));
        return r ? 0 : 1;
    }

    MapterhornConfig cfg;
    cfg.limits = *lim;
    cfg.source.id = "mapterhorn";
    cfg.source.kind = AcquisitionSourceKind::Pmtiles;
    cfg.source.index_url = get("index-url", "https://download.mapterhorn.com/download_urls.json");
    cfg.source.attribution_url = get("attribution-url", "https://download.mapterhorn.com/attribution.json");
    cfg.source.coverage = "global";
    cfg.source.max_zoom = 16;
    cfg.source.raw_layer = "g2m.src.elev.mapterhorn";
    cfg.scope = "smoke";
    cfg.layer = "g2m.src.elev.mapterhorn";

    std::vector<TileKey> keys;
    std::unique_ptr<TileStore> local;
    const std::string local_scope = get("local-scope", "home"), local_layer = get("local-layer", "g2m.src.elev.dgm1");
    if (a.count("local-store")) {
        TileStoreConfig lc;
        lc.dir = a["local-store"];
        lc.read_only = true;
        auto l = TileStore::open(lc);
        if (!l) { std::fprintf(stderr, "local store: %s\n", l.error().message.c_str()); return 1; }
        local = std::move(*l);
        auto idx = local->index(local_scope);
        if (!idx) { std::fprintf(stderr, "local index: %s\n", idx.error().message.c_str()); return 1; }
        // every 7th level-2 tile of the layer from the middle on, so the keys spread over the local region
        std::vector<TileKey> all;
        for (const auto& e : *idx)
            if (e.layer == local_layer && e.key.level == 2) all.push_back(e.key);
        for (std::size_t i = all.size() / 2; i < all.size() && static_cast<int>(keys.size()) < want_keys; i += 7) keys.push_back(all[i]);
    } else {
        const double lon = std::stod(get("lon", "8.5")), lat = std::stod(get("lat", "50.0"));
        const geo::Utm utm;
        const auto zone = geo::utm_standard_zone(lat, lon);
        if (!zone) { std::fprintf(stderr, "point outside UTM\n"); return 1; }
        const auto f = utm.forward(*zone, lat, lon);
        for (int i = 0; i < want_keys; ++i)
            keys.push_back(TileKey{*zone, 2, static_cast<std::int32_t>(std::floor(f.easting / 1024.0)) + i % 2,
                                   static_cast<std::int32_t>(std::floor(f.northing / 1024.0)) + i / 2});
    }
    if (keys.empty()) { std::fprintf(stderr, "no keys\n"); return 1; }

    if (get("source", "mapterhorn") == "glo30") {
        Glo30Config gc;
        gc.limits = *lim;
        gc.source.id = "glo30";
        gc.source.kind = AcquisitionSourceKind::CogDem;
        gc.source.index_url = get("base-url", "https://copernicus-dem-30m.s3.amazonaws.com");
        gc.source.coverage = "global";
        gc.source.raw_layer = "g2m.src.elev.glo30";
        gc.source.fallback_for = "mapterhorn";
        gc.scope = "smoke";
        gc.layer = "g2m.src.elev.glo30";
        auto pin = (*store)->put_source_pin("mapterhorn:smoke-standin", Sha256::of(std::string_view("smoke stand-in")), "{}", 1);
        if (!pin) { std::fprintf(stderr, "pin: %s\n", pin.error().message.c_str()); return 1; }
        for (const TileKey& key : keys) {
            LedgerRequest req;
            req.source_id = "mapterhorn";
            req.raw_key = key.packed();
            req.pin_id = pin->id;
            req.kind = AcquisitionKind::Tombstone;
            req.reason = "smoke stand-in tombstone";
            req.created_at = 1;
            if (auto w = (*store)->append_ledger(req, {}); !w) { std::fprintf(stderr, "ledger: %s\n", w.error().message.c_str()); return 1; }
        }
        const auto g0 = std::chrono::steady_clock::now();
        auto gacq = Glo30Acquirer::create(fetcher, **store, **raw, gc, 1);
        if (!gacq) { std::fprintf(stderr, "create: %s\n", gacq.error().message.c_str()); return 1; }
        std::vector<double> diffs;
        for (const TileKey& key : keys) {
            const auto k0 = std::chrono::steady_clock::now();
            auto r = (*gacq)->acquire(key, 2);
            const double ks = std::chrono::duration<double>(std::chrono::steady_clock::now() - k0).count();
            if (!r) { std::printf("key %llu: ERROR %s\n", static_cast<unsigned long long>(key.packed()), r.error().message.c_str()); continue; }
            std::printf("key %llu (x %d y %d): outcome %d in %.1f s\n", static_cast<unsigned long long>(key.packed()), key.x, key.y, static_cast<int>(*r), ks);
            auto led = (*store)->find_ledger("glo30", key.packed());
            if (led && *led) std::printf("  ledger row: %s\n", (*led)->reason.c_str());
            if (*r != AcquireOutcome::Imported) continue;
            bool ok1 = false;
            const ElevTile mine = load_elev(**raw, TileAddress{gc.scope, gc.layer, key}, ok1);
            if (!ok1) continue;
            std::int32_t lo = INT32_MAX, hi = INT32_MIN;
            for (auto h : mine.heights.data()) if (h != kHeightNoData) { lo = std::min(lo, h); hi = std::max(hi, h); }
            std::printf("  heights %.1f .. %.1f m\n", lo / 256.0, hi / 256.0);
            if (local) {
                bool ok2 = false;
                const ElevTile ref = load_elev(*local, TileAddress{local_scope, local_layer, key}, ok2);
                if (!ok2 || mine.georef.width != ref.georef.width || mine.georef.height != ref.georef.height) continue;
                for (int pi = 0; pi < 20; ++pi)
                    for (int pj = 0; pj < 20; ++pj) {
                        const int col = 20 + pi * (mine.georef.width - 40) / 19, row = 20 + pj * (mine.georef.height - 40) / 19;
                        const auto h1 = mine.heights.at(col, row), h2 = ref.heights.at(col, row);
                        if (h1 != kHeightNoData && h2 != kHeightNoData) diffs.push_back(std::abs(static_cast<double>(h1) - static_cast<double>(h2)) / 256.0);
                    }
            }
        }
        const double gsecs = std::chrono::duration<double>(std::chrono::steady_clock::now() - g0).count();
        std::printf("requests %llu, bytes %llu, time %.1f s\n", static_cast<unsigned long long>(fetcher.requests()),
                    static_cast<unsigned long long>(fetcher.bytes()), gsecs);
        if (!diffs.empty()) {
            std::sort(diffs.begin(), diffs.end());
            double mean = 0;
            for (double d : diffs) mean += d;
            std::printf("height check vs %s/%s: %zu points, mean abs %.2f m, 95th %.2f m, max %.2f m\n", local_scope.c_str(), local_layer.c_str(),
                        diffs.size(), mean / static_cast<double>(diffs.size()), diffs[diffs.size() * 95 / 100], diffs.back());
        }
        std::printf("frozen: %s\n", (*gacq)->frozen() ? "yes" : "no");
        std::printf("peak RSS %.0f MB\n", static_cast<double>(peak_rss_bytes()) / 1048576.0);
        return 0;
    }

    const auto t0 = std::chrono::steady_clock::now();
    auto acq = MapterhornAcquirer::create(fetcher, **store, **raw, cfg, 1);
    if (!acq) { std::fprintf(stderr, "create: %s\n", acq.error().message.c_str()); return 1; }
    double worst = 0, sum_abs = 0;
    int compared = 0;
    for (const TileKey& key : keys) {
        auto r = (*acq)->acquire(key, 2);
        if (!r) { std::printf("key %llu: ERROR %s\n", static_cast<unsigned long long>(key.packed()), r.error().message.c_str()); continue; }
        std::printf("key %llu (x %d y %d): outcome %d\n", static_cast<unsigned long long>(key.packed()), key.x, key.y, static_cast<int>(*r));
        if (*r != AcquireOutcome::Imported || !local) continue;
        bool ok1 = false, ok2 = false;
        const ElevTile mine = load_elev(**raw, TileAddress{cfg.scope, cfg.layer, key}, ok1);
        const ElevTile ref = load_elev(*local, TileAddress{local_scope, local_layer, key}, ok2);
        if (!ok1 || !ok2) { std::printf("  compare: tile missing on one side\n"); continue; }
        if (mine.georef.width != ref.georef.width || mine.georef.height != ref.georef.height || mine.georef.registration != ref.georef.registration ||
            mine.georef.row_order != ref.georef.row_order) {
            std::printf("  compare: rasters differ in layout (%dx%d vs %dx%d), skipped\n", mine.georef.width, mine.georef.height, ref.georef.width, ref.georef.height);
            continue;
        }
        // 5 x 4 = 20 points spread over the tile
        for (int pi = 0; pi < 5; ++pi)
            for (int pj = 0; pj < 4; ++pj) {
                const int col = 100 + pi * (mine.georef.width - 200) / 4, row = 100 + pj * (mine.georef.height - 200) / 3;
                const auto h1 = mine.heights.at(col, row), h2 = ref.heights.at(col, row);
                if (h1 == kHeightNoData || h2 == kHeightNoData) continue;
                const double d = std::abs(static_cast<double>(h1) - static_cast<double>(h2)) / 256.0;
                worst = std::max(worst, d);
                sum_abs += d;
                ++compared;
            }
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("requests %llu, bytes %llu, time %.1f s\n", static_cast<unsigned long long>(fetcher.requests()),
                static_cast<unsigned long long>(fetcher.bytes()), secs);
    for (const auto& p : (*acq)->pins())
        std::printf("pin %s identity %s\n", p.source_id.c_str(), to_hex(std::span<const std::uint8_t>(p.identity.data(), p.identity.size())).c_str());
    if (compared > 0)
        std::printf("height check vs %s/%s: %d points, max abs difference %.3f m, mean %.3f m\n", local_scope.c_str(), local_layer.c_str(), compared, worst, sum_abs / compared);
    std::printf("frozen: %s\n", (*acq)->frozen() ? "yes" : "no");
    return 0;
}
