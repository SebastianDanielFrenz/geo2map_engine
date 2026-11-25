// g2m_acquire_smoke - ONE manual live run of the Mapterhorn acquirer (docs/pipeline/acquisition.md "Live smoke run").
//
//   g2m_acquire_smoke --i-understand-this-uses-the-network --out DIR --limits data/acquisition/limits.json
//       [--index-url U] [--attribution-url U]
//       [--max-total-bytes 52428800] [--max-requests-per-s 2] [--keys N]
//       [--local-store DIR --local-scope S --local-layer L]  keys are taken from that store (level 2), heights compared
//       [--lon L --lat B]                                    else N keys around this point
//   --source osm [--lon L --lat B] [--epoch YYMMDD] [--index-url U]   the OSM acquirer: ONE key at that point (default
//       Bremen) = one whole Geofabrik extract; use a small extract and a cap that fits it (e.g. --max-total-bytes 157286400)
//   --source osm-index --pbf FILE --golden FILE [--limit-tiles N] [--jobs N] [--reuse-index 1]   OFFLINE (no flag needed): the OSM
//       index gates (b) all golden tile hashes equal and (f) peak RSS within import_rss_budget_bytes, see run_osm_index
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
#include "g2m/core/hash.h"
#include "g2m/http/http_fetcher.h"
#include "g2m/import/osm_index.h"
#include "g2m/import/osm_index_tiles.h"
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
#include <set>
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

// --source osm-index: gates (b) and (f) of the OSM index (docs/formats/osm_index.md). NO network: builds the index of a local
// PBF (stage 1), then every tile listed in a golden file (`<TileKey::packed hex> <body sha256>` per line) through stage 2 and
// compares each tile's body hash on the spot (a hashing sink: nothing is kept in memory). Reports stage 1 time and peak RSS,
// total time, tiles equal / different / missing, peak RSS against import_rss_budget_bytes.
class HashSink final : public g2m::import::ITileSink {
public:
    explicit HashSink(const std::map<std::uint64_t, std::string>& golden) : golden_(golden) {}
    g2m::Result<void> put(const std::string&, const g2m::TileKey& key, g2m::TileHeader, std::span<const std::uint8_t> body) override {
        const auto it = golden_.find(key.packed());
        if (it == golden_.end()) { ++extra; return {}; }
        const auto d = g2m::Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(body.data()), body.size()));
        if (g2m::to_hex(std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(d.data()), d.size())) == it->second) ++equal;
        else { ++different; if (different <= 5) std::printf("DIFFERENT tile %016llx\n", static_cast<unsigned long long>(key.packed())); }
        seen.insert(key.packed());
        return {};
    }
    std::uint64_t equal = 0, different = 0, extra = 0;
    std::set<std::uint64_t> seen;

private:
    const std::map<std::uint64_t, std::string>& golden_;
};

int run_osm_index(std::map<std::string, std::string>& a, const g2m::AcquisitionLimits& lim) {
    namespace fs = std::filesystem;
    if (!a.count("pbf") || !a.count("golden")) { std::fprintf(stderr, "--source osm-index needs --pbf FILE and --golden FILE\n"); return 2; }
    const auto limits = lim.for_source("osm");
    std::map<std::uint64_t, std::string> golden;
    {
        std::ifstream in(a["golden"]);
        std::string line;
        while (std::getline(in, line)) {
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();   // git may have turned LF into CRLF
            if (line.size() < 18) continue;
            golden[std::stoull(line.substr(0, 16), nullptr, 16)] = line.substr(17);
        }
    }
    std::vector<g2m::TileKey> keys;
    for (const auto& [packed, h] : golden) {
        const auto k = g2m::TileKey::unpack(packed);
        if (k) keys.push_back(*k);
    }
    if (a.count("limit-tiles")) keys.resize(std::min<std::size_t>(keys.size(), std::stoull(a["limit-tiles"])));
    const fs::path dir = fs::path(a["out"]) / "osm_index_check";
    if (!a.count("reuse-index")) { std::error_code ec; fs::remove_all(dir, ec); }
    std::printf("golden tiles %zu, checking %zu\n", golden.size(), keys.size());

    g2m::import::OsmIndexOptions io;
    if (limits.index_spill_buffer_bytes > 0) io.spill_buffer_bytes = static_cast<std::uint64_t>(limits.index_spill_buffer_bytes);
    if (limits.index_node_cache_bytes > 0) io.node_cache_bytes = static_cast<std::uint64_t>(limits.index_node_cache_bytes);
    if (limits.index_sort_chunk_bytes > 0) io.sort_chunk_bytes = static_cast<std::uint64_t>(limits.index_sort_chunk_bytes);
    auto last = std::chrono::steady_clock::now();
    std::string last_stage;
    io.progress = [&](const std::string& stage, std::uint64_t done) {
        if (stage != last_stage) {
            std::printf("  stage %s (%llu) at %.1f s, RSS %.0f MB\n", stage.c_str(), static_cast<unsigned long long>(done),
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count(), static_cast<double>(peak_rss_bytes()) / 1048576.0);
            last_stage = stage;
        }
    };
    const auto t0 = std::chrono::steady_clock::now();
    if (!fs::exists(dir / "index.json")) {
        auto built = g2m::import::build_osm_index(a["pbf"], dir, io);
        if (!built) { std::printf("ERROR index: %s\n", built.error().message.c_str()); return 1; }
        std::printf("index: %llu nodes, %llu ways (%llu incomplete, %llu long), %llu relations\n", static_cast<unsigned long long>(built->nodes),
                    static_cast<unsigned long long>(built->ways), static_cast<unsigned long long>(built->ways_incomplete),
                    static_cast<unsigned long long>(built->long_ways), static_cast<unsigned long long>(built->relations));
    }
    const double stage1_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const std::uint64_t rss1 = peak_rss_bytes();
    auto opened = g2m::import::OsmIndex::open(dir, false);
    if (!opened) { std::printf("ERROR open: %s\n", opened.error().message.c_str()); return 1; }
    std::printf("stage 1: %.1f s, peak RSS %.0f MB, index %.0f MB\n", stage1_s, static_cast<double>(rss1) / 1048576.0,
                static_cast<double>((*opened)->total_bytes()) / 1048576.0);

    HashSink sink(golden);
    g2m::import::OsmIndexImportOptions opt;
    opt.jobs = static_cast<unsigned>(std::stoi(a.count("jobs") ? a["jobs"] : "4"));
    if (limits.index_node_cache_bytes > 0) opt.node_cache_bytes = static_cast<std::uint64_t>(limits.index_node_cache_bytes);
    const std::shared_ptr<const g2m::import::OsmIndex> idx[] = {*opened};
    const auto t1 = std::chrono::steady_clock::now();
    auto rep = g2m::import::import_osm_from_index(idx, keys, sink, opt);
    if (!rep) { std::printf("ERROR tiles: %s\n", rep.error().message.c_str()); return 1; }
    const double stage2_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    std::uint64_t missing = 0;
    for (const auto& k : keys)
        if (!sink.seen.count(k.packed())) ++missing;
    const std::uint64_t rss = peak_rss_bytes();
    std::printf("stage 2: %.1f s for %zu tiles (%.1f ms/tile)\n", stage2_s, keys.size(), 1000.0 * stage2_s / static_cast<double>(std::max<std::size_t>(1, keys.size())));
    std::printf("gate (b): equal %llu, different %llu, missing %llu, tiles written %llu, empty %llu\n", static_cast<unsigned long long>(sink.equal),
                static_cast<unsigned long long>(sink.different), static_cast<unsigned long long>(missing), static_cast<unsigned long long>(rep->tiles_written),
                static_cast<unsigned long long>(rep->tiles_empty));
    std::printf("gate (f): peak RSS %.0f MB (budget %.0f MB), total %.1f s\n", static_cast<double>(rss) / 1048576.0,
                static_cast<double>(limits.import_rss_budget_bytes) / 1048576.0, stage1_s + stage2_s);
    const bool ok_b = sink.different == 0 && missing == 0 && sink.equal == keys.size();
    const bool ok_f = limits.import_rss_budget_bytes == 0 || rss <= static_cast<std::uint64_t>(limits.import_rss_budget_bytes);
    std::printf("RESULT (b) %s, (f) %s\n", ok_b ? "PASS" : "FAIL", ok_f ? "PASS" : "FAIL");
    return ok_b && ok_f ? 0 : 1;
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
    if (a.count("source") && a["source"] == "osm-index" && a.count("out") && a.count("limits")) {   // offline: no network
        auto limits = load_acquisition_limits(read_file(a["limits"]));
        if (!limits) { std::fprintf(stderr, "limits: %s\n", limits.error().message.c_str()); return 1; }
        return run_osm_index(a, *limits);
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
