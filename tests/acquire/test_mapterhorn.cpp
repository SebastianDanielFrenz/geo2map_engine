// The Mapterhorn acquirer (docs/pipeline/acquisition.md, increment 4) on an in-memory fetcher double and a small
// PMTiles v3 archive built by the test itself (lossless WebP Terrarium tiles). No network, no committed binaries.
//
// The synthetic terrain is linear in global Web Mercator pixel coordinates, so bilinear sampling is exact and the
// expected height of every sample of the acquired key is an analytic formula (tolerance: Terrarium's 1/256 m steps).
// Recorded sabotages (each fails the named checks, verified by hand):
//   - If-Match dropped in range_source.cpp  -> "with_if_match == range_reads - 1" fails (the ETag comparison on the answer
//     still freezes a changed archive, so the freeze case alone would not notice)
//   - Terrarium offset 32768 -> 32767 in the test's encoder is not a sabotage of the product; the product-side one is
//     decode/terrarium_dem.cpp's offset: every height check fails by 1 m.

#include "test_tmp.h"
#include "g2m/acquire/mapterhorn.h"
#include "g2m/core/det_math.h"
#include "g2m/core/geo/utm.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/tile_container.h"
#include "g2m/server/request_governor.h"

#include <catch2/catch_test_macros.hpp>
#include <webp/encode.h>

#include <atomic>
#include <functional>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>

using namespace g2m;

namespace {

constexpr int kZoom = 10;
constexpr int kTile = 32;                    // pixels per tile side in the test archive
constexpr double kLon = 8.5, kLat = 50.0;    // inside UTM 32N

std::filesystem::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_mh_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    std::filesystem::remove_all(p);
    return p;
}

std::vector<std::byte> read_bytes(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    REQUIRE(f.good());
    std::ostringstream o;
    o << f.rdbuf();
    const std::string s = o.str();
    return {reinterpret_cast<const std::byte*>(s.data()), reinterpret_cast<const std::byte*>(s.data()) + s.size()};
}

void varint(std::vector<std::uint8_t>& out, std::uint64_t v) {
    while (v >= 0x80) { out.push_back(static_cast<std::uint8_t>(v | 0x80)); v >>= 7; }
    out.push_back(static_cast<std::uint8_t>(v));
}
void u64le(std::vector<std::uint8_t>& h, std::size_t at, std::uint64_t v) {
    for (int i = 0; i < 8; ++i) h[at + i] = static_cast<std::uint8_t>(v >> (8 * i));
}

// Terrain model: pixel value at global pixel (i, j) of the zoom-kZoom mosaic.
struct Terrain {
    double i0, j0;
    double height(double gx, double gy) const { return 300.0 + 0.02 * (gx - i0) + 0.03 * (gy - j0); }
};
double world_px() { return static_cast<double>(std::int64_t{1} << kZoom) * kTile; }
double gx_of(double lon) { return (lon + 180.0) / 360.0 * world_px(); }
double gy_of(double lat) { return (1.0 - det::asinh(det::tan(lat * det::kPi / 180.0)) / det::kPi) * 0.5 * world_px(); }

std::vector<std::uint8_t> webp_tile(int tx, int ty, const Terrain& t) {
    std::vector<std::uint8_t> rgba(kTile * kTile * 4);
    for (int r = 0; r < kTile; ++r)
        for (int c = 0; c < kTile; ++c) {
            const double h = t.height(static_cast<double>(tx) * kTile + c, static_cast<double>(ty) * kTile + r);
            const auto v = static_cast<std::uint32_t>(std::llround((h + 32768.0) * 256.0));
            std::uint8_t* p = &rgba[(static_cast<std::size_t>(r) * kTile + c) * 4];
            p[0] = static_cast<std::uint8_t>(v >> 16);
            p[1] = static_cast<std::uint8_t>(v >> 8);
            p[2] = static_cast<std::uint8_t>(v);
            p[3] = 255;
        }
    std::uint8_t* out = nullptr;
    const std::size_t n = WebPEncodeLosslessRGBA(rgba.data(), kTile, kTile, kTile * 4, &out);
    REQUIRE(n > 0);
    std::vector<std::uint8_t> bytes(out, out + n);
    WebPFree(out);
    return bytes;
}

// A PMTiles v3 archive (uncompressed directories, one root directory, no leaves) of the tiles x0..x1 / y0..y1.
std::string build_archive(int x0, int x1, int y0, int y1, const Terrain& t, int max_zoom = kZoom) {
    struct T { std::uint64_t id; std::vector<std::uint8_t> bytes; };
    std::vector<T> tiles;
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            const auto id = pmtiles_zxy_to_tile_id(kZoom, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
            REQUIRE(id.ok());
            tiles.push_back({*id, webp_tile(x, y, t)});
        }
    std::sort(tiles.begin(), tiles.end(), [](const T& a, const T& b) { return a.id < b.id; });
    std::vector<std::uint8_t> dir, data;
    varint(dir, tiles.size());
    std::uint64_t last = 0;
    for (const auto& tl : tiles) { varint(dir, tl.id - last); last = tl.id; }
    for (std::size_t i = 0; i < tiles.size(); ++i) varint(dir, 1);
    for (const auto& tl : tiles) varint(dir, tl.bytes.size());
    std::uint64_t off = 0;
    for (std::size_t i = 0; i < tiles.size(); ++i) { varint(dir, i == 0 ? off + 1 : 0); off += tiles[i].bytes.size(); }
    for (const auto& tl : tiles) data.insert(data.end(), tl.bytes.begin(), tl.bytes.end());
    const std::string meta = "{}";
    std::vector<std::uint8_t> h(127, 0);
    std::memcpy(h.data(), "PMTiles", 7);
    h[7] = 3;
    const std::uint64_t root_off = 127, meta_off = root_off + dir.size(), tile_off = meta_off + meta.size();
    u64le(h, 8, root_off);   u64le(h, 16, dir.size());
    u64le(h, 24, meta_off);  u64le(h, 32, meta.size());
    u64le(h, 40, 0);         u64le(h, 48, 0);
    u64le(h, 56, tile_off);  u64le(h, 64, data.size());
    u64le(h, 72, tiles.size()); u64le(h, 80, tiles.size()); u64le(h, 88, tiles.size());
    h[96] = 1; h[97] = 1; h[98] = 1; h[99] = 4; h[100] = kZoom; h[101] = static_cast<std::uint8_t>(max_zoom);
    std::string out(h.begin(), h.end());
    out.append(dir.begin(), dir.end());
    out += meta;
    out.append(data.begin(), data.end());
    return out;
}

// In-memory HTTP server double: GET, Range, If-Match, ETag; every request is recorded.
class Fake final : public IFetcher {
public:
    struct File { std::string bytes; std::string etag; };
    struct Seen { std::string url; bool range; std::string if_match; };
    void put(const std::string& url, std::string bytes, std::string etag) {
        std::lock_guard l(mu);
        files[url] = {std::move(bytes), std::move(etag)};
    }
    void set_etag(const std::string& url, std::string etag) {
        std::lock_guard l(mu);
        files[url].etag = std::move(etag);
    }
    Result<FetchResponse> fetch(const FetchRequest& req) override {
        std::lock_guard l(mu);
        seen.push_back({req.url, req.range.has_value(), req.if_match});
        FetchResponse r;
        const auto it = files.find(req.url);
        if (it == files.end()) { r.http_status = 404; return r; }
        const File& f = it->second;
        if (!req.if_match.empty() && req.if_match != f.etag) { r.http_status = 412; return r; }
        r.etag = f.etag;
        if (!req.range) {
            r.http_status = 200;
            r.body.assign(f.bytes.begin(), f.bytes.end());
            r.content_length = static_cast<std::int64_t>(f.bytes.size());
            return r;
        }
        const std::uint64_t a = req.range->first;
        const std::uint64_t b = std::min<std::uint64_t>(req.range->last, f.bytes.size() - 1);
        r.http_status = 206;
        r.range_start = static_cast<std::int64_t>(a);
        r.range_total = static_cast<std::int64_t>(f.bytes.size());
        if (a < f.bytes.size()) r.body.assign(f.bytes.begin() + static_cast<std::ptrdiff_t>(a), f.bytes.begin() + static_cast<std::ptrdiff_t>(b + 1));
        r.content_length = static_cast<std::int64_t>(r.body.size());
        return r;
    }
    std::size_t count(const std::string& prefix) const {
        std::size_t n = 0;
        for (const auto& s : seen) n += s.url.rfind(prefix, 0) == 0;
        return n;
    }
    std::mutex mu;
    std::map<std::string, File> files;
    std::vector<Seen> seen;
};

const char* kIndexUrl = "http://source.test/download_urls.json";
const char* kAttrUrl = "http://source.test/attribution.json";
const char* kArchiveUrl = "https://download.test/region.pmtiles";   // as the index names it

TileKey home_key(int dx = 0, int dy = 0) {
    const geo::Utm utm;
    const auto zone = geo::utm_standard_zone(kLat, kLon);
    REQUIRE(zone.has_value());
    const auto f = utm.forward(*zone, kLat, kLon);
    return TileKey{*zone, 2, static_cast<std::int32_t>(std::floor(f.easting / 1024.0)) + dx, static_cast<std::int32_t>(std::floor(f.northing / 1024.0)) + dy};
}

struct Rig {
    std::filesystem::path dir;
    Fake fake;
    Terrain terrain;
    std::unique_ptr<AcquisitionStore> store;
    std::unique_ptr<TileStore> raw;
    MapterhornConfig cfg;
    std::string archive;

    explicit Rig(const char* name, bool with_data = true) {
        dir = fresh_dir(name);
        terrain = {std::floor(gx_of(kLon)), std::floor(gy_of(kLat))};
        const int cx = static_cast<int>(std::floor(gx_of(kLon) / kTile));
        const int cy = static_cast<int>(std::floor(gy_of(kLat) / kTile));
        archive = with_data ? build_archive(cx - 1, cx + 1, cy - 1, cy + 1, terrain) : build_archive(cx + 50, cx + 51, cy + 50, cy + 51, terrain);
        std::ostringstream idx;
        idx << R"({"version":"test","items":[{"name":"region.pmtiles","url":")" << kArchiveUrl << R"(","md5sum":"x","size":)" << archive.size()
            << R"(,"min_lon":8.0,"min_lat":49.5,"max_lon":9.0,"max_lat":50.5,"min_zoom":0,"max_zoom":)" << kZoom << "}]}";
        fake.put(kIndexUrl, idx.str(), "\"idx\"");
        fake.put(kAttrUrl, "[]", "\"att\"");
        fake.put(kArchiveUrl, archive, "\"arch-1\"");

        auto lim = load_acquisition_limits(read_bytes(std::filesystem::path(G2M_SOURCE_DIR) / "data" / "acquisition" / "limits.json"));
        REQUIRE(lim.ok());
        cfg.limits = *lim;
        cfg.source.id = "mapterhorn";
        cfg.source.kind = AcquisitionSourceKind::Pmtiles;
        cfg.source.index_url = kIndexUrl;
        cfg.source.attribution_url = kAttrUrl;
        cfg.source.coverage = "global";
        cfg.source.max_zoom = 16;
        cfg.source.raw_layer = "g2m.src.elev.mapterhorn";
        cfg.scope = "world";
        cfg.layer = "g2m.src.elev.mapterhorn";

        AcquisitionStoreConfig sc;
        sc.dir = dir / "acq";
        sc.inline_max_bytes = lim->origin_inline_max_bytes;
        auto s = AcquisitionStore::open(sc);
        REQUIRE(s.ok());
        store = std::move(*s);
        TileStoreConfig tc;
        tc.dir = dir / "raw";
        auto r = TileStore::open(tc);
        REQUIRE(r.ok());
        raw = std::move(*r);
    }
    std::unique_ptr<MapterhornAcquirer> acquirer() {
        auto a = MapterhornAcquirer::create(fake, *store, *raw, cfg, 1000);
        REQUIRE(a.ok());
        return std::move(*a);
    }
    ElevTile load(const TileKey& key) {
        auto st = raw->get(TileAddress{cfg.scope, cfg.layer, key});
        REQUIRE(st.ok());
        REQUIRE(st->has_value());
        auto body = decode_body((*st)->body);
        REQUIRE(body.ok());
        auto e = decode_src_elev(*body);
        REQUIRE(e.ok());
        return std::move(*e);
    }
};

// The analytic height (m) of sample (col,row) of the key's 1 m cell raster.
double expected_height(const Terrain& t, const TileKey& key, int col, int row) {
    const geo::Utm utm;
    const double e = static_cast<double>(key.min_easting()) + col + 0.5;
    const double n = static_cast<double>(key.min_northing() + key.size_m()) - (row + 0.5);
    const auto ll = utm.reverse(key.zone, e, n);
    return t.height(gx_of(ll.lon) - 0.5, gy_of(ll.lat) - 0.5);
}

} // namespace

TEST_CASE("mapterhorn: archive choice and index parsing", "[acquisition][mapterhorn]") {
    const std::string j = R"({"version":"v","items":[
      {"name":"planet","url":"https://h/planet.pmtiles","md5sum":"a","size":1000,"min_lon":-180,"min_lat":-90,"max_lon":180,"max_lat":90,"min_zoom":0,"max_zoom":12},
      {"name":"de","url":"https://h/de.pmtiles","md5sum":"b","size":50,"min_lon":5,"min_lat":47,"max_lon":16,"max_lat":55,"min_zoom":13,"max_zoom":17},
      {"name":"de2","url":"https://h/de2.pmtiles","md5sum":"c","size":40,"min_lon":5,"min_lat":47,"max_lon":16,"max_lat":55,"min_zoom":13,"max_zoom":17}]})";
    auto idx = parse_mapterhorn_index({reinterpret_cast<const std::uint8_t*>(j.data()), j.size()});
    REQUIRE(idx.ok());
    REQUIRE(idx->archives.size() == 3);
    // the deepest usable zoom wins (cap 16: de/de2 give 16, planet 12), then the smaller file
    CHECK(choose_mapterhorn_archive(*idx, 8, 50, 8.1, 50.1, 16)->name == "de2");
    // a box outside the regional archives falls back to the planet file
    CHECK(choose_mapterhorn_archive(*idx, -70, -10, -69.9, -9.9, 16)->name == "planet");
    // a cap below the regional minimum zoom excludes it
    CHECK(choose_mapterhorn_archive(*idx, 8, 50, 8.1, 50.1, 12)->name == "planet");
    // a box straddling the regional edge needs the planet file
    CHECK(choose_mapterhorn_archive(*idx, 15.9, 50, 16.1, 50.1, 16)->name == "planet");
    const std::string bad = R"({"items":[{"name":"x"}]})";
    CHECK_FALSE(parse_mapterhorn_index({reinterpret_cast<const std::uint8_t*>(bad.data()), bad.size()}).ok());
}

TEST_CASE("mapterhorn: a key is built from byte ranges, heights match the analytic terrain", "[acquisition][mapterhorn]") {
    Rig rig("import");
    auto a = rig.acquirer();
    const TileKey key = home_key();
    auto r = a->acquire(key, 2000);
    REQUIRE(r.ok());
    REQUIRE(*r == AcquireOutcome::Imported);

    const ElevTile e = rig.load(key);
    CHECK(e.heights.width() == 1024);
    CHECK(e.heights.height() == 1024);
    for (const auto [col, row] : {std::pair{0, 0}, {1023, 0}, {0, 1023}, {1023, 1023}, {512, 512}, {100, 900}, {900, 100}}) {
        const double got = static_cast<double>(e.heights.at(col, row)) / 256.0;
        CHECK(std::abs(got - expected_height(rig.terrain, key, col, row)) < 0.02);
    }

    // The tile records its inputs: the WebP blobs and the pin identity, and the pin names the archive.
    auto st = rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, key});
    REQUIRE(st.ok());
    CHECK((*st)->header.inputs.size() >= 2);
    REQUIRE(a->pins().size() == 1);
    CHECK(a->pins()[0].source_id == "mapterhorn:region.pmtiles");

    // Every range read carries If-Match with the pinned ETag; the archive is never fetched whole.
    // The first read (header + root window) learns the ETag; every later one sends it.
    std::size_t range_reads = 0, with_if_match = 0;
    for (const auto& s : rig.fake.seen)
        if (s.url == kArchiveUrl) {
            CHECK(s.range);
            ++range_reads;
            if (s.if_match.empty()) continue;
            CHECK(s.if_match == "\"arch-1\"");
            ++with_if_match;
        }
    CHECK(range_reads >= 2);
    CHECK(with_if_match == range_reads - 1);
    const auto st1 = a->stats();
    CHECK(st1.bytes < rig.archive.size() + 1000);

    // Repeating the key answers from the ledger without a request.
    const auto before = rig.fake.seen.size();
    auto again = a->acquire(key, 3000);
    REQUIRE(again.ok());
    CHECK(*again == AcquireOutcome::AlreadyPresent);
    CHECK(rig.fake.seen.size() == before);
}

TEST_CASE("mapterhorn: the same inputs give the same raw tile in two independent stores", "[acquisition][mapterhorn]") {
    Rig r1("det1"), r2("det2");
    auto a1 = r1.acquirer();
    auto a2 = r2.acquirer();
    const TileKey key = home_key();
    REQUIRE(*a1->acquire(key, 10) == AcquireOutcome::Imported);
    REQUIRE(*a2->acquire(key, 99999) == AcquireOutcome::Imported);
    auto s1 = r1.raw->get(TileAddress{r1.cfg.scope, r1.cfg.layer, key});
    auto s2 = r2.raw->get(TileAddress{r2.cfg.scope, r2.cfg.layer, key});
    REQUIRE(s1.ok());
    REQUIRE(s2.ok());
    CHECK((*s1)->container() == (*s2)->container());
}

TEST_CASE("mapterhorn: a key the archive does not cover is a tombstone, definitive and request-free the second time", "[acquisition][mapterhorn]") {
    Rig rig("nodata", /*with_data=*/false);
    auto a = rig.acquirer();
    const TileKey key = home_key();
    auto r = a->acquire(key, 2000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::NoData);
    auto led = rig.store->find_ledger("mapterhorn", key.packed());
    REQUIRE(led.ok());
    REQUIRE(led->has_value());
    CHECK((*led)->kind == AcquisitionKind::Tombstone);
    CHECK_FALSE((*led)->reason.empty());
    CHECK_FALSE(rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, key})->has_value());
    const auto before = rig.fake.seen.size();
    CHECK(*a->acquire(key, 3000) == AcquireOutcome::AlreadyPresent);
    CHECK(rig.fake.seen.size() == before);
}

TEST_CASE("mapterhorn: a changed archive freezes the source; acquired tiles stay, nothing more is fetched", "[acquisition][mapterhorn]") {
    Rig rig("freeze");
    auto a = rig.acquirer();
    const TileKey k1 = home_key();
    REQUIRE(*a->acquire(k1, 2000) == AcquireOutcome::Imported);
    const auto kept = (*rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, k1}))->container();

    rig.fake.set_etag(kArchiveUrl, "\"arch-2\"");   // the remote archive was replaced
    const TileKey k2 = home_key(1, 0);
    auto r = a->acquire(k2, 3000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Frozen);
    CHECK(a->frozen());
    CHECK(a->frozen_reason().find("remote changed") != std::string::npos);

    // frozen: no further request of any kind, a known key still answers, the earlier tile is untouched
    const auto before = rig.fake.seen.size();
    CHECK(*a->acquire(home_key(0, 1), 4000) == AcquireOutcome::Frozen);
    CHECK(*a->acquire(k1, 4001) == AcquireOutcome::AlreadyPresent);
    CHECK(rig.fake.seen.size() == before);
    CHECK((*rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, k1}))->container() == kept);
    CHECK_FALSE(rig.store->find_ledger("mapterhorn", k2.packed())->has_value());
}

TEST_CASE("mapterhorn: a freeze is recorded, survives a restart, and leaves the world id and served keys alone", "[acquisition][mapterhorn]") {
    Rig rig("freeze_persist");
    auto a = rig.acquirer();
    const TileKey k1 = home_key();
    REQUIRE(*a->acquire(k1, 2000) == AcquireOutcome::Imported);

    // a world that started with this archive
    auto w = rig.store->create_world("{\"elev\":1}", "{}", 2100);
    REQUIRE(w.ok());
    REQUIRE(rig.store->add_world_pin(w->id, a->pins()[0]).ok());
    auto id = rig.store->seal_world(w->id);
    REQUIRE(id.ok());

    rig.fake.set_etag(kArchiveUrl, "\"arch-2\"");
    REQUIRE(*a->acquire(home_key(1, 0), 3000) == AcquireOutcome::Frozen);
    auto ev = rig.store->source_events("mapterhorn");
    REQUIRE(ev.ok());
    REQUIRE(ev->size() == 1);
    CHECK(ev->front().kind == "frozen");
    CHECK(ev->front().detail.find("remote changed") != std::string::npos);
    CHECK(*rig.store->compute_world_id(w->id) == *id);   // the world id did not move

    // a restart: a new acquirer on the same stores is frozen at once, makes no request (not even the index), still answers known keys
    const auto before = rig.fake.seen.size();
    auto b = MapterhornAcquirer::create(rig.fake, *rig.store, *rig.raw, rig.cfg, 4000);
    REQUIRE(b.ok());
    CHECK((*b)->frozen());
    CHECK(rig.fake.seen.size() == before);
    CHECK(*(*b)->acquire(k1, 4001) == AcquireOutcome::AlreadyPresent);
    CHECK(*(*b)->acquire(home_key(0, 1), 4002) == AcquireOutcome::Frozen);
    CHECK(rig.fake.seen.size() == before);
    CHECK(rig.store->source_events("mapterhorn")->size() == 1);   // the same event is not written twice
}

TEST_CASE("mapterhorn: an archive that no longer matches the world's pin freezes the source, even with an unchanged ETag", "[acquisition][mapterhorn]") {
    Rig rig("pinned");
    SourcePin pin;
    {
        auto a = rig.acquirer();
        REQUIRE(*a->acquire(home_key(), 2000) == AcquireOutcome::Imported);
        pin = a->pins()[0];
    }
    // a fresh server run on the same stores: the world's pin is handed to the acquirer
    rig.cfg.expected_pins["region.pmtiles"] = pin;
    {
        const std::size_t seen_before = rig.fake.seen.size();
        auto a = rig.acquirer();
        REQUIRE(*a->acquire(home_key(1, 0), 3000) == AcquireOutcome::Imported);   // same archive: fine, validators sent from the first read
        for (std::size_t i = seen_before; i < rig.fake.seen.size(); ++i)
            if (rig.fake.seen[i].url == kArchiveUrl) CHECK_FALSE(rig.fake.seen[i].if_match.empty());   // even the first read carried If-Match
    }
    // the archive is rebuilt behind the same URL, the same ETag and size (validators that do not change): only the identity
    // (header + root directory + metadata) notices; here the header's maximum zoom differs
    const int cx = static_cast<int>(std::floor(gx_of(kLon) / kTile)), cy = static_cast<int>(std::floor(gy_of(kLat) / kTile));
    rig.fake.put(kArchiveUrl, build_archive(cx - 1, cx + 1, cy - 1, cy + 1, rig.terrain, kZoom + 1), "\"arch-1\"");
    auto a = rig.acquirer();
    auto r = a->acquire(home_key(0, 1), 5000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Frozen);
    CHECK(a->frozen_reason().find("identity") != std::string::npos);
    CHECK_FALSE(rig.store->find_ledger("mapterhorn", home_key(0, 1).packed())->has_value());
}

namespace {
// Fails the first `fail_first` archive requests with `status` (and a Retry-After), then lets everything through.
struct Flaky final : IFetcher {
    IFetcher& inner;
    int fail_first;
    int status;
    int archive_calls = 0;
    Flaky(IFetcher& i, int n, int s) : inner(i), fail_first(n), status(s) {}
    Result<FetchResponse> fetch(const FetchRequest& r) override {
        if (r.url == kArchiveUrl && archive_calls++ < fail_first) {
            FetchResponse x;
            x.http_status = status;
            x.retry_after_s = 3;
            return x;
        }
        return inner.fetch(r);
    }
};
struct TestClock final : IGovernorClock {
    std::int64_t t = 5'000'000;
    std::int64_t now_ms() override { return t; }
    void sleep_ms(std::int64_t ms) override { t += ms; }
};
} // namespace

TEST_CASE("mapterhorn: transient 503/429 on the archive are retried behind the governor; a down source is Unavailable, not frozen", "[acquisition][mapterhorn]") {
    {
        Rig rig("flaky");
        Flaky flaky(rig.fake, 2, 503);
        TestClock clock;
        GovernedFetcher governed(flaky, rig.cfg.limits.for_source("mapterhorn"), clock, 3);
        auto a = MapterhornAcquirer::create(governed, *rig.store, *rig.raw, rig.cfg, 1000);
        REQUIRE(a.ok());
        auto r = (*a)->acquire(home_key(), 2000);
        REQUIRE(r.ok());
        CHECK(*r == AcquireOutcome::Imported);
        CHECK(governed.stats().retries == 2);
        CHECK_FALSE((*a)->frozen());
    }
    {
        Rig rig("down");
        Flaky flaky(rig.fake, 1000, 503);
        TestClock clock;
        auto l = rig.cfg.limits.for_source("mapterhorn");
        l.circuit_open_after_failures = 1;
        GovernedFetcher governed(flaky, l, clock, 3);
        auto a = MapterhornAcquirer::create(governed, *rig.store, *rig.raw, rig.cfg, 1000);
        REQUIRE(a.ok());
        auto r1 = (*a)->acquire(home_key(), 2000);   // retries exhausted, the circuit opens
        REQUIRE_FALSE(r1.ok());
        CHECK(r1.error().code == ErrorCode::Busy);
        const int calls = flaky.archive_calls;
        auto r2 = (*a)->acquire(home_key(), 2001);   // open circuit: nothing leaves
        REQUIRE_FALSE(r2.ok());
        CHECK(r2.error().code == ErrorCode::Busy);
        CHECK(flaky.archive_calls == calls);
        CHECK_FALSE((*a)->frozen());
        CHECK(rig.store->source_events("mapterhorn")->empty());
        CHECK_FALSE(rig.store->find_ledger("mapterhorn", home_key().packed())->has_value());   // nothing was recorded for a failure
    }
}

namespace {
// Forwards to the double and lets a test look at the acquirer's status at every request.
class Spy final : public IFetcher {
public:
    explicit Spy(IFetcher& inner) : inner_(inner) {}
    Result<FetchResponse> fetch(const FetchRequest& req) override {
        if (on_request) on_request(req);
        return inner_.fetch(req);
    }
    std::function<void(const FetchRequest&)> on_request;
private:
    IFetcher& inner_;
};
} // namespace

TEST_CASE("mapterhorn: the status shows busy and the tile ranges' bytes (total known before the first tile byte)", "[acquisition][mapterhorn][status]") {
    Rig rig("status");
    Spy spy(rig.fake);
    auto created = MapterhornAcquirer::create(spy, *rig.store, *rig.raw, rig.cfg, 1000);
    REQUIRE(created.ok());
    auto a = std::move(*created);
    CHECK_FALSE(a->status().busy);
    std::vector<MapterhornAcquirer::Status> seen;
    spy.on_request = [&](const FetchRequest& req) {
        if (req.url == kArchiveUrl) seen.push_back(a->status());
    };
    auto r = a->acquire(home_key(), 2000);
    REQUIRE(r.ok());
    REQUIRE(*r == AcquireOutcome::Imported);
    CHECK_FALSE(a->status().busy);
    const auto done = a->status();
    CHECK(done.bytes_total > 0);
    CHECK(done.bytes_done == done.bytes_total);
    REQUIRE_FALSE(seen.empty());
    for (const auto& s : seen) CHECK(s.busy);
    // the last request of the archive is a tile range: by then the total of all ranges is known, and not everything is done
    CHECK(seen.back().bytes_total == done.bytes_total);
    CHECK(seen.back().bytes_done < seen.back().bytes_total);
}
