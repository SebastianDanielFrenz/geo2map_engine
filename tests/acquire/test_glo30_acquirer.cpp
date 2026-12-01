// The GLO-30 fallback acquirer (docs/pipeline/acquisition.md, increment 8b): range reads of a (synthetic) COG served by a
// fake fetcher, a tile only where the primary source has a tombstone, a ledger row that says who served and how coarse the
// source is, a freeze when the remote file changes. No network. Tag [acquisition][glo30].
//
// Recorded sabotages (verified by hand, each fails the named cases):
//   - the fallback condition removed (acquire without looking at the primary's row) -> "only where mapterhorn has a tombstone"
//   - the If-Match / pinned ETag not passed to the range source                      -> "a changed COG freezes"
//   - header.datum left Unspecified                                                  -> "a tombstone of the primary: ..."
//   - the `served_by` / `native_post_m` keys dropped from the ledger row             -> "a tombstone of the primary: ..."

#include "test_tmp.h"
#include "g2m/acquire/glo30_acquirer.h"
#include "g2m/core/geo/utm.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/tile_container.h"
#include "g2m/server/acquisition_config.h"
#include "g2m/server/acquisition_store.h"
#include "g2m/server/tile_store.h"

#include "tiff_builder.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>

using namespace g2m;
using nlohmann::json;

namespace {

std::filesystem::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() /
             ("g2m_glo30_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    std::filesystem::remove_all(p);
    return p;
}

std::string read_text(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    REQUIRE(f.good());
    std::ostringstream o;
    o << f.rdbuf();
    return o.str();
}

class Fake final : public IFetcher {
public:
    struct File { std::string bytes; std::string etag; };
    struct Seen { std::string url; bool range; std::string if_match; };
    void put(const std::string& url, std::string bytes, std::string etag) {
        std::lock_guard l(mu);
        files[url] = {std::move(bytes), std::move(etag)};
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
            return r;
        }
        const std::uint64_t a = req.range->first;
        const std::uint64_t b = std::min<std::uint64_t>(req.range->last, f.bytes.size() - 1);
        r.http_status = 206;
        r.range_start = static_cast<std::int64_t>(a);
        r.range_total = static_cast<std::int64_t>(f.bytes.size());
        if (a < f.bytes.size()) r.body.assign(f.bytes.begin() + static_cast<std::ptrdiff_t>(a), f.bytes.begin() + static_cast<std::ptrdiff_t>(b + 1));
        return r;
    }
    std::size_t count(const std::string& needle) const {
        std::lock_guard l(mu);
        std::size_t n = 0;
        for (const auto& s : seen) n += s.url.find(needle) != std::string::npos;
        return n;
    }
    mutable std::mutex mu;
    std::map<std::string, File> files;
    std::vector<Seen> seen;
};

// A w x h float GeoTIFF (uncompressed, one strip) whose upper-left post is (west, north) with spacing d degrees; the height
// is the affine field 10*lon + 20*lat - 1100, which bilinear resampling reproduces exactly.
std::string tile_bytes(double west, double north, double d, int w, int h) {
    test_support::TiffBuilder b;
    b.add_long(256, static_cast<std::uint32_t>(w));
    b.add_long(257, static_cast<std::uint32_t>(h));
    b.add_short(258, 32);
    b.add_short(259, 1);
    b.add_short(262, 1);
    b.add_short(277, 1);
    b.add_long(278, static_cast<std::uint32_t>(h));
    b.add_short(339, 3);
    b.add_double_array(33550, {d, d, 0});
    b.add_double_array(33922, {0, 0, 0, west, north, 0});
    b.add_short_array(34735, {1, 1, 0, 3, 1024, 0, 1, 2, 1025, 0, 1, 2, 2048, 0, 1, 4326});
    std::vector<float> values(static_cast<std::size_t>(w * h));
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) values[static_cast<std::size_t>(y * w + x)] = static_cast<float>(10 * (west + x * d) + 20 * (north - y * d) - 1100);
    std::vector<std::byte> bytes(values.size() * 4);
    std::memcpy(bytes.data(), values.data(), bytes.size());
    const auto tiff = b.build(bytes);
    return std::string(reinterpret_cast<const char*>(tiff.data()), tiff.size());
}

const geo::UtmZone kZone{32, geo::Hemisphere::North};
const TileKey kKey{kZone, 2, 456, 5419};   // about lat 50.07, lon 8.6: inside tile N50 E008
const std::string kBase = "https://glo.test";

std::string cog_url(const std::string& name) { return kBase + "/" + name + "/" + name + ".tif"; }

struct Rig {
    std::filesystem::path dir;
    Fake fake;
    std::unique_ptr<AcquisitionStore> store;
    std::unique_ptr<TileStore> raw;
    Glo30Config cfg;

    explicit Rig(const char* name) : dir(fresh_dir(name)) {
        // lat 50..51 x lon 8..9 in 64 x 64 posts of 1/64 degree: ~1.1-1.7 km posts, coarse on purpose.
        fake.put(cog_url("Copernicus_DSM_COG_10_N50_00_E008_00_DEM"), tile_bytes(8.0, 51.0, 1.0 / 64, 64, 64), "\"cog1\"");
        const auto lim_text = read_text(std::filesystem::path(G2M_SOURCE_DIR) / "data" / "acquisition" / "limits.json");
        auto lim = load_acquisition_limits(std::span<const std::byte>(reinterpret_cast<const std::byte*>(lim_text.data()), lim_text.size()));
        REQUIRE(lim.ok());
        cfg.limits = *lim;
        cfg.source.id = "glo30";
        cfg.source.kind = AcquisitionSourceKind::CogDem;
        cfg.source.index_url = kBase;
        cfg.source.coverage = "global";
        cfg.source.raw_layer = "g2m.src.elev.glo30";
        cfg.source.fallback_for = "mapterhorn";
        cfg.scope = "world";
        cfg.layer = "g2m.src.elev.glo30";
        cfg.read_align_bytes = 4096;   // small enough that the fixture needs several range reads
        AcquisitionStoreConfig sc;
        sc.dir = dir / "acq";
        sc.inline_max_bytes = static_cast<std::int32_t>(lim->origin_inline_max_bytes);
        auto s = AcquisitionStore::open(sc);
        REQUIRE(s.ok());
        store = std::move(*s);
        TileStoreConfig tc;
        tc.dir = dir / "raw";
        auto r = TileStore::open(tc);
        REQUIRE(r.ok());
        raw = std::move(*r);
    }
    std::int64_t primary_pin() {
        auto pin = store->put_source_pin("mapterhorn:test", Sha256::of(std::string_view("archive")), "{}", 1);
        REQUIRE(pin.ok());
        return pin->id;
    }
    void primary_tombstone(const TileKey& k, const char* why = "the archive has no tile for this key") {
        LedgerRequest req;
        req.source_id = "mapterhorn";
        req.raw_key = k.packed();
        req.pin_id = primary_pin();
        req.kind = AcquisitionKind::Tombstone;
        req.reason = why;
        req.created_at = 10;
        REQUIRE(store->append_ledger(req, {}).ok());
    }
    void primary_data(const TileKey& k) {
        const std::string tag = "mapterhorn tile";
        const std::vector<std::uint8_t> blob(tag.begin(), tag.end());
        auto h = store->put_origin(blob, 10);
        REQUIRE(h.ok());
        LedgerRequest req;
        req.source_id = "mapterhorn";
        req.raw_key = k.packed();
        req.pin_id = primary_pin();
        req.created_at = 10;
        const OriginHash hs[] = {*h};
        REQUIRE(store->append_ledger(req, hs).ok());
    }
    std::unique_ptr<Glo30Acquirer> acquirer(std::int64_t now = 1000) {
        auto a = Glo30Acquirer::create(fake, *store, *raw, cfg, now);
        REQUIRE(a.ok());
        return std::move(*a);
    }
};

double expected_height(const TileKey& key, int col, int row) {
    const geo::Utm utm;
    const double e = static_cast<double>(key.min_easting()) + col + 0.5;
    const double n = static_cast<double>(key.min_northing() + key.size_m()) - (row + 0.5);
    const auto ll = utm.reverse(key.zone, e, n);
    return 10 * ll.lon + 20 * ll.lat - 1100;
}

} // namespace

TEST_CASE("glo30: tile names follow the bucket's pattern", "[acquisition][glo30]") {
    CHECK(glo30_tile_name(50, 8) == "Copernicus_DSM_COG_10_N50_00_E008_00_DEM");
    CHECK(glo30_tile_name(-3, -12) == "Copernicus_DSM_COG_10_S03_00_W012_00_DEM");
    CHECK(glo30_tile_name(0, 0) == "Copernicus_DSM_COG_10_N00_00_E000_00_DEM");
}

TEST_CASE("glo30: only where mapterhorn has a tombstone - never where it has data or has not answered", "[acquisition][glo30]") {
    Rig rig("gate");
    auto a = rig.acquirer();
    // Not answered yet: refused, nothing requested.
    auto r0 = a->acquire(kKey, 1000);
    REQUIRE_FALSE(r0.ok());
    CHECK(rig.fake.count("glo.test") == 0);
    // Data in the primary: refused, still nothing requested, no row of ours.
    rig.primary_data(kKey);
    auto r1 = a->acquire(kKey, 1000);
    REQUIRE_FALSE(r1.ok());
    CHECK(rig.fake.count("glo.test") == 0);
    auto none = rig.store->find_ledger("glo30", kKey.packed());
    REQUIRE(none.ok());
    CHECK_FALSE(none->has_value());
    auto st = rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, kKey});
    REQUIRE(st.ok());
    CHECK_FALSE(st->has_value());
}

TEST_CASE("glo30: a tombstone of the primary is served from GLO-30 alone; the row says who served and how coarse it is", "[acquisition][glo30]") {
    Rig rig("serve");
    rig.primary_tombstone(kKey);
    auto a = rig.acquirer();
    auto r = a->acquire(kKey, 1000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);
    CHECK(rig.fake.count("mapterhorn") == 0);
    CHECK(rig.fake.count("glo.test") >= 2);   // the first read plus at least one more range
    for (const auto& s : rig.fake.seen) CHECK(s.url.rfind(kBase, 0) == 0);

    auto st = rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, kKey});
    REQUIRE(st.ok());
    REQUIRE(st->has_value());
    CHECK((*st)->header.datum == VerticalDatum::EGM2008);
    CHECK((*st)->header.layer == "g2m.src.elev.glo30");
    auto body = decode_body((*st)->body);
    REQUIRE(body.ok());
    auto elev = decode_src_elev(*body);
    REQUIRE(elev.ok());
    for (const auto& [col, row] : std::vector<std::pair<int, int>>{{0, 0}, {512, 512}, {1023, 1023}, {17, 900}}) {
        const auto h = elev->heights.at(col, row);
        REQUIRE(h != kHeightNoData);
        CHECK(static_cast<double>(h) / 256.0 == Catch::Approx(expected_height(kKey, col, row)).margin(0.01));
    }

    auto led = rig.store->find_ledger("glo30", kKey.packed());
    REQUIRE(led.ok());
    REQUIRE(led->has_value());
    CHECK((*led)->kind == AcquisitionKind::Data);
    const json row = json::parse((*led)->reason);
    CHECK(row["served_by"] == "glo30");
    CHECK(row["fallback_for"] == "mapterhorn");
    CHECK(row["fallback_because"].get<std::string>().find("mapterhorn tombstone") == 0);
    CHECK(row["tiles"] == json::array({"Copernicus_DSM_COG_10_N50_00_E008_00_DEM"}));
    CHECK(row["lattice_m"] == 1);
    CHECK(row["native_post_m"]["north_south"].get<double>() == Catch::Approx(30.9).margin(0.1));
    CHECK(row["native_post_m"]["east_west"].get<double>() == Catch::Approx(29.8).margin(0.3));   // 1.5 arc seconds of longitude (the 50-60 N band) at 50.07 N
    CHECK(row["vertical_datum"] == "EGM2008");
    CHECK(row["surface"] == "DSM");
    // Asking again is a ledger hit: no request.
    const auto before = rig.fake.seen.size();
    auto again = a->acquire(kKey, 2000);
    REQUIRE(again.ok());
    CHECK(*again == AcquireOutcome::AlreadyPresent);
    CHECK(rig.fake.seen.size() == before);
}

TEST_CASE("glo30: a key with no COG (ocean) is a tombstone of ours", "[acquisition][glo30]") {
    Rig rig("ocean");
    const TileKey far{kZone, 2, 456, 5320};   // about lat 49.2: tile N49 is not served
    rig.primary_tombstone(far);
    auto a = rig.acquirer();
    auto r = a->acquire(far, 1000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::NoData);
    auto led = rig.store->find_ledger("glo30", far.packed());
    REQUIRE(led.ok());
    REQUIRE(led->has_value());
    CHECK((*led)->kind == AcquisitionKind::Tombstone);
    auto st = rig.raw->get(TileAddress{rig.cfg.scope, rig.cfg.layer, far});
    REQUIRE(st.ok());
    CHECK_FALSE(st->has_value());
}

TEST_CASE("glo30: a frozen primary without a row for the key allows the fallback", "[acquisition][glo30]") {
    Rig rig("frozen_primary");
    REQUIRE(rig.store->record_source_event("mapterhorn", 0, "frozen", "{}", 5).ok());
    auto a = rig.acquirer();
    auto r = a->acquire(kKey, 1000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);
    auto led = rig.store->find_ledger("glo30", kKey.packed());
    REQUIRE(led.ok());
    CHECK(json::parse((*led)->reason)["fallback_because"] == "mapterhorn frozen");
}

TEST_CASE("glo30: a changed COG freezes the source, keeps what was acquired, and a restart stays frozen", "[acquisition][glo30]") {
    Rig rig("change");
    const TileKey k2{kZone, 2, 457, 5419};
    rig.primary_tombstone(kKey);
    rig.primary_tombstone(k2);
    {
        auto a = rig.acquirer();
        auto r = a->acquire(kKey, 1000);
        REQUIRE(r.ok());
        CHECK(*r == AcquireOutcome::Imported);
        // The object is replaced behind the URL.
        rig.fake.put(cog_url("Copernicus_DSM_COG_10_N50_00_E008_00_DEM"), tile_bytes(8.0, 51.0, 1.0 / 64, 64, 64), "\"cog2\"");
        auto r2 = a->acquire(k2, 2000);
        REQUIRE(r2.ok());
        CHECK(*r2 == AcquireOutcome::Frozen);
        CHECK(a->frozen());
        CHECK(a->frozen_reason().find("remote changed") == 0);
    }
    auto led = rig.store->find_ledger("glo30", kKey.packed());
    REQUIRE(led.ok());
    CHECK(led->has_value());   // kept
    const auto before = rig.fake.seen.size();
    auto b = rig.acquirer(3000);
    CHECK(b->frozen());
    auto r3 = b->acquire(k2, 3000);
    REQUIRE(r3.ok());
    CHECK(*r3 == AcquireOutcome::Frozen);
    CHECK(rig.fake.seen.size() == before);   // no request at all
}

TEST_CASE("glo30: every range read carries If-Match with the COG's ETag after the first read", "[acquisition][glo30]") {
    Rig rig("ifmatch");
    rig.primary_tombstone(kKey);
    auto a = rig.acquirer();
    REQUIRE(a->acquire(kKey, 1000).ok());
    REQUIRE(rig.fake.seen.size() >= 2);
    CHECK(rig.fake.seen[0].if_match.empty());
    for (std::size_t i = 1; i < rig.fake.seen.size(); ++i) {
        CHECK(rig.fake.seen[i].range);
        CHECK(rig.fake.seen[i].if_match == "\"cog1\"");
    }
}
