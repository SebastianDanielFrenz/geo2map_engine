// [acquisition][osm]: the OSM acquirer against an in-memory Geofabrik double that serves the committed Hoechst fixture
// PBF (testdata/fixtures/osm) under dated URLs, with Range, If-Match, ETag and .md5 files. No outside network.
#include "test_tmp.h"
#include "g2m/acquire/md5.h"
#include "g2m/acquire/osm_acquirer.h"
#include "g2m/acquire/raw_acquirers.h"
#include "g2m/core/geo/utm.h"
#include "g2m/core/hash.h"
#include "g2m/import/osm.h"
#include "g2m/import/sink.h"
#include "g2m/layer/region.h"
#include "g2m/server/acquisition_config.h"
#include "g2m/server/acquisition_store.h"
#include "g2m/server/tile_store.h"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <atomic>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <thread>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <sstream>

using namespace g2m;
using nlohmann::json;

namespace {

std::filesystem::path fresh_dir(const char* name) {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() / ("g2m_osm_" + std::string(name) + "_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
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
    void set_etag(const std::string& url, std::string etag) {
        std::lock_guard l(mu);
        files[url].etag = std::move(etag);
    }
    Result<FetchResponse> fetch(const FetchRequest& req) override {
        std::function<void(const FetchRequest&)> hook_copy;
        {
            std::lock_guard l(mu);
            hook_copy = hook;
        }
        if (hook_copy) hook_copy(req);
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
    std::size_t count(const std::string& needle) const {
        std::lock_guard l(mu);
        std::size_t n = 0;
        for (const auto& s : seen) n += s.url.find(needle) != std::string::npos;
        return n;
    }
    std::size_t total() const {
        std::lock_guard l(mu);
        return seen.size();
    }
    mutable std::mutex mu;
    std::map<std::string, File> files;
    std::vector<Seen> seen;
    std::function<void(const FetchRequest&)> hook;
};

const char* kIndex = "https://geo.test/index-v1.json";
constexpr const char* kEpoch = "260101";
const geo::UtmZone kZone{32, geo::Hemisphere::North};

std::string fixture_path() { return std::string(G2M_SOURCE_DIR) + "/testdata/fixtures/osm/frankfurt_hoechst.osm.pbf"; }

struct Box { const char* id; double e0, e1, n0, n1; double he0 = 0, he1 = 0, hn0 = 0, hn1 = 0; };   // he1 > he0: a hole

std::string pbf_url(const char* id) { return std::string("https://geo.test/eu/") + id + "-latest.osm.pbf"; }
std::string dated_url(const char* id) { return std::string("https://geo.test/eu/") + id + "-" + kEpoch + ".osm.pbf"; }

// index-v1.json with rectangular extracts given in UTM 32N metres (their lon/lat corners are the polygon vertices).
std::string make_index(const std::vector<Box>& boxes) {
    const geo::Utm utm;
    json features = json::array();
    for (const auto& b : boxes) {
        json ring = json::array();
        for (const auto& [e, n] : {std::pair{b.e0, b.n0}, std::pair{b.e1, b.n0}, std::pair{b.e1, b.n1}, std::pair{b.e0, b.n1}, std::pair{b.e0, b.n0}}) {
            const auto ll = utm.reverse(kZone, e, n);
            ring.push_back(json::array({ll.lon, ll.lat}));
        }
        json rings = json::array({ring});
        if (b.he1 > b.he0) {
            json hole = json::array();
            for (const auto& [e, n] : {std::pair{b.he0, b.hn0}, std::pair{b.he0, b.hn1}, std::pair{b.he1, b.hn1}, std::pair{b.he1, b.hn0}, std::pair{b.he0, b.hn0}}) {
                const auto ll = utm.reverse(kZone, e, n);
                hole.push_back(json::array({ll.lon, ll.lat}));
            }
            rings.push_back(hole);
        }
        features.push_back({{"type", "Feature"},
                            {"properties", {{"id", b.id}, {"name", b.id}, {"urls", {{"pbf", pbf_url(b.id)}}}}},
                            {"geometry", {{"type", "Polygon"}, {"coordinates", rings}}}});
    }
    return json({{"type", "FeatureCollection"}, {"features", features}}).dump();
}

std::vector<std::uint8_t> direct_body(const TileKey& k, bool* has = nullptr) {
    ResolvedRegion r;
    r.name = "direct";
    r.scheme = geo::utm_scheme_name(k.zone);
    r.level = 2;
    r.halo_m = 2000;
    r.tiles = {CoverageRun{k.y, k.x, k.x}};
    r.tile_count = 1;
    r.pbf_name = "f";
    auto set = import::extract_region_set(fixture_path(), r);
    REQUIRE(set.ok());
    import::MemorySink sink;
    auto rep = import::import_osm(r, *set, sink, "direct");
    REQUIRE(rep.ok());
    for (const auto& [id, entry] : sink.entries())
        if (id.first == "g2m.src.osm" && id.second == k) {
            if (has) *has = true;
            return entry.body;
        }
    if (has) *has = false;
    return {};
}

struct Rig {
    std::filesystem::path dir;
    Fake fake;
    std::unique_ptr<AcquisitionStore> store;
    std::unique_ptr<TileStore> raw;
    OsmAcquirerConfig cfg;
    std::string pbf;

    explicit Rig(const char* name, std::vector<Box> boxes = {{"hessen_test", 465000, 485000, 5550000, 5570000}}, std::size_t range_bytes = 65536,
                 bool serve_all = true)
        : dir(fresh_dir(name)) {
        pbf = read_text(fixture_path());
        fake.put(kIndex, make_index(boxes), "\"idx\"");
        if (serve_all)
            for (const auto& b : boxes) serve(b.id, pbf);
        const auto lim_text = read_text(std::filesystem::path(G2M_SOURCE_DIR) / "data" / "acquisition" / "limits.json");
        auto lim = load_acquisition_limits(std::span<const std::byte>(reinterpret_cast<const std::byte*>(lim_text.data()), lim_text.size()));
        REQUIRE(lim.ok());
        cfg.limits = *lim;
        cfg.limits.sources["osm"].max_range_bytes = static_cast<std::int64_t>(range_bytes);
        cfg.source.id = "osm";
        cfg.source.kind = AcquisitionSourceKind::OsmExtract;
        cfg.source.index_url = kIndex;
        cfg.source.coverage = "global";
        cfg.source.halo_m = 2000;
        cfg.source.epoch_rule = "latest_january_first";
        cfg.source.raw_layer = "g2m.src.osm";
        cfg.scope = "world";
        cfg.layer = "g2m.src.osm";
        cfg.epoch = kEpoch;
        cfg.work_dir = dir / "work";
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
    void serve(const char* id, const std::string& bytes, const std::string& etag = "\"e1\"") {
        fake.put(dated_url(id), bytes, etag);
        fake.put(dated_url(id) + ".md5", md5_hex(Md5::of(bytes)) + "  " + id + "-" + kEpoch + ".osm.pbf\n", "\"m\"");
    }
    std::unique_ptr<OsmAcquirer> acquirer(std::int64_t now = 1000) {
        auto a = OsmAcquirer::create(fake, *store, *raw, cfg, now);
        REQUIRE(a.ok());
        return std::move(*a);
    }
    std::optional<std::vector<std::uint8_t>> stored_body(const TileKey& k) {
        auto st = raw->get(TileAddress{cfg.scope, cfg.layer, k});
        REQUIRE(st.ok());
        if (!st->has_value()) return std::nullopt;
        return (*st)->body;
    }
    std::size_t ledger_rows() {
        auto l = store->ledger(0, 1000000);
        REQUIRE(l.ok());
        return l->size();
    }
};

// A key whose halo box lies in the fixture's neighbourhood (Hoechst, UTM 32N x 463, y 5430) and has OSM data.
const TileKey kKey{kZone, 2, 463, 5430};

} // namespace

TEST_CASE("osm: index parsing, dated URL and the epoch rule", "[acquisition][osm]") {
    const std::string idx = make_index({{"hessen_test", 465000, 485000, 5550000, 5570000}});
    auto parsed = parse_geofabrik_index(std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(idx.data()), idx.size()));
    REQUIRE(parsed.ok());
    REQUIRE(parsed->size() == 1);
    CHECK((*parsed)[0].id == "hessen_test");
    CHECK((*parsed)[0].rings.size() == 1);
    CHECK((*parsed)[0].rings[0].size() == 4);   // the closing vertex is dropped
    CHECK(dated_pbf_url((*parsed)[0], "260101") == dated_url("hessen_test"));
    OsmExtract odd;
    odd.pbf_url = "https://x/y.osm.pbf";
    CHECK(dated_pbf_url(odd, "260101").empty());
    // the latest 1 January of the UTC year
    CHECK(osm_epoch_for(1795564800) == "260101");   // 2026-11-24
    CHECK(osm_epoch_for(1798761599) == "260101");   // 2026-12-31 23:59:59
    CHECK(osm_epoch_for(1798761600) == "270101");   // 2027-01-01 00:00:00
    CHECK(osm_epoch_for(1767225600) == "260101");   // 2026-01-01 00:00:00
    CHECK(osm_epoch_for(1767225599) == "250101");   // 2025-12-31 23:59:59
    const std::string junk = "{}";
    CHECK_FALSE(parse_geofabrik_index(std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(junk.data()), junk.size())).ok());
}

TEST_CASE("osm: MD5 matches the RFC 1321 vectors", "[acquisition][osm]") {
    CHECK(md5_hex(Md5::of("")) == "d41d8cd98f00b204e9800998ecf8427e");
    CHECK(md5_hex(Md5::of("abc")) == "900150983cd24fb0d6963f7d28e17f72");
    CHECK(md5_hex(Md5::of("12345678901234567890123456789012345678901234567890123456789012345678901234567890")) == "57edf4a22be3c955ac49da2e2107b67a");
    Md5 m;   // chunked == one piece
    const std::string s(1000, 'x');
    for (std::size_t i = 0; i < s.size(); i += 37) m.update(s.data() + i, std::min<std::size_t>(37, s.size() - i));
    CHECK(md5_hex(m.finish()) == md5_hex(Md5::of(s)));
}

TEST_CASE("osm: a key builds itself and its ring; tiles equal a direct import; one dated file, range reads with If-Match; a later key reuses the index", "[acquisition][osm]") {
    Rig rig("main");
    auto a = rig.acquirer();
    REQUIRE(a->extracts_for(kKey) == std::vector<std::string>{"hessen_test"});
    auto r = a->acquire(kKey, 2000);
    INFO(std::string(r.ok() ? "" : r.error().message));
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);

    // the dated file only, the published md5 before any range read, then chunked ranges carrying the learned ETag
    CHECK(rig.fake.count("-latest") == 0);   // never the moving "-latest" file
    std::size_t md5_at = 0, first_range = 0, ranges = 0, with_match = 0;
    for (std::size_t i = 0; i < rig.fake.seen.size(); ++i) {
        const auto& s = rig.fake.seen[i];
        if (s.url == dated_url("hessen_test") + ".md5") md5_at = i + 1;
        if (s.url == dated_url("hessen_test")) {
            CHECK(s.range);
            if (first_range == 0) first_range = i + 1;
            ++ranges;
            if (!s.if_match.empty()) { CHECK(s.if_match == "\"e1\""); ++with_match; }
        }
    }
    CHECK(md5_at != 0);
    CHECK(md5_at < first_range);
    CHECK(ranges >= 10);                 // 800 KB in 64 KB chunks
    CHECK(with_match == ranges - 1);     // the first read learns the ETag
    CHECK_FALSE(std::filesystem::exists(rig.cfg.work_dir / ("osm-hessen_test-" + std::string(kEpoch) + ".part")));

    // one origin file with the SHA-256 of the fixture
    const auto sha = Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(rig.pbf.data()), rig.pbf.size()));
    auto origins = rig.store->list_origin();
    REQUIRE(origins.ok());
    bool found = false;
    for (const auto& o : *origins)
        if (o.hash == sha) { found = true; CHECK(o.size == rig.pbf.size()); CHECK(o.pinned); }
    CHECK(found);

    // the key and its ring (halo 2000 m = 2 tiles of 1024 m: 25 tiles) got a ledger row (data or tombstone); the key itself
    // carries data equal to a direct import; the index of the file stays in the work directory
    CHECK(rig.ledger_rows() == 25);
    CHECK(std::filesystem::exists(rig.cfg.work_dir / "osm_index"));
    bool has = false;
    const auto want = direct_body(kKey, &has);
    REQUIRE(has);
    const auto got = rig.stored_body(kKey);
    REQUIRE(got.has_value());
    CHECK(*got == want);
    std::size_t data_tiles = 0;
    auto led = rig.store->ledger(0, 1000000);
    REQUIRE(led.ok());
    for (const auto& e : *led) {
        if (e.kind != AcquisitionKind::Data) continue;
        ++data_tiles;
        CHECK(e.origins.size() == 1);
        const auto k = TileKey::unpack(e.raw_key);
        REQUIRE(k.has_value());
        const auto body = rig.stored_body(*k);
        REQUIRE(body.has_value());
        CHECK(*body == direct_body(*k));
    }
    CHECK(data_tiles >= 3);

    // another key of the same extract: no request, nothing changes
    const auto before = rig.fake.total();
    CHECK(*a->acquire(TileKey{kZone, 2, 462, 5429}, 3000) == AcquireOutcome::AlreadyPresent);
    CHECK(*a->acquire(kKey, 3001) == AcquireOutcome::AlreadyPresent);
    CHECK(rig.fake.total() == before);
    // a key of the same extract beyond the ring: built from the index, no new request (the file is in the origin store)
    const TileKey beyond{kZone, 2, 470, 5430};
    const auto rows_before = rig.ledger_rows();
    auto b = a->acquire(beyond, 3003);
    REQUIRE(b.ok());
    CHECK(rig.fake.total() == before);
    CHECK(rig.ledger_rows() > rows_before);
    {
        bool has_direct = false;
        const auto want_b = direct_body(beyond, &has_direct);
        const auto got_b = rig.stored_body(beyond);
        CHECK(got_b.has_value() == has_direct);
        if (has_direct && got_b) CHECK(*got_b == want_b);
    }
    // a key far outside every extract: a tombstone, no request
    const TileKey far{kZone, 2, 100, 5430};
    REQUIRE(a->extracts_for(far).empty());
    CHECK(*a->acquire(far, 3002) == AcquireOutcome::NoData);
    CHECK(rig.fake.total() == before);
    const auto t = rig.store->find_ledger("osm", far.packed());
    REQUIRE(t.ok());
    REQUIRE(t->has_value());
    CHECK((*t)->kind == AcquisitionKind::Tombstone);
    CHECK(a->stats().bytes >= rig.pbf.size());
}

TEST_CASE("osm: at an extract border both extracts are fetched and the tile equals a direct import", "[acquisition][osm]") {
    // west | east, the border at easting 475000 runs through the key's halo
    Rig rig("border", {{"east_test", 475000, 485000, 5550000, 5570000}, {"west_test", 465000, 475000, 5550000, 5570000}});
    auto a = rig.acquirer();
    CHECK(a->extracts_for(kKey) == std::vector<std::string>{"east_test", "west_test"});
    // a key deep inside one of them needs that one only
    CHECK(a->extracts_for(TileKey{kZone, 2, 470, 5430}) == std::vector<std::string>{"east_test"});
    auto r = a->acquire(kKey, 2000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);
    CHECK(rig.fake.count(dated_url("east_test")) > 1);
    CHECK(rig.fake.count(dated_url("west_test")) > 1);
    const auto got = rig.stored_body(kKey);
    REQUIRE(got.has_value());
    CHECK(*got == direct_body(kKey));
    // the ledger row links the files' origin (both files are the same bytes here: one distinct origin)
    auto e = rig.store->find_ledger("osm", kKey.packed());
    REQUIRE(e.ok());
    REQUIRE(e->has_value());
    CHECK((*e)->origins.size() == 1);
    // only the border group was imported: a deep-interior tile of west_test is still pending (no ledger row)
    auto deep = rig.store->find_ledger("osm", TileKey{kZone, 2, 450, 5430}.packed());
    REQUIRE(deep.ok());
    CHECK_FALSE(deep->has_value());
}

TEST_CASE("osm: a wrong published md5 is refused and leaves nothing behind", "[acquisition][osm]") {
    Rig rig("md5");
    rig.fake.put(dated_url("hessen_test") + ".md5", std::string(32, '0') + "  x\n", "\"m\"");
    auto a = rig.acquirer();
    auto r = a->acquire(kKey, 2000);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::HashMismatch);
    CHECK(r.error().message.find("md5") != std::string::npos);
    CHECK_FALSE(a->frozen());
    CHECK(rig.ledger_rows() == 0);
    CHECK_FALSE(rig.stored_body(kKey).has_value());
    auto origins = rig.store->list_origin();
    REQUIRE(origins.ok());
    for (const auto& o : *origins) CHECK(o.size < rig.pbf.size());   // only the index blob
    CHECK_FALSE(std::filesystem::exists(rig.cfg.work_dir / ("osm-hessen_test-" + std::string(kEpoch) + ".part")));
}

TEST_CASE("osm: a missing dated file is NotFound and a file above max_file_bytes is refused before it is read", "[acquisition][osm]") {
    Rig missing("missing", {{"hessen_test", 465000, 485000, 5550000, 5570000}}, 65536, /*serve_all=*/false);
    auto a = missing.acquirer();
    auto r = a->acquire(kKey, 2000);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::NotFound);
    CHECK_FALSE(a->frozen());

    Rig big("big");
    big.cfg.limits.sources["osm"].max_file_bytes = 100000;   // the fixture is 800 KB
    auto b = big.acquirer();
    auto rb = b->acquire(kKey, 2000);
    REQUIRE_FALSE(rb.ok());
    CHECK(rb.error().code == ErrorCode::LimitExceeded);
    CHECK(big.fake.count(dated_url("hessen_test")) == 2);   // the .md5 and the first chunk only
    CHECK(big.ledger_rows() == 0);
}

TEST_CASE("osm: a file replaced mid-download freezes the source, a restart stays frozen without a request, the ledger still answers", "[acquisition][osm]") {
    Rig rig("freeze");
    std::atomic<int> n{0};
    rig.fake.hook = [&](const FetchRequest& req) {
        if (req.url == dated_url("hessen_test") && req.range && ++n == 3) rig.fake.set_etag(req.url, "\"e2\"");
    };
    auto a = rig.acquirer();
    auto r = a->acquire(kKey, 2000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Frozen);
    CHECK(a->frozen());
    CHECK(a->frozen_reason().find("remote changed") != std::string::npos);
    CHECK(a->status().phase == OsmStatus::Phase::Frozen);
    CHECK(rig.ledger_rows() == 0);
    CHECK_FALSE(rig.stored_body(kKey).has_value());
    CHECK_FALSE(std::filesystem::exists(rig.cfg.work_dir / ("osm-hessen_test-" + std::string(kEpoch) + ".part")));

    // a tombstone written before the freeze still answers; a restart makes no request at all
    rig.fake.hook = nullptr;
    const auto before = rig.fake.total();
    auto b = rig.acquirer(5000);
    CHECK(rig.fake.total() == before);   // not even the index
    CHECK(b->frozen());
    CHECK(*b->acquire(kKey, 5001) == AcquireOutcome::Frozen);
    CHECK(rig.fake.total() == before);
    auto ev = rig.store->source_events("osm");
    REQUIRE(ev.ok());
    CHECK(std::count_if(ev->begin(), ev->end(), [](const SourceEvent& e) { return e.kind == "frozen"; }) == 1);
}

TEST_CASE("osm: a file that differs from the world's pin freezes the source", "[acquisition][osm]") {
    Rig rig("pin");
    SourcePin wrong;
    wrong.source_id = "osm:hessen_test";
    wrong.identity.fill(7);
    rig.cfg.expected_pins["hessen_test"] = wrong;
    auto a = rig.acquirer();
    auto r = a->acquire(kKey, 2000);
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Frozen);
    CHECK(rig.ledger_rows() == 0);
    // and with the right identity it imports
    Rig ok("pin_ok");
    SourcePin right;
    right.source_id = "osm:hessen_test";
    right.identity = Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(ok.pbf.data()), ok.pbf.size()));
    ok.cfg.expected_pins["hessen_test"] = right;
    auto b = ok.acquirer();
    CHECK(*b->acquire(kKey, 2000) == AcquireOutcome::Imported);
}

TEST_CASE("osm: status shows the download, then the indexing stages, then ready", "[acquisition][osm]") {
    Rig rig("status");
    auto a = rig.acquirer();
    std::vector<OsmStatus> seen;
    std::mutex mu;
    OsmAcquirer* ap = a.get();
    rig.fake.hook = [&](const FetchRequest& req) {
        if (req.url != dated_url("hessen_test") || !req.range) return;
        std::lock_guard l(mu);
        seen.push_back(ap->status());
    };
    CHECK(a->status().phase == OsmStatus::Phase::Idle);
    REQUIRE(*a->acquire(kKey, 2000) == AcquireOutcome::Imported);
    REQUIRE(seen.size() >= 10);
    std::uint64_t last = 0;
    bool total_known = false;
    for (const auto& s : seen) {
        CHECK(s.phase == OsmStatus::Phase::Downloading);
        CHECK(s.extract_id == "hessen_test");
        CHECK(s.bytes_done >= last);
        last = s.bytes_done;
        if (s.bytes_total != 0) { total_known = true; CHECK(s.bytes_total == rig.pbf.size()); }
    }
    CHECK(total_known);
    const auto end = a->status();
    CHECK(end.phase == OsmStatus::Phase::Ready);
    CHECK(end.tiles_total == 25);
    CHECK(end.tiles_done == end.tiles_total);
}

TEST_CASE("osm: 1 and 4 import threads store identical tiles", "[acquisition][osm]") {
    const auto dump = [&](unsigned jobs) {
        Rig rig(jobs == 1 ? "jobs1" : "jobs4");
        rig.cfg.import_jobs = jobs;
        auto a = rig.acquirer();
        REQUIRE(*a->acquire(kKey, 2000) == AcquireOutcome::Imported);
        std::map<std::uint64_t, std::string> out;
        auto led = rig.store->ledger(0, 1000000);
        REQUIRE(led.ok());
        for (const auto& e : *led) {
            std::string v = e.kind == AcquisitionKind::Data ? "data:" : "tomb:";
            if (e.kind == AcquisitionKind::Data) {
                const auto k = TileKey::unpack(e.raw_key);
                const auto body = rig.stored_body(*k);
                REQUIRE(body.has_value());
                v += to_hex(Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(body->data()), body->size())));
            }
            out[e.raw_key] = v;
        }
        return out;
    };
    const auto one = dump(1);
    const auto four = dump(4);
    CHECK(one.size() == 25);
    CHECK(one == four);
}

TEST_CASE("osm: through AcquiringUpstream - 503 first, then the tile, status counts, no request while disabled", "[acquisition][osm][upstream]") {
    Rig rig("upstream");
    AcquiringUpstreamConfig uc;
    uc.store = rig.store.get();
    uc.raw = rig.raw.get();
    uc.sources.push_back(make_osm_acquiring_source(*rig.store, *rig.raw, rig.cfg));
    uc.clock = [] { return std::int64_t{2000}; };

    uc.enabled = false;
    {
        AcquiringUpstream off(uc);
        UpstreamContext ctx;
        ctx.fetcher = &rig.fake;
        CHECK(off.fetch(ctx, "g2m.src.osm", kKey).kind == UpstreamReply::Kind::NotFound);
        CHECK(rig.fake.seen.empty());   // nothing leaves the machine while the checkbox is off
    }
    uc.enabled = true;
    AcquiringUpstream up(uc);
    UpstreamContext ctx;
    ctx.fetcher = &rig.fake;
    CHECK(rig.fake.seen.empty());   // an enabled upstream with no request has made none either
    CHECK(up.fetch(ctx, "g2m.src.osm", kKey).kind == UpstreamReply::Kind::Unavailable);
    REQUIRE(up.wait_idle(std::chrono::seconds(60)));
    const auto reply = up.fetch(ctx, "g2m.src.osm", kKey);
    REQUIRE(reply.kind == UpstreamReply::Kind::Found);
    const auto stored = rig.stored_body(kKey);
    REQUIRE(stored);
    CHECK(reply.body == *stored);
    const auto st = up.acquisition_status();
    REQUIRE(st.sources.size() == 1);
    CHECK(st.sources[0].source_id == "osm");
    CHECK(st.sources[0].imported == 1);
    CHECK(st.sources[0].failed == 0);
    CHECK_FALSE(st.sources[0].frozen);
    CHECK(rig.fake.count("-latest") == 0);
}

TEST_CASE("osm: an extract that straddles a zone boundary serves keys of both zones from one index", "[acquisition][osm][zones]") {
    // A box from Hoechst (zone 32, 8.6 deg E) to 12.2 deg E: the 12 deg E zone boundary is inside it.
    Rig rig("zones", {{"wide", 465000, 740000, 5555000, 5565000}});
    auto a = rig.acquirer();
    REQUIRE(a->extracts_for(kKey) == std::vector<std::string>{"wide"});
    auto r = a->acquire(kKey, 2000);
    INFO(std::string(r.ok() ? "" : r.error().message));
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);
    CHECK(rig.ledger_rows() == 25);   // the key's ring only, in the key's own zone
    const std::size_t requests_after_first = rig.fake.seen.size();

    // Zone 33 tiles inside the polygon: each is built on request from the SAME index (cells are geographic), no new request,
    // a tombstone because the fixture has data only at Hoechst.
    const geo::Utm utm;
    const geo::UtmZone z33{33, geo::Hemisphere::North};
    const auto key33 = [&](double lon) {
        const auto f = utm.forward(z33, 50.12, lon);
        return TileKey{z33, 2, static_cast<int>(std::floor(f.easting / 1024.0)), static_cast<int>(std::floor(f.northing / 1024.0))};
    };
    for (double lon = 12.02; lon < 12.18; lon += 0.04) {
        const TileKey k = key33(lon);
        auto led = rig.store->find_ledger("osm", k.packed());
        REQUIRE(led.ok());
        if (!led->has_value()) {
            auto o = a->acquire(k, 3000);
            INFO("zone 33 tile x " << k.x << " y " << k.y << " lon " << lon);
            REQUIRE(o.ok());
            CHECK(*o == AcquireOutcome::NoData);
        }
        auto after = rig.store->find_ledger("osm", k.packed());
        REQUIRE(after.ok());
        REQUIRE(after->has_value());
        CHECK((*after)->kind == AcquisitionKind::Tombstone);
    }
    CHECK(rig.fake.seen.size() == requests_after_first);
    // A zone 33 tile outside the polygon: a tombstone without a request.
    {
        const TileKey k = key33(12.6);
        REQUIRE(a->extracts_for(k).empty());
        auto o = a->acquire(k, 3100);
        REQUIRE(o.ok());
        CHECK(*o == AcquireOutcome::NoData);
        CHECK(rig.fake.seen.size() == requests_after_first);
    }
}

TEST_CASE("osm: the index disk budget deletes the least recently used index; one alone over the budget is refused and leaves nothing", "[acquisition][osm][budget]") {
    // two extracts with different bytes: hessen_test (the fixture) and other_test (the fixture with another header byte pattern is not
    // needed - the second file is the second fixture PBF)
    const auto other_path = std::filesystem::path(G2M_SOURCE_DIR) / "testdata" / "fixtures" / "osm" / "hoechst_a66.osm.pbf";
    Rig rig("budget", {{"first_test", 465000, 485000, 5550000, 5570000}, {"second_test", 365000, 385000, 5550000, 5570000}}, 65536, false);
    rig.serve("first_test", rig.pbf);
    rig.serve("second_test", read_text(other_path));
    const auto root = rig.cfg.work_dir / "osm_index";
    const auto count_indexes = [&] {
        std::size_t n = 0;
        std::error_code ec;
        if (std::filesystem::exists(root, ec))
            for (const auto& e : std::filesystem::directory_iterator(root))
                if (e.is_directory() && e.path().extension() != ".building") ++n;
        return n;
    };
    // The index size depends on the platform (9x a tiny PBF on Linux, 13x on Windows; 5.5x on a real extract): build the first
    // with no budget, then set one that holds it but not it plus the estimate (5x PBF) of the second.
    const auto size_of = [&](const std::filesystem::path& d) {
        std::uint64_t n = 0;
        std::error_code ec;
        for (auto it = std::filesystem::recursive_directory_iterator(d, ec); !ec && it != std::filesystem::recursive_directory_iterator(); it.increment(ec))
            if (it->is_regular_file(ec)) n += static_cast<std::uint64_t>(it->file_size(ec));
        return n;
    };
    {
        auto first = rig.acquirer();
        REQUIRE(first->acquire(kKey, 1900).ok());
    }
    const std::uint64_t first_bytes = size_of(root);
    REQUIRE(first_bytes > 0);
    CHECK(count_indexes() == 1);
    // (the second index is estimated from the first's size ratio; the budget must also force the reverse eviction below)
    const double p1 = static_cast<double>(rig.pbf.size()), p2 = static_cast<double>(read_text(other_path).size());
    const double second_bytes = static_cast<double>(first_bytes) * p2 / p1;
    rig.cfg.limits.sources["osm"].index_disk_budget_bytes = static_cast<std::int64_t>(std::min(static_cast<double>(first_bytes) + 5 * p2, second_bytes + 5 * p1) - 1);
    auto a = rig.acquirer();
    auto r1 = a->acquire(kKey, 2000);
    INFO(std::string(r1.ok() ? "" : r1.error().message));
    REQUIRE(r1.ok());
    CHECK((*r1 == AcquireOutcome::Imported || *r1 == AcquireOutcome::AlreadyPresent));
    CHECK(count_indexes() == 1);
    const TileKey second{kZone, 2, 363, 5430};   // 372 km east of nothing: inside second_test (365..385 km easting)
    REQUIRE(a->extracts_for(second) == std::vector<std::string>{"second_test"});
    auto r2 = a->acquire(second, 3000);
    INFO(std::string(r2.ok() ? "" : r2.error().message));
    REQUIRE(r2.ok());
    CHECK(count_indexes() == 1);   // the first extract's index was deleted to make room
    // its tiles stay served from the ledger; a new key of the first extract rebuilds its index (and deletes the second's)
    REQUIRE(a->acquire(TileKey{kZone, 2, 470, 5430}, 3100).ok());
    CHECK(count_indexes() == 1);

    // a single index above the budget: refused, no partial index
    Rig tiny("budget_tiny");
    tiny.cfg.limits.sources["osm"].index_disk_budget_bytes = 1000;
    auto t = tiny.acquirer();
    auto tr = t->acquire(kKey, 2000);
    REQUIRE_FALSE(tr.ok());
    CHECK(tr.error().code == ErrorCode::LimitExceeded);
    CHECK(tr.error().message.find("index_disk_budget_bytes") != std::string::npos);
    std::error_code ec;
    CHECK((!std::filesystem::exists(tiny.cfg.work_dir / "osm_index", ec) || std::filesystem::is_empty(tiny.cfg.work_dir / "osm_index", ec)));
    CHECK(tiny.ledger_rows() == 0);
    // above the estimate but below the real size: built, measured, deleted
    Rig post("budget_post");
    post.cfg.limits.sources["osm"].index_disk_budget_bytes = static_cast<std::int64_t>(8 * post.pbf.size());
    auto pa = post.acquirer();
    auto pr = pa->acquire(kKey, 2000);
    REQUIRE_FALSE(pr.ok());
    CHECK(pr.error().message.find("it was deleted") != std::string::npos);
    CHECK((!std::filesystem::exists(post.cfg.work_dir / "osm_index", ec) || std::filesystem::is_empty(post.cfg.work_dir / "osm_index", ec)));
    CHECK(post.ledger_rows() == 0);
}

TEST_CASE("osm: a key inside a polygon's hole is not served by that extract; a key outside the hole still is", "[acquisition][osm][holes]") {
    // 465000..485000 x 5550000..5570000 with a hole 470000..480000 x 5555000..5568000 (kKey, at 474 km, lies in it).
    Rig rig("holes", {{"ring", 465000, 485000, 5550000, 5570000, 470000, 480000, 5555000, 5568000}});
    auto a = rig.acquirer();
    CHECK(a->extracts_for(kKey).empty());
    CHECK(a->extracts_for(TileKey{kZone, 2, 457, 5430}) == std::vector<std::string>{"ring"});   // 468 km: the halo reaches the hole, the ring still covers part of it
    CHECK(a->extracts_for(TileKey{kZone, 2, 456, 5430}) == std::vector<std::string>{"ring"});   // 467 km, halo inside the ring
}

TEST_CASE("osm: the index is pinned per epoch - a second create makes no index request and ignores a changed remote index until the next epoch", "[acquisition][osm][index]") {
    Rig rig("index_pin");
    {
        auto a = rig.acquirer();
        CHECK(rig.fake.count("index-v1.json") == 1);
        CHECK(a->extracts_for(kKey) == std::vector<std::string>{"hessen_test"});
    }
    // The remote index changes (a new, smaller extract appears and the old one is gone).
    rig.fake.put(kIndex, make_index({{"new_test", 465000, 485000, 5550000, 5570000}}), "\"idx2\"");
    {
        auto a = rig.acquirer();
        CHECK(rig.fake.count("index-v1.json") == 1);   // reused: no request
        CHECK(a->extracts_for(kKey) == std::vector<std::string>{"hessen_test"});   // the pinned copy still decides
        CHECK_FALSE(a->frozen());                       // not served data: nothing freezes
    }
    // The pin is a source event with the index hash and a fetch row; a new epoch fetches the new index.
    auto events = rig.store->source_events("osm");
    REQUIRE(events.ok());
    int pins = 0;
    for (const auto& e : *events) pins += e.kind == "index:" + std::string(kEpoch);
    CHECK(pins == 1);
    rig.cfg.epoch = "270101";
    rig.serve("new_test", rig.pbf);   // (dated URLs differ by epoch; the index is all this check needs)
    {
        auto a = rig.acquirer();
        CHECK(rig.fake.count("index-v1.json") == 2);
        CHECK(a->extracts_for(kKey) == std::vector<std::string>{"new_test"});
    }
}

namespace {
std::string hex_digest(const Sha256::Digest& d) {
    static const char* k = "0123456789abcdef";
    std::string s;
    for (const auto b : d) { s += k[b >> 4]; s += k[b & 15]; }
    return s;
}
void record_index_event(Rig& rig, const std::string& sha_hex) {
    nlohmann::json d;
    d["url"] = kIndex;
    d["sha256"] = sha_hex;
    REQUIRE(rig.store->record_source_event("osm", 0, "index:" + std::string(kEpoch), d.dump(), 1000).ok());
}
} // namespace

TEST_CASE("osm: the index blob is a pinned origin blob - eviction down to zero keeps it and the epoch makes no new index request", "[acquisition][osm][index]") {
    Rig rig("index_evict");
    { auto a = rig.acquirer(); }
    REQUIRE(rig.store->evict_unpinned(0).ok());
    auto a = rig.acquirer();
    CHECK(rig.fake.count("index-v1.json") == 1);
    CHECK(a->extracts_for(kKey) == std::vector<std::string>{"hessen_test"});
    CHECK(a->status().phase == OsmStatus::Phase::Idle);
}

TEST_CASE("osm: a missing index copy is refetched and used only when it has the recorded hash", "[acquisition][osm][index]") {
    const std::string idx = make_index({{"hessen_test", 465000, 485000, 5550000, 5570000}});
    SECTION("equal hash: used") {
        Rig rig("index_damage_equal");
        record_index_event(rig, hex_digest(Sha256::of(std::string_view(idx))));
        auto a = rig.acquirer();
        CHECK(rig.fake.count("index-v1.json") == 1);
        CHECK(a->extracts_for(kKey) == std::vector<std::string>{"hessen_test"});
        CHECK(a->status().phase == OsmStatus::Phase::Idle);
    }
    SECTION("different hash: refused, status failed naming both hashes, nothing frozen") {
        Rig rig("index_damage_differs");
        const std::string recorded = hex_digest(Sha256::of(std::string_view("some other index")));
        record_index_event(rig, recorded);
        auto a = rig.acquirer();
        const auto st = a->status();
        CHECK(st.phase == OsmStatus::Phase::Failed);
        CHECK(st.message.find(recorded) != std::string::npos);
        CHECK(st.message.find(hex_digest(Sha256::of(std::string_view(idx)))) != std::string::npos);
        CHECK_FALSE(a->frozen());
        auto r = a->acquire(kKey, 2000);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::HashMismatch);
    }
}

// ---- background download + stage 1 (item 8.7) -----------------------------------------------------------------------
// Recorded sabotage (run 2026-11-25, restored): bg_run appends a tombstone ledger row for the interest key after the download
// -> "never writes a ledger row" (ledger_rows() == 0), the 25-row count and the mid-build row comparison all fail (7 CHECKs).
// The request priority (the job yields to a waiting acquire() at a step boundary) is not separately sabotage-tested: a request
// waits on the same mutex either way, so the observable results are equal; the guard is the status/ledger/index-bytes equality.
namespace {
std::map<std::string, std::string> index_files(const std::filesystem::path& work) {
    std::map<std::string, std::string> out;
    const auto root = work / "osm_index";
    std::error_code ec;
    if (!std::filesystem::exists(root, ec)) return out;
    for (const auto& d : std::filesystem::directory_iterator(root))
        if (d.is_directory())
            for (const auto& f : std::filesystem::recursive_directory_iterator(d.path()))
                if (f.is_regular_file()) out[std::filesystem::relative(f.path(), d.path()).generic_string()] = read_text(f.path());
    return out;
}
} // namespace

TEST_CASE("osm: background build makes the PBF and the index, never a ledger row or a tile; the index bytes equal an on-request build", "[acquisition][osm][background]") {
    Rig bg("bg_on");
    bg.cfg.limits.sources["osm"].background_build = 1;
    Rig req("bg_off");
    {
        auto a = bg.acquirer();
        std::atomic<bool> stop{false};
        std::atomic<bool> bad_detail{false};
        std::thread poll([&] {
            while (!stop) {
                const auto s = a->status();
                if (s.phase == OsmStatus::Phase::Indexing && s.detail.rfind("background: ", 0) != 0) bad_detail = true;
            }
        });
        a->set_interest_point(kKey, 1000);
        a->wait_background();
        stop = true;
        poll.join();
        CHECK_FALSE(bad_detail.load());
        CHECK(bg.ledger_rows() == 0);                     // never a ledger row
        CHECK_FALSE(bg.stored_body(kKey).has_value());    // never a tile
        CHECK(a->status().phase == OsmStatus::Phase::Idle);
        CHECK_FALSE(index_files(bg.cfg.work_dir).empty());
        const auto before = bg.fake.total();
        // the request after the background job: no new request, tiles as ever
        auto r = a->acquire(kKey, 2000);
        REQUIRE(r.ok());
        CHECK(*r == AcquireOutcome::Imported);
        CHECK(bg.fake.total() == before);
        CHECK(bg.ledger_rows() == 25);
    }
    {
        auto a = req.acquirer();
        REQUIRE(a->acquire(kKey, 2000).ok());
    }
    CHECK(index_files(bg.cfg.work_dir) == index_files(req.cfg.work_dir));   // same index bytes, background or on request
    bool has = false;
    const auto want = direct_body(kKey, &has);
    const auto got = bg.stored_body(kKey);
    CHECK(got.has_value() == has);
    if (has && got) CHECK(*got == want);
}

TEST_CASE("osm: without osm.background_build the interest point does nothing", "[acquisition][osm][background]") {
    Rig rig("bg_default");
    auto a = rig.acquirer();
    a->set_interest_point(kKey, 1000);
    a->wait_background();
    CHECK(rig.fake.total() == 1);   // only the index-v1.json fetch of create()
    CHECK(index_files(rig.cfg.work_dir).empty());
}

TEST_CASE("osm: a request arriving mid background download waits for the step and gets the same tiles", "[acquisition][osm][background]") {
    Rig base("bg_base");
    {
        auto a = base.acquirer();
        REQUIRE(a->acquire(kKey, 2000).ok());
    }
    Rig rig("bg_mid");
    rig.cfg.limits.sources["osm"].background_build = 1;
    std::mutex gate_mu;
    std::condition_variable gate_cv;
    bool open = false, reached = false;
    rig.fake.hook = [&](const FetchRequest& req) {
        if (req.range.has_value() && req.url.find(".osm.pbf") != std::string::npos) {
            std::unique_lock l(gate_mu);
            reached = true;
            gate_cv.notify_all();
            gate_cv.wait(l, [&] { return open; });
        }
    };
    auto a = rig.acquirer();
    a->set_interest_point(kKey, 1000);
    {
        std::unique_lock l(gate_mu);
        gate_cv.wait(l, [&] { return reached; });   // the background download is in progress
    }
    CHECK(a->status().phase == OsmStatus::Phase::Downloading);
    Result<AcquireOutcome> r = AcquireOutcome::NoData;
    std::thread requester([&] { r = a->acquire(kKey, 2000); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    {
        std::lock_guard l(gate_mu);
        open = true;
    }
    gate_cv.notify_all();
    requester.join();
    a->wait_background();
    REQUIRE(r.ok());
    CHECK(*r == AcquireOutcome::Imported);
    CHECK(rig.ledger_rows() == base.ledger_rows());
    bool has = false;
    const auto want = direct_body(kKey, &has);
    const auto got = rig.stored_body(kKey);
    CHECK(got.has_value() == has);
    if (has && got) CHECK(*got == want);
    CHECK(index_files(rig.cfg.work_dir) == index_files(base.cfg.work_dir));
    CHECK(rig.fake.count(".osm.pbf") == base.fake.count(".osm.pbf"));   // one download, not two
}
