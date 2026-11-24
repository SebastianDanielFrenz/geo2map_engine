// PMTiles v3 reader (g2m_acquire) against the committed fixture archives in testdata/pmtiles. Every expectation in
// expected.json was produced by the Python reference reader (tools/extract_mapterhorn_pmtiles.py), so these tests are
// a cross-check of two independent decoders. The archives are served over HTTP by a local cpp-httplib server
// (127.0.0.1) through the real HttpFetcher and FetcherRangeSource, so request and byte counts are real.

#include "g2m/acquire/pmtiles.h"
#include "g2m/acquire/range_source.h"
#include "g2m/http/http_fetcher.h"
#include "g2m/server/acquisition_config.h"

#include <catch2/catch_test_macros.hpp>
#include <httplib.h>
#include <nlohmann/json.hpp>

#include <atomic>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <thread>

using namespace g2m;
using json = nlohmann::json;

namespace {

std::string read_file(const std::string& rel) {
    std::ifstream in(std::string(G2M_SOURCE_DIR) + "/" + rel, std::ios::binary);
    REQUIRE(in.good());
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

const json& expected() {
    static const json j = json::parse(read_file("testdata/pmtiles/expected.json"));
    return j;
}

const json& archive_expectation(const std::string& file) {
    for (const auto& a : expected().at("archives"))
        if (a.at("file") == file) return a;
    FAIL("no expectation for " << file);
    return expected();
}

PmtilesLimits shipped_pmtiles_limits() {
    const std::string text = read_file("data/acquisition/limits.json");
    const auto l = load_acquisition_limits({reinterpret_cast<const std::byte*>(text.data()), text.size()});
    REQUIRE(l.ok());
    return l->pmtiles;
}

std::string sha_hex(const std::vector<std::uint8_t>& b) {
    return to_hex(Sha256::of({reinterpret_cast<const std::byte*>(b.data()), b.size()}));
}

class Server {
public:
    Server() {
        server_.Get(R"(/(.*))", [this](const httplib::Request& req, httplib::Response& res) {
            std::lock_guard lock(mu_);
            const auto it = files_.find(req.matches[1]);
            if (it == files_.end()) {
                res.status = 404;
                return;
            }
            res.set_header("ETag", etag_);
            res.set_content(it->second, "application/octet-stream");   // httplib answers Range with 206
        });
        port_ = server_.bind_to_any_port("127.0.0.1");
        REQUIRE(port_ > 0);
        thread_ = std::thread([this] { server_.listen_after_bind(); });
        server_.wait_until_ready();
    }
    ~Server() {
        server_.stop();
        thread_.join();
    }
    void add(const std::string& name, std::string bytes) {
        std::lock_guard lock(mu_);
        files_[name] = std::move(bytes);
    }
    void set_etag(std::string etag) {
        std::lock_guard lock(mu_);
        etag_ = std::move(etag);
    }
    std::string url(const std::string& name) const { return "http://127.0.0.1:" + std::to_string(port_) + "/" + name; }

private:
    httplib::Server server_;
    std::thread thread_;
    int port_ = 0;
    std::mutex mu_;
    std::map<std::string, std::string> files_;
    std::string etag_ = "\"fixture-1\"";
};

struct Rig {
    Server server;
    std::unique_ptr<IFetcher> fetcher;
    Rig() {
        auto f = http::make_http_fetcher();
        REQUIRE(f.ok());
        fetcher = std::move(*f);
        server.add("small.pmtiles", read_file("testdata/pmtiles/small.pmtiles"));
        server.add("deep.pmtiles", read_file("testdata/pmtiles/deep.pmtiles"));
    }
    std::unique_ptr<FetcherRangeSource> source(const std::string& name) {
        RangeSourceConfig c;
        c.url = server.url(name);
        return std::make_unique<FetcherRangeSource>(*fetcher, c);
    }
};

std::vector<std::uint64_t> tile_ids(const json& archive) {
    std::vector<std::uint64_t> ids;
    for (const auto& t : archive.at("tiles")) ids.push_back(t.at("id").get<std::uint64_t>());
    return ids;
}

} // namespace

TEST_CASE("pmtiles: tile ids are the Hilbert ids of the spec and round-trip", "[acquire][pmtiles]") {
    // Spec anchors: z0 = 0, z1 order (0,0) (0,1) (1,1) (1,0), z2 starts at 5.
    CHECK(*pmtiles_zxy_to_tile_id(0, 0, 0) == 0);
    CHECK(*pmtiles_zxy_to_tile_id(1, 0, 0) == 1);
    CHECK(*pmtiles_zxy_to_tile_id(1, 0, 1) == 2);
    CHECK(*pmtiles_zxy_to_tile_id(1, 1, 1) == 3);
    CHECK(*pmtiles_zxy_to_tile_id(1, 1, 0) == 4);
    CHECK(*pmtiles_zxy_to_tile_id(2, 0, 0) == 5);
    // Every id the Python reference resolved matches its (z, x, y).
    for (const char* file : {"small.pmtiles", "deep.pmtiles"}) {
        for (const auto& t : archive_expectation(file).at("tiles")) {
            const auto id = pmtiles_zxy_to_tile_id(t.at("z"), t.at("x"), t.at("y"));
            REQUIRE(id.ok());
            CHECK(*id == t.at("id").get<std::uint64_t>());
            const auto zxy = pmtiles_tile_id_to_zxy(*id);
            REQUIRE(zxy.ok());
            CHECK((zxy->z == t.at("z").get<unsigned>() && zxy->x == t.at("x").get<std::uint32_t>() && zxy->y == t.at("y").get<std::uint32_t>()));
        }
    }
    // Round trip across zooms, including the edge of the uint64 range.
    for (unsigned z : {0u, 1u, 5u, 12u, 16u, 18u, 30u, 31u}) {
        const std::uint32_t last = z == 0 ? 0 : static_cast<std::uint32_t>((std::uint64_t{1} << z) - 1);
        for (const auto& [x, y] : {std::pair<std::uint32_t, std::uint32_t>{0, 0}, {last, 0}, {0, last}, {last, last}, {last / 3, last / 5}}) {
            const auto id = pmtiles_zxy_to_tile_id(z, x, y);
            REQUIRE(id.ok());
            const auto back = pmtiles_tile_id_to_zxy(*id);
            REQUIRE(back.ok());
            CHECK((back->z == z && back->x == x && back->y == y));
        }
    }
    CHECK_FALSE(pmtiles_zxy_to_tile_id(32, 0, 0).ok());
    CHECK_FALSE(pmtiles_zxy_to_tile_id(2, 4, 0).ok());
    CHECK_FALSE(pmtiles_tile_id_to_zxy(~std::uint64_t{0}).ok());
}

TEST_CASE("pmtiles: open reads header, root and metadata and matches the reference", "[acquire][pmtiles]") {
    Rig rig;
    for (const char* file : {"small.pmtiles", "deep.pmtiles"}) {
        const json& exp = archive_expectation(file);
        auto src = rig.source(file);
        const auto reader = PmtilesReader::open(*src, shipped_pmtiles_limits(), 1 << 20);
        REQUIRE(reader.ok());
        const PmtilesReader& r = **reader;
        const json& h = exp.at("header");
        CHECK(r.header().root_offset == h.at("root_offset").get<std::uint64_t>());
        CHECK(r.header().root_length == h.at("root_length").get<std::uint64_t>());
        CHECK(r.header().metadata_offset == h.at("metadata_offset").get<std::uint64_t>());
        CHECK(r.header().metadata_length == h.at("metadata_length").get<std::uint64_t>());
        CHECK(r.header().leaf_offset == h.at("leaf_offset").get<std::uint64_t>());
        CHECK(r.header().leaf_length == h.at("leaf_length").get<std::uint64_t>());
        CHECK(r.header().tile_offset == h.at("tile_offset").get<std::uint64_t>());
        CHECK(r.header().tile_length == h.at("tile_length").get<std::uint64_t>());
        CHECK(r.header().addressed_tiles == h.at("addressed_tiles").get<std::uint64_t>());
        CHECK(r.header().tile_entries == h.at("tile_entries").get<std::uint64_t>());
        CHECK(r.header().tile_contents == h.at("tile_contents").get<std::uint64_t>());
        CHECK(r.header().clustered == h.at("clustered").get<bool>());
        CHECK(r.header().internal_compression == h.at("internal_compression").get<int>());
        CHECK(r.header().tile_compression == h.at("tile_compression").get<int>());
        CHECK(r.header().min_zoom == h.at("min_zoom").get<int>());
        CHECK(r.header().max_zoom == h.at("max_zoom").get<int>());
        CHECK(json::parse(r.metadata_json()) == exp.at("metadata"));
        CHECK(to_hex(r.identity_sha256()) == exp.at("identity_sha256").get<std::string>());
        CHECK(src->total_size() == exp.at("size").get<std::int64_t>());

        // The whole archive fits the first 16 KiB read: opening costs exactly one request.
        CHECK(src->stats().requests == 1);
        INFO(file << ": open = " << src->stats().requests << " request, " << src->stats().bytes << " bytes");

        // Root directory identical to the reference's decode.
        const auto& root = r.root_entries();
        REQUIRE(root.size() == exp.at("root_entries").size());
        for (std::size_t i = 0; i < root.size(); ++i) {
            const auto& e = exp.at("root_entries")[i];
            CHECK((root[i].tile_id == e[0].get<std::uint64_t>() && root[i].offset == e[1].get<std::uint64_t>() &&
                   root[i].length == e[2].get<std::uint64_t>() && root[i].run_length == e[3].get<std::uint64_t>()));
        }
        // Leaf directories identical too.
        for (const auto& leaf : exp.at("leaves")) {
            const auto entries = const_cast<PmtilesReader&>(r).leaf_entries(leaf.at("offset"), leaf.at("length"));
            REQUIRE(entries.ok());
            REQUIRE(entries->size() == leaf.at("entries").size());
            for (std::size_t i = 0; i < entries->size(); ++i) {
                const auto& e = leaf.at("entries")[i];
                CHECK(((*entries)[i] == PmtilesEntry{e[0].get<std::uint64_t>(), e[1].get<std::uint64_t>(), e[2].get<std::uint64_t>(), e[3].get<std::uint64_t>()}));
            }
        }
    }
}

TEST_CASE("pmtiles: every tile the reference resolves is located and read byte for byte", "[acquire][pmtiles]") {
    Rig rig;
    for (const char* file : {"small.pmtiles", "deep.pmtiles"}) {
        const json& exp = archive_expectation(file);
        auto src = rig.source(file);
        auto reader = PmtilesReader::open(*src, shipped_pmtiles_limits(), 1 << 20);
        REQUIRE(reader.ok());
        PmtilesReader& r = **reader;

        // locate(): offsets are the reference's, plus the tile section start.
        for (const auto& t : exp.at("tiles")) {
            const auto ref = r.locate(t.at("id").get<std::uint64_t>());
            REQUIRE(ref.ok());
            REQUIRE(ref->has_value());
            CHECK((*ref)->file_offset == r.header().tile_offset + t.at("offset").get<std::uint64_t>());
            CHECK((*ref)->length == t.at("length").get<std::uint64_t>());
        }
        // Absent ids answer "no tile", not an error.
        for (const auto& id : exp.at("absent_ids")) {
            const auto ref = r.locate(id.get<std::uint64_t>());
            REQUIRE(ref.ok());
            CHECK_FALSE(ref->has_value());
        }
        // read_tiles(): decompressed bytes hash to the reference's.
        const auto ids = tile_ids(exp);
        const auto tiles = r.read_tiles(ids, ReadPlanParams{});
        REQUIRE(tiles.ok());
        REQUIRE(tiles->size() == ids.size());
        for (std::size_t i = 0; i < ids.size(); ++i) {
            REQUIRE((*tiles)[i].has_value());
            CHECK(sha_hex(*(*tiles)[i]) == exp.at("tiles")[i].at("sha256").get<std::string>());
            CHECK((*tiles)[i]->size() == exp.at("tiles")[i].at("size").get<std::size_t>());
        }
    }
}

TEST_CASE("pmtiles: requests and bytes per key on the fixture", "[acquire][pmtiles]") {
    Rig rig;
    const json& exp = archive_expectation("deep.pmtiles");
    auto src = rig.source("deep.pmtiles");
    auto reader = PmtilesReader::open(*src, shipped_pmtiles_limits(), 1 << 20);
    REQUIRE(reader.ok());
    PmtilesReader& r = **reader;
    const auto after_open = src->stats();
    CHECK(after_open.requests == 1);

    // One key = a 3 x 3 block of nearby tiles (the real mapping needs 9-16 z16 tiles per 1 km key).
    std::vector<std::uint64_t> key;
    for (const auto& t : exp.at("tiles")) {
        if (key.size() < 9) key.push_back(t.at("id").get<std::uint64_t>());
    }
    const auto tiles = r.read_tiles(key, ReadPlanParams{});
    REQUIRE(tiles.ok());
    const auto after_key = src->stats();
    const auto s = r.stats();
    // Leaf directories read (at most 3 in this archive), then ONE merged range for all nine tiles (contiguous data).
    CHECK(s.tile_range_reads == 1);
    CHECK(s.directory_reads <= 3);
    CHECK(after_key.requests == after_open.requests + s.directory_reads + s.tile_range_reads);
    INFO("key of 9 tiles: " << (after_key.requests - after_open.requests) << " requests, " << (after_key.bytes - after_open.bytes) << " bytes");

    // The same key again: directories come from the cache, tiles are one range again.
    const auto before_again = src->stats();
    const auto again = r.read_tiles(key, ReadPlanParams{});
    REQUIRE(again.ok());
    CHECK(r.stats().directory_reads == s.directory_reads);   // no new leaf read
    CHECK(src->stats().requests == before_again.requests + 1);

    // A small max range splits the key into several requests; the bytes are the same.
    ReadPlanParams split;
    split.max_range_bytes = 400;
    split.range_merge_gap_bytes = 0;
    const auto tiny = r.read_tiles(key, split);
    REQUIRE(tiny.ok());
    CHECK(r.stats().tile_range_reads > s.tile_range_reads + 1 + 1);
    for (std::size_t i = 0; i < key.size(); ++i) CHECK(*(*tiny)[i] == *(*tiles)[i]);
}

TEST_CASE("pmtiles: a zero-capacity directory cache reads a leaf again", "[acquire][pmtiles]") {
    Rig rig;
    const json& exp = archive_expectation("deep.pmtiles");
    auto src = rig.source("deep.pmtiles");
    auto reader = PmtilesReader::open(*src, shipped_pmtiles_limits(), 0);
    REQUIRE(reader.ok());
    const std::uint64_t id = exp.at("tiles")[0].at("id");
    REQUIRE((*reader)->locate(id).ok());
    REQUIRE((*reader)->locate(id).ok());
    CHECK((*reader)->stats().directory_reads == 2);
    CHECK((*reader)->stats().directory_cache_hits == 0);
}

TEST_CASE("pmtiles: a changed remote file is reported as 'remote changed'", "[acquire][pmtiles]") {
    Rig rig;
    const json& exp = archive_expectation("deep.pmtiles");
    auto src = rig.source("deep.pmtiles");
    auto reader = PmtilesReader::open(*src, shipped_pmtiles_limits(), 0);   // no cache: every locate reads the leaf
    REQUIRE(reader.ok());
    rig.server.set_etag("\"fixture-2\"");   // the archive behind the URL is replaced
    const auto ref = (*reader)->locate(exp.at("tiles")[0].at("id"));
    REQUIRE_FALSE(ref.ok());
    CHECK(ref.error().code == ErrorCode::HashMismatch);
    CHECK(ref.error().message.find("remote changed") != std::string::npos);
}

TEST_CASE("pmtiles: corrupt and hostile archives fail by value", "[acquire][pmtiles]") {
    Rig rig;
    const std::string good = read_file("testdata/pmtiles/deep.pmtiles");
    const auto open_named = [&](const std::string& name, std::string bytes, PmtilesLimits limits = shipped_pmtiles_limits()) {
        rig.server.add(name, std::move(bytes));
        auto src = rig.source(name);
        return PmtilesReader::open(*src, limits, 1 << 20);
    };
    {
        std::string b = good;
        b[0] = 'X';
        const auto r = open_named("magic.pmtiles", b);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::BadMagic);
    }
    {
        std::string b = good;
        b[7] = 2;
        const auto r = open_named("version.pmtiles", b);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Unsupported);
    }
    {
        const auto r = open_named("short.pmtiles", good.substr(0, 100));
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Truncated);
    }
    {
        const auto r = open_named("cut.pmtiles", good.substr(0, 300));   // header ok, sections beyond the end
        REQUIRE_FALSE(r.ok());
    }
    {
        std::string b = good;
        b[99] = 1;   // tile type MVT, not WebP
        const auto r = open_named("type.pmtiles", b);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Unsupported);
    }
    {
        std::string b = good;
        b[130] ^= 0x55;   // inside the gzip root directory
        const auto r = open_named("rootbits.pmtiles", b);
        REQUIRE_FALSE(r.ok());
    }
    {
        PmtilesLimits tight = shipped_pmtiles_limits();
        tight.max_archive_bytes = 1000;
        const auto r = open_named("big.pmtiles", good, tight);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::LimitExceeded);
    }
    {
        PmtilesLimits tight = shipped_pmtiles_limits();
        tight.max_tile_bytes = 100;   // every fixture tile is larger
        auto src = rig.source("deep.pmtiles");
        auto reader = PmtilesReader::open(*src, tight, 1 << 20);
        REQUIRE(reader.ok());
        const std::uint64_t id = archive_expectation("deep.pmtiles").at("tiles")[0].at("id");
        const std::vector<std::uint64_t> ids{id};
        const auto tiles = (*reader)->read_tiles(ids, ReadPlanParams{});
        REQUIRE_FALSE(tiles.ok());
        CHECK(tiles.error().code == ErrorCode::LimitExceeded);
    }
}

TEST_CASE("pmtiles: directory decoder rejects what the reference rejects", "[acquire][pmtiles]") {
    const auto dir = [](std::initializer_list<std::uint8_t> bytes) { return std::vector<std::uint8_t>(bytes); };
    CHECK_FALSE(decode_pmtiles_directory(dir({}), 100).ok());                              // empty
    CHECK_FALSE(decode_pmtiles_directory(dir({0}), 100).ok());                             // zero entries
    CHECK_FALSE(decode_pmtiles_directory(dir({1, 5}), 100).ok());                          // truncated columns
    CHECK_FALSE(decode_pmtiles_directory(dir({1, 5, 1, 0, 1}), 100).ok());                 // first offset marker 0
    CHECK(decode_pmtiles_directory(dir({1, 5, 1, 7, 1}), 100).ok());                       // id 5, run 1, length 7, offset 0
    CHECK_FALSE(decode_pmtiles_directory(dir({1, 5, 1, 7, 1, 0}), 100).ok());              // trailing byte
    CHECK_FALSE(decode_pmtiles_directory(dir({1, 5, 1, 0, 1}), 100).ok());                 // zero length
    CHECK_FALSE(decode_pmtiles_directory(dir({2, 5, 0, 1, 1, 1, 1, 2}), 100).ok());        // zero delta: ids not increasing
    CHECK_FALSE(decode_pmtiles_directory(dir({0x80, 0x00}), 100).ok());                    // non-canonical varint
    CHECK_FALSE(decode_pmtiles_directory(dir({2, 5, 1, 1, 1, 1, 1, 1, 2}), 1).ok());       // count above the entry budget
    CHECK_FALSE(decode_pmtiles_directory(dir({2, 5, 4, 5, 1, 1, 1, 1, 1}), 100).ok());     // run of 5 overlaps the next id (9)
}

TEST_CASE("pmtiles: gunzip_bounded", "[acquire][pmtiles]") {
    // A real gzip stream of 1000 zero bytes (made with Python's gzip, mtime 0).
    static const std::uint8_t kGzip1000Zeros[] = {0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xff, 0x63, 0x60, 0x18, 0x05, 0xa3, 0x60,
                                                  0x14, 0x0c, 0x77, 0x00, 0x00, 0x80, 0x17, 0x0b, 0x06, 0xe8, 0x03, 0x00, 0x00};
    const std::span<const std::uint8_t> gz(kGzip1000Zeros, sizeof(kGzip1000Zeros));
    const auto ok = gunzip_bounded(gz, 1000);
    REQUIRE(ok.ok());
    CHECK(ok->size() == 1000);
    const auto over = gunzip_bounded(gz, 999);
    REQUIRE_FALSE(over.ok());
    CHECK(over.error().code == ErrorCode::LimitExceeded);
    std::vector<std::uint8_t> trailing(gz.begin(), gz.end());
    trailing.push_back(0);
    CHECK_FALSE(gunzip_bounded(trailing, 1000).ok());
    CHECK_FALSE(gunzip_bounded(gz.subspan(0, gz.size() - 5), 1000).ok());
    CHECK_FALSE(gunzip_bounded({}, 1000).ok());
}
