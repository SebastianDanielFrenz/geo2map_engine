// On-demand acquisition data files (docs/pipeline/acquisition.md): g2m.acquisition_limits/1 and
// g2m.acquisition_sources/1 loaders. Pure parsing, no file access beyond reading the shipped data files; no network.

#include "g2m/server/acquisition_config.h"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <fstream>
#include <iterator>
#include <sstream>

using namespace g2m;
using json = nlohmann::json;

namespace {

std::string read_text(const std::string& rel) {
    std::ifstream in(std::string(G2M_SOURCE_DIR) + "/" + rel, std::ios::binary);
    REQUIRE(in.good());
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::span<const std::byte> as_bytes(const std::string& s) {
    return {reinterpret_cast<const std::byte*>(s.data()), s.size()};
}

Result<AcquisitionLimits> load_limits(const json& j) {
    const std::string s = j.dump();
    return load_acquisition_limits(as_bytes(s));
}

json shipped_limits() { return json::parse(read_text("data/acquisition/limits.json")); }

// Runs `mutate` on a copy of the shipped file and expects the load to fail with `needle` in the message.
template <class F>
void expect_rejected(F mutate, const std::string& needle) {
    json j = shipped_limits();
    mutate(j);
    const auto r = load_limits(j);
    INFO("expected rejection containing: " << needle);
    REQUIRE_FALSE(r.ok());
    INFO("message: " << r.error().message);
    CHECK(r.error().message.find(needle) != std::string::npos);
}

} // namespace

TEST_CASE("acquisition limits: the shipped file equals the documented defaults", "[server][acquisition]") {
    const std::string text = read_text("data/acquisition/limits.json");
    const auto r = load_acquisition_limits(as_bytes(text));
    REQUIRE(r.ok());
    const AcquisitionLimits& l = *r;
    CHECK(l.origin_store_cap_bytes == 100ll * 1024 * 1024 * 1024);
    CHECK(l.origin_inline_max_bytes == 65536);
    CHECK(l.acquisition_queue_max == 4096);
    CHECK(l.tile_batch_max_keys == 64);   // [M] tools/batch_bench 2026-11-26, chosen for round trips
    CHECK(l.tile_batch_max_response_bytes == 8388608);
    CHECK(l.on_remote_changed == OnRemoteChanged::Freeze);
    CHECK(l.user_agent == "geo2map/0.1");
    CHECK(l.user_agent_contact.empty());
    CHECK(l.tls_ca_bundle_path.empty());
    CHECK(l.user_agent_header() == "geo2map/0.1");

    CHECK(l.defaults.max_concurrent_requests_per_host == 4);
    CHECK(l.defaults.max_requests_per_second_per_host == 8);
    CHECK(l.defaults.max_bytes_per_hour_per_source == 2ll * 1024 * 1024 * 1024);
    CHECK(l.defaults.max_bytes_per_day_per_source == 16ll * 1024 * 1024 * 1024);
    CHECK(l.defaults.range_merge_gap_bytes == 65536);
    CHECK(l.defaults.max_range_bytes == 16 * 1024 * 1024);
    CHECK(l.defaults.max_file_bytes == 4ll * 1024 * 1024 * 1024);
    CHECK(l.defaults.request_timeout_s == 30);
    CHECK(l.defaults.retry_max_attempts == 4);
    CHECK(l.defaults.retry_base_s == 1);
    CHECK(l.defaults.retry_max_s == 60);
    CHECK(l.defaults.circuit_open_after_failures == 5);
    CHECK(l.defaults.circuit_open_s == 120);
    CHECK(l.defaults.directory_cache_bytes == 256ll * 1024 * 1024);
    CHECK(l.defaults.prefetch_radius_m == 3000);

    // Mapterhorn takes the defaults unchanged.
    REQUIRE(l.sources.count("mapterhorn") == 1);
    CHECK(l.for_source("mapterhorn") == l.defaults);

    // OSM: one connection, one request per second, a longer budget and timeout, a far prefetch.
    const SourceLimits& osm = l.for_source("osm");
    CHECK(osm.max_concurrent_requests_per_host == 1);
    CHECK(osm.max_requests_per_second_per_host == 1);
    CHECK(osm.max_bytes_per_hour_per_source == 4ll * 1024 * 1024 * 1024);
    CHECK(osm.max_bytes_per_day_per_source == l.defaults.max_bytes_per_day_per_source);
    CHECK(osm.request_timeout_s == 1800);
    CHECK(osm.retry_max_attempts == 3);
    CHECK(osm.retry_base_s == 30);
    CHECK(osm.retry_max_s == 600);
    CHECK(osm.circuit_open_after_failures == 3);
    CHECK(osm.circuit_open_s == 900);
    CHECK(osm.prefetch_radius_m == 20000);
    CHECK(osm.import_peak_rss_warn_bytes == 8ll * 1024 * 1024 * 1024);   // [AS] warning threshold, 8 GB
    CHECK(l.defaults.import_peak_rss_warn_bytes == 0);
    // OSM index keys ([AS], ROADS 2026-11-25)
    CHECK(osm.import_rss_budget_bytes == 2ll * 1024 * 1024 * 1024);
    CHECK(osm.index_disk_budget_bytes == 40ll * 1024 * 1024 * 1024);
    CHECK(osm.index_spill_buffer_bytes == 256ll * 1024 * 1024);
    CHECK(osm.index_node_cache_bytes == 256ll * 1024 * 1024);
    CHECK(osm.index_sort_chunk_bytes == 512ll * 1024 * 1024);
    CHECK(osm.background_build == 0);
    CHECK(l.defaults.import_rss_budget_bytes == 0);
    CHECK(osm.max_file_bytes == l.defaults.max_file_bytes);   // not overridden: inherited

    // An unknown source id gets the defaults.
    CHECK(&l.for_source("nothing") == &l.defaults);

    // The PMTiles reader limits are the Python reference's, except the archive cap raised for the planet archive.
    CHECK(l.pmtiles.max_archive_bytes == (1ll << 40));
    CHECK(l.pmtiles.max_root_bytes == 16257);
    CHECK(l.pmtiles.max_directory_bytes == 8 * 1024 * 1024);
    CHECK(l.pmtiles.max_directory_entries == 100000);
    CHECK(l.pmtiles.max_leaf_directory_bytes == 8 * 1024 * 1024);
    CHECK(l.pmtiles.max_tile_bytes == 8 * 1024 * 1024);
    CHECK(l.pmtiles.max_leaf_depth == 4);
}

TEST_CASE("acquisition limits: every key is required and every unknown key is rejected", "[server][acquisition]") {
    for (const char* section : {"global", "defaults", "pmtiles"}) {
        const json base = shipped_limits();
        for (auto it = base.at(section).begin(); it != base.at(section).end(); ++it) {
            const std::string key = it.key();
            SECTION(std::string("missing ") + section + "." + key) {
                json j = base;
                j[section].erase(key);
                const auto r = load_limits(j);
                REQUIRE_FALSE(r.ok());
                CHECK(r.error().message.find(key) != std::string::npos);
            }
        }
    }
    expect_rejected([](json& j) { j["bogus"] = 1; }, "unknown key 'bogus'");
    expect_rejected([](json& j) { j["global"]["bogus"] = 1; }, "unknown key 'bogus' in global");
    expect_rejected([](json& j) { j["defaults"]["bogus"] = 1; }, "unknown key 'bogus' in defaults");
    expect_rejected([](json& j) { j["pmtiles"]["bogus"] = 1; }, "unknown key 'bogus' in pmtiles");
    expect_rejected([](json& j) { j["sources"]["osm"]["bogus"] = 1; }, "unknown key 'bogus' in sources.osm");
}

TEST_CASE("acquisition limits: wrong types and out-of-range values are rejected with the key path", "[server][acquisition]") {
    expect_rejected([](json& j) { j["defaults"]["request_timeout_s"] = "30"; }, "defaults.request_timeout_s must be an integer");
    expect_rejected([](json& j) { j["defaults"]["request_timeout_s"] = 30.5; }, "defaults.request_timeout_s must be an integer");
    expect_rejected([](json& j) { j["defaults"]["request_timeout_s"] = 0; }, "defaults.request_timeout_s out of range");
    expect_rejected([](json& j) { j["defaults"]["max_concurrent_requests_per_host"] = 65; }, "max_concurrent_requests_per_host out of range");
    expect_rejected([](json& j) { j["defaults"]["max_bytes_per_hour_per_source"] = -1; }, "max_bytes_per_hour_per_source out of range");
    expect_rejected([](json& j) { j["defaults"]["retry_max_attempts"] = 21; }, "retry_max_attempts out of range");
    expect_rejected([](json& j) { j["defaults"]["prefetch_radius_m"] = 200001; }, "prefetch_radius_m out of range");
    expect_rejected([](json& j) { j["global"]["origin_inline_max_bytes"] = -1; }, "global.origin_inline_max_bytes out of range");
    expect_rejected([](json& j) { j["global"]["acquisition_queue_max"] = 0; }, "global.acquisition_queue_max out of range");
    expect_rejected([](json& j) { j["global"]["tile_batch_max_keys"] = 0; }, "global.tile_batch_max_keys out of range");
    expect_rejected([](json& j) { j["global"]["tile_batch_max_keys"] = 4097; }, "global.tile_batch_max_keys out of range");
    expect_rejected([](json& j) { j["global"]["tile_batch_max_response_bytes"] = 1000; }, "global.tile_batch_max_response_bytes out of range");
    expect_rejected([](json& j) { j["global"]["origin_store_cap_bytes"] = true; }, "global.origin_store_cap_bytes must be an integer");
    expect_rejected([](json& j) { j["pmtiles"]["max_root_bytes"] = 16258; }, "pmtiles.max_root_bytes out of range");
    expect_rejected([](json& j) { j["pmtiles"]["max_leaf_depth"] = 9; }, "pmtiles.max_leaf_depth out of range");
    // A per-source override is range checked as the resolved block, with the source's own path.
    expect_rejected([](json& j) { j["sources"]["osm"]["request_timeout_s"] = 86401; }, "sources.osm.request_timeout_s out of range");
    expect_rejected([](json& j) { j["sources"] = json::array(); }, "sources must be an object");
    // the OSM index keys
    expect_rejected([](json& j) { j["sources"]["osm"]["background_build"] = 2; }, "sources.osm.background_build out of range");
    expect_rejected([](json& j) { j["sources"]["osm"]["index_disk_budget_bytes"] = -1; }, "index_disk_budget_bytes out of range");
    expect_rejected([](json& j) { j["defaults"].erase("index_node_cache_bytes"); }, "index_node_cache_bytes");
}

TEST_CASE("acquisition limits: cross-key rules", "[server][acquisition]") {
    expect_rejected([](json& j) { j["defaults"]["max_bytes_per_day_per_source"] = 1024; },
                    "max_bytes_per_day_per_source is below max_bytes_per_hour_per_source");
    expect_rejected([](json& j) { j["defaults"]["retry_max_s"] = 0; }, "retry_max_s is below retry_base_s");
    // The rule also binds a source whose override breaks it.
    expect_rejected([](json& j) { j["sources"]["osm"]["max_bytes_per_hour_per_source"] = 1ll << 40; },
                    "sources.osm: max_bytes_per_day_per_source is below max_bytes_per_hour_per_source");
}

TEST_CASE("acquisition limits: format, JSON and policy checks", "[server][acquisition]") {
    {
        const std::string s = "{not json";
        const auto r = load_acquisition_limits(as_bytes(s));
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Malformed);
    }
    {
        json j = shipped_limits();
        j["format"] = "g2m.acquisition_limits/2";
        const auto r = load_limits(j);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Unsupported);
    }
    expect_rejected([](json& j) { j["global"]["on_remote_changed"] = "rollover"; }, "on_remote_changed must be \"freeze\"");
    expect_rejected([](json& j) { j["global"]["user_agent"] = ""; }, "global.user_agent must be");
    expect_rejected([](json& j) { j["global"]["user_agent"] = "geo2map/0.1\r\nX-Evil: 1"; }, "global.user_agent must be");
    expect_rejected([](json& j) { j["global"]["user_agent_contact"] = "caf\xc3\xa9"; }, "global.user_agent_contact must be");
    expect_rejected([](json& j) { j["global"]["user_agent_contact"] = std::string(201, 'a'); }, "global.user_agent_contact must be");
    expect_rejected([](json& j) { j["global"]["tls_ca_bundle_path"] = std::string(401, 'a'); }, "global.tls_ca_bundle_path must be");
}

TEST_CASE("acquisition limits: a local overlay changes any key without touching the shipped file", "[server][acquisition]") {
    const std::string base = read_text("data/acquisition/limits.json");

    // The operator types the contact into the overlay only.
    {
        const std::string overlay = R"({"global": {"user_agent_contact": "ops@example.org"}})";
        const auto r = load_acquisition_limits(as_bytes(base), as_bytes(overlay));
        REQUIRE(r.ok());
        CHECK(r->user_agent_contact == "ops@example.org");
        CHECK(r->user_agent_header() == "geo2map/0.1 (+ops@example.org)");
        CHECK(r->defaults == load_acquisition_limits(as_bytes(base))->defaults);   // nothing else moved
    }
    // One key of one source, alone; the rest of that source's block stays.
    {
        const std::string overlay = R"({"sources": {"osm": {"max_bytes_per_hour_per_source": 1073741824}}})";
        const auto r = load_acquisition_limits(as_bytes(base), as_bytes(overlay));
        REQUIRE(r.ok());
        CHECK(r->for_source("osm").max_bytes_per_hour_per_source == 1073741824);
        CHECK(r->for_source("osm").request_timeout_s == 1800);
        CHECK(r->for_source("mapterhorn").max_bytes_per_hour_per_source == 2ll * 1024 * 1024 * 1024);
    }
    // A default changed in the overlay reaches sources that inherit it, not those that override it.
    {
        const std::string overlay = R"({"defaults": {"max_concurrent_requests_per_host": 2, "request_timeout_s": 10}})";
        const auto r = load_acquisition_limits(as_bytes(base), as_bytes(overlay));
        REQUIRE(r.ok());
        CHECK(r->for_source("mapterhorn").max_concurrent_requests_per_host == 2);
        CHECK(r->for_source("mapterhorn").request_timeout_s == 10);
        CHECK(r->for_source("osm").max_concurrent_requests_per_host == 1);
        CHECK(r->for_source("osm").request_timeout_s == 1800);
    }
    // A new source id inherits the defaults.
    {
        const std::string overlay = R"({"sources": {"mirror": {"max_requests_per_second_per_host": 2}}})";
        const auto r = load_acquisition_limits(as_bytes(base), as_bytes(overlay));
        REQUIRE(r.ok());
        CHECK(r->for_source("mirror").max_requests_per_second_per_host == 2);
        CHECK(r->for_source("mirror").max_concurrent_requests_per_host == 4);
    }
    // The overlay is validated like the base: unknown keys, bad values, null (which removes a key), bad JSON.
    for (const char* bad : {R"({"global": {"bogus": 1}})", R"({"defaults": {"request_timeout_s": 0}})",
                            R"({"defaults": {"request_timeout_s": null}})", R"({"global": {"on_remote_changed": "rollover"}})",
                            R"([1, 2])", R"({broken)"}) {
        const std::string overlay = bad;
        INFO("overlay: " << overlay);
        CHECK_FALSE(load_acquisition_limits(as_bytes(base), as_bytes(overlay)).ok());
    }
    // The overlay cannot change the format.
    {
        const std::string overlay = R"({"format": "g2m.acquisition_limits/9"})";
        const auto r = load_acquisition_limits(as_bytes(base), as_bytes(overlay));
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Unsupported);
    }
}

TEST_CASE("acquisition sources: the shipped file loads and is pinned", "[server][acquisition]") {
    const std::string text = read_text("data/acquisition/sources.json");
    const auto r = load_acquisition_sources(as_bytes(text));
    REQUIRE(r.ok());
    REQUIRE(r->sources.size() == 3);
    CHECK(r->sources[0].id == "glo30");   // ascending id
    CHECK(r->sources[1].id == "mapterhorn");
    CHECK(r->sources[2].id == "osm");

    const AcquisitionSource* g = r->find("glo30");
    REQUIRE(g);
    CHECK(g->kind == AcquisitionSourceKind::CogDem);
    CHECK(g->index_url == "https://copernicus-dem-30m.s3.amazonaws.com");
    CHECK(g->raw_layer == "g2m.src.elev.glo30");
    CHECK(g->fallback_for == "mapterhorn");

    const AcquisitionSource* m = r->find("mapterhorn");
    REQUIRE(m);
    CHECK(m->kind == AcquisitionSourceKind::Pmtiles);
    CHECK(m->index_url == "https://download.mapterhorn.com/download_urls.json");
    CHECK(m->attribution_url == "https://download.mapterhorn.com/attribution.json");
    CHECK(m->coverage == "global");
    CHECK(m->max_zoom == 16);
    CHECK(m->raw_layer == "g2m.src.elev.mapterhorn");

    const AcquisitionSource* o = r->find("osm");
    REQUIRE(o);
    CHECK(o->kind == AcquisitionSourceKind::OsmExtract);
    CHECK(o->index_url == "https://download.geofabrik.de/index-v1.json");
    CHECK(o->halo_m == 2000);
    CHECK(o->epoch_rule == "latest_january_first");
    CHECK(o->raw_layer == "g2m.src.osm");
    CHECK(r->find("nothing") == nullptr);

    // Every limits source id has a source entry.
    const auto limits = load_acquisition_limits(as_bytes(read_text("data/acquisition/limits.json")));
    REQUIRE(limits.ok());
    for (const auto& kv : limits->sources) CHECK(r->find(kv.first) != nullptr);
}

TEST_CASE("acquisition sources: rejections", "[server][acquisition]") {
    const json base = json::parse(read_text("data/acquisition/sources.json"));
    const auto load = [](const json& j) {
        static std::string keep;
        keep = j.dump();
        return load_acquisition_sources(as_bytes(keep));
    };
    const auto rejects = [&](auto mutate, const std::string& needle) {
        json j = base;
        mutate(j);
        const auto r = load(j);
        INFO("expected: " << needle);
        REQUIRE_FALSE(r.ok());
        INFO("message: " << r.error().message);
        CHECK(r.error().message.find(needle) != std::string::npos);
    };
    rejects([](json& j) { j["bogus"] = 1; }, "unknown key 'bogus'");
    rejects([](json& j) { j["sources"][0]["bogus"] = 1; }, "unknown key 'bogus' in sources[0]");
    rejects([](json& j) { j["sources"][0].erase("max_zoom"); }, "max_zoom");
    rejects([](json& j) { j["sources"][2]["halo_m"] = -1; }, "halo_m out of range");
    rejects([](json& j) { j["sources"][2]["epoch_rule"] = "newest"; }, "epoch_rule must be");
    rejects([](json& j) { j["sources"][0]["kind"] = "zip"; }, "kind must be");
    rejects([](json& j) { j["sources"][2]["id"] = "mapterhorn"; }, "duplicate id");
    rejects([](json& j) { j["sources"][0]["index_url"] = "ftp://x/y"; }, "invalid URL");
    rejects([](json& j) { j["sources"][0]["index_url"] = "https://a b/c"; }, "invalid URL");
    rejects([](json& j) { j["sources"][0]["coverage"] = "region"; }, "coverage must be");
    rejects([](json& j) { j["sources"][1]["fallback_for"] = "nowhere"; }, "unknown source 'nowhere'");
    rejects([](json& j) { j["sources"][1]["fallback_for"] = "glo30"; }, "must name another source");
    rejects([](json& j) { j["sources"][1].erase("fallback_for"); }, "fallback_for");
    rejects([](json& j) { j["sources"] = json::array(); }, "1..32 entries");
    rejects([](json& j) { j["format"] = "g2m.acquisition_sources/2"; }, "format");
    // Not JSON.
    const std::string bad = "[";
    CHECK_FALSE(load_acquisition_sources(as_bytes(bad)).ok());
    // A source must be https: plain http is refused in the data file (index and attribution URL alike).
    rejects([](json& j) { j["sources"][0]["index_url"] = "http://download.mapterhorn.com/download_urls.json"; }, "invalid URL");
    rejects([](json& j) { j["sources"][0]["attribution_url"] = "http://download.mapterhorn.com/attribution.json"; }, "invalid URL");
}
