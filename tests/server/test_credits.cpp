// Credits and licences (docs/pipeline/acquisition.md, increment 9): the shipped catalogue, its loader and the CreditsService
// that joins a world's served ledger with it. Pure local files, no network.
//
// Recorded sabotages (verified by hand, each fails the named case):
//   - CreditsService ignoring the layer filter (always list_served)             -> "credits: a layer and a tile narrow the answer"
//   - the mapterhorn catalogue read without latest_fetch (always empty list)     -> "credits: Mapterhorn lists the per-source attributions"
//   - the per-tile query returning the full entry (catalogue list leaks)         -> "credits: a tile credit is the short form"
//   - load_credits skipping the https licence_url check                          -> "credits: the loader rejects"

#include "test_tmp.h"
#include "g2m/server/credits.h"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>

using namespace g2m;
using json = nlohmann::json;

namespace {

std::string read_text(const std::string& rel) {
    std::ifstream in(std::string(G2M_SOURCE_DIR) + "/" + rel, std::ios::binary);
    REQUIRE(in.good());
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::span<const std::byte> as_bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), s.size()}; }

Result<CreditsCatalogue> load(const json& j) {
    const std::string s = j.dump();
    return load_credits(as_bytes(s));
}

std::filesystem::path fresh_dir() {
    static std::atomic<int> n{0};
    auto p = g2m_test::temp_root() /
             ("g2m_credits_" + std::to_string(static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(n++));
    std::filesystem::remove_all(p);
    return p;
}

OriginHash hash_str(const std::string& s) { return Sha256::of(std::span<const std::byte>(reinterpret_cast<const std::byte*>(s.data()), s.size())); }

TileKey key_at(int x, int y) { return TileKey{geo::UtmZone{32, geo::Hemisphere::North}, 2, x, y}; }

json good_entry() {
    return json{{"source_id", "x"}, {"layers", json::array({"g2m.src.x"})}, {"name", "X"}, {"licence", "L"}, {"licence_url", "https://example.org/l"},
                {"notice", "© X"}, {"cited_from", "page"}, {"retrieved", "2026-11-24"}};
}

json doc_with(const json& entry) { return json{{"format", "g2m.credits/1"}, {"entries", json::array({entry})}}; }

struct Fixture {
    std::unique_ptr<AcquisitionStore> store;
    std::int64_t world = 0;
    Fixture() {
        AcquisitionStoreConfig c;
        c.dir = fresh_dir();
        auto s = AcquisitionStore::open(c);
        REQUIRE(s.ok());
        store = std::move(*s);
        auto pin = store->put_source_pin("osm:index", hash_str("p"), "{}", 1);
        REQUIRE(pin.ok());
        auto w = store->create_world("v", "s", 1);
        REQUIRE(w.ok());
        REQUIRE(store->add_world_pin(w->id, *pin).ok());
        REQUIRE(store->seal_world(w->id).ok());
        world = w->id;
    }
    void served(const std::string& layer, const TileKey& k, const std::string& tag, std::vector<std::string> sources) {
        REQUIRE(store->record_served(world, layer, k.packed(), hash_str(tag), sources, 2).ok());
    }
};

CreditsCatalogue shipped() {
    auto c = load_credits(as_bytes(read_text("data/acquisition/credits.json")));
    REQUIRE(c.ok());
    return std::move(*c);
}

} // namespace

TEST_CASE("credits: the shipped catalogue loads and its texts are pinned", "[credits][acquisition]") {
    const auto c = shipped();
    REQUIRE(c.entries.size() == 3);
    CHECK(c.entries[0].source_id == "glo30");
    CHECK(c.entries[1].source_id == "mapterhorn");
    CHECK(c.entries[2].source_id == "osm");
    CHECK(c.find("osm")->notice == "© OpenStreetMap contributors");
    CHECK(c.find("osm")->licence_statement ==
          "OpenStreetMap is open data, licensed under the Open Data Commons Open Database License (ODbL) by the OpenStreetMap Foundation (OSMF).");
    CHECK(c.find("mapterhorn")->notice == "© Mapterhorn");
    CHECK(c.find("mapterhorn")->catalogue_url == "https://download.mapterhorn.com/attribution.json");
    CHECK(c.find("glo30")->notice ==
          "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved");
    CHECK(c.find("glo30")->notice_when_modified.rfind("produced using Copernicus WorldDEM-30", 0) == 0);
    CHECK(c.find("nope") == nullptr);
    // owner 2026-11-25: Geofabrik is not named in player-facing text; GLO-30 carries the surface-model line (data, not code)
    for (const auto& e : c.entries)
        for (const std::string* tx : {&e.name, &e.notice, &e.licence, &e.licence_statement, &e.credits_screen_note}) CHECK(tx->find("Geofabrik") == std::string::npos);
    CHECK(c.find("osm")->name == "OpenStreetMap");
    CHECK(c.find("glo30")->credits_screen_note.find("surface model") != std::string::npos);
}

TEST_CASE("credits: the loader rejects", "[credits][acquisition]") {
    REQUIRE(load(doc_with(good_entry())).ok());
    const auto without = [&](const char* k) { json e = good_entry(); e.erase(k); return load(doc_with(e)); };
    for (const char* k : {"source_id", "layers", "name", "licence", "licence_url", "notice", "cited_from", "retrieved"}) CHECK_FALSE(without(k).ok());
    json e = good_entry();
    e["licence_url"] = "http://example.org/l";
    CHECK_FALSE(load(doc_with(e)).ok());
    e = good_entry();
    e["retrieved"] = "yesterday";
    CHECK_FALSE(load(doc_with(e)).ok());
    e = good_entry();
    e["notice"] = "";
    CHECK_FALSE(load(doc_with(e)).ok());
    e = good_entry();
    e["bogus"] = 1;
    CHECK_FALSE(load(doc_with(e)).ok());
    e = good_entry();
    e["layers"] = json::array();
    CHECK_FALSE(load(doc_with(e)).ok());
    json dup = doc_with(good_entry());
    dup["entries"].push_back(good_entry());
    CHECK_FALSE(load(dup).ok());
    json fmt = doc_with(good_entry());
    fmt["format"] = "g2m.credits/2";
    CHECK_FALSE(load(fmt).ok());
    CHECK_FALSE(load_credits(as_bytes("not json")).ok());
}

TEST_CASE("credits: a layer and a tile narrow the answer", "[credits][acquisition]") {
    Fixture f;
    f.served("g2m.dem", key_at(1, 1), "a", {"glo30", "mapterhorn"});
    f.served("g2m.dem", key_at(2, 1), "b", {"mapterhorn"});
    f.served("g2m.osm", key_at(1, 1), "c", {"osm"});
    f.served("g2m.zzz", key_at(1, 1), "d", {"mystery"});
    CreditsService svc(*f.store, f.world, shipped());

    const auto ids = [](const std::string& s) {
        std::vector<std::string> v;
        const json doc = json::parse(s);
        for (const auto& o : doc["sources"]) v.push_back(o["source_id"].get<std::string>());
        return v;
    };
    auto all = svc.credits_json({});
    REQUIRE(all.ok());
    CHECK(json::parse(*all)["format"] == "g2m.credits_result/1");
    CHECK(ids(*all) == std::vector<std::string>{"glo30", "mapterhorn", "mystery", "osm"});
    // a source the catalogue does not know is named, flagged, never dropped
    const json all_doc = json::parse(*all);
    for (const auto& o : all_doc["sources"])
        if (o["source_id"] == "mystery") CHECK(o["no_text"] == true);

    auto dem = svc.credits_json({"g2m.dem", std::nullopt});
    REQUIRE(dem.ok());
    CHECK(ids(*dem) == std::vector<std::string>{"glo30", "mapterhorn"});
    CHECK(json::parse(*dem)["layer"] == "g2m.dem");

    auto tile = svc.credits_json({"g2m.dem", key_at(2, 1)});
    REQUIRE(tile.ok());
    CHECK(ids(*tile) == std::vector<std::string>{"mapterhorn"});
    CHECK(json::parse(*tile)["key"] == to_string(key_at(2, 1)));

    auto none = svc.credits_json({"g2m.dem", key_at(9, 9)});
    REQUIRE(none.ok());
    CHECK(ids(*none).empty());

    CHECK_FALSE(svc.credits_json({"", key_at(1, 1)}).ok());   // a key needs a layer
}

TEST_CASE("credits: Mapterhorn lists the per-source attributions", "[credits][acquisition]") {
    Fixture f;
    f.served("g2m.dem", key_at(1, 1), "a", {"mapterhorn"});
    CreditsService svc(*f.store, f.world, shipped());

    // before any attribution.json was fetched: the catalogue is present and empty
    auto none = svc.credits_json({});
    REQUIRE(none.ok());
    auto j0 = json::parse(*none)["sources"][0]["catalogue"];
    CHECK(j0["count"] == 0);
    CHECK_FALSE(j0.contains("sha256"));

    const std::string att =
        R"([{"source":"zz","name":"Z","producer":"P","license":"CC0","website":"https://z","resolution":10,"access_year":2025,"extra":1},)"
        R"({"source":"aa","name":"A","producer":"Q","license":"CC-BY 4.0","website":"https://a","license_pdf":"https://a/l.pdf"}])";
    auto h = f.store->put_origin(std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(att.data()), att.size()), 3);
    REQUIRE(h.ok());
    REQUIRE(f.store->record_fetch("mapterhorn", "https://download.mapterhorn.com/attribution.json", *h, "", 200, 3).ok());
    REQUIRE(f.store->pin_origin(*h).ok());
    REQUIRE(f.store->evict_unpinned(0).ok());   // the pinned blob survives the eviction cap

    auto out = svc.credits_json({});
    REQUIRE(out.ok());
    const auto cat = json::parse(*out)["sources"][0]["catalogue"];
    CHECK(cat["count"] == 2);
    CHECK(cat["sources"][0]["source"] == "aa");   // sorted by source id
    CHECK(cat["sources"][1]["source"] == "zz");
    CHECK(cat["sources"][0]["license_pdf"] == "https://a/l.pdf");
    CHECK_FALSE(cat["sources"][1].contains("extra"));
    CHECK(cat["sha256"].get<std::string>().size() == 64);
}

TEST_CASE("credits: an unsealed world is refused", "[credits][acquisition]") {
    Fixture f;
    auto w = f.store->create_world("v2", "s2", 1);
    REQUIRE(w.ok());
    CreditsService svc(*f.store, w->id, shipped());
    CHECK_FALSE(svc.credits_json({}).ok());
}

TEST_CASE("credits: a tile credit is the short form", "[credits][acquisition]") {
    Fixture f;
    f.served("g2m.dem", key_at(1, 1), "a", {"glo30", "mapterhorn"});
    f.served("g2m.osm", key_at(1, 1), "c", {"osm"});
    const std::string att = R"([{"source":"aa","name":"A","producer":"Q","license":"CC-BY 4.0","website":"https://a"},{"source":"bb","name":"B","producer":"Q","license":"CC0","website":"https://b"}])";
    auto h = f.store->put_origin(std::span<const std::uint8_t>(reinterpret_cast<const std::uint8_t*>(att.data()), att.size()), 3);
    REQUIRE(h.ok());
    REQUIRE(f.store->record_fetch("mapterhorn", "https://download.mapterhorn.com/attribution.json", *h, "", 200, 3).ok());
    REQUIRE(f.store->pin_origin(*h).ok());
    CreditsService svc(*f.store, f.world, shipped());
    const auto cat = shipped();

    // per tile: exactly source_id, name, notice, licence_url - no attribution list, no ODbL statement, no screen note
    auto tile = svc.credits_json({"g2m.dem", key_at(1, 1)});
    REQUIRE(tile.ok());
    const json td = json::parse(*tile);
    REQUIRE(td["sources"].size() == 2);
    for (const auto& o : td["sources"]) {
        CHECK(o.size() == 4);
        const CreditEntry* e = cat.find(o["source_id"].get<std::string>());
        REQUIRE(e != nullptr);
        CHECK(o["name"] == e->name);
        CHECK(o["notice"] == e->notice);
        CHECK(o["licence_url"] == e->licence_url);
    }
    CHECK(td["sources"][1]["notice"] == "© Mapterhorn");
    CHECK(tile->find("attribution.json") == std::string::npos);
    CHECK(tile->find("aa") == std::string::npos);
    auto osm = svc.credits_json({"g2m.osm", key_at(1, 1)});
    REQUIRE(osm.ok());
    CHECK(osm->find("Geofabrik") == std::string::npos);

    // the credits screen (no key): the full list of the pinned catalogue and the GLO-30 note
    auto screen = svc.credits_json({});
    REQUIRE(screen.ok());
    const json sd = json::parse(*screen);
    for (const auto& o : sd["sources"]) {
        if (o["source_id"] == "mapterhorn") CHECK(o["catalogue"]["count"] == 2);
        if (o["source_id"] == "glo30") CHECK(o["credits_screen_note"] == cat.find("glo30")->credits_screen_note);
    }
    auto layer = svc.credits_json({"g2m.dem", std::nullopt});
    REQUIRE(layer.ok());
    CHECK(layer->find("credits_screen_note") != std::string::npos);
}
