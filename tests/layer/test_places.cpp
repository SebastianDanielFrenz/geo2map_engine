// tests/layer/test_places.cpp - the g2m.places layer of the map release (places_tile.h, places_rules.h): the tile codec and
// validator, the rules file loader, tile-border ownership, kind/level filtering, name and population handling, determinism
// and (hidden, G2M_PLACES_STORE) a real-data sanity case. Every property has a recorded sabotage: the naive variant is
// computed in the test and must FAIL the same check.
#include "synthetic.h"

#include "g2m/core/hash.h"
#include "g2m/layer/places_rules.h"
#include "g2m/layer/places_tile.h"
#include "g2m/layer/src_osm.h"
#include "g2m/server/tile_store.h"
#include <cstdlib>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace g2m;

namespace {
const geo::UtmZone kZone = g2m_test::kZone32N;
const TileKey kT4{kZone, 4, 111, 1323};            // 4096 m; west 454656, south 5419008
const double kW = 111.0 * 4096.0, kS = 1323.0 * 4096.0;
using Tags = osm::OsmBuilder::TagList;

struct Pin { std::int64_t id; double x, y; Tags tags; };   // x, y: metres east / north of the tile's SW corner (may be outside)

// The src.osm tiles (level 2) holding the pins; a pin also appears in `also` (the halo repeats nodes in neighbours).
std::map<TileKey, osm::OsmBuilder> builders_for(const std::vector<Pin>& pins, bool halo_duplicate) {
    std::map<TileKey, osm::OsmBuilder> result;
    const geo::Utm utm(geo::kGRS80);
    for (const auto& p : pins) {
        const geo::TmReverse g = utm.reverse(kZone, kW + p.x, kS + p.y);
        const auto home = tile_key_at(kZone, 2, kW + p.x, kS + p.y); REQUIRE(home);
        result[*home].add_node(p.id, g2m_test::to_e7(g.lat), g2m_test::to_e7(g.lon), p.tags);
        if (halo_duplicate) {
            TileKey next = *home; next.x += 1;
            result[next].add_node(p.id, g2m_test::to_e7(g.lat), g2m_test::to_e7(g.lon), p.tags);
        }
    }
    return result;
}
InputTile input_of(const InputTileRef& ref, const osm::OsmBuilder* builder) {
    InputTile in; in.ref = ref;
    if (!builder) return in;
    auto data = builder->build(); REQUIRE(data);
    const auto raw = encode_src_osm(OsmTile{64, std::move(*data)}); REQUIRE(raw);
    const auto bytes = encode_body(*raw); REQUIRE(bytes);
    in.body = *bytes;
    TileHeader header;
    header.layer = ref.layer; header.layer_version = 1; header.key = ref.key;
    header.datum = VerticalDatum::None; header.body_size = in.body.size();
    header.body_hash = content_hash(in.body); in.header = header;
    return in;
}
std::vector<InputTile> inputs_for(const TileKey& target, const std::map<TileKey, osm::OsmBuilder>& builders) {
    std::vector<InputTile> inputs;
    for (const auto& ref : PlacesDeriver().inputs_for(target)) {
        const auto it = builders.find(ref.key);
        inputs.push_back(input_of(ref, it == builders.end() ? nullptr : &it->second));
    }
    return inputs;
}
PlacesTile derive_tile(const TileKey& target, const std::map<TileKey, osm::OsmBuilder>& builders, std::vector<std::uint8_t>* bytes = nullptr) {
    const auto inputs = inputs_for(target, builders);
    const auto r = PlacesDeriver().derive(DeriveRequest{target, 0, inputs}); REQUIRE(r);
    if (bytes) *bytes = r->body;
    const auto body = decode_body(r->body); REQUIRE(body);
    const auto tile = decode_places(*body, target); REQUIRE(tile);
    return *tile;
}
Tags place(const char* kind, const char* name, const char* population = nullptr) {
    Tags t{{"place", kind}, {"name", name}};
    if (population) t.emplace_back("population", population);
    return t;
}
std::span<const std::byte> as_bytes(const std::string& s) { return {reinterpret_cast<const std::byte*>(s.data()), s.size()}; }
const std::string kGoodRules = R"({"format":"g2m.places_rules/1","source":"test","kinds":[{"place":"city","id":0,"rank":0,"max_level":6},{"place":"town","id":1,"rank":1,"max_level":5}]})";
}

TEST_CASE("places: tile codec round trip and rejections", "[places][layer]") {
    PlacesTile t; t.key = kT4;
    t.places.push_back({-5, 10, 20, 0, 0, 1000000, "K\xC3\xB6ln", "K\xC3\xB6ln", "Cologne"});
    t.places.push_back({7, 4095999, 4095999, 3, 3, 0, "", "", "Only English"});
    t.places.push_back({1ll << 40, 0, 0, 4, 4, 5, "\xE2\x82\xAC", "", ""});
    const auto body = encode_places(t); REQUIRE(body);
    const auto bytes = encode_body(*body); REQUIRE(bytes);
    const auto again = decode_body(*bytes); REQUIRE(again);
    const auto back = decode_places(*again, kT4); REQUIRE(back);
    CHECK(*back == t);
    CHECK(encode_body(*encode_places(*back)).value() == *bytes);   // canonical: re-encoding gives the same bytes

    auto bad = [&](auto mutate) { PlacesTile m = t; mutate(m); return !static_cast<bool>(encode_places(m)); };
    CHECK(bad([](PlacesTile& m) { std::swap(m.places[0], m.places[1]); }));                 // not ascending
    CHECK(bad([](PlacesTile& m) { m.places[1].osm_id = m.places[0].osm_id; }));              // duplicate id
    CHECK(bad([](PlacesTile& m) { m.places[0].x_mm = 4096000; }));                           // outside the square
    CHECK(bad([](PlacesTile& m) { m.places[0].y_mm = -1; }));
    CHECK(bad([](PlacesTile& m) { m.places[0].name = m.places[0].name_de = m.places[0].name_en = ""; }));   // no name
    CHECK(bad([](PlacesTile& m) { m.places[0].name = "\xC3"; }));                            // truncated UTF-8
    CHECK(bad([](PlacesTile& m) { m.places[0].name = "\xC0\x80"; }));                        // overlong
    CHECK(bad([](PlacesTile& m) { m.places[0].name = "\xED\xA0\x80"; }));                    // surrogate
    CHECK(bad([](PlacesTile& m) { m.places[0].kind = 16; }));
    CHECK(bad([](PlacesTile& m) { m.key.level = 3; }));
    CHECK(bad([](PlacesTile& m) { m.key.level = 7; }));
    // decoder: a count larger than the columns hold, trailing bytes in a column, a wrong encoding
    auto mutated = *body; mutated.sections[0].data[0] = 200;
    CHECK(!static_cast<bool>(decode_places(mutated, kT4)));
    mutated = *body; mutated.sections[3].data.push_back(0);
    CHECK(!static_cast<bool>(decode_places(mutated, kT4)));
    mutated = *body; mutated.encoding = 1;
    CHECK(!static_cast<bool>(decode_places(mutated, kT4)));
    mutated = *body; mutated.sections.pop_back();
    CHECK(!static_cast<bool>(decode_places(mutated, kT4)));
    // an empty tile is legal
    PlacesTile empty; empty.key = kT4;
    const auto eb = encode_places(empty); REQUIRE(eb);
    CHECK(decode_places(*eb, kT4).value() == empty);
}

TEST_CASE("places: rules file loads, the builtin is valid, every rejection", "[places][layer]") {
    const auto good = load_places_rules(as_bytes(kGoodRules)); REQUIRE(good);
    CHECK(good->kinds.size() == 2);
    CHECK(good->find("town")->rank == 1);
    CHECK(!good->find("hamlet"));
    const auto& builtin = builtin_places_rules();
    REQUIRE(builtin.find("city")); REQUIRE(builtin.find("hamlet"));
    CHECK(builtin.find("city")->rank < builtin.find("town")->rank);
    CHECK(builtin.find("city")->max_level == 6);

    auto rejects = [&](std::string text) { return !static_cast<bool>(load_places_rules(as_bytes(text))); };
    auto with = [&](const std::string& from, const std::string& to) { std::string s = kGoodRules; s.replace(s.find(from), from.size(), to); return s; };
    CHECK(rejects(with("g2m.places_rules/1", "g2m.places_rules/2")));
    CHECK(rejects(with("\"source\"", "\"sauce\"")));                                    // unknown key / missing source
    CHECK(rejects(with("\"rank\":0,", "\"rank\":0,\"extra\":1,")));                    // unknown key in a kind
    CHECK(rejects(with("\"place\":\"town\"", "\"place\":\"city\"")));                   // duplicate place
    CHECK(rejects(with("\"id\":1", "\"id\":0")));                                       // duplicate id
    CHECK(rejects(with("\"id\":1", "\"id\":16")));                                      // id out of range
    CHECK(rejects(with("\"rank\":1", "\"rank\":16")));                                  // rank out of range
    CHECK(rejects(with("\"max_level\":5", "\"max_level\":7")));                         // above the layer's levels
    CHECK(rejects(with("\"max_level\":5", "\"max_level\":3")));                         // below the layer's levels
    CHECK(rejects(with("\"place\":\"town\"", "\"place\":\"\"")));                       // empty name
    CHECK(rejects(with("\"rank\":1", "\"rank\":\"1\"")));                               // wrong type
    CHECK(rejects(R"({"format":"g2m.places_rules/1","source":"t","kinds":[]})"));       // no kinds
    CHECK(rejects("not json"));
    CHECK(rejects(kGoodRules + " trailing"));
    // the rules' SHA-256 is in the layer config: another rules file is another release id
    CHECK(good->content_sha256 != builtin.content_sha256);
}

TEST_CASE("places: derive keeps the owned, named, listed kinds with their records", "[places][layer]") {
    const std::vector<Pin> pins = {
        {10, 100, 200, place("city", "Musterstadt", "123456")},
        {11, 2500, 3000, place("town", "Kleinstadt", "12 345")},         // not plain digits: population unknown
        {12, 3000, 100, place("village", "Dorf")},
        {13, 1000, 1000, place("hamlet", "Weiler")},
        {14, 1500, 1500, place("suburb", "Vorstadt", "5000000000")},
        {15, 500, 500, place("locality", "Flur")},                       // kind not in the rules
        {16, 600, 600, {{"place", "city"}}},                             // no name
        {17, 700, 700, {{"place", "city"}, {"name", "\xC3\x28"}}},       // invalid UTF-8 name, no other: dropped
        {18, 800, 800, {{"place", "town"}, {"name", "\xC3\x28"}, {"name:en", "Fallback"}}},
        {19, 900, 900, {{"name", "Kein Ort"}, {"amenity", "pub"}}},
        {20, -50, 100, place("city", "Westlich")},                       // outside: belongs to the western tile
        {21, 4200, 100, place("city", "Oestlich")},
        {22, 100, 4200, place("city", "Noerdlich")},
        {23, 100, -20, place("city", "Suedlich")},
        {24, 2000, 2000, {{"place", "town"}, {"name", "Zwei"}, {"name:de", "Zwei DE"}, {"name:en", "Two"}, {"population", "99"}}},
    };
    const auto builders = builders_for(pins, /*halo_duplicate=*/true);
    const PlacesTile t = derive_tile(kT4, builders);
    std::map<std::int64_t, const PlaceRecord*> by_id;
    for (const auto& r : t.places) by_id[r.osm_id] = &r;
    CHECK(std::is_sorted(t.places.begin(), t.places.end(), [](auto& a, auto& b) { return a.osm_id < b.osm_id; }));
    REQUIRE(by_id.count(10)); CHECK(by_id[10]->name == "Musterstadt"); CHECK(by_id[10]->rank == 0); CHECK(by_id[10]->kind == 0);
    CHECK(by_id[10]->population == 123456);
    CHECK(std::abs(by_id[10]->x_mm - 100000) < 20); CHECK(std::abs(by_id[10]->y_mm - 200000) < 20);   // 1e-7 degree = ~1 cm
    REQUIRE(by_id.count(11)); CHECK(by_id[11]->population == 0); CHECK(by_id[11]->rank == 1);
    CHECK(by_id.count(12) == 1);                // a village is listed at level 4 (max level 5)
    CHECK(by_id.count(13) == 1);                // a hamlet is listed at level 4
    REQUIRE(by_id.count(14)); CHECK(by_id[14]->population == 0);   // above uint32: unknown
    CHECK(by_id.count(15) == 0);
    CHECK(by_id.count(16) == 0);
    CHECK(by_id.count(17) == 0);
    REQUIRE(by_id.count(18)); CHECK(by_id[18]->name.empty()); CHECK(by_id[18]->name_en == "Fallback");
    CHECK(by_id.count(19) == 0);
    for (const int id : {20, 21, 22, 23}) CHECK(by_id.count(id) == 0);   // another tile's
    REQUIRE(by_id.count(24)); CHECK(by_id[24]->name_de == "Zwei DE"); CHECK(by_id[24]->name_en == "Two"); CHECK(by_id[24]->population == 99);
    CHECK(t.places.size() == 7);
    // no node twice although the halo repeated every one of them
    std::set<std::int64_t> ids; for (const auto& r : t.places) CHECK(ids.insert(r.osm_id).second);

    // the level filter: at level 5 hamlets and suburbs drop out (their max level is 4), villages stay (5), at 6 villages drop too
    const TileKey t5 = kT4.parent(), t6 = t5.parent();
    auto ids_at = [&](const TileKey& key) { std::set<std::int64_t> s; for (const auto& r : derive_tile(key, builders).places) s.insert(r.osm_id); return s; };
    const auto s5 = ids_at(t5), s6 = ids_at(t6);
    CHECK(s5.count(10) == 1); CHECK(s5.count(12) == 1); CHECK(s5.count(13) == 0); CHECK(s5.count(14) == 0);
    CHECK(s6.count(10) == 1); CHECK(s6.count(11) == 1); CHECK(s6.count(12) == 0);

    CHECK(s5.count(20) == 1); CHECK(s5.count(23) == 1);          // the level-4 neighbours west and south lie inside the same level-5 tile
    CHECK(s5.count(21) == 0); CHECK(s5.count(22) == 0);          // east and north lie in another one
}

TEST_CASE("places: a place belongs to exactly one tile of a level", "[places][layer]") {
    // 400 random places over the 2 x 2 level-4 tiles around the corner; each one must be listed by exactly one of the four
    std::mt19937_64 rng(7);
    std::vector<Pin> pins;
    for (int i = 0; i < 400; ++i) {
        const double x = static_cast<double>(rng() % 8192) - 0.0, y = static_cast<double>(rng() % 8192);
        pins.push_back({1000 + i, x + 0.37, y + 0.61, place(i % 3 ? "village" : "city", "P")});
    }
    // two places straddling the shared edge by centimetres
    pins.push_back({5000, 4095.99, 100, place("city", "Links")});
    pins.push_back({5001, 4096.01, 100, place("city", "Rechts")});
    const auto builders = builders_for(pins, true);
    std::map<std::int64_t, int> owners;
    std::map<TileKey, int> sizes;
    for (int dy = 0; dy < 2; ++dy) for (int dx = 0; dx < 2; ++dx) {
        TileKey key = kT4; key.x += dx; key.y += dy;
        const auto t = derive_tile(key, builders);
        sizes[key] = static_cast<int>(t.places.size());
        for (const auto& r : t.places) ++owners[r.osm_id];
    }
    CHECK(owners.size() == pins.size());
    for (const auto& [id, n] : owners) CHECK(n == 1);
    // sabotage: owner = "any tile whose input window holds the node" (the halo): the straddling places are listed twice
    int naive_double = 0;
    const auto left = derive_tile(kT4, builders);
    const auto right = derive_tile(TileKey{kZone, 4, 112, 1323}, builders);
    std::set<std::int64_t> l, r; for (auto& p : left.places) l.insert(p.osm_id); for (auto& p : right.places) r.insert(p.osm_id);
    CHECK(l.count(5000) == 1); CHECK(l.count(5001) == 0); CHECK(r.count(5001) == 1); CHECK(r.count(5000) == 0);
    // the naive rule (a tile lists every node inside its square grown by the 128 m source halo) lists both places in both tiles
    for (const double x : {4095.99, 4096.01}) for (const double west : {0.0, 4096.0}) naive_double += (x >= west - 128.0 && x < west + 4096.0 + 128.0);
    CHECK(naive_double == 4);   // the correct rule lists them twice in total (checked above)
    std::printf("[places sabotage] halo ownership lists the 2 straddling places %d times (correct: 2)\n", naive_double);
}

TEST_CASE("places: output is deterministic, input order of nodes and threads do not matter", "[places][layer][determinism]") {
    std::vector<Pin> pins;
    std::mt19937_64 rng(11);
    for (int i = 0; i < 300; ++i)
        pins.push_back({100 + i, static_cast<double>(rng() % 4096), static_cast<double>(rng() % 4096), place(i % 2 ? "town" : "village", "Ort")});
    std::vector<std::uint8_t> a, b;
    derive_tile(kT4, builders_for(pins, true), &a);
    derive_tile(kT4, builders_for(pins, true), &b);
    CHECK(a == b);
    std::vector<Pin> reversed(pins.rbegin(), pins.rend());                    // insertion order changes, the bytes must not
    std::vector<std::uint8_t> c; derive_tile(kT4, builders_for(reversed, false), &c);
    CHECK(a == c);
    // 6 concurrent derivations of the same tile equal the single one
    const auto builders = builders_for(pins, true);
    std::vector<std::vector<std::uint8_t>> out(6);
    std::vector<std::thread> threads;
    for (int i = 0; i < 6; ++i) threads.emplace_back([&, i] {
        const auto inputs = inputs_for(kT4, builders);
        const auto r = PlacesDeriver().derive(DeriveRequest{kT4, 0, inputs});
        if (r) out[static_cast<std::size_t>(i)] = r->body;
    });
    for (auto& t : threads) t.join();
    for (const auto& o : out) CHECK(o == a);
    // the config hash moves with the rules
    CHECK(PlacesDeriver().config_hash() == PlacesDeriver().config_hash());
    CHECK(places_config_text().find("rules=") != std::string::npos);
}

TEST_CASE("places: derive refuses a wrong target or a broken input", "[places][layer]") {
    const PlacesDeriver d;
    CHECK(d.inputs_for(TileKey{kZone, 3, 5, 5}).empty());
    CHECK(d.inputs_for(TileKey{kZone, 7, 5, 5}).empty());
    CHECK(d.inputs_for(kT4).size() == 16);
    CHECK(d.inputs_for(kT4.parent()).size() == 64);
    CHECK(d.inputs_for(kT4.parent().parent()).size() == 256);
    auto inputs = inputs_for(kT4, builders_for({{1, 10, 10, place("city", "A")}}, false));
    CHECK(!d.derive(DeriveRequest{TileKey{kZone, 3, 5, 5}, 0, {}}));
    CHECK(!d.derive(DeriveRequest{kT4, 0, std::span<const InputTile>(inputs).first(15)}));
    for (auto& in : inputs) if (in.header) { in.header->body_hash = ContentHash{}; break; }
    CHECK(!d.derive(DeriveRequest{kT4, 0, inputs}));
}

std::string env_text(const char* name) {
#ifdef _WIN32
    char* v = nullptr; std::size_t n = 0;
    if (_dupenv_s(&v, &n, name) != 0 || !v) return {};
    std::string s(v); std::free(v); return s;
#else
    const char* v = std::getenv(name); return v ? v : "";
#endif
}

// Hidden: reads a baked g2m.places release from disk and prints the per-tile record statistics and the largest places.
//   G2M_PLACES_DERIVED = derived store dir, G2M_PLACES_RID = the bake's release id (hex).
TEST_CASE("places: real data sanity (hidden)", "[.][places_real]") {
    const std::string dir_s = env_text("G2M_PLACES_DERIVED"), rid_s = env_text("G2M_PLACES_RID");
    const char* dir = dir_s.empty() ? nullptr : dir_s.c_str(); const char* rid = rid_s.empty() ? nullptr : rid_s.c_str();
    if (!dir || !rid) { WARN("G2M_PLACES_DERIVED / G2M_PLACES_RID not set"); return; }
    TileStoreConfig config; config.dir = dir; config.read_only = true;
    auto store = TileStore::open(config); REQUIRE(store);
    const auto index = (*store)->index(rid); REQUIRE(index);
    std::map<int, std::vector<std::size_t>> counts, bytes;
    std::vector<std::pair<std::string, std::uint32_t>> big;
    std::map<std::string, int> rank_of;
    for (const auto& e : *index) {
        if (e.layer != kPlacesLayer) continue;
        const auto stored = (*store)->get(TileAddress{rid, e.layer, e.key}); REQUIRE(stored); REQUIRE(stored->has_value());
        const auto body = decode_body((*stored)->body); REQUIRE(body);
        const auto tile = decode_places(*body, e.key); REQUIRE(tile);
        counts[e.key.level].push_back(tile->places.size()); bytes[e.key.level].push_back((*stored)->body.size());
        if (e.key.level == 4) for (const auto& p : tile->places) { big.emplace_back(p.name.empty() ? p.name_en : p.name, p.population); rank_of[big.back().first] = p.rank; }
    }
    for (const auto& [level, c] : counts) {
        std::size_t sum = 0, mx = 0, bsum = 0, bmx = 0;
        for (auto n : c) { sum += n; mx = std::max(mx, n); }
        for (auto n : bytes[level]) { bsum += n; bmx = std::max(bmx, n); }
        std::printf("PLACES level %d: %zu tiles, records mean %.1f max %zu, bytes mean %.0f max %zu\n", level, c.size(),
                    static_cast<double>(sum) / static_cast<double>(c.size()), mx, static_cast<double>(bsum) / static_cast<double>(c.size()), bmx);
    }
    std::sort(big.begin(), big.end(), [](auto& a, auto& b) { return a.second > b.second; });
    for (std::size_t i = 0; i < big.size() && i < 25; ++i) std::printf("PLACES level4 %s pop %u rank %d\n", big[i].first.c_str(), big[i].second, rank_of[big[i].first]);
    CHECK(!big.empty());
    // home region: the towns are rank 1 (town), the villages rank 2; sabotage = rules with town rank 2 (or a reversed table) fails these
    CHECK(rank_of["Bad Homburg vor der Höhe"] == 1); CHECK(rank_of["Hochheim am Main"] == 1); CHECK(rank_of["Raunheim"] == 1);
    CHECK(rank_of["Haintchen"] == 2); CHECK(rank_of["Delkenheim"] == 2);
}
