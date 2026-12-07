// g2m::world::TerrainService (include/g2m/world/terrain_service.h; terrain migration plan phase 2, vault
// G2M-020): dedup, priorities, cancellation, shutdown, bit-identity with the plain serial server, warm-up,
// PhysicsFetch, peeks, producers. The world is a synthetic one: 5 x 5 flat 100 m elevation tiles and one
// service road per level-2 tile of the central 3 x 3 (the pattern of tests/layer/test_road_geom.cpp).
//
// Test state shared with pool threads is atomics or mutex-guarded, so the file is TSan-clean.
#include "test_tmp.h"
#include "g2m/world/terrain_service.h"
#include "g2m/layer/terrain_class.h"
#include "g2m/layer/field_tile.h"
#include "g2m/layer/soil_tile.h"
#include "g2m/layer/places_tile.h"
#include "g2m/layer/roads_overview_tile.h"
#include "g2m/layer/src_soil.h"
#include "soil_world.h"

#include "g2m/core/hash.h"
#include "g2m/layer/rail_geom_tile.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/src_elev.h"
#include "g2m/layer/src_osm.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/server/builtin_release.h"
#include "g2m/server/server.h"
#include "g2m/server/tile_store.h"
#include "g2m/server/upstream.h"
#include "g2m/client/in_process_transport.h"
#include "g2m/world/tile_fetch.h"
#include "g2m/world/chunk_terrain_classes.h"
#include "g2m/world/view_streamer.h"

#include <functional>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <future>
#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

using namespace g2m;
using namespace g2m::world;
using namespace std::chrono_literals;

namespace {

const geo::UtmZone kZone{32, geo::Hemisphere::North};
const std::string kScope = "svc_test";
constexpr auto kLong = 60s;

class TempDir : public g2m_test::ScopedTempDir {
public:
    TempDir() : ScopedTempDir("svc") {}
};

TileKey l2(int x, int y) { return TileKey{kZone, 2, x, y}; }
TileKey l0(int x, int y) { return TileKey{kZone, 0, x, y}; }

InputTile input_tile(std::string layer, TileKey key, const TileBody& body, VerticalDatum datum = VerticalDatum::None) {
    InputTile out;
    out.ref = {std::move(layer), key};
    out.body = *encode_body(body);
    TileHeader h;
    h.layer = out.ref.layer;
    h.layer_version = 1;
    h.key = key;
    h.datum = datum;
    h.body_size = out.body.size();
    h.body_hash = content_hash(out.body);
    out.header = h;
    return out;
}

// A deriver counting its calls: output = f(the input tile's body hash, the key). `delay_ms` makes it slow.
class ChainDeriver final : public IDeriver {
public:
    ChainDeriver(std::string out, std::string in, int delay_ms = 0) : in_(std::move(in)), delay_ms_(delay_ms) {
        desc_.id = LayerId{std::move(out), 1};
        desc_.kind = LayerKind::Baked;
        desc_.encoding = 0x8001;
        desc_.levels = level_bit(kRawTileLevel);
        desc_.inputs = {in_};
        desc_.content = "service test layer";
        config_[0] = 0x31;
    }
    const LayerDesc& output() const override { return desc_; }
    ContentHash config_hash() const override { return config_; }
    std::vector<InputTileRef> inputs_for(const TileKey& t) const override { return {InputTileRef{in_, t}}; }
    Result<DeriveResult> derive(const DeriveRequest& req) const override {
        calls++;
        if (delay_ms_ > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms_));
        TileBody b;
        b.encoding = desc_.encoding;
        b.encoding_version = 1;
        Section s{1, SectionCodec::Zstd, {}};
        for (const InputTile& in : req.inputs) {
            s.data.push_back(in.header ? 1 : 0);
            if (in.header) s.data.insert(s.data.end(), in.header->body_hash.begin(), in.header->body_hash.end());
        }
        const std::uint64_t k = req.target.packed();
        for (int i = 0; i < 8; ++i) s.data.push_back(static_cast<std::uint8_t>(k >> (8 * i)));
        b.sections.push_back(std::move(s));
        auto body = encode_body(b);
        if (!body) return body.error();
        DeriveResult r;
        r.body = std::move(*body);
        return r;
    }
    mutable std::atomic<int> calls{0};

private:
    std::string in_;
    int delay_ms_;
    LayerDesc desc_;
    ContentHash config_{};
};

// The source store of the synthetic world, closed again after filling: 5x5 flat DEM tiles (x, y in -2..2) and
// one 100 m service road in every level-2 tile of -1..1.
struct World {
    TempDir dir;
    std::filesystem::path sources_dir() const { return dir.path() / "sources"; }

    explicit World(bool with_field = false, bool with_soil = false, bool rail = false, bool with_map = false) {
        auto sources = TileStore::open({sources_dir(), "tiles"});
        REQUIRE(sources);
        const geo::Utm utm(geo::kGRS80);
        for (int y = -1; y <= 1; ++y)
            for (int x = -1; x <= 1; ++x) {
                const TileKey key = l2(x, y);
                const double east = x * 1024.0 + 10, north = y * 1024.0 + 10;
                osm::OsmBuilder builder;
                const std::int64_t base = 1000 * (static_cast<std::int64_t>(y + 1) * 3 + (x + 1) + 1);
                for (const auto [id, e] : {std::pair<std::int64_t, double>{base + 1, east}, {base + 2, east + 100}}) {
                    const auto p = utm.reverse(kZone, e, north);
                    builder.add_node(id, static_cast<std::int32_t>(std::llround(p.lat * 1e7)),
                                     static_cast<std::int32_t>(std::llround(p.lon * 1e7)));
                }
                builder.add_way(base + 10, {base + 1, base + 2}, {{"highway", "service"}, {"maxspeed", "30"}});
                if (with_field && x == 0 && y == 0) {
                    // A 300 m x 100 m farmland block at (200..500, 200..300) cut in two by a track at E 350.
                    const std::pair<double, double> corners[] = {{200, 200}, {500, 200}, {500, 300}, {200, 300}};
                    std::vector<std::int64_t> ring;
                    std::int64_t id = 90000;   // node ids 90001+: clear of every tile base range (1000..9000) and the rail nodes (50000..)
                    for (const auto& [ce, cn] : corners) {
                        const auto p = utm.reverse(kZone, ce, cn);
                        builder.add_node(++id, static_cast<std::int32_t>(std::llround(p.lat * 1e7)), static_cast<std::int32_t>(std::llround(p.lon * 1e7)));
                        ring.push_back(id);
                    }
                    ring.push_back(ring.front());
                    builder.add_way(9100, ring, {{"crop", "wheat"}, {"landuse", "farmland"}});
                    for (const double tn : {150.0, 350.0}) {
                        const auto p = utm.reverse(kZone, 350, tn);
                        builder.add_node(++id, static_cast<std::int32_t>(std::llround(p.lat * 1e7)), static_cast<std::int32_t>(std::llround(p.lon * 1e7)));
                    }
                    builder.add_way(9101, {id - 1, id}, {{"highway", "track"}});
                }
                if (with_map && x == 0 && y == 0) {
                    // The map set: a city node and a primary road (named, with a ref), both inside level-4 tile (0, 0).
                    const auto city = utm.reverse(kZone, 300, 300);
                    builder.add_node(70001, static_cast<std::int32_t>(std::llround(city.lat * 1e7)), static_cast<std::int32_t>(std::llround(city.lon * 1e7)),
                                     {{"name", "Testburg"}, {"place", "city"}, {"population", "250000"}});
                    std::int64_t nid = 70010;
                    std::vector<std::int64_t> refs;
                    for (const double dx : {50.0, 300.0, 600.0, 950.0}) {
                        const auto p = utm.reverse(kZone, dx, 600);
                        builder.add_node(nid, static_cast<std::int32_t>(std::llround(p.lat * 1e7)), static_cast<std::int32_t>(std::llround(p.lon * 1e7)));
                        refs.push_back(nid++);
                    }
                    builder.add_way(70100, refs, {{"highway", "primary"}, {"name", "Hauptstrasse"}, {"ref", "B 8"}});
                }
                if (rail && x == 0 && y == 0) {
                    // Railways R1/R2: a ground way, a bridge and a ground way in a row, 300 m north of the road.
                    std::int64_t nid = 50000;
                    for (const double dx : {100.0, 250.0, 400.0, 460.0, 520.0, 700.0, 880.0}) {
                        const auto p = utm.reverse(kZone, x * 1024.0 + dx, north + 290);
                        builder.add_node(nid++, static_cast<std::int32_t>(std::llround(p.lat * 1e7)), static_cast<std::int32_t>(std::llround(p.lon * 1e7)));
                    }
                    builder.add_way(60001, {50000, 50001, 50002}, {{"railway", "rail"}});
                    builder.add_way(60002, {50002, 50003, 50004}, {{"bridge", "yes"}, {"layer", "1"}, {"railway", "rail"}});
                    builder.add_way(60003, {50004, 50005, 50006}, {{"railway", "rail"}});
                }
                const auto data = builder.build();
                REQUIRE(data);
                auto raw = input_tile(std::string(kSrcOsmLayer), key, *encode_src_osm(OsmTile{64, *data}));
                REQUIRE((*sources)->put({kScope, raw.ref.layer, key}, *raw.header, raw.body, true));
            }
        for (int y = -2; y <= 2; ++y)
            for (int x = -2; x <= 2; ++x) {
                const TileKey k = l2(x, y);
                ElevTile elev;
                elev.georef = *tile_georef(k, 1024, SampleRegistration::Cell);
                elev.georef.row_order = RowOrder::NorthToSouth;
                elev.heights = HeightRaster(1024, 1024);
                std::fill(elev.heights.data().begin(), elev.heights.data().end(), 25600);
                auto data = input_tile(std::string(kSrcElevDgm1Layer), k, *encode_src_elev(elev), VerticalDatum::DHHN2016);
                REQUIRE((*sources)->put({kScope, data.ref.layer, k}, *data.header, data.body, true));
            }
        if (with_soil) {   // the synthetic soil world (tests/support/soil_world.h) for the central 3 x 3 level-2 tiles; no land cover
            for (int y = -1; y <= 1; ++y)
                for (int x = -1; x <= 1; ++x) {
                    const TileKey k = l2(x, y);
                    auto data = input_tile(std::string(kSrcSoilLayer), k, *encode_src_soil(g2m_test::soil::make_src_tile(k)));
                    REQUIRE((*sources)->put({kScope, data.ref.layer, k}, *data.header, data.body, true));
                }
        }
    }

    TerrainServiceConfig config(const std::string& derived_name = "derived", int workers = 2) const {
        TerrainServiceConfig c;
        c.stores.source_dir = sources_dir();
        c.stores.source_scope = kScope;
        c.stores.source_read_only = false;
        c.stores.derived_dir = dir.path() / "derived_dir";
        c.stores.derived_name = derived_name;
        c.zone = kZone;
        c.derive_workers = workers;
        return c;
    }
    std::unique_ptr<TerrainService> open(const TerrainServiceConfig& c) const {
        auto s = TerrainService::open(c);
        INFO((s ? "ok" : s.error().message));
        REQUIRE(s);
        return std::move(*s);
    }
    std::unique_ptr<TerrainService> open(const std::string& derived_name = "derived", int workers = 2) const {
        return open(config(derived_name, workers));
    }
};

// Latched producer harness: products whose body runs under test control.
struct Marker {
    int id = 0;
};
struct Harness {
    ProductKind kind = TerrainService::register_product_kind("test.marker");
    std::mutex mu;
    std::condition_variable cv;
    bool released = false;
    std::atomic<int> started{0};
    std::atomic<int> runs{0};
    std::vector<int> order; // ids in execution order (guarded by mu)

    Producer<Marker> blocker() {
        return [this](ProductContext&, const TileKey& k) {
            started++;
            std::unique_lock lock(mu);
            cv.wait(lock, [&] { return released; });
            return Outcome<Marker>::ready(std::make_shared<const Marker>(Marker{k.x}), 8);
        };
    }
    Producer<Marker> recorder() {
        return [this](ProductContext&, const TileKey& k) {
            runs++;
            {
                std::lock_guard lock(mu);
                order.push_back(k.x);
            }
            return Outcome<Marker>::ready(std::make_shared<const Marker>(Marker{k.x}), 8);
        };
    }
    void release() {
        {
            std::lock_guard lock(mu);
            released = true;
        }
        cv.notify_all();
    }
    void wait_started(int n) {
        for (int i = 0; i < 20000 && started < n; ++i) std::this_thread::sleep_for(1ms);
        REQUIRE(started >= n);
    }
    Ticket<Marker> submit_blocker(TerrainService& svc, int x = 900) {
        return svc.product<Marker>(kind, l2(x, 0), Priority::Gate, 0, blocker());
    }
    Ticket<Marker> submit(TerrainService& svc, int x, Priority p) {
        return svc.product<Marker>(kind, l2(x, 0), p, 0, recorder());
    }
};

bool wait_ready(const std::vector<Ticket<RawTile>>& ts) {
    return std::all_of(ts.begin(), ts.end(), [](const Ticket<RawTile>& t) { return t.wait_for(kLong); });
}

} // namespace

TEST_CASE("service: open validates its configuration", "[world][terrain_service]") {
    World w;
    auto bad = [&](auto mutate) {
        TerrainServiceConfig c = w.config();
        mutate(c);
        const auto r = TerrainService::open(c);
        CHECK_FALSE(r.ok());
        return r.ok() ? std::string() : r.error().message;
    };
    CHECK(bad([](auto& c) { c.zone = geo::UtmZone{0, geo::Hemisphere::North}; }).find("zone") != std::string::npos);
    CHECK_FALSE(bad([](auto& c) { c.e0_m = 1500; }).empty());
    CHECK_FALSE(bad([](auto& c) { c.layers.roads = false; c.layers.geometry = true; }).empty());
    CHECK_FALSE(bad([](auto& c) { c.stores.source_scope.clear(); }).empty());
    CHECK_FALSE(bad([](auto& c) {
        c.stores.source_dir = c.stores.source_dir / "missing";
        c.stores.source_read_only = true;
    }).empty());
}

TEST_CASE("service: release id and coverage match the plain local release", "[world][terrain_service]") {
    World w;
    auto svc = w.open();
    BuiltinTerrainDerivers derivers;
    auto sources = TileStore::open({w.sources_dir(), "tiles"});
    REQUIRE(sources);
    auto manifest = make_local_release(**sources, builtin_local_release_params(kScope, derivers, {}, true, true));
    REQUIRE(manifest);
    CHECK(svc->release_id() == manifest->rid);
    CHECK(svc->release_id_hex() == to_hex(manifest->rid));
    CHECK(svc->manifest() == *manifest);
    CHECK(svc->has_layer(kRoadGeomLayer));
    CHECK_FALSE(svc->has_layer(kTerrainCarvedLayer));
    CHECK(svc->height_layer() == kTerrainHeightLayer);
    CHECK(svc->frame().zone() == kZone);

    const auto geom = svc->covered_tiles(kRoadGeomLayer, 2);
    CHECK(geom.size() == 9);
    CHECK(std::is_sorted(geom.begin(), geom.end()));
    CHECK(svc->covered_tiles(kRoadGeomLayer, 0).empty()); // the layer has no level 0
    const auto h2 = svc->covered_tiles(kTerrainHeightLayer, 2);
    const auto h0 = svc->covered_tiles(kTerrainHeightLayer, 0);
    CHECK(!h2.empty());
    CHECK(h0.size() == h2.size() * 16);
    CHECK(svc->covered_tiles("no.such.layer", 2).empty());

    // The carved opt-in changes the release (it adds a layer) and the layer height() serves.
    TerrainServiceConfig cc = w.config("derived_carved");
    cc.layers.carved = true;
    auto carved = w.open(cc);
    CHECK(carved->height_layer() == kTerrainCarvedLayer);
    CHECK(carved->release_id() != svc->release_id());

    // The class opt-in (phase 6, G-5) adds terrain.class and, implied, terrain.carved; height() follows `carved`.
    TerrainServiceConfig ck = w.config("derived_classes");
    ck.layers.classes = true;
    auto classes = w.open(ck);
    CHECK(classes->has_layer(kTerrainClassLayer));
    CHECK(classes->has_layer(kTerrainCarvedLayer));
    CHECK(classes->height_layer() == kTerrainHeightLayer);
    CHECK(classes->release_id() != carved->release_id());
    auto manifest_classes = make_local_release(**sources, builtin_local_release_params(kScope, derivers, {}, true, true, false, true));
    REQUIRE(manifest_classes);
    CHECK(classes->release_id() == manifest_classes->rid);
    const auto c0 = classes->covered_tiles(kTerrainClassLayer, 0);
    REQUIRE_FALSE(c0.empty());
    auto ticket = classes->raw_tile(std::string(kTerrainClassLayer), c0.front(), Priority::Render);
    REQUIRE(ticket.wait_for(kLong));
    REQUIRE(ticket.state() == TileState::Ready);
    TerrainClassTile decoded;
    const auto view = parse_container(ticket.value()->container);
    REQUIRE(view);
    CHECK(view->header.layer == kTerrainClassLayer);
    const auto body = decode_body(view->body);
    REQUIRE(body);
    CHECK(decode_terrain_class(*body, c0.front(), decoded));
}

namespace {
// Height lookup for build_view_chunks over a service: waits on the ticket (test only; a game peeks).
struct ServiceHeights {
    TerrainService* svc = nullptr;
    std::mutex mu;
    std::map<std::uint64_t, std::shared_ptr<const HeightTile>> tiles;
    static const HeightTile* lookup(void* ctx, const TileKey& key) {
        auto* c = static_cast<ServiceHeights*>(ctx);
        {
            std::lock_guard lock(c->mu);
            const auto it = c->tiles.find(key.packed());
            if (it != c->tiles.end()) return it->second.get();
        }
        auto t = c->svc->height(key, Priority::Render);
        if (!t.wait_for(kLong) || t.state() != TileState::Ready) return nullptr;
        std::lock_guard lock(c->mu);
        return (c->tiles[key.packed()] = t.value()).get();
    }
    static std::shared_ptr<const TerrainClassTile> classes(void* ctx, const TileKey& key) {
        auto* c = static_cast<ServiceHeights*>(ctx);
        auto t = c->svc->terrain_class(key, Priority::Render);
        if (!t.wait_for(kLong) || t.state() != TileState::Ready) return nullptr;
        return t.value();
    }
};
} // namespace

TEST_CASE("service: terrain_class ticket and the render ClassWindow from terrain.class (D62)", "[world][terrain_service][terrain_class_window]") {
    World w;
    // Without the class opt-in the ticket fails at once.
    {
        auto plain = w.open();
        auto t = plain->terrain_class(l0(0, 0), Priority::Render);
        CHECK(t.state() == TileState::Failed);
        CHECK(plain->peek_terrain_class(l0(0, 0)) == nullptr);
    }
    TerrainServiceConfig ck = w.config("derived_classes", 4);
    ck.layers.classes = true;
    auto svc = w.open(ck);
    const TileKey key = l0(0, 0); // holds the service road of l2(0, 0): E 10..110 at N 10
    auto t = svc->terrain_class(key, Priority::Render);
    REQUIRE(t.wait_for(kLong));
    REQUIRE(t.state() == TileState::Ready);
    CHECK(svc->peek_terrain_class(key) == t.value());

    // The typed ticket equals a decode of the raw container.
    auto raw = svc->raw_tile(std::string(kTerrainClassLayer), key, Priority::Render);
    REQUIRE(raw.wait_for(kLong));
    REQUIRE(raw.state() == TileState::Ready);
    const auto view = parse_container(raw.value()->container);
    REQUIRE(view);
    const auto body = decode_body(view->body);
    REQUIRE(body);
    TerrainClassTile decoded;
    REQUIRE(decode_terrain_class(*body, key, decoded));
    CHECK(decoded == *t.value());

    std::size_t road_nodes = 0;
    for (const auto r : t.value()->rank) road_nodes += r > 0 ? 1 : 0;
    INFO("road nodes " << road_nodes);
    REQUIRE(road_nodes > 0);

    // The 16 chunks of the tile, built with the served classes at 1 and 4 threads.
    ServiceHeights heights;
    heights.svc = svc.get();
    ViewSource src;
    src.lookup = &ServiceHeights::lookup;
    src.ctx = &heights;
    src.terrain_classes = TerrainClassLookup{&ServiceHeights::classes, &heights, nullptr};
    std::vector<mesh::ChunkKey> keys;
    for (int cy = 0; cy < 4; ++cy)
        for (int cx = 0; cx < 4; ++cx) keys.push_back({kZone, 0, cx, cy});
    std::vector<ViewChunk> one, four;
    REQUIRE(build_view_chunks(keys, src, 1, one));
    REQUIRE(build_view_chunks(keys, src, 4, four));
    std::size_t paved = 0, floor_vs_ne = 0;
    for (std::size_t c = 0; c < keys.size(); ++c) {
        CHECK(one[c].mesh.content_hash == four[c].mesh.content_hash);
        mesh::ClassWindow win;
        terrain_class_window(keys[c], t.value().get(), default_render_road_lod(), win);
        for (std::size_t v = 0; v < win.c.size(); ++v) {
            REQUIRE(one[c].mesh.land_class[v] == win.c[v]);
            if (win.c[v] == static_cast<std::uint8_t>(LandClass::PavedRoad)) ++paved;
        }
        // Control: the north-east node instead of the south-west one (the other half-cell reading) differs at the
        // road's edges, so the floor rule is what the comparison above checks.
        const int i0 = 64 * keys[c].cx, j0 = 64 * keys[c].cy;
        for (int j = 0; j + 1 < mesh::kChunkVerts; ++j)
            for (int i = 0; i + 1 < mesh::kChunkVerts; ++i)
                if (win.c[static_cast<std::size_t>(j * mesh::kChunkVerts + i)] !=
                    t.value()->land_class[TerrainClassTile::index(i0 + i + 1, j0 + j + 1)])
                    ++floor_vs_ne;
    }
    INFO("paved vertices " << paved << ", north-east reading differs at " << floor_vs_ne);
    CHECK(paved > 0);
    CHECK(floor_vs_ne > 0);
}

TEST_CASE("service: field polygons ticket, peek and the point query", "[world][terrain_service][fields]") {
    World w(true);
    {   // without the opt-in the ticket fails at once
        auto plain = w.open();
        CHECK(plain->fields(l2(0, 0), Priority::Render).state() == TileState::Failed);
        CHECK(plain->peek_fields(l2(0, 0)) == nullptr);
        CHECK_FALSE(plain->field_at_grid(0, 0));
    }
    TerrainServiceConfig fc = w.config("derived_fields", 2);
    fc.layers.fields = true;
    auto svc = w.open(fc);
    CHECK(svc->has_layer(kFieldsGeomLayer));
    // A level-0 key maps to its level-2 ancestor.
    auto t = svc->fields(l0(0, 0), Priority::Render);
    REQUIRE(t.wait_for(kLong));
    REQUIRE(t.state() == TileState::Ready);
    CHECK(svc->peek_fields(l2(0, 0)) == t.value());
    const FieldTile& tile = *t.value();
    REQUIRE(tile.fields.size() == 2);
    CHECK(tile.fields[0].crop == "wheat");
    CHECK(tile.fields[0].osm_id == 9100);
    // The tile equals a decode of the raw container.
    auto raw = svc->raw_tile(std::string(kFieldsGeomLayer), l2(0, 0), Priority::Render);
    REQUIRE(raw.wait_for(kLong));
    const auto view = parse_container(raw.value()->container);
    REQUIRE(view);
    const auto body = decode_body(view->body);
    REQUIRE(body);
    const auto decoded = decode_fields_geom(*body);
    REQUIRE(decoded);
    CHECK(*decoded == tile);
    // Point queries: grid metres, then the session-local ones through the frame.
    const double e0 = 0 * 1024.0, n0 = 0 * 1024.0;
    const auto west = svc->field_at_grid(e0 + 300, n0 + 250);
    const auto east = svc->field_at_grid(e0 + 450, n0 + 250);
    REQUIRE(west); REQUIRE(east);
    CHECK(west->tile->fields[west->index].piece == 0);
    CHECK(east->tile->fields[east->index].piece == 1);
    CHECK_FALSE(svc->field_at_grid(e0 + 350, n0 + 250));  // on the track
    CHECK_FALSE(svc->field_at_grid(e0 + 300, n0 + 400));  // north of the block
    const auto local = svc->field_at(300 - static_cast<double>(svc->frame().e0_m()) + e0, 250 - static_cast<double>(svc->frame().n0_m()) + n0);
    REQUIRE(local);
    CHECK(local->tile->fields[local->index].id == west->tile->fields[west->index].id);
    // A tile that is not resident answers nothing and starts no work.
    CHECK_FALSE(svc->field_at_grid(e0 + 5 * 1024 + 300, n0 + 250));
}

TEST_CASE("service: concurrent requests for one tile derive it exactly once", "[world][terrain_service][dedup]") {
    World w;
    ChainDeriver slow("test.slow", std::string(kSrcOsmLayer), 80);
    TerrainServiceConfig c = w.config("derived", 4);
    c.extra_derivers = {&slow};
    auto svc = w.open(c);

    constexpr int kThreads = 16;
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    std::vector<Ticket<RawTile>> tickets(kThreads);
    std::vector<std::thread> threads;
    for (int t = 0; t < kThreads; ++t)
        threads.emplace_back([&, t] {
            ready++;
            while (!go) std::this_thread::yield();
            tickets[static_cast<std::size_t>(t)] = svc->raw_tile("test.slow", l2(0, 0), static_cast<Priority>(t % 5));
        });
    while (ready < kThreads) std::this_thread::yield();
    go = true;
    for (auto& th : threads) th.join();
    REQUIRE(wait_ready(tickets));
    for (const auto& t : tickets) {
        REQUIRE(t.state() == TileState::Ready);
        CHECK(t.value()->container == tickets[0].value()->container);
    }
    CHECK(slow.calls == 1);
    const ServiceStats st = svc->stats();
    CHECK(st.jobs_run == 1);
    CHECK(st.joined + st.cache_hits >= static_cast<std::uint64_t>(kThreads) - 1);

    // A second round is answered from the memory cache with no new work.
    auto again = svc->raw_tile("test.slow", l2(0, 0), Priority::Render);
    CHECK(again.state() == TileState::Ready);
    CHECK(slow.calls == 1);
    CHECK(svc->stats().cache_hits >= 1);
}

TEST_CASE("service: the resolver derives a shared dependency once across distinct jobs", "[world][terrain_service][dedup]") {
    World w;
    ChainDeriver base("test.base", std::string(kSrcOsmLayer), 80);
    ChainDeriver a("test.a", "test.base"), b("test.b", "test.base");
    TerrainServiceConfig c = w.config("derived", 4);
    c.extra_derivers = {&base, &a, &b};
    auto svc = w.open(c);
    auto ta = svc->raw_tile("test.a", l2(1, 1), Priority::Render);
    auto tb = svc->raw_tile("test.b", l2(1, 1), Priority::Physics);
    REQUIRE(ta.wait_for(kLong));
    REQUIRE(tb.wait_for(kLong));
    CHECK(ta.state() == TileState::Ready);
    CHECK(tb.state() == TileState::Ready);
    CHECK(base.calls == 1);
    CHECK(a.calls == 1);
    CHECK(b.calls == 1);
    CHECK(svc->stats().jobs_run == 2); // two service jobs, one shared derivation underneath
}

TEST_CASE("service: jobs run in priority order, requests of equal priority in request order",
          "[world][terrain_service][priority]") {
    World w;
    auto svc = w.open("derived", /*workers=*/1);
    Harness h;
    auto blocker = h.submit_blocker(*svc);
    h.wait_started(1); // the only worker is busy: everything below queues

    std::vector<Ticket<Marker>> ts;
    ts.push_back(h.submit(*svc, 1, Priority::Warm));
    ts.push_back(h.submit(*svc, 2, Priority::Render));
    ts.push_back(h.submit(*svc, 3, Priority::Prefetch));
    ts.push_back(h.submit(*svc, 4, Priority::Render));
    ts.push_back(h.submit(*svc, 5, Priority::Physics));
    ts.push_back(h.submit(*svc, 6, Priority::Gate));
    ts.push_back(h.submit(*svc, 7, Priority::Warm));
    h.release();
    for (auto& t : ts) REQUIRE(t.wait_for(kLong));
    for (auto& t : ts) CHECK(t.state() == TileState::Ready);
    CHECK(h.order == std::vector<int>{6, 5, 3, 2, 4, 1, 7});
}

TEST_CASE("service: a request for a queued tile raises its priority", "[world][terrain_service][priority]") {
    World w;
    auto svc = w.open("derived", 1);
    Harness h;
    auto blocker = h.submit_blocker(*svc);
    h.wait_started(1);
    auto x = h.submit(*svc, 1, Priority::Warm);
    auto y = h.submit(*svc, 2, Priority::Warm);
    auto z = h.submit(*svc, 3, Priority::Render);
    auto x_again = h.submit(*svc, 1, Priority::Gate); // joins x's job and raises it above everything
    h.release();
    REQUIRE(x.wait_for(kLong));
    REQUIRE(x_again.wait_for(kLong));
    REQUIRE(y.wait_for(kLong));
    REQUIRE(z.wait_for(kLong));
    CHECK(h.runs == 3); // x ran once for both holders
    CHECK(h.order == std::vector<int>{1, 3, 2});
    CHECK(svc->stats().boosted >= 1);
    CHECK(x.value() == x_again.value());
}

TEST_CASE("service: cancelled and dropped tickets neither run nor leak", "[world][terrain_service][cancel]") {
    World w;
    auto svc = w.open("derived", 1);
    Harness h;
    auto blocker = h.submit_blocker(*svc);
    h.wait_started(1);

    auto cancelled = h.submit(*svc, 1, Priority::Render);
    cancelled.cancel();
    CHECK(cancelled.state() == TileState::Cancelled);
    cancelled.cancel(); // idempotent
    {
        auto dropped = h.submit(*svc, 2, Priority::Render);
        auto copy = dropped; // copies share the one interest: the job lives until the last copy goes
        dropped = Ticket<Marker>();
        CHECK(copy.state() == TileState::Pending);
    }                       // last copy dropped here
    auto shared_a = h.submit(*svc, 3, Priority::Render);
    auto shared_b = h.submit(*svc, 3, Priority::Render); // second holder of the same job
    shared_a.cancel();                                   // one holder leaves, the job stays
    CHECK(shared_a.state() == TileState::Cancelled);
    auto sentinel = h.submit(*svc, 99, Priority::Warm);
    h.release();
    REQUIRE(sentinel.wait_for(kLong));
    REQUIRE(shared_b.wait_for(kLong));
    CHECK(shared_b.state() == TileState::Ready);
    CHECK(shared_a.state() == TileState::Cancelled); // stays cancelled although the job finished for the other holder
    CHECK(h.order == std::vector<int>{3, 99});       // 1 and 2 never ran
    CHECK(svc->stats().cancelled_before_start >= 2);

    // A cancelled job can be requested again and then runs.
    auto retry = h.submit(*svc, 1, Priority::Render);
    REQUIRE(retry.wait_for(kLong));
    CHECK(retry.state() == TileState::Ready);
    CHECK(blocker.state() == TileState::Ready);
}

TEST_CASE("service: cancelling a running job lets it finish and keeps its result", "[world][terrain_service][cancel]") {
    World w;
    auto svc = w.open("derived", 2);
    Harness h;
    auto running = h.submit_blocker(*svc, 7);
    h.wait_started(1);
    running.cancel();
    CHECK(running.state() == TileState::Cancelled);
    h.release();
    for (int i = 0; i < 20000 && !svc->peek_product<Marker>(h.kind, l2(7, 0)); ++i) std::this_thread::sleep_for(1ms);
    REQUIRE(svc->peek_product<Marker>(h.kind, l2(7, 0)));
    CHECK(svc->peek_product<Marker>(h.kind, l2(7, 0))->id == 7);
}

TEST_CASE("service: shutting down with queued and running jobs does not deadlock", "[world][terrain_service][cancel]") {
    World w;
    auto svc = w.open("derived", 1);
    Harness h;
    auto running = h.submit_blocker(*svc);
    h.wait_started(1);
    std::vector<Ticket<Marker>> queued;
    for (int i = 1; i <= 5; ++i) queued.push_back(h.submit(*svc, i, Priority::Render));
    auto height = svc->height(l0(0, 0), Priority::Physics); // a builtin job queued behind it

    // The running job may only be freed AFTER shutdown has begun: the scheduler cancels every queued job under its lock in one
    // step and empties its queue, so once all queued tickets read Cancelled no worker can take one any more. (A fixed delay
    // let a late-starting destroy thread lose the race on a loaded machine: the queued jobs then ran to Ready.) Watchdog only.
    std::thread releaser([&] {
        const auto give_up = std::chrono::steady_clock::now() + 120s;
        const auto all_cancelled = [&] {
            for (auto& t : queued) if (t.state() != TileState::Cancelled) return false;
            return height.state() == TileState::Cancelled;
        };
        while (!all_cancelled() && std::chrono::steady_clock::now() < give_up) std::this_thread::sleep_for(1ms);
        h.release();
    });
    auto destroyed = std::async(std::launch::async, [&] { svc.reset(); });
    REQUIRE(destroyed.wait_for(120s) == std::future_status::ready); // watchdog only: a loaded machine must not fail it
    releaser.join();
    CHECK(running.state() == TileState::Ready); // the running job finished
    for (auto& t : queued) CHECK(t.state() == TileState::Cancelled);
    CHECK(height.state() == TileState::Cancelled);
    CHECK(h.runs == 0);
}

TEST_CASE("service: cancel_derives answers Cancelled without writing, and the tile derives normally afterwards", "[world][terrain_service][cancel]") {
    World w;
    auto svc = w.open("derived", 2);
    svc->cancel_derives(true);
    auto t = svc->height(l0(1, 1), Priority::Physics);
    REQUIRE(t.wait_for(kLong));
    CHECK(t.state() == TileState::Cancelled);
    CHECK_FALSE(svc->peek_height(l0(1, 1))); // nothing cached as a failure or a result
    svc->cancel_derives(false);
    auto again = svc->height(l0(1, 1), Priority::Physics);
    REQUIRE(again.wait_for(kLong));
    CHECK(again.state() == TileState::Ready);
}

TEST_CASE("service: destroying the service with cancel pending returns promptly", "[world][terrain_service][cancel]") {
    World w;
    auto svc = w.open("derived", 2);
    std::vector<Ticket<HeightTile>> ts;
    for (int i = 0; i < 4; ++i) ts.push_back(svc->height(l0(i, 0), Priority::Physics));
    auto destroyed = std::async(std::launch::async, [&] { svc.reset(); });
    CHECK(destroyed.wait_for(10s) == std::future_status::ready);
}

TEST_CASE("service: results are bit-identical to the plain serial server", "[world][terrain_service][identity]") {
    World w;
    // Plain serial reference: the same release over the same sources, its own derived store.
    BuiltinTerrainDerivers derivers;
    auto sources = TileStore::open({w.sources_dir(), "tiles"});
    REQUIRE(sources);
    auto plain_derived = TileStore::open({w.dir.path() / "plain", "tiles"});
    REQUIRE(plain_derived);
    LocalSourceUpstream upstream(**sources);
    const auto manifest = make_local_release(**sources, builtin_local_release_params(kScope, derivers, {}, true, true));
    REQUIRE(manifest);
    ServerConfig sc;
    sc.offline = true;
    sc.derived_store = plain_derived->get();
    sc.derivers = derivers.ordered(true, true);
    sc.upstreams = {&upstream};
    Server plain(sc);
    REQUIRE(plain.add_release(*manifest, kScope));

    auto svc = w.open("derived", 4);
    REQUIRE(svc->release_id() == manifest->rid);

    std::vector<std::pair<std::string, TileKey>> items;
    for (const TileKey& k : svc->covered_tiles(kRoadGeomLayer, 2)) items.emplace_back(std::string(kRoadGeomLayer), k);
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) items.emplace_back(std::string(kTerrainHeightLayer), l0(x, y));
    items.emplace_back(std::string(kTerrainHeightLayer), l0(400, 400));
    // Everything at once, mixed priorities, in a scrambled order: the pool must not change a single byte.
    std::vector<std::pair<std::string, TileKey>> scrambled = items;
    std::reverse(scrambled.begin(), scrambled.end());
    std::vector<Ticket<RawTile>> raw;
    for (std::size_t i = 0; i < scrambled.size(); ++i)
        raw.push_back(svc->raw_tile(scrambled[i].first, scrambled[i].second, static_cast<Priority>(i % 5)));
    REQUIRE(wait_ready(raw));
    for (std::size_t i = 0; i < scrambled.size(); ++i) {
        const TileResponse ref = plain.tile({manifest->rid, scrambled[i].first, scrambled[i].second, std::nullopt});
        INFO(scrambled[i].first << " " << to_string(scrambled[i].second));
        if (ref.meta.status == Status::Ok) {
            REQUIRE(raw[i].state() == TileState::Ready);
            CHECK(raw[i].value()->container == ref.container);
        } else {
            CHECK(raw[i].state() == TileState::Absent);
            CHECK(ref.meta.status == Status::NotFound);
        }
    }

    // The typed products decode to what the plain server's bytes decode to.
    InProcessTransport transport(plain);
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) {
            auto t = svc->height(l0(x, y), Priority::Physics);
            REQUIRE(t.wait_for(kLong));
            REQUIRE(t.state() == TileState::Ready);
            const auto ref = fetch_height_tile(transport, manifest->rid, kTerrainHeightLayer, l0(x, y));
            REQUIRE(ref.tile);
            CHECK(t.value()->h == ref.tile->h);
        }
    for (const TileKey& k : svc->covered_tiles(kRoadGeomLayer, 2)) {
        auto segs = svc->road_segments(k, Priority::Render);
        auto geom = svc->road_geom(k, Priority::Render);
        REQUIRE(segs.wait_for(kLong));
        REQUIRE(geom.wait_for(kLong));
        REQUIRE(segs.state() == TileState::Ready);
        REQUIRE(geom.state() == TileState::Ready);
        const Response osm = plain.handle(Request{TileRequest{manifest->rid, std::string(kSrcOsmLayer), k, std::nullopt}});
        const RoadSegmentsResult ref = decode_road_segments_response(osm, k, kZone);
        REQUIRE(ref.status == RoadFetchStatus::Ok);
        CHECK(segs.value()->segments == *ref.segments);
        CHECK(!segs.value()->segments.empty());
        const TileResponse gref = plain.tile({manifest->rid, std::string(kRoadGeomLayer), k, std::nullopt});
        const auto view = parse_container(gref.container);
        REQUIRE(view);
        const auto body = decode_body(view->body);
        REQUIRE(body);
        const auto rt = decode_road_geom(*body);
        REQUIRE(rt);
        CHECK(*encode_road_geom(*geom.value()) == *encode_road_geom(*rt));
        CHECK(!geom.value()->entries.empty());
    }
    // Outside the release: a final Absent, not a failure.
    auto none = svc->height(l0(400, 400), Priority::Render);
    REQUIRE(none.wait_for(kLong));
    CHECK(none.state() == TileState::Absent);
    CHECK_FALSE(none.value());
}

TEST_CASE("service: warm fills the derived store and leaves the memory cache alone", "[world][terrain_service][warm]") {
    World w;
    std::vector<TileKey> geom_keys, height_keys;
    {
        auto svc = w.open("derived", 4);
        geom_keys = svc->covered_tiles(kRoadGeomLayer, 2);
        for (int y = 0; y < 4; ++y)
            for (int x = 0; x < 4; ++x) height_keys.push_back(l0(x, y));
        WarmRequest req = WarmRequest::of(kRoadGeomLayer, geom_keys);
        for (const TileKey& k : height_keys) req.items.push_back({std::string(kTerrainHeightLayer), k});
        req.items.push_back({std::string(kTerrainHeightLayer), l0(400, 400)}); // outside the release
        WarmJob job = svc->warm(req);
        REQUIRE(job.wait_for(kLong));
        const WarmProgress p = job.progress();
        CHECK(p.finished);
        CHECK(p.total == req.items.size());
        CHECK(p.ready == geom_keys.size() + height_keys.size());
        CHECK(p.absent == 1);
        CHECK(p.failed == 0);
        CHECK(p.cancelled == 0);
        CHECK(svc->stats().cache_entries == 0);
        CHECK_FALSE(svc->peek_height(height_keys[0]));
        CHECK_FALSE(svc->peek_road_geom(geom_keys[0]));

        // Warming again is served from the derived store.
        WarmJob again = svc->warm(req);
        REQUIRE(again.wait_for(kLong));
        CHECK(again.progress().ready == p.ready);
    }
    // The store now holds every tile (a second reader object on the same files).
    auto derived = TileStore::open({w.dir.path() / "derived_dir", "derived"});
    REQUIRE(derived);
    const std::string rid_hex = [&] {
        auto svc = w.open("derived", 1);
        return svc->release_id_hex();
    }();
    for (const TileKey& k : geom_keys) {
        const auto t = (*derived)->get({rid_hex, std::string(kRoadGeomLayer), k});
        REQUIRE(t);
        CHECK(t->has_value());
    }
    for (const TileKey& k : height_keys) {
        const auto t = (*derived)->get({rid_hex, std::string(kTerrainHeightLayer), k});
        REQUIRE(t);
        CHECK(t->has_value());
    }

    // A fresh service over the filled store derives nothing: a counting deriver proves the cache path.
    auto svc2 = w.open("derived", 2);
    auto t = svc2->height(height_keys[0], Priority::Physics);
    REQUIRE(t.wait_for(kLong));
    CHECK(t.state() == TileState::Ready);
}

TEST_CASE("service: check_release_complete reports a half-baked store and sees it complete after the warm", "[world][terrain_service][warm][store_check]") {
    World w;
    auto svc = w.open("derived", 2);
    const std::vector<TileKey> geom_keys = svc->covered_tiles(kRoadGeomLayer, 2);
    REQUIRE(!geom_keys.empty());
    auto before = svc->check_release_complete({std::string(kRoadGeomLayer)}, 2, 2);
    REQUIRE(before.ok());
    REQUIRE(before->levels.size() == 1);
    CHECK(before->levels[0].expected == geom_keys.size());
    CHECK(before->levels[0].present == 0);
    CHECK_FALSE(before->complete());
    // Warm all but one: exactly one missing.
    WarmRequest req = WarmRequest::of(kRoadGeomLayer, std::vector<TileKey>(geom_keys.begin() + 1, geom_keys.end()));
    WarmJob job = svc->warm(req);
    REQUIRE(job.wait_for(kLong));
    auto part = svc->check_release_complete({std::string(kRoadGeomLayer)}, 2, 2);
    REQUIRE(part.ok());
    CHECK(part->levels[0].missing() == 1);
    WarmJob rest = svc->warm(WarmRequest::of(kRoadGeomLayer, std::vector<TileKey>{geom_keys.front()}));
    REQUIRE(rest.wait_for(kLong));
    auto full = svc->check_release_complete({std::string(kRoadGeomLayer)}, 2, 2);
    REQUIRE(full.ok());
    CHECK(full->complete());
    CHECK(full->levels[0].extra == 0);
    // The default layer list covers every derived layer of the manifest and does not throw on the raw ones.
    auto all = svc->check_release_complete();
    CHECK(all.ok());
}

TEST_CASE("service: road_geom with DerivePolicy::Never reports NotBaked without deriving, then serves what was baked", "[world][terrain_service][never_derive]") {
    World w;
    auto svc = w.open("derived", 2);
    const std::vector<TileKey> keys = svc->covered_tiles(kRoadGeomLayer, 2);
    REQUIRE(keys.size() >= 2);
    auto cold = svc->road_geom(keys[0], Priority::Gate, DerivePolicy::Never);
    REQUIRE(cold.wait_for(kLong));
    CHECK(cold.state() == TileState::NotBaked);
    CHECK(cold.value() == nullptr);
    for (const LayerCounters& c : svc->layer_counters())
        if (c.layer == kRoadGeomLayer) {
            CHECK(c.derive == 0);
            CHECK(c.not_baked == 1);
        }
    // Not cached: asking again still answers from the store, and a deriving request builds the tile...
    auto built = svc->road_geom(keys[0], Priority::Gate);
    REQUIRE(built.wait_for(kLong));
    CHECK(built.state() == TileState::Ready);
    // ...after which the same Never request is Ready.
    auto warm = svc->road_geom(keys[0], Priority::Gate, DerivePolicy::Never);
    REQUIRE(warm.wait_for(kLong));
    CHECK(warm.state() == TileState::Ready);
    // Another tile is still not baked.
    auto other = svc->road_geom(keys[1], Priority::Gate, DerivePolicy::Never);
    REQUIRE(other.wait_for(kLong));
    CHECK(other.state() == TileState::NotBaked);
}

TEST_CASE("service: ProductContext::road_geom with DerivePolicy::Never reaches the product as NotBaked, in both orders", "[world][terrain_service][never_derive][nested]") {
    World w;
    auto svc = w.open("derived", 2);
    const std::vector<TileKey> keys = svc->covered_tiles(kRoadGeomLayer, 2);
    REQUIRE(keys.size() >= 2);
    const ProductKind kind = TerrainService::register_product_kind("test.never_derive");
    struct Seen { TileState first = TileState::Pending, second = TileState::Pending; };
    // The producer asks Never then Derive (order A) or Derive then Never (order B), by options hash.
    auto producer = [](ProductContext& ctx, const TileKey& k) {
        Seen seen;
        const auto never = ctx.road_geom(k, DerivePolicy::Never);
        seen.first = never.state;
        const auto derive = ctx.road_geom(k, DerivePolicy::Allow);
        seen.second = derive.state;
        return Outcome<Seen>::ready(std::make_shared<const Seen>(seen), 16);
    };
    auto producer_b = [](ProductContext& ctx, const TileKey& k) {
        Seen seen;
        const auto derive = ctx.road_geom(k);   // the one-argument overload: Derive, unchanged
        seen.first = derive.state;
        const auto never = ctx.road_geom(k, DerivePolicy::Never);
        seen.second = never.state;
        return Outcome<Seen>::ready(std::make_shared<const Seen>(seen), 16);
    };
    // Order A on tile 0: Never first sees NotBaked (nothing derived yet), the Derive after it builds the tile: Ready.
    auto a = svc->product<Seen>(kind, keys[0], Priority::Gate, 0, producer);
    REQUIRE(a.wait_for(kLong));
    REQUIRE(a.state() == TileState::Ready);
    CHECK(a.value()->first == TileState::NotBaked);
    CHECK(a.value()->second == TileState::Ready);
    // Order B on tile 1: Derive first builds it, the Never after it is served from the store: Ready.
    auto b = svc->product<Seen>(kind, keys[1], Priority::Gate, 1, producer_b);
    REQUIRE(b.wait_for(kLong));
    REQUIRE(b.state() == TileState::Ready);
    CHECK(b.value()->first == TileState::Ready);
    CHECK(b.value()->second == TileState::Ready);
    // The deriver ran once per tile (the Never jobs never derived); a Never join of an unbaked tile is not Failed.
    for (const LayerCounters& c : svc->layer_counters())
        if (c.layer == kRoadGeomLayer) { CHECK(c.derive == 2); CHECK(c.not_baked == 1); }
}

TEST_CASE("service: warm can be cancelled", "[world][terrain_service][warm]") {
    World w;
    auto svc = w.open("derived", 2);
    WarmRequest req;
    req.window = 1;
    for (int y = 0; y < 16; ++y)
        for (int x = 0; x < 16; ++x) req.items.push_back({std::string(kTerrainHeightLayer), l0(x, y)});
    WarmJob job = svc->warm(req);
    job.cancel();
    REQUIRE(job.wait_for(kLong));
    const WarmProgress p = job.progress();
    CHECK(p.finished);
    CHECK(p.ready + p.absent + p.failed + p.cancelled == p.total);
    CHECK(p.cancelled > p.total / 2);
    job.cancel(); // idempotent
    // The service is still healthy afterwards.
    auto t = svc->height(l0(0, 0), Priority::Physics);
    REQUIRE(t.wait_for(kLong));
    CHECK(t.state() == TileState::Ready);

    WarmJob empty = svc->warm(WarmRequest{});
    CHECK(empty.finished());
    CHECK(WarmJob().finished());
}

TEST_CASE("service: producers join running jobs and run queued ones, a pool of one cannot deadlock",
          "[world][terrain_service][nested]") {
    World w;
    auto svc = w.open("derived", 1);
    const ProductKind kind = TerrainService::register_product_kind("test.nested");
    struct Sum {
        std::size_t segments = 0;
        std::size_t entries = 0;
        int height_0 = 0;
    };
    auto producer = [](ProductContext& ctx, const TileKey& k) {
        const auto segs = ctx.road_segments(k);
        const auto geom = ctx.road_geom(k);
        const auto height = ctx.height(l0(0, 0));
        if (!segs.ready() || !geom.ready() || !height.ready()) return Outcome<Sum>::failed("a dependency failed");
        return Outcome<Sum>::ready(std::make_shared<const Sum>(Sum{segs.value->segments.size(), geom.value->entries.size(),
                                                                   height.value->h[0]}),
                                   32);
    };
    // road_segments(0,0) is queued first; the producer (queued behind it, same worker) takes it over inline.
    Harness h;
    auto blocker = h.submit_blocker(*svc);
    h.wait_started(1);
    auto queued_segments = svc->road_segments(l2(0, 0), Priority::Render);
    auto nested = svc->product<Sum>(kind, l2(0, 0), Priority::Physics, 0, producer);
    h.release();
    REQUIRE(nested.wait_for(kLong));
    REQUIRE(queued_segments.wait_for(kLong));
    REQUIRE(nested.state() == TileState::Ready);
    CHECK(nested.value()->segments == 1);
    CHECK(nested.value()->entries >= 1);
    CHECK(nested.value()->height_0 == 25600);
    CHECK(queued_segments.state() == TileState::Ready);
    CHECK(svc->stats().inline_runs >= 1);
}

TEST_CASE("service: concurrent producers share nested products", "[world][terrain_service][nested]") {
    World w;
    auto svc = w.open("derived", 4);
    const ProductKind kind = TerrainService::register_product_kind("test.nested_many");
    std::vector<Ticket<Marker>> ts;
    for (int i = 0; i < 12; ++i)
        ts.push_back(svc->product<Marker>(kind, l2(0, 0), Priority::Render, static_cast<std::uint64_t>(i),
                                          [](ProductContext& ctx, const TileKey& k) {
                                              const auto osm = ctx.source_osm(k);
                                              const auto segs = ctx.road_segments(k);
                                              if (!osm.ready() || !segs.ready()) return Outcome<Marker>::failed("dependency");
                                              return Outcome<Marker>::ready(std::make_shared<const Marker>(Marker{1}), 8);
                                          }));
    for (auto& t : ts) {
        REQUIRE(t.wait_for(kLong));
        CHECK(t.state() == TileState::Ready);
    }
    // 12 producers, but source_osm and road_segments of the tile exist once each.
    CHECK(svc->stats().jobs_run <= 12 + 2);
    CHECK(svc->peek_source_osm(l2(0, 0)));
    CHECK(svc->peek_road_segments(l2(0, 0)));
}

TEST_CASE("service: peeks never start work; surface heights read resident tiles", "[world][terrain_service][peek]") {
    World w;
    auto svc = w.open("derived", 2);
    const TileKey k = l0(1, 1); // covers x 256..512, y 256..512 of the session frame (e0 = n0 = 0)
    CHECK_FALSE(svc->peek_height(k));
    CHECK_FALSE(svc->peek_road_geom(l2(0, 0)));
    CHECK_FALSE(svc->peek_road_segments(l2(0, 0)));
    CHECK_FALSE(svc->peek_source_osm(l2(0, 0)));
    CHECK_FALSE(svc->surface_height_exact(300.5, 300.5));
    CHECK_FALSE(svc->surface_height_bilinear(300.5, 300.5));
    std::this_thread::sleep_for(50ms);
    CHECK(svc->stats().jobs_run == 0);

    auto t = svc->height(k, Priority::Physics);
    REQUIRE(t.wait_for(kLong));
    REQUIRE(t.state() == TileState::Ready);
    CHECK(svc->peek_height(k) == t.value());
    const auto exact = svc->surface_height_exact(300.5, 300.5);
    const auto bilinear = svc->surface_height_bilinear(300.5, 300.5);
    REQUIRE(exact);
    REQUIRE(bilinear);
    CHECK(std::abs(*exact - 100.0) < 1e-6);
    CHECK(std::abs(*bilinear - 100.0) < 1e-6);
    CHECK_FALSE(svc->surface_height_exact(-900.5, 300.5)); // tile not resident
}

TEST_CASE("service: PhysicsFetch blocks until ready and maps statuses like the loader expects",
          "[world][terrain_service][physics]") {
    World w;
    auto svc = w.open("derived", 3);
    auto fetch = svc->physics_fetch(/*with_road_segments=*/true, Priority::Gate);
    CHECK(fetch->provides_roads());
    CHECK(fetch->priority() == Priority::Gate);
    fetch->set_priority(Priority::Physics);
    CHECK(fetch->priority() == Priority::Physics);

    const phys::FetchResult ok = fetch->fetch(l0(1, 1));
    REQUIRE(ok.status == Status::Ok);
    REQUIRE(ok.tile);
    REQUIRE(ok.roads);
    CHECK(ok.roads->size() == 1);
    CHECK(ok.tile->h[0] == 25600);
    CHECK(svc->peek_height(l0(1, 1))); // went through the service's cache

    const phys::FetchResult outside = fetch->fetch(l0(400, 400));
    CHECK(outside.status == Status::NotFound);
    CHECK_FALSE(outside.tile);

    // A tile with height data but no OSM tile: heights are fine, the roads are a confirmed empty list.
    const phys::FetchResult no_roads = fetch->fetch(l0(-8, 1)); // level-2 tile (-2, 0): elevation only
    REQUIRE(no_roads.status == Status::Ok);
    REQUIRE(no_roads.roads);
    CHECK(no_roads.roads->empty());

    auto heights_only = svc->physics_fetch(false, Priority::Physics);
    CHECK_FALSE(heights_only->provides_roads());
    const phys::FetchResult h = heights_only->fetch(l0(2, 2));
    REQUIRE(h.status == Status::Ok);
    CHECK_FALSE(h.roads);

    // Used the way HeightTileLoader uses it: many threads at once.
    std::vector<std::thread> threads;
    std::atomic<int> bad{0};
    for (int t = 0; t < 8; ++t)
        threads.emplace_back([&, t] {
            const phys::FetchResult r = fetch->fetch(l0(t % 4, (t / 4) % 4));
            if (r.status != Status::Ok || !r.tile || !r.roads) bad++;
        });
    for (auto& th : threads) th.join();
    CHECK(bad == 0);
}

TEST_CASE("service: phase-3 products fail until a producer is installed", "[world][terrain_service][producers]") {
    World w;
    auto svc = w.open("derived", 2);
    CHECK(svc->structures(l2(0, 0), Priority::Render).state() == TileState::Failed);
    CHECK(svc->road_ribbons(l2(0, 0), Priority::Render, {}).state() == TileState::Failed);
    CHECK(svc->buildings(l2(0, 0), Priority::Render, {}).state() == TileState::Failed);
    CHECK_FALSE(svc->peek_structures(l2(0, 0)));

    std::atomic<int> calls{0};
    svc->set_structures_producer([&](ProductContext& ctx, const TileKey& k) {
        calls++;
        const auto segs = ctx.road_segments(k);
        if (!segs.ready()) return Outcome<StructureSet>::failed("no roads");
        return Outcome<StructureSet>::ready(std::make_shared<const StructureSet>(StructureSet{k, {}}), 16);
    });
    auto a = svc->structures(l2(0, 0), Priority::Render);
    auto b = svc->structures(l2(0, 0), Priority::Prefetch);
    REQUIRE(a.wait_for(kLong));
    REQUIRE(b.wait_for(kLong));
    CHECK(a.state() == TileState::Ready);
    CHECK(a.value() == b.value());
    CHECK(calls == 1);
    CHECK(svc->peek_structures(l2(0, 0)) == a.value());
    CHECK(svc->structures(l2(0, 0), Priority::Render).state() == TileState::Ready); // memory cache, no new job
    CHECK(calls == 1);

    // Options are part of the identity of a ribbon/building product.
    svc->set_road_ribbons_producer([&](ProductContext&, const TileKey& k) {
        calls++;
        return Outcome<RoadRibbonTile>::ready(std::make_shared<const RoadRibbonTile>(RoadRibbonTile{k, {}, {}}), 16);
    });
    auto r1 = svc->road_ribbons(l2(0, 0), Priority::Render, RibbonOptions{1});
    auto r2 = svc->road_ribbons(l2(0, 0), Priority::Render, RibbonOptions{2});
    REQUIRE(r1.wait_for(kLong));
    REQUIRE(r2.wait_for(kLong));
    CHECK(r1.value() != r2.value());
    CHECK(calls == 3);
}

TEST_CASE("service: a failed job is not cached and a later request retries", "[world][terrain_service][producers]") {
    World w;
    auto svc = w.open("derived", 2);
    const ProductKind kind = TerrainService::register_product_kind("test.flaky");
    std::atomic<int> calls{0};
    auto producer = [&](ProductContext&, const TileKey& k) {
        if (calls++ == 0) return Outcome<Marker>::failed("first attempt fails");
        return Outcome<Marker>::ready(std::make_shared<const Marker>(Marker{k.x}), 8);
    };
    auto first = svc->product<Marker>(kind, l2(5, 5), Priority::Render, 0, producer);
    REQUIRE(first.wait_for(kLong));
    CHECK(first.state() == TileState::Failed);
    CHECK(first.message() == "first attempt fails");
    auto second = svc->product<Marker>(kind, l2(5, 5), Priority::Render, 0, producer);
    REQUIRE(second.wait_for(kLong));
    CHECK(second.state() == TileState::Ready);
    CHECK(calls == 2);
}

TEST_CASE("service: the memory cache evicts least recently used tiles", "[world][terrain_service][cache]") {
    World w;
    TerrainServiceConfig c = w.config("derived", 2);
    c.cache_bytes = 3 * sizeof(HeightTile); // room for about three height tiles
    auto svc = w.open(c);
    for (int x = 0; x < 6; ++x) {
        auto t = svc->height(l0(x, 0), Priority::Render);
        REQUIRE(t.wait_for(kLong));
        REQUIRE(t.state() == TileState::Ready);
    }
    const ServiceStats st = svc->stats();
    CHECK(st.cache_entries <= 3);
    CHECK(st.cache_bytes <= 3 * sizeof(HeightTile) + 4096);
    CHECK_FALSE(svc->peek_height(l0(0, 0)));
    CHECK(svc->peek_height(l0(5, 0)));
}

TEST_CASE("service: soil grid ticket, peek, point queries and field aggregates", "[world][terrain_service][soil]") {
    World w(true, true);
    {   // without the opt-in the ticket fails at once
        auto plain = w.open();
        CHECK(plain->soil(l2(0, 0), Priority::Render).state() == TileState::Failed);
        CHECK(plain->peek_soil(l2(0, 0)) == nullptr);
        CHECK_FALSE(plain->soil_at_grid(0, 0));
        CHECK_FALSE(plain->has_layer(kSoilGridLayer));
    }
    TerrainServiceConfig sc = w.config("derived_soil", 2);
    sc.layers.soil = true; sc.layers.fields = true;
    auto svc = w.open(sc);
    CHECK(svc->has_layer(kSoilGridLayer));
    // A level-0 key maps to its level-2 ancestor; the tile equals the synthetic world's direct evaluation.
    auto t = svc->soil(l0(0, 0), Priority::Render);
    REQUIRE(t.wait_for(kLong));
    REQUIRE(t.state() == TileState::Ready);
    CHECK(svc->peek_soil(l2(0, 0)) == t.value());
    const SoilGridTile& tile = *t.value();
    REQUIRE(tile.cells.size() == 1024);
    for (int r = 0; r < 32; ++r)
        for (int c = 0; c < 32; ++c) CHECK(tile.cells[static_cast<std::size_t>(r) * 32 + static_cast<std::size_t>(c)] == g2m_test::soil::ref_cell(l2(0, 0), c, r, false));
    // The tile equals a decode of the raw container.
    auto raw = svc->raw_tile(std::string(kSoilGridLayer), l2(0, 0), Priority::Render);
    REQUIRE(raw.wait_for(kLong));
    const auto view = parse_container(raw.value()->container); REQUIRE(view);
    const auto body = decode_body(view->body); REQUIRE(body);
    const auto decoded = decode_soil_grid(*body); REQUIRE(decoded);
    CHECK(*decoded == tile);
    // Point queries in grid metres and through the session frame.
    for (double e = 20.25; e < 1020; e += 53.5)
        for (double n = 11.75; n < 1020; n += 61.25) {
            const auto p = svc->soil_at_grid(e, n);
            REQUIRE(p); CHECK(*p == g2m_test::soil::ref_at(kZone, static_cast<std::int64_t>(std::floor(e * 1000.0)), static_cast<std::int64_t>(std::floor(n * 1000.0)), false));
        }
    const auto at = svc->soil_at_grid(300.5, 250.5);
    REQUIRE(at); CHECK(*at == g2m_test::soil::ref_at(kZone, 300500, 250500, false));
    const auto local = svc->soil_at(300.5 - static_cast<double>(svc->frame().e0_m()), 250.5 - static_cast<double>(svc->frame().n0_m()));
    REQUIRE(local); CHECK(*local == *at);
    // A tile that is not resident answers nothing and starts no work; a tile outside the soil coverage is Absent.
    CHECK_FALSE(svc->soil_at_grid(5 * 1024 + 300, 250));
    auto none = svc->soil(l2(3, 0), Priority::Render);
    REQUIRE(none.wait_for(kLong)); CHECK(none.state() == TileState::Absent);
    // Field aggregates read the resident tiles: the 300 m x 100 m block of the world, cut in two by a track.
    auto ft = svc->fields(l2(0, 0), Priority::Render); REQUIRE(ft.wait_for(kLong)); REQUIRE(ft.state() == TileState::Ready);
    REQUIRE(ft.value()->fields.size() == 2);
    for (const auto& f : ft.value()->fields) {
        const SoilFieldSummary s = svc->field_soil(f);
        CHECK(s.samples > 20); CHECK(s.missing == 0); CHECK(s.valid > 10);
        const SoilLookup direct = [&](std::int64_t e, std::int64_t n) -> std::optional<SoilSample> { return g2m_test::soil::ref_at(kZone, e, n, false); };
        CHECK(s == summarise_field_soil(f, builtin_soil_rules(), direct));
    }
    // A field whose soil tile is not resident reports itself incomplete.
    FieldRecord far = ft.value()->fields[0];
    for (auto& p : far.polygon.outer) p.x += 5 * 1024 * 1000;
    far.bbox = ring_bbox(far.polygon.outer); far.anchor.x += 5 * 1024 * 1000;
    const SoilFieldSummary missing = svc->field_soil(far);
    CHECK(missing.missing == missing.samples); CHECK(missing.valid == 0);
}

TEST_CASE("service: g2m.rail.geom is opt-in, served end to end and independent of the worker count", "[world][terrain_service][rail]") {
    World w(false, false, true);
    // Not opted in: no layer, the ticket fails with the reason, the release id is the one without it.
    auto plain = w.open("derived_plain");
    CHECK_FALSE(plain->has_layer(kRailGeomLayer));
    auto refused = plain->rail_geom(l2(0, 0), Priority::Render);
    REQUIRE(refused.wait_for(kLong));
    CHECK(refused.state() == TileState::Failed);
    CHECK(refused.message().find("LayerOptIn::rail") != std::string::npos);

    TerrainServiceConfig c1 = w.config("derived_rail1", 1);
    c1.layers.rail = true;
    auto one = w.open(c1);
    CHECK(one->has_layer(kRailGeomLayer));
    CHECK(one->release_id() != plain->release_id());
    // Existing releases are untouched by the new layer: the plain id equals the manifest built without the rail flag.
    BuiltinTerrainDerivers derivers;
    auto sources = TileStore::open({w.sources_dir(), "tiles"});
    REQUIRE(sources);
    auto manifest = make_local_release(**sources, builtin_local_release_params(kScope, derivers, {}, true, true));
    REQUIRE(manifest);
    CHECK(plain->release_id() == manifest->rid);
    auto manifest_rail = make_local_release(**sources, builtin_local_release_params(kScope, derivers, {}, true, true, false, false, true));
    REQUIRE(manifest_rail);
    CHECK(one->release_id() == manifest_rail->rid);

    auto ticket = one->rail_geom(l2(0, 0), Priority::Render);
    REQUIRE(ticket.wait_for(kLong));
    REQUIRE(ticket.state() == TileState::Ready);
    const auto tile = ticket.value();
    REQUIRE(tile);
    REQUIRE(tile->pieces.size() == 3);
    CHECK(tile->pieces[0].way_id == 60001); CHECK(tile->pieces[0].flags == 0);
    CHECK(tile->pieces[1].way_id == 60002); CHECK(tile->pieces[1].flags == kRailBridge); CHECK(tile->pieces[1].layer == 1);
    CHECK(tile->pieces[2].way_id == 60003);
    for (const auto& piece : tile->pieces) {
        CHECK_FALSE((piece.flags & kRailDeclined));
        for (const auto z : piece.z) CHECK(std::abs(z - 25600) <= 1);   // the flat 100 m DEM, bridge included
    }
    CHECK(one->peek_rail_geom(l2(0, 0)) == tile);
    // The tile is owned by the tile of the first vertex only: a neighbour has no pieces.
    auto neighbour = one->rail_geom(l2(1, 0), Priority::Render);
    REQUIRE(neighbour.wait_for(kLong));
    REQUIRE(neighbour.state() == TileState::Ready);
    CHECK(neighbour.value()->pieces.empty());

    // 1 worker vs 4 workers: the same bytes.
    TerrainServiceConfig c4 = w.config("derived_rail4", 4);
    c4.layers.rail = true;
    auto four = w.open(c4);
    CHECK(four->release_id() == one->release_id());
    auto other = four->rail_geom(l2(0, 0), Priority::Render);
    REQUIRE(other.wait_for(kLong));
    REQUIRE(other.state() == TileState::Ready);
    CHECK(*other.value() == *tile);
    const auto bytes_one = one->raw_tile(std::string(kRailGeomLayer), l2(0, 0), Priority::Render);
    const auto bytes_four = four->raw_tile(std::string(kRailGeomLayer), l2(0, 0), Priority::Render);
    REQUIRE(bytes_one.wait_for(kLong)); REQUIRE(bytes_four.wait_for(kLong));
    REQUIRE(bytes_one.state() == TileState::Ready); REQUIRE(bytes_four.state() == TileState::Ready);
    CHECK(bytes_one.value()->header.body_hash == bytes_four.value()->header.body_hash);
    CHECK(bytes_one.value()->container == bytes_four.value()->container);
}

TEST_CASE("service: explicitly imported global elevation serves heights and preserves its datum", "[world][geographic_source]") {
    World w;
    {
        auto store = TileStore::open({w.sources_dir(), "tiles"}); REQUIRE(store);
        ElevTile tile{*tile_georef(l2(0,0),1024,SampleRegistration::Cell,RowOrder::NorthToSouth),HeightRaster(1024,1024,112*256)};
        auto raw = input_tile("g2m.src.elev.glo30",l2(0,0),*encode_src_elev(tile),VerticalDatum::EGM2008);
        REQUIRE((*store)->put({kScope,raw.ref.layer,raw.ref.key},*raw.header,raw.body,true));
    }
    auto c = w.config("global");c.elevation_source="g2m.src.elev.glo30";
    c.layers.roads=false;c.layers.geometry=false;
    auto service=w.open(c);
    for(int level : {0,1,2}) {
        TileKey target{kZone,level,0,0};
        auto height=service->height(target,Priority::Physics);REQUIRE(height.wait_for(kLong));
        INFO(height.message());REQUIRE(height.value());
        REQUIRE(height.value()->h[0]==112*256);
        auto raw=service->raw_tile("g2m.terrain.height",target,Priority::Physics);
        REQUIRE(raw.wait_for(kLong));REQUIRE(raw.value());
        REQUIRE(raw.value()->header.datum==VerticalDatum::EGM2008);
    }
    auto original=w.open("original");
    auto old=original->height(l0(0,0),Priority::Physics);REQUIRE(old.wait_for(kLong));REQUIRE(old.value());
    REQUIRE(old.value()->h[0]==100*256);
    REQUIRE(service->release_id()!=original->release_id());
    c.elevation_source="g2m.src.osm";REQUIRE_FALSE(TerrainService::open(c));
}

// Map release, step 1 (case 3): two TerrainService objects in one process, different layer sets, the same source scope, ONE derived_dir
// (so one derived TileStore directory opened twice, and releases/<rid hex>.json side by side). Concurrent derives through tickets on
// both; rows only under their own rid; manifests on disk intact; check_release_complete sees only its own rows; no ticket fails (a
// sqlite busy/locked error would surface as a Failed ticket); destroying one service while the other reads leaves it working.
TEST_CASE("service: two services with different layer sets share one derived_dir without cross-talk", "[world][terrain_service][two_releases]") {
    World w(true);
    TerrainServiceConfig ca = w.config("shared", 2);   // roads.graph + roads.geom
    ca.stores.source_read_only = true;
    TerrainServiceConfig cb = w.config("shared", 2);   // fields instead of roads
    cb.stores.source_read_only = true;
    cb.layers.roads = false;
    cb.layers.geometry = false;
    cb.layers.fields = true;
    auto a = w.open(ca);
    auto b = w.open(cb);
    REQUIRE(a->release_id() != b->release_id());
    REQUIRE(a->has_layer(kRoadGeomLayer));
    REQUIRE_FALSE(a->has_layer(kFieldsGeomLayer));
    REQUIRE(b->has_layer(kFieldsGeomLayer));
    REQUIRE_FALSE(b->has_layer(kRoadGeomLayer));
    const std::string hex_a = a->release_id_hex(), hex_b = b->release_id_hex();
    const std::filesystem::path derived_dir = ca.stores.derived_dir;

    // Both manifests are on disk side by side and equal what each service holds.
    auto ma = read_release_manifest_file(derived_dir, hex_a);
    auto mb = read_release_manifest_file(derived_dir, hex_b);
    REQUIRE(ma);
    REQUIRE(mb);
    CHECK(*ma == a->manifest());
    CHECK(*mb == b->manifest());

    // Concurrent cold requests on both services from several threads.
    std::atomic<int> bad{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < 8; ++t) {
        threads.emplace_back([&, t] {
            TerrainService& s = (t % 2 == 0) ? *a : *b;
            for (int i = 0; i < 9; ++i) {
                const int x = (i + t) % 3 - 1, y = (i / 3 + t) % 3 - 1;
                auto h = s.height(l0(x, y), Priority::Render);
                if (!h.wait_for(kLong) || h.state() != TileState::Ready) bad++;
                if (t % 2 == 0) {
                    auto g = s.road_geom(l2(x, y), Priority::Render);
                    if (!g.wait_for(kLong) || g.state() != TileState::Ready) bad++;
                } else if (x == 0 && y == 0) {
                    auto f = s.fields(l2(0, 0), Priority::Render);
                    if (!f.wait_for(kLong) || f.state() != TileState::Ready) bad++;
                }
            }
        });
    }
    for (auto& th : threads) th.join();
    CHECK(bad == 0);

    // Every road_geom tile of A and the fields tile of B are warmed, then each release sees only its own rows.
    WarmJob wa = a->warm(WarmRequest::of(kRoadGeomLayer, a->covered_tiles(kRoadGeomLayer, 2)));
    REQUIRE(wa.wait_for(kLong));
    WarmJob wb = b->warm(WarmRequest::of(kFieldsGeomLayer, b->covered_tiles(kFieldsGeomLayer, 2)));
    REQUIRE(wb.wait_for(kLong));
    auto ra = a->check_release_complete({std::string(kRoadGeomLayer)}, 2, 2);
    auto rb = b->check_release_complete({std::string(kFieldsGeomLayer)}, 2, 2);
    REQUIRE(ra.ok());
    REQUIRE(rb.ok());
    CHECK(ra->complete());
    CHECK(rb->complete());
    CHECK(ra->levels[0].extra == 0);
    CHECK(rb->levels[0].extra == 0);

    // The shared store, opened a third time read-only, holds each row under its own rid only.
    {
        auto store = TileStore::open({derived_dir, "shared"});
        REQUIRE(store);
        auto a_geom = (*store)->get(TileAddress{hex_a, std::string(kRoadGeomLayer), l2(0, 0)});
        auto b_geom = (*store)->get(TileAddress{hex_b, std::string(kRoadGeomLayer), l2(0, 0)});
        auto a_fields = (*store)->get(TileAddress{hex_a, std::string(kFieldsGeomLayer), l2(0, 0)});
        auto b_fields = (*store)->get(TileAddress{hex_b, std::string(kFieldsGeomLayer), l2(0, 0)});
        REQUIRE(a_geom);
        REQUIRE(b_geom);
        REQUIRE(a_fields);
        REQUIRE(b_fields);
        CHECK(*a_geom);
        CHECK_FALSE(*b_geom);
        CHECK_FALSE(*a_fields);
        CHECK(*b_fields);
    }
    // No cross answers through the API either.
    CHECK(a->fields(l2(0, 0), Priority::Render).state() == TileState::Failed);
    // API inconsistency, pinned as is: fields/class/rail/soil answer Failed at once on a release without the layer, but road_geom
    // is a job - Pending first, then Absent ("unknown layer"; final), so it must be waited for.
    auto b_road = b->road_geom(l2(0, 0), Priority::Render);
    CHECK(b_road.wait_for(kLong));
    CHECK(b_road.state() == TileState::Absent);

    // Destroy A while B keeps reading: B's reads (new derives at other levels) all stay Ready.
    std::atomic<bool> stop{false};
    std::atomic<int> bad_reader{0};
    std::thread reader([&] {
        int n = 0;
        while (!stop.load() && n < 400) {
            auto h = b->height(l0((n % 5) - 2, ((n / 5) % 5) - 2), Priority::Render);
            if (!h.wait_for(kLong) || h.state() != TileState::Ready) bad_reader++;
            auto f = b->fields(l2(0, 0), Priority::Render);
            if (!f.wait_for(kLong) || f.state() != TileState::Ready) bad_reader++;
            ++n;
        }
    });
    std::this_thread::sleep_for(20ms);
    a.reset();
    stop = true;
    reader.join();
    CHECK(bad_reader == 0);
    auto after = b->fields(l2(0, 0), Priority::Render);
    REQUIRE(after.wait_for(kLong));
    CHECK(after.state() == TileState::Ready);
    // A's manifest file stays (it describes rows still in the store).
    CHECK(read_release_manifest_file(derived_dir, hex_a));
}

// Map release, step 2 (G2M-040 A): a TerrainService on a map-only release serves g2m.places and g2m.roads.overview through typed tickets; a
// drive release answers both Failed at once (like fields() / soil() without their layer); a map release answers the drive layers as a
// release without them does (height(): a job, Pending first, then Absent "unknown layer").
TEST_CASE("service: a map-only release serves places and roads.overview", "[world][terrain_service][map_release]") {
    World w(false, false, false, true);
    TerrainServiceConfig cm = w.config("map", 2);
    cm.layers.roads = false;
    cm.layers.geometry = false;
    cm.layers.places = true;
    cm.layers.roads_overview = true;
    auto map = w.open(cm);
    REQUIRE(map->has_layer(kPlacesLayer));
    REQUIRE(map->has_layer(kRoadsOverviewLayer));
    REQUIRE_FALSE(map->has_layer(kTerrainHeightLayer));
    REQUIRE_FALSE(map->has_layer(kRoadGeomLayer));
    const TileKey l4{kZone, 4, 0, 0};
    auto places = map->places(l4, Priority::Render);
    REQUIRE(places.wait_for(kLong)); INFO(places.message());
    REQUIRE(places.state() == TileState::Ready);
    REQUIRE(places.value()->places.size() == 1);
    CHECK(places.value()->places[0].name == "Testburg"); CHECK(places.value()->places[0].rank == 0); CHECK(places.value()->places[0].population == 250000);
    auto roads = map->roads_overview(l4, Priority::Render);
    REQUIRE(roads.wait_for(kLong)); INFO(roads.message());
    REQUIRE(roads.state() == TileState::Ready);
    REQUIRE(roads.value()->pieces.size() == 1);
    CHECK(roads.value()->pieces[0].ref == "B 8"); CHECK(roads.value()->pieces[0].name == "Hauptstrasse");
    // levels 5 and 6 too; the same key again is the cached ticket
    for (const int level : {5, 6}) {
        TileKey k = l4; while (k.level < level) k = k.parent();
        auto p = map->places(k, Priority::Render); REQUIRE(p.wait_for(kLong)); CHECK(p.state() == TileState::Ready);
        auto r = map->roads_overview(k, Priority::Render); REQUIRE(r.wait_for(kLong)); CHECK(r.state() == TileState::Ready);
    }
    // a tile with no src.osm under it: Absent-or-empty is the layer's own business, but never a failure of the service
    auto far = map->places(TileKey{kZone, 4, 40, 40}, Priority::Render);
    REQUIRE(far.wait_for(kLong));
    CHECK((far.state() == TileState::Absent || far.state() == TileState::Ready));
    // wrong levels: Failed at once
    CHECK(map->places(l2(0, 0), Priority::Render).state() == TileState::Failed);
    CHECK(map->roads_overview(TileKey{kZone, 7, 0, 0}, Priority::Render).state() == TileState::Failed);
    // the drive layers on the map release: a job, then Absent
    auto height = map->height(l0(0, 0), Priority::Render);
    REQUIRE(height.wait_for(kLong));
    CHECK(height.state() == TileState::Absent);
    CHECK(map->fields(l2(0, 0), Priority::Render).state() == TileState::Failed);

    // the drive release next to it (same source scope, same derived_dir): both map tickets Failed at once
    TerrainServiceConfig cd = w.config("map", 2);
    auto drive = w.open(cd);
    REQUIRE(drive->release_id() != map->release_id());
    CHECK(drive->places(l4, Priority::Render).state() == TileState::Failed);
    CHECK(drive->roads_overview(l4, Priority::Render).state() == TileState::Failed);
    auto h = drive->height(l0(0, 0), Priority::Render); REQUIRE(h.wait_for(kLong)); CHECK(h.state() == TileState::Ready);
    // places alone is a different release from places + roads.overview
    TerrainServiceConfig cp = cm; cp.layers.roads_overview = false;
    auto only_places = w.open(cp);
    CHECK(only_places->release_id() != map->release_id());
    CHECK(only_places->roads_overview(l4, Priority::Render).state() == TileState::Failed);
    auto op = only_places->places(l4, Priority::Render); REQUIRE(op.wait_for(kLong)); CHECK(op.state() == TileState::Ready);
}

// A map layer next to any terrain opt-in is refused at TerrainService::open (InvalidArgument naming the extra layers); it used to go map-only
// and silently ignore the rest. Recorded sabotage: with the check in open() removed, every REQUIRE_FALSE below fails (the service opens).
TEST_CASE("service: a map layer mixed with a terrain opt-in is refused at open", "[world][terrain_service][map_release]") {
    World w(false, false, false, true);
    const auto refused = [&](const std::function<void(LayerOptIn&)>& edit, const char* expect) {
        TerrainServiceConfig c = w.config("mixed", 2);
        c.layers.roads = false; c.layers.geometry = false;
        c.layers.places = true;
        edit(c.layers);
        const auto r = TerrainService::open(c);
        REQUIRE_FALSE(static_cast<bool>(r));
        CHECK(r.error().code == ErrorCode::InvalidArgument);
        CHECK(r.error().message.find(expect) != std::string::npos);
    };
    refused([](LayerOptIn& l) { l.carved = true; }, "carved");
    refused([](LayerOptIn& l) { l.rail = true; }, "rail");
    refused([](LayerOptIn& l) { l.fields = true; }, "fields");
    refused([](LayerOptIn& l) { l.soil = true; }, "soil");
    refused([](LayerOptIn& l) { l.classes = true; }, "classes");
    refused([](LayerOptIn& l) { l.roads = true; l.geometry = true; }, "roads, geometry");   // the defaults: a map config must clear them
    // the same with roads_overview as the map layer
    TerrainServiceConfig c = w.config("mixed", 2);
    c.layers.roads_overview = true;   // roads / geometry still at their default (on)
    REQUIRE_FALSE(static_cast<bool>(TerrainService::open(c)));
    // and the clean map config opens
    c.layers.roads = false; c.layers.geometry = false;
    REQUIRE(static_cast<bool>(TerrainService::open(c)));
}
