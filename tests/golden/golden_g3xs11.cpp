// tests/golden/golden_g3xs11.cpp - G3xs11 golden hashes (ROADS R6, 2026-11-27): roads.geom as served by default since R6
// (lane surfaces on, encoding 11) over the committed OSM fixtures of G3xs (frankfurt_hoechst and hoechst_a66). Unlike G3xs
// (golden_g3xs.cpp, the builder with lane surfaces off: the encoding-10 pin), the tile comes from the real
// RoadGeomDeriver{} (its default options) through the server protocol - inputs_for, additional_inputs_for until nothing
// new (so the lane-surface ring walk runs), derive - with the same flat 100 m DEM.
//
// Per fixture: the FNV-1a 64 of every level-2 tile's served body (which holds the lane-surface section), a tile-list hash
// and one hash over which entries carry a lane record (way id, stretch refs, record present; count = records). Guards: every tile must be encoding 11, and the fixture's first tile derived with RoadGeomDeriverOptions{false}
// must give exactly G3xs's builder bytes, so the switch-off path stays tied to the G3xs pin. testdata/golden/g3xs11_golden.txt.

#include "golden.h"

#include "road_fixture.h"

#include "g2m/core/hash.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_graph_tile.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/layer/tile_container.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>
#include <vector>

namespace g2m_golden {
namespace {

using g2m::Fnv1a64;

[[noreturn]] void fail(const std::string& what) {
    std::fprintf(stderr, "golden g3xs11: %s\n", what.c_str());
    std::abort();
}

g2m::InputTile input_tile(std::string layer, const g2m::TileKey& key, const g2m::TileBody& body, g2m::VerticalDatum datum) {
    g2m::InputTile out; out.ref = {std::move(layer), key};
    auto bytes = g2m::encode_body(body); if (!bytes) fail("encode_body: " + bytes.error().message);
    out.body = std::move(*bytes);
    g2m::TileHeader h; h.layer = out.ref.layer; h.layer_version = 1; h.key = key; h.datum = datum;
    h.body_size = out.body.size(); h.body_hash = g2m::content_hash(out.body); out.header = h;
    return out;
}

// The server protocol over `world` with a flat 100 m DEM (fill_dem's default); returns the served body bytes.
std::vector<std::uint8_t> served_body(const g2m::RoadGraph& world, const g2m::TileKey& target, const g2m::RoadGeomDeriver& deriver) {
    using namespace g2m;
    std::vector<InputTile> inputs;
    const auto resolve = [&](const InputTileRef& ref) {
        if (ref.layer == kRoadGraphLayer) {
            auto g = select_road_graph_tile(world, ref.key); if (!g) fail("graph tile: " + g.error().message);
            auto body = encode_road_graph(*g); if (!body) fail("encode graph: " + body.error().message);
            return input_tile(ref.layer, ref.key, *body, VerticalDatum::None);
        }
        HeightTile t; t.key = ref.key; g2m_test::fill_dem(t, {});
        auto body = encode_height_tile(t); if (!body) fail("encode height: " + body.error().message);
        return input_tile(ref.layer, ref.key, *body, VerticalDatum::DHHN2016);
    };
    for (const auto& ref : deriver.inputs_for(target)) inputs.push_back(resolve(ref));
    const auto sort_inputs = [&] { std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; }); };
    sort_inputs();
    for (std::size_t stage = 0; stage < deriver.discovery_stages(); ++stage) {
        const auto more = deriver.additional_inputs_for({target, 0, inputs}); if (!more) fail("additional_inputs_for: " + more.error().message);
        std::size_t added = 0;
        for (const auto& ref : *more) {
            if (std::any_of(inputs.begin(), inputs.end(), [&](const auto& in) { return in.ref == ref; })) continue;
            inputs.push_back(resolve(ref)); ++added;
        }
        sort_inputs();
        if (added == 0) break;
    }
    const auto result = deriver.derive({target, 0, inputs}); if (!result) fail("derive: " + result.error().message);
    return result->body;
}

void fixture(std::vector<Entry>& out, const std::string& name, const std::string& file) {
    const auto data = g2m_test::read_osm_fixture(std::string(G2M_SOURCE_DIR) + "/testdata/fixtures/osm/" + file);
    auto world = g2m::build_road_graph(data, g2m_test::kZone32N);
    if (!world) fail(name + ": graph: " + world.error().message);
    std::set<g2m::TileKey> keys;
    for (const auto& node : world->nodes) {
        const auto key = g2m::tile_key_at(g2m_test::kZone32N, 2, static_cast<double>(node.position.x) / 1000.0, static_cast<double>(node.position.y) / 1000.0);
        if (key) keys.insert(*key);
    }
    const g2m::RoadGeomDeriver deriver;   // the default options: lane surfaces on since ROADS R6
    if (!g2m::RoadGeomDeriverOptions{}.lane_surfaces) fail("the default RoadGeomDeriverOptions has lane surfaces off");
    Fnv1a64 tiles_hash; std::uint64_t tiles = 0;
    Fnv1a64 lanes_hash; std::uint64_t records = 0;
    bool off_checked = false;
    for (const auto& key : keys) {
        const auto probe = g2m::select_road_graph_tile(*world, key);
        if (!probe || probe->owned_edges.empty()) continue;
        const auto bytes = served_body(*world, key, deriver);
        const auto body = g2m::decode_body(bytes); if (!body) fail(name + ": decode_body: " + body.error().message);
        const auto tile = g2m::decode_road_geom(*body); if (!tile) fail(name + ": decode_road_geom: " + tile.error().message);
        if (tile->encoding != g2m::kRoadGeomEncodingLaneSurfaces) fail(name + ": served tile is not encoding 11");
        if (!off_checked) {
            // The switch-off path is the G3xs builder path, byte for byte.
            const g2m::RoadGeomDeriver off(g2m::RoadGeomDeriverOptions{false});
            const auto off_bytes = served_body(*world, key, off);
            const auto ref = g2m_test::served_geometry_in_tile(*world, key); if (!ref) fail(name + ": g3xs geometry: " + ref.error().message);
            const auto ref_body = g2m::encode_road_geom(*ref); if (!ref_body) fail(name + ": g3xs encode: " + ref_body.error().message);
            const auto ref_bytes = g2m::encode_body(*ref_body); if (!ref_bytes) fail(name + ": g3xs body: " + ref_bytes.error().message);
            if (off_bytes != *ref_bytes) fail(name + ": RoadGeomDeriverOptions{false} differs from the G3xs builder bytes");
            off_checked = true;
        }
        Entry e; e.name = "g3xs11." + name + ".tile." + std::to_string(key.x) + "." + std::to_string(key.y);
        e.count = bytes.size();
        e.hash = Fnv1a64().bytes(bytes.data(), bytes.size()).value();
        out.push_back(std::move(e));
        tiles_hash.i32(key.x).i32(key.y); ++tiles;
        for (std::size_t i = 0; i < tile->entries.size(); ++i) {
            const auto& entry = tile->entries[i];
            const auto* rec = g2m::lane_record_of(*tile, i);
            lanes_hash.i64(entry.way_id).u32(entry.stretch.start_ref).u32(entry.stretch.end_ref).u8(rec ? 1 : 0);
            if (rec) ++records;
        }
        lanes_hash.u64(tile->lane_surfaces.components.size());
    }
    if (!off_checked) fail(name + ": no tile");
    out.push_back({"g3xs11." + name + ".tiles", tiles, tiles_hash.value()});
    out.push_back({"g3xs11." + name + ".lane_records", records, lanes_hash.value()});
}

} // namespace

std::vector<Entry> compute_g3xs11() {
    std::vector<Entry> out;
    fixture(out, "frankfurt_hoechst", "frankfurt_hoechst.osm.pbf");
    fixture(out, "hoechst_a66", "hoechst_a66.osm.pbf");
    Fnv1a64 all; std::uint64_t n = 0;
    for (const Entry& e : out) { all.str(e.name).u64(e.count).u64(e.hash); n += e.count; }
    out.push_back({"all", n, all.value()});
    return out;
}

} // namespace g2m_golden
