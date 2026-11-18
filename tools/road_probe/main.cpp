#include "g2m/layer/road_graph_tile.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_attributes.h"
#include "g2m/layer/road_profile.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/road_underpass.h"
#include "g2m/layer/road_dem_dependencies.h"
#include "g2m/layer/derive_terrain.h"
#include "g2m/core/det_math.h"
#include "g2m/server/tile_store.h"
#include <chrono>
#include <fstream>
#include <iostream>
#include <iomanip>
#include "g2m/core/geo/utm.h"
#include <string_view>
#include <map>
#include <algorithm>
using namespace g2m;
namespace {
// --geom-declines (ROADS stage 12, diagnostic): every roads.geom tile of a scope; counts the stretch declines by message
// (digits folded to N so "band width 22500 mm" groups) and the cross-section declines by code.
int geom_declines(int argc, char** argv) {
    if (argc != 4) { std::cerr << "usage: g2m_road_probe --geom-declines DERIVED_STORE SCOPE\n"; return 1; }
    TileStoreConfig cfg; cfg.dir = argv[2]; cfg.read_only = true;
    auto store = TileStore::open(cfg); if (!store) { std::cerr << store.error().message << '\n'; return 1; }
    const std::string scope = argv[3];
    auto index = (*store)->index(scope); if (!index) { std::cerr << index.error().message << '\n'; return 1; }
    std::map<std::string, std::uint64_t> declines, xs; std::uint64_t tiles = 0, entries = 0, profiled = 0;
    for (const auto& e : *index) {
        if (e.layer != kRoadGeomLayer) continue;
        auto tile = (*store)->get({scope, e.layer, e.key}); if (!tile || !*tile) { std::cerr << "read failed\n"; return 1; }
        const auto body = decode_body((*tile)->body); if (!body) { std::cerr << body.error().message << '\n'; return 1; }
        const auto geom = decode_road_geom(*body); if (!geom) { std::cerr << geom.error().message << '\n'; return 1; }
        ++tiles;
        for (const auto& en : geom->entries) {
            ++entries; if (en.profile) ++profiled;
            if (en.decline) {
                std::string m = en.decline->message, f; for (std::size_t i = 0; i < m.size(); ++i) {
                    if (m[i] >= '0' && m[i] <= '9') { f += 'N'; while (i + 1 < m.size() && ((m[i + 1] >= '0' && m[i + 1] <= '9') || m[i + 1] == '.')) ++i; }
                    else f += m[i]; }
                ++declines["code " + std::to_string(static_cast<int>(en.decline->code)) + " " + f];
            }
            if (en.cross_section_decline) ++xs["xs code " + std::to_string(static_cast<int>(en.cross_section_decline->code))];
        }
    }
    std::cout << "tiles " << tiles << " entries " << entries << " profiled " << profiled << '\n';
    for (const auto& [k, n] : declines) std::cout << n << "\t" << k << '\n';
    for (const auto& [k, n] : xs) std::cout << n << "\t" << k << '\n';
    return 0;
}
// --geom-deps (ROADS stage 11, diagnostic): for each roads.geom target, resolve its staged dependency set the way the
// server does (discovery stages over the baked derived store: present = a row under the release scope, absent = none),
// and print every absent input with the helper that names it, plus whether the raw DEM exists in the source store.
int geom_deps(int argc, char** argv) {
    if (argc != 7) {
        std::cerr << "usage: g2m_road_probe --geom-deps DERIVED_STORE RELEASE_SCOPE SOURCE_STORE SOURCE_SCOPE KEYS_FILE\n"
                     "  KEYS_FILE: one packed level-2 tile key per line\n"; return 1;
    }
    TileStoreConfig dcfg; dcfg.dir = argv[2]; dcfg.read_only = true;
    auto derived = TileStore::open(dcfg); if (!derived) { std::cerr << derived.error().message << '\n'; return 1; }
    TileStoreConfig scfg; scfg.dir = argv[4]; scfg.read_only = true;
    auto source = TileStore::open(scfg); if (!source) { std::cerr << source.error().message << '\n'; return 1; }
    const std::string scope = argv[3], source_scope = argv[5];
    std::ifstream keys(argv[6]); if (!keys) { std::cerr << "cannot open keys file\n"; return 1; }
    const auto fetch = [&](const InputTileRef& ref) -> Result<InputTile> {
        InputTile in; in.ref = ref;
        auto tile = (*derived)->get({scope, ref.layer, ref.key}); if (!tile) return tile.error();
        if (*tile) { in.header = std::move((*tile)->header); in.body = std::move((*tile)->body); }
        return in;
    };
    const auto decode = [](const InputTile& in) -> Result<RoadGraphTile> {
        const auto body = decode_body(in.body); if (!body) return body.error();
        return decode_road_graph(*body);
    };
    RoadGeomDeriver deriver; ElevBaseDeriver elevation; std::string line;
    while (std::getline(keys, line)) {
        if (line.empty() || line == "\r") continue;
        const auto key = TileKey::unpack(std::stoull(line));
        if (!key || key->level != 2) { std::cerr << "bad key " << line << '\n'; return 1; }
        std::cout << "target key=" << key->packed() << " x=" << key->x << " y=" << key->y;
        std::vector<InputTile> inputs;
        for (const auto& ref : deriver.inputs_for(*key)) {
            auto in = fetch(ref); if (!in) { std::cerr << in.error().message << '\n'; return 1; } inputs.push_back(std::move(*in)); }
        if (!inputs.front().header) { std::cout << " graph=absent\n"; continue; }
        std::size_t stages = 0;
        for (; stages < deriver.discovery_stages(); ++stages) {
            const auto extra = deriver.additional_inputs_for({*key, 0, inputs});
            if (!extra) { std::cout << " discovery_error=" << extra.error().message; break; }
            std::size_t added = 0;
            for (const auto& ref : *extra) {
                if (std::find_if(inputs.begin(), inputs.end(), [&](const auto& in) { return in.ref == ref; }) != inputs.end()) continue;
                auto in = fetch(ref); if (!in) { std::cerr << in.error().message << '\n'; return 1; }
                inputs.push_back(std::move(*in)); ++added;
            }
            std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; });
            if (!added) break;
        }
        const auto target_in = std::find_if(inputs.begin(), inputs.end(), [&](const auto& in) {
            return in.ref.layer == kRoadGraphLayer && in.ref.key == *key; });
        const auto tile = decode(*target_in); if (!tile) { std::cerr << tile.error().message << '\n'; return 1; }
        std::vector<RoadGraphTile> present;
        for (const auto& in : inputs)
            if (in.ref.layer == kRoadGraphLayer && in.ref.key != *key && in.header) {
                auto t = decode(in); if (!t) { std::cerr << t.error().message << '\n'; return 1; }
                present.push_back(std::move(*t));
            }
        std::vector<const RoadGraph*> graphs{&tile->graph};
        for (const auto& t : present) graphs.push_back(&t.graph);
        const auto context = merge_road_graphs(graphs); if (!context) { std::cerr << context.error().message << '\n'; return 1; }
        const auto margin = road_dem_dependencies(tile->graph, key->zone);
        const auto far = road_bridge_dependencies(tile->graph, *context, key->zone, &*key, 0);
        const auto walk = road_bridge_dependencies(tile->graph, *context, key->zone, &*key);
        const auto portal = road_portal_dependencies(tile->graph, *context, key->zone, &*key);
        const auto component = road_component_dependencies(tile->graph, *context, key->zone, &*key);
        if (!margin || !far || !walk || !portal || !component) { std::cerr << "dependency helper failed\n"; return 1; }
        const auto has = [](const std::vector<InputTileRef>& v, const InputTileRef& r) { return std::binary_search(v.begin(), v.end(), r); };
        std::size_t absent = 0, graphs_absent = 0;
        for (const auto& in : inputs) if (!in.header) { if (in.ref.layer == kRoadGraphLayer) ++graphs_absent; else ++absent; }
        std::size_t link_ways = 0;
        for (const auto& way : tile->graph.ways)
            for (const auto& tag : way.tags)
                if (tag.first == "highway" && tag.second.size() > 5 && tag.second.ends_with("_link")) { ++link_ways; break; }
        std::cout << " link_ways=" << link_ways;
        const auto result = deriver.derive({*key, 0, inputs});
        std::cout << " stages=" << stages << " inputs=" << inputs.size() << " absent_dem=" << absent
                  << " absent_context_graphs=" << graphs_absent << " derive=" << (result ? std::string("ok") : result.error().message) << '\n';
        for (const auto& in : inputs) {
            if (in.header || in.ref.layer == kRoadGraphLayer) continue;
            std::string why;
            if (has(*margin, in.ref)) why += "margin,";
            if (has(*far, in.ref)) why += "bridge_far_end,";
            else if (has(*walk, in.ref)) why += "bridge_walk,";
            if (has(*portal, in.ref)) why += "portal,";
            if (has(*component, in.ref)) why += "tunnel_component,";
            if (why.empty()) why = "other,";
            why.pop_back();
            std::size_t raw = 0, raw_total = 0;
            for (const auto& ref : elevation.inputs_for(in.ref.key)) {
                ++raw_total; auto s = (*source)->get({source_scope, ref.layer, ref.key});
                if (!s) { std::cerr << s.error().message << '\n'; return 1; }
                if (*s) ++raw;
            }
            std::cout << "  absent layer=" << in.ref.layer << " key=" << in.ref.key.packed() << " level=" << in.ref.key.level
                      << " x=" << in.ref.key.x << " y=" << in.ref.key.y << " e=" << in.ref.key.min_easting()
                      << " n=" << in.ref.key.min_northing() << " why=" << why << " raw_dem=" << raw << '/' << raw_total << '\n';
        }
    }
    return 0;
}
}
int main(int argc, char** argv) {
    if (argc > 1 && std::string_view(argv[1]) == "--geom-declines") return geom_declines(argc, argv);
    if (argc > 1 && std::string_view(argv[1]) == "--geom-deps") return geom_deps(argc, argv);
    bool exceptions_enabled = false, profiles_enabled = false, underpasses_enabled = false;
    for (int i = 5; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--exceptions" && !exceptions_enabled) exceptions_enabled = true;
        else if (std::string_view(argv[i]) == "--profiles" && !profiles_enabled) profiles_enabled = true;
        else if (std::string_view(argv[i]) == "--underpasses" && !underpasses_enabled) underpasses_enabled = true;
        else { std::cerr << "unknown or repeated option\n"; return 1; }
    }
    // --underpasses (request G-6) prints the census of road_underpass.h over the tile's roads.geom; implies --profiles.
    if (underpasses_enabled) profiles_enabled = true;
    if (argc < 5 || argc > 8) {
        std::cerr << "usage: g2m_road_probe STORE SCOPE TILE_KEY OUTPUT_CSV [--exceptions] [--profiles] [--underpasses]\n"
                     "       g2m_road_probe --geom-deps DERIVED_STORE RELEASE_SCOPE SOURCE_STORE SOURCE_SCOPE KEYS_FILE\n"; return 1;
    }
    const auto key = parse_tile_path(argv[3]);
    if (!key || key->level != 2) { std::cerr << "level-2 tile key required\n"; return 1; }
    TileStoreConfig config; config.dir = argv[1]; config.read_only = true;
    auto store = TileStore::open(config); if (!store) { std::cerr << store.error().message << '\n'; return 1; }
    RoadGraphDeriver deriver; std::vector<InputTile> inputs;
    for (const auto& ref : deriver.inputs_for(*key)) {
        auto tile = (*store)->get({argv[2], ref.layer, ref.key});
        if (!tile) { std::cerr << tile.error().message << '\n'; return 1; }
        InputTile input; input.ref = ref;
        if (*tile) { input.header = std::move((*tile)->header); input.body = std::move((*tile)->body); }
        inputs.push_back(std::move(input));
    }
    if (std::none_of(inputs.begin(), inputs.end(), [](const auto& input) { return input.header.has_value(); })) {
        std::cerr << "no source OSM tiles for scope/target\n"; return 1;
    }
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now(); const auto derived = deriver.derive({*key, 0, inputs});
    const auto graph_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    if (!derived) { std::cerr << derived.error().message << '\n'; return 1; }
    const auto body = decode_body(derived->body); if (!body) { std::cerr << body.error().message << '\n'; return 1; }
    const auto tile = decode_road_graph(*body); if (!tile) { std::cerr << tile.error().message << '\n'; return 1; }
    std::ofstream edges_csv(std::string(argv[4]) + ".edges.csv");
    if (!edges_csv) { std::cerr << "cannot open edges CSV\n"; return 1; }
    edges_csv << "way_id,pair_index,from_node,to_node,bridge,tunnel\n";
    for (const auto& edge : tile->graph.edges) {
        const auto way = std::lower_bound(tile->graph.ways.begin(), tile->graph.ways.end(), edge.way_id,
            [](const auto& w, auto id) { return w.osm_id < id; });
        const auto attrs = resolve_road_attributes(*way); if (!attrs) return 1;
        edges_csv << edge.way_id << ',' << edge.segment_index << ',' << edge.from_node << ',' << edge.to_node
            << ',' << attrs->bridge << ',' << attrs->tunnel << '\n';
    }
    std::ofstream csv(argv[4]); if (!csv) { std::cerr << "cannot open output CSV\n"; return 1; }
    csv << "way_id,highway,rank,refs,min_class_radius_m,median_source_radius_m,owned_edges,reference_ok,stretches,failed_stretches,failed_owned_edges,fitted_length_m,reference_ms,error\n";
    const auto references_begin = Clock::now(); std::size_t accepted = 0; double length = 0;
    const auto builder = RoadReferenceBuilder::make(tile->graph); if (!builder) { std::cerr << builder.error().message << '\n'; return 1; }
    std::map<std::int64_t, std::size_t> owned;
    std::map<std::int64_t, std::vector<std::uint32_t>> owned_pairs;
    for (const auto index : tile->owned_edges) {
        const auto& edge = tile->graph.edges[index]; ++owned[edge.way_id]; owned_pairs[edge.way_id].push_back(edge.segment_index);
    }
    ReferenceFitLimits limits; limits.allow_curvature_exceptions = exceptions_enabled;
    std::size_t exceptions = 0;
    std::size_t total_stretches = 0, failed_stretches = 0, failed_owned_edges = 0;
    std::map<std::string, std::size_t> failures;
    for (const auto& way : tile->graph.ways) {
        const auto start = Clock::now(); const auto parts = builder->fit_stretches(way.osm_id, limits);
        const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (!parts) { std::cerr << parts.error().message << '\n'; return 1; }
        total_stretches += parts->size(); std::size_t failed = 0, local_failed = 0; double fitted_length = 0; std::string reason;
        for (const auto& part : *parts) {
            if (part.reference) { if (part.reference->curvature_exception) ++exceptions; fitted_length += part.reference->length_m; continue; }
            ++failed; ++failures[part.reference.error().message];
            if (reason.empty()) reason = part.reference.error().message;
            for (const auto pair : owned_pairs[way.osm_id])
                if (pair >= part.stretch.start_ref && pair < part.stretch.end_ref) ++local_failed;
        }
        failed_stretches += failed; failed_owned_edges += local_failed; length += fitted_length;
        if (!failed) ++accepted;
        const auto highway = std::find_if(way.tags.begin(), way.tags.end(), [](const auto& tag) { return tag.first == "highway"; });
        const auto attrs = resolve_road_attributes(way); if (!attrs) { std::cerr << attrs.error().message << '\n'; return 1; }
        const auto point = [&](auto id) {
            return std::lower_bound(tile->graph.nodes.begin(), tile->graph.nodes.end(), id,
                [](const auto& n, auto search) { return n.osm_id < search; })->position;
        };
        std::vector<double> radii;
        for (std::size_t i = 1; i + 1 < way.node_ids.size(); ++i) {
            const auto a = point(way.node_ids[i - 1]), b = point(way.node_ids[i]), c = point(way.node_ids[i + 1]);
            const auto ax = (b.x - a.x) / 1000.0, ay = (b.y - a.y) / 1000.0;
            const auto bx = (c.x - b.x) / 1000.0, by = (c.y - b.y) / 1000.0;
            const auto cx = (c.x - a.x) / 1000.0, cy = (c.y - a.y) / 1000.0;
            const auto cross = std::fabs(ax * by - ay * bx);
            if (cross < 1e-8) continue;
            radii.push_back(det::sqrt((ax * ax + ay * ay) * (bx * bx + by * by) * (cx * cx + cy * cy)) / (2 * cross));
        }
        std::sort(radii.begin(), radii.end()); const auto median_radius = radii.empty() ? 0 : radii[radii.size() / 2];
        csv << way.osm_id << ',' << (highway == way.tags.end() ? "" : highway->second) << ',' << way.rank << ',' << way.node_ids.size()
            << ',' << attrs->min_horizontal_radius_m << ',' << median_radius << ',' << owned[way.osm_id] << ',' << (failed == 0) << ',' << parts->size() << ',' << failed << ',' << local_failed
            << ',' << fitted_length << ',' << elapsed << ',' << reason << '\n';
    }
    if (!csv) { std::cerr << "failed writing CSV\n"; return 1; }
    const auto reference_ms = std::chrono::duration<double, std::milli>(Clock::now() - references_begin).count();
    std::cout << "tile=" << to_string(*key) << " nodes=" << tile->graph.nodes.size() << " ways=" << tile->graph.ways.size()
        << " edges=" << tile->graph.edges.size() << " owned=" << tile->owned_edges.size()
        << " graph_body_bytes=" << derived->body.size() << " body_bytes_per_km2=" << derived->body.size() / 1.048576
        << " graph_ms=" << graph_ms << " reference_ok=" << accepted << " reference_km=" << length / 1000
        << " reference_ms=" << reference_ms << " stretches=" << total_stretches << " declined_stretches=" << failed_stretches
        << " curvature_exceptions=" << exceptions << " declined_owned_edges=" << failed_owned_edges << '\n';
    for (const auto& [reason, count] : failures) std::cout << "declined_stretches=" << count << " reason=" << reason << '\n';
    if (profiles_enabled) {
        const auto deps = road_dem_dependencies(tile->graph, key->zone); if (!deps) { std::cerr << deps.error().message << '\n'; return 1; }
        std::vector<HeightTile> heights; heights.reserve(deps->size()); ElevBaseDeriver elevation;
        const auto profile_begin = Clock::now();
        for (const auto& dep : *deps) {
            std::vector<InputTile> raw;
            for (const auto& ref : elevation.inputs_for(dep.key)) {
                auto stored = (*store)->get({argv[2], ref.layer, ref.key});
                if (!stored) { std::cerr << stored.error().message << '\n'; return 1; }
                InputTile input; input.ref = ref;
                if (*stored) { input.header = std::move((*stored)->header); input.body = std::move((*stored)->body); }
                raw.push_back(std::move(input));
            }
            const auto derived_height = elevation.derive({dep.key, 0, raw});
            if (!derived_height) { std::cerr << derived_height.error().message << '\n'; return 1; }
            const auto height_body = decode_body(derived_height->body); if (!height_body) { std::cerr << height_body.error().message << '\n'; return 1; }
            heights.emplace_back(); const auto decoded = decode_height_tile(*height_body, dep.key, heights.back());
            if (!decoded) { std::cerr << decoded.error().message << '\n'; return 1; }
        }
        std::vector<const HeightTile*> views; for (const auto& height : heights) views.push_back(&height);
        const auto dem = RoadDemSampler::make(views); if (!dem) { std::cerr << dem.error().message << '\n'; return 1; }
        std::map<std::string, std::size_t> declined; std::size_t fitted = 0, bridges = 0;
        std::ofstream profiles_csv(std::string(argv[4]) + ".profiles.csv");
        if (!profiles_csv) { std::cerr << "cannot open profiles CSV\n"; return 1; }
        profiles_csv << "way_id,start_ref,end_ref,ok,start_height_m,end_height_m,start_grade,end_grade,error\n";
        RoadProfileLimits profile_limits; profile_limits.reference = limits;
        for (const auto& way : tile->graph.ways) {
            const auto stretches = builder->stretches(way.osm_id); if (!stretches) { std::cerr << stretches.error().message << '\n'; return 1; }
            for (const auto stretch : *stretches) {
                const auto profile = build_road_profile(*builder, *dem, key->zone, way.osm_id, stretch, profile_limits);
                profiles_csv << way.osm_id << ',' << stretch.start_ref << ',' << stretch.end_ref << ',' << bool(profile);
                if (profile) {
                    const auto a = profile->at(0), b = profile->at(profile->reference.length_m);
                    profiles_csv << ',' << a->height_m << ',' << b->height_m << ',' << a->grade << ',' << b->grade << ",\n";
                } else profiles_csv << ",,,,,\"" << profile.error().message << "\"\n";
                if (profile) {
                    ++fitted;
                    if (profile->attributes.bridge) {
                        ++bridges; const auto first = profile->at(0), last = profile->at(profile->reference.length_m);
                        std::cout << "bridge_profile_way=" << way.osm_id << " length_m=" << profile->reference.length_m
                            << " deck_start_m=" << first->height_m << " deck_end_m=" << last->height_m
                            << " start_grade=" << first->grade << " end_grade=" << last->grade
                            << " inferred_start=" << profile->start_anchor_inferred << " inferred_end=" << profile->end_anchor_inferred
                            << " adjusted_start=" << profile->start_anchor_adjusted << " adjusted_end=" << profile->end_anchor_adjusted << '\n';
                    }
                }
                else {
                    const auto count = ++declined[profile.error().message];
                    if (count <= 3) {
                        const auto point = [&](std::uint32_t index) {
                            return std::lower_bound(tile->graph.nodes.begin(), tile->graph.nodes.end(), way.node_ids[index],
                                [](const auto& node, auto id) { return node.osm_id < id; })->position;
                        };
                        const auto a = dem->junction_height(key->zone, point(stretch.start_ref));
                        const auto b = dem->junction_height(key->zone, point(stretch.end_ref));
                        const auto reference = builder->fit_stretch(way.osm_id, stretch, limits);
                        std::cout << "profile_example_way=" << way.osm_id << " start_ref=" << stretch.start_ref
                            << " end_ref=" << stretch.end_ref;
                        if (a && b && reference) std::cout << " length_m=" << reference->length_m
                            << " dem_endpoint_rise_m=" << (static_cast<double>(*b) - *a) / 256
                            << " dem_endpoint_mean_grade=" << (static_cast<double>(*b) - *a) / (256 * reference->length_m);
                        for (const auto index : {stretch.start_ref, stretch.end_ref}) {
                            const auto p = point(index); const auto ll = geo::Utm{}.reverse(key->zone, p.x / 1000.0, p.y / 1000.0);
                            std::cout << std::setprecision(10) << " node=" << way.node_ids[index] << " lat=" << ll.lat << " lon=" << ll.lon;
                        }
                        std::cout << " reason=" << profile.error().message << '\n';
                    }
                }
            }
        }
        const auto geometry = build_road_geom_tile(*tile, *dem, profile_limits);
        if (!geometry) { std::cerr << geometry.error().message << '\n'; return 1; }
        const auto geometry_body = encode_road_geom(*geometry); if (!geometry_body) return 1;
        const auto geometry_bytes = encode_body(*geometry_body); if (!geometry_bytes) return 1;
        const auto geometry_decoded = decode_road_geom(*geometry_body); if (!geometry_decoded) return 1;
        std::cout << "roads_geom_bytes=" << geometry_bytes->size() << " entries=" << geometry->entries.size() << '\n';
        std::cout << "dem_tiles=" << heights.size() << " profile_ok=" << fitted << " bridge_profiles=" << bridges
            << " profile_with_dem_ms=" << std::chrono::duration<double, std::milli>(Clock::now() - profile_begin).count() << '\n';
        for (const auto& [reason, count] : declined) std::cout << "declined_profiles=" << count << " reason=" << reason << '\n';
        if (underpasses_enabled) {
            const auto census = road_underpass_census(*geometry);
            std::cout << "underpass_census ground_entries=" << census.ground_entries << " crossings=" << census.crossings.size()
                << " same_layer=" << census.same_layer << " short_side=" << census.short_side
                << " over_0_3m=" << census.over_threshold << " max_dip_m=" << census.max_dip_m << '\n';
            for (const auto& x : census.crossings) {
                const auto ll = geo::Utm{}.reverse(key->zone, x.x_m, x.y_m);
                std::cout << std::setprecision(10) << "underpass upper_way=" << x.upper_way << " lower_way=" << x.lower_way
                    << " lower_layer=" << x.lower_layer << " lower_tunnel=" << x.lower_tunnel << " station_m=" << x.station_m
                    << " dip_m=" << x.dip_m << " lat=" << ll.lat << " lon=" << ll.lon << '\n';
            }
        }
    }
    return 0;
}
