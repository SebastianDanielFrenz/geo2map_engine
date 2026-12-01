#include "g2m/layer/road_geom_tile.h"
#include "g2m/core/cancel.h"
#include "g2m/layer/stage_timer.h"
#include "g2m/layer/road_dem_dependencies.h"
#include "g2m/layer/road_lane_serving.h"
#include "g2m/layer/road_underpass.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/core/hash.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <set>
namespace g2m {
namespace {
Result<RoadGraphTile> decode_graph_input(const InputTile& graph) {
    if (!graph.header) return make_error(ErrorCode::NotFound, "roads.geom: graph dependency absent");
    if (graph.header->key != graph.ref.key || graph.header->layer != graph.ref.layer || graph.header->layer_version != 1 || graph.header->body_size != graph.body.size() || graph.header->body_hash != content_hash(graph.body))
        return make_error(ErrorCode::Malformed, "roads.geom: graph header mismatch");
    const auto body = decode_body(graph.body); if (!body) return body.error();
    auto tile = decode_road_graph(*body); if (!tile) return tile.error();
    if (tile->key != graph.ref.key) return make_error(ErrorCode::Malformed, "roads.geom: graph key mismatch");
    tile->restrictions.clear(); // roads.geom embeds the encoding-5 graph: no turn restrictions
    return tile;
}
Result<RoadGraphTile> graph_input(const DeriveRequest& request) {
    if (!request.target.valid() || request.target.level != 2) return make_error(ErrorCode::InvalidArgument, "roads.geom: level-2 target required");
    const InputTile* graph = nullptr;
    for (const auto& input : request.inputs) if (input.ref.layer == kRoadGraphLayer && input.ref.key == request.target) {
        if (graph) return make_error(ErrorCode::Malformed, "roads.geom: duplicate graph"); graph = &input;
    }
    if (!graph) return make_error(ErrorCode::NotFound, "roads.geom: graph dependency absent");
    return decode_graph_input(*graph);
}
// Stage 1: DEM tiles under the complete ways plus the roads.graph tiles that hold
// every way incident to their nodes (stretch context), sorted and unique.
Result<std::vector<InputTileRef>> dependencies(const RoadGraphTile& graph, geo::UtmZone zone) {
    auto dem = road_dem_dependencies(graph.graph, zone); if (!dem) return dem.error();
    auto context = road_context_dependencies(graph.graph, zone, &graph.key); if (!context) return context.error();
    dem->insert(dem->end(), context->begin(), context->end()); std::sort(dem->begin(), dem->end());
    return dem;
}
// Stage 2 (decision D35): the stage-1 context tiles found among `inputs` (nullopt while any is still missing, i.e. in
// stage 1 itself; an explicitly absent tile counts as present and adds nothing), merged with the tile graph, give the
// bridge ways incident to the tile's nodes; road_bridge_dependencies names their DEM and their nodes' graph tiles.
Result<std::optional<std::vector<InputTileRef>>> bridge_dependencies(const RoadGraphTile& graph, geo::UtmZone zone,
    std::span<const InputTile> inputs) {
    const auto context_refs = road_context_dependencies(graph.graph, zone, &graph.key); if (!context_refs) return context_refs.error();
    std::vector<RoadGraphTile> tiles;
    for (const auto& ref : *context_refs) {
        const InputTile* found = nullptr;
        for (const auto& input : inputs) if (input.ref == ref) { found = &input; break; }
        if (!found) return std::optional<std::vector<InputTileRef>>{};
        if (!found->header) continue;
        auto tile = decode_graph_input(*found); if (!tile) return tile.error();
        tiles.push_back(std::move(*tile));
    }
    std::vector<const RoadGraph*> graphs{&graph.graph};
    for (const auto& tile : tiles) graphs.push_back(&tile.graph);
    const auto context = merge_road_graphs(graphs); if (!context) return context.error();
    auto bridges = road_bridge_dependencies(graph.graph, *context, zone, &graph.key); if (!bridges) return bridges.error();
    auto portals = road_portal_dependencies(graph.graph, *context, zone, &graph.key); if (!portals) return portals.error();   // 7a-1
    bridges->insert(bridges->end(), portals->begin(), portals->end());
    std::sort(bridges->begin(), bridges->end()); bridges->erase(std::unique(bridges->begin(), bridges->end()), bridges->end());
    return std::optional<std::vector<InputTileRef>>(std::move(*bridges));
}
// Stage 3.. (7a-2): the connected tunnel components the tile's tunnel ways belong to. road_component_dependencies is one
// round of the walk over the context known so far; the roads.graph tiles it names that are not in the context yet extend
// the context (decoded from `inputs` when resolved) and the walk runs again, until a round names no new graph tile. Absent
// from `inputs` = the caller must resolve it first (complete = false, the refs so far are returned, a later stage repeats).
// A pure function of (tile, inputs) once complete: the closure is the component, whatever tile asks.
// `step_of` is one round over the context known so far: road_component_dependencies (tunnels, 7a-2) or lane_surface_dependencies
// (R5 D2, the lane-surface ring).
// The closure round cap (ROADS 2026-11-25): a hit is a LimitExceeded tile error, never a fallback. It moves into de.json
// ("closure.max_rounds") at R6 together with the golden re-record (de.json is hashed into the config; the patch is kept with the
// R6 list). In served derivation the 32 discovery stages bind first (docs/pipeline/roads.md, "Dependency caps").
constexpr int kRoadClosureMaxRounds = 256;
template <class Step>
Result<std::vector<InputTileRef>> closure_dependencies(const RoadGraphTile& graph, std::span<const InputTile> inputs,
    std::span<const InputTileRef> stage_one_context, bool* complete, const Step& step_of, const char* what, RoadClosureMemo* memo = nullptr) {
    // Memo key (see RoadClosureMemo): the target's body hash, then each merged context tile in merge order.
    std::string memo_key; bool memo_ok = memo != nullptr;
    const auto key_part = [&](const InputTile& in) {
        if (!in.header) { memo_ok = false; return; }
        memo_key += std::to_string(in.ref.key.level); memo_key += ',';
        memo_key += std::to_string(in.ref.key.x); memo_key += ','; memo_key += std::to_string(in.ref.key.y); memo_key += ':';
        memo_key.append(reinterpret_cast<const char*>(in.header->body_hash.data()), in.header->body_hash.size()); memo_key += ';';
    };
    if (memo_ok) {
        memo_key = what; memo_key += '|';
        const InputTile* self = nullptr;
        for (const auto& input : inputs) if (input.ref.layer == kRoadGraphLayer && input.ref.key == graph.key) { self = &input; break; }
        if (!self) memo_ok = false; else key_part(*self);
        memo_key += '|';
    }
    std::set<InputTileRef> known(stage_one_context.begin(), stage_one_context.end());
    std::vector<RoadGraphTile> tiles;
    for (const auto& ref : stage_one_context) {
        if (ref.layer != kRoadGraphLayer) continue;
        const InputTile* found = nullptr;
        for (const auto& input : inputs) if (input.ref == ref) { found = &input; break; }
        if (!found) { *complete = false; return std::vector<InputTileRef>{}; }
        if (!found->header) continue;
        auto tile = decode_graph_input(*found); if (!tile) return tile.error();
        tiles.push_back(std::move(*tile));
        if (memo_ok) key_part(*found);
    }
    // Every ref any round named (ROADS R6 bake, 2026-11-27): a round over a larger context may name fewer tiles than the one before
    // (the surface plan's components change as the context grows), but the server has resolved every tile an earlier round named
    // and the context below already holds its graph; returning only the last round's refs made the derive's expected set one
    // short of the inputs ("incomplete dependency set"). The union is what the walk read, and equals the last round's refs
    // whenever the rounds only grow.
    std::set<InputTileRef> named;
    const auto all_named = [&]() { return std::vector<InputTileRef>(named.begin(), named.end()); };
    for (int round = 0; round < kRoadClosureMaxRounds; ++round) {
        if (cancel_requested()) return cancelled_error();   // item K: between rounds
        std::vector<InputTileRef> refs;
        bool hit = false;
        if (memo_ok) {
            std::lock_guard lock(memo->mu);
            const auto it = memo->rounds.find(memo_key);
            if (it != memo->rounds.end()) { refs = it->second.refs; hit = true; ++memo->hits; }
        }
        if (!hit) {
            std::vector<const RoadGraph*> graphs{&graph.graph};
            for (const auto& tile : tiles) graphs.push_back(&tile.graph);
            const auto context = merge_road_graphs(graphs); if (!context) return context.error();
            auto step = step_of(*context); if (!step) return step.error();
            refs = std::move(*step);
            if (memo_ok) {
                std::lock_guard lock(memo->mu);
                ++memo->misses;
                if (memo->rounds.size() >= RoadClosureMemo::kMax) memo->rounds.clear();
                memo->rounds[memo_key] = RoadClosureMemo::Entry{graph.key, refs};
            }
        }
        named.insert(refs.begin(), refs.end());
        bool progress = false, missing = false;
        for (const auto& ref : refs) {
            if (ref.layer != kRoadGraphLayer || !known.insert(ref).second) continue;
            progress = true;
            const InputTile* found = nullptr;
            for (const auto& input : inputs) if (input.ref == ref) { found = &input; break; }
            if (!found) { missing = true; continue; }
            if (!found->header) continue;
            auto tile = decode_graph_input(*found); if (!tile) return tile.error();
            tiles.push_back(std::move(*tile));
            if (memo_ok) key_part(*found);
        }
        if (missing) { *complete = false; return all_named(); }
        if (!progress) return all_named();
    }
    return dependency_cap_error("roads.geom", "closure rounds", std::string(what) + " closure did not converge");
}
Result<std::vector<InputTileRef>> component_dependencies(const RoadGraphTile& graph, geo::UtmZone zone, std::span<const InputTile> inputs,
    std::span<const InputTileRef> stage_one_context, bool* complete, RoadClosureMemo* memo) {
    return closure_dependencies(graph, inputs, stage_one_context, complete,
        [&](const RoadGraph& context) { return road_component_dependencies(graph.graph, context, zone, &graph.key); }, "tunnel component", memo);
}
Result<std::vector<InputTileRef>> lane_dependencies(const RoadGraphTile& graph, geo::UtmZone zone, std::span<const InputTile> inputs,
    std::span<const InputTileRef> stage_context, bool* complete, RoadClosureMemo* memo) {
    return closure_dependencies(graph, inputs, stage_context, complete,
        [&](const RoadGraph& context) { return lane_surface_dependencies(graph.graph, context, zone, builtin_road_rules_de(), {}, &graph.key); },
        "lane surface", memo);
}
// The roads.graph tiles holding every way that crosses a segment of the tile's ways (D57, underpass decks); empty with
// the rules' underpass block off. Part of stage 1.
Result<std::vector<InputTileRef>> crossing_dependencies(const RoadGraphTile& graph, geo::UtmZone zone) {
    if (!builtin_road_rules_de().underpass.enabled) return std::vector<InputTileRef>{};
    return road_crossing_dependencies(graph.graph, zone, &graph.key);
}
// Stage 1 plus, once the context is resolved, stage 2: sorted and unique. `crossings_out` (optional) receives the
// crossing tiles (D57), which are part of the set but never of the stretch context.
Result<std::vector<InputTileRef>> all_dependencies(const RoadGraphTile& graph, geo::UtmZone zone, std::span<const InputTile> inputs,
    bool lanes, RoadClosureMemo* memo, bool* complete = nullptr, std::vector<InputTileRef>* context_out = nullptr, std::vector<InputTileRef>* crossings_out = nullptr) {
    std::optional<StageTimer> st;   // stage timers (stage_timer.h): off unless a sink is installed
    st.emplace("deps.stage1");
    auto deps = dependencies(graph, zone); if (!deps) return deps.error();
    st.emplace("deps.bridges"); if (cancel_requested()) return cancelled_error();
    const auto bridges = bridge_dependencies(graph, zone, inputs); if (!bridges) return bridges.error();
    bool is_complete = bridges->has_value();
    if (*bridges) {
        deps->insert(deps->end(), (*bridges)->begin(), (*bridges)->end());
        std::sort(deps->begin(), deps->end()); deps->erase(std::unique(deps->begin(), deps->end()), deps->end());
    }
    st.emplace("deps.tunnel_components"); if (cancel_requested()) return cancelled_error();
    if (is_complete && served_road_completion_options().tunnel_design_floor) {   // 7a-2: the tunnel components of the tile
        const auto stage = *deps;
        const auto components = component_dependencies(graph, zone, inputs, stage, &is_complete, memo); if (!components) return components.error();
        deps->insert(deps->end(), components->begin(), components->end());
        std::sort(deps->begin(), deps->end()); deps->erase(std::unique(deps->begin(), deps->end()), deps->end());
    }
    st.emplace("deps.lane_ring"); if (cancel_requested()) return cancelled_error();
    if (is_complete && lanes) {   // R5 D2: the lane-surface ring, after the tunnel walk
        const auto stage = *deps;
        const auto ring = lane_dependencies(graph, zone, inputs, stage, &is_complete, memo); if (!ring) return ring.error();
        deps->insert(deps->end(), ring->begin(), ring->end());
        std::sort(deps->begin(), deps->end()); deps->erase(std::unique(deps->begin(), deps->end()), deps->end());
    }
    if (complete) *complete = is_complete;
    if (context_out) *context_out = *deps;
    st.emplace("deps.crossings"); if (cancel_requested()) return cancelled_error();
    const auto crossings = crossing_dependencies(graph, zone); if (!crossings) return crossings.error();
    if (crossings_out) *crossings_out = *crossings;
    deps->insert(deps->end(), crossings->begin(), crossings->end());
    std::sort(deps->begin(), deps->end()); deps->erase(std::unique(deps->begin(), deps->end()), deps->end());
    return deps;
}
}
Result<std::vector<InputTileRef>> road_dependency_closure_for_test(const RoadGraphTile& graph, std::span<const InputTile> inputs,
    std::span<const InputTileRef> stage_context, bool* complete, const std::function<Result<std::vector<InputTileRef>>(const RoadGraph&)>& step) {
    return closure_dependencies(graph, inputs, stage_context, complete, step, "test");
}
LayerDesc road_geom_desc() {
    return {{std::string(kRoadGeomLayer), 1}, LayerKind::Baked, kRoadGeomEncoding, 1, level_bit(2),
        {std::string(kRoadGraphLayer), std::string(kElevBaseLayer)}, "complete parametric road profiles and explicit declined stretches"};
}
namespace {
std::string hex_of(const ContentHash& h) { return to_hex(std::span<const std::uint8_t>(h.data(), h.size())); }
// An option value in the config text: integral values as integers, anything else with 17 significant digits.
std::string option_value(double v) {
    if (v > -1e15 && v < 1e15 && static_cast<double>(static_cast<long long>(v)) == v) return std::to_string(static_cast<long long>(v));
    char buf[64]; std::snprintf(buf, sizeof buf, "%.17g", v); return buf;
}
}
std::string road_geom_config_text(const RoadGeomDeriverOptions& options) {
    // xs=1: the cross-section and feature sections (P1); enc=9: junctions, furniture and provenance (P2 slice 8) with
    // tunnel floors (D47) and underpass decks (D56). The
    // rules hash ties a release to the exact de.json bytes (junction and furniture blocks included); every value of the
    // served completion options is part of the text (the relaxed completion limits are code constants, completion=1).
    const auto& rules_hash = builtin_road_rules_de().content_sha256;
    const auto c = served_road_completion_options();
    return "g2m.roads.geom/1 class-policy-2026-10-02 spacing=5 max-samples=2048 iterations=4096 curvature-exceptions=true sloping-plane-r3 approach=32 height-correction=.25 merge-agreement=.5 incline-soft=5 dependency-margin=65 coverage=graph"
        " xs=1 enc=9 rules=de:" + to_hex(std::span<const std::uint8_t>(rules_hash.data(), rules_hash.size())) + " join-bisector=1 context=nodes"
        " junction=1 furniture=1 completion=1 completion-retry=" + option_value(c.retry_spacing_m) + "/" + std::to_string(c.retry_iterations) +
        " completion-abutment=" + option_value(c.abutment_ground_m) + "/" + option_value(c.abutment_path_m) +
        " completion-ground=" + option_value(c.ground_spacing_m) + "/" + option_value(c.ground_ramp_m) + " strict-anchor=1 ring-nesting=2mm"
        " bridge-far-end=1"    // D35: two discovery stages, the DEM and graph tiles of every incident bridge's far end
        " ground-ease=8/0.05"  // D43: ground completion eases contradicting end grades toward the chord in eighths, mismatch <= 0.05
        " corner-fillet=1"     // D44: kerb returns on block corners (radii from the rules), per-corner fallback to sharp
        " width-taper=5"       // D46: a width step between two continuing stubs tapers 1:5
        // D47 (terrain migration phase 4): tunnel floors (spacing/max grade/min radius/chord threshold, 0 = DEM floor
        // for every length) and the accepted-bridge anchors with the walk over every incident bridge edge.
        " tunnel-floor=" + std::string(c.tunnel_floors ? "" : "off/") + option_value(c.tunnel_spacing_m) + "/" + option_value(c.tunnel_max_grade) + "/" + option_value(c.tunnel_min_radius_m) +
        "/chord:" + option_value(c.tunnel_chord_min_length_m) +
        // D65: short tunnels through a bank (open cuts): max length / hump band, chord floor.
        " tunnel-cut=" + option_value(c.tunnel_cut_max_length_m) + "/" + option_value(c.tunnel_cut_hump_min_m) + "/" + option_value(c.tunnel_cut_hump_max_m) +
        " bridge-anchor-reuse=" + (c.bridge_anchor_reuse ? "1" : "0") +
        // D48 (terrain migration phase 5): the walk budget above is 200 m; its DEM and graph reads are covered by the
        // stage-2 squares of this half-width around every node of the incident bridges.
        " bridge-walk-margin=" + std::to_string(kRoadBridgeWalkMarginMm / 1000) +
        // D53-D58: underpass decks (encoding 9, section 8); the parameters are de.json's underpass block (in the rules
        // hash above); crossing-context=1: the roads.graph tiles of every way crossing a tile way's segment (D57);
        // underpass-join: covered crossings at a degree-two way boundary give both ways the node's rim-chord plane, the
        // crossing tiles adding the squares of this half-width (mm) around every tile way's end nodes (D63).
        " underpass=" + std::string(builtin_road_rules_de().underpass.enabled ? "1" : "off") + " crossing-context=1 underpass-tags=D61 underpass-join=D63/" + std::to_string(kRoadUnderpassJoinMarginMm) +
        // D64: a ground stretch under an upper bridge (a higher layer, bridge=*) masks the hump the bare-earth DEM holds there with the lower rim chord and takes its end planes from it.
        " overpass-mask=D64"
        // G2M-024: reference fits keep within half the road width plus a margin of the OSM chord (de.json reference block,
        // percent/mm), else the rounded fallback; the values are in the rules hash too, the token versions the algorithm.
        " reference-chord=G2M-024/" + std::to_string(builtin_road_rules_de().reference.chord_half_width_percent) + "/" +
        std::to_string(builtin_road_rules_de().reference.chord_margin_mm)
        // 7a-1: a tunnel floor end and the ground stretch meeting it take one portal plane (the adjacent ground profile's end,
        // else the approach level); the stage-2 set adds the incident ground ways' DEM and node tiles at every portal.
        + std::string(c.tunnel_portal_anchor ? " portal-anchor=7a1" : "")
        // 7a-2: the tunnel floor is the design floor of the connected tunnel component (clearance + roof, max grade, reach share), the
        // stage-3 set walks the component to its closure; replaces the D47 chord and D65 cut floors above when on.
        + (c.tunnel_design_floor ? " tunnel-design-floor=7a2/" + option_value(c.structure_clearance_m) + "/" + option_value(c.structure_roof_m) + "/" + option_value(c.structure_max_grade) + "/reach:0.9 component-walk=1" : std::string())
        // G2M-032: the added lane of a merge/exit node is full width at the node (no taper to zero under the link's landing).
        + " merge-lane-full=G2M-032 landing-widths=ROADS-3c merge-taper=ROADS-6r non-link-arms=ROADS-7b taper-bed=ROADS-8a landing-curv=ROADS-8a3 ramp-side-join=ROADS-8a4 hint-gap=ROADS-9 fork-role=ROADS-10r"
        // ROADS-12: elev.base outside coverage declines the stretches that need it; loop ways and over-wide bands decline the stretch.
        " geom-edge=ROADS-12"
        // ROADS-14: at a landed lane-add node the through pair's residual counts the added lanes at full width (gap-checked).
        " landed-align=ROADS-14"
        // ROADS-16: a landing's centre correction on a stretch whose ramps are scaled uses the served lengths (gap-checked).
        " landed-centre=ROADS-16"
        // R5: lane surfaces (encoding 11) with the lane rule files' bytes (lane graph + surface plan + profile block, marking table,
        // section-9 limits) and the ring walk to 2 * component_max_extent_m + shared_max_m.
        + (options.lane_surfaces ? " lane-surfaces=R5 lane-graph=" + hex_of(builtin_lane_graph_rules_de().content_sha256) +
            " markings=" + hex_of(builtin_marking_table_de().content_sha256) +
            " lane-limits=" + hex_of(builtin_lane_surface_limits_de().content_sha256) + " lane-ring=R5D2" : std::string());
}
ContentHash RoadGeomDeriver::config_hash() const { return Sha256::of(road_geom_config_text(options_)); }
std::vector<InputTileRef> RoadGeomDeriver::inputs_for(const TileKey& target) const {
    if (!target.valid() || target.level != 2) return {}; return {{std::string(kRoadGraphLayer), target}};
}
Result<std::vector<InputTileRef>> RoadGeomDeriver::additional_inputs_for(const DeriveRequest& request) const {
    StageTimer discover("discover");
    std::optional<StageTimer> st; st.emplace("discover.decode_graph");
    const auto graph = graph_input(request); if (!graph) return graph.error();
    st.reset();
    auto deps = all_dependencies(*graph, request.target.zone, request.inputs, options_.lane_surfaces, memo_.get());
    if (!deps && deps.error().code == ErrorCode::Cancelled) {   // item K: a cancelled request leaves none of its rounds behind
        std::lock_guard lock(memo_->mu);
        for (auto it = memo_->rounds.begin(); it != memo_->rounds.end();) it = it->second.target == request.target ? memo_->rounds.erase(it) : std::next(it);
    }
    return deps;
}
Result<DeriveResult> RoadGeomDeriver::derive(const DeriveRequest& request) const {
    StageTimer whole("derive");
    struct MemoRelease {   // the request ends here: drop this target's rounds (a later request recomputes them, keyed the same way)
        RoadClosureMemo& memo; TileKey target;
        ~MemoRelease() { std::lock_guard lock(memo.mu); for (auto it = memo.rounds.begin(); it != memo.rounds.end();) it = it->second.target == target ? memo.rounds.erase(it) : std::next(it); }
    } memo_release{*memo_, request.target};
    std::optional<StageTimer> st;   // stage timers (stage_timer.h): off unless a sink is installed
    st.emplace("derive.decode_graph");
    const auto graph = graph_input(request); if (!graph) return graph.error();
    st.emplace("derive.dependencies");
    bool complete = false;
    std::vector<InputTileRef> context_refs, crossing_refs;
    auto expected = all_dependencies(*graph, request.target.zone, request.inputs, options_.lane_surfaces, memo_.get(), &complete, &context_refs, &crossing_refs);
    if (!expected) return expected.error();
    if (!complete) return dependency_cap_error("roads.geom", "discovery stages", "incomplete dependency set");   // served: the stage budget ran out
    expected->push_back({std::string(kRoadGraphLayer), request.target}); std::sort(expected->begin(), expected->end());
    if (request.inputs.size() != expected->size()) return make_error(ErrorCode::InvalidArgument, "roads.geom: incomplete dependency set");
    st.emplace("derive.decode_inputs");
    std::set<InputTileRef> seen; std::vector<HeightTile> heights; std::vector<RoadGraphTile> context_tiles, crossing_tiles;
    std::optional<VerticalDatum> datum, known_datum; std::size_t bytes = 0;
    std::vector<TileKey> absent_graph;   // the lane plan's coverage edge (ROADS ruling 2026-11-25, 2b)
    for (const auto& input : request.inputs) {
        if (cancel_requested()) return cancelled_error();
        if (!std::binary_search(expected->begin(), expected->end(), input.ref) || !seen.insert(input.ref).second)
            return make_error(ErrorCode::Malformed, "roads.geom: unexpected or duplicate dependency");
        if (input.body.size() > kMaxBodyRawSize - bytes) return dependency_cap_error("roads.geom", "input bytes", "input byte budget"); bytes += input.body.size();
        // A context graph tile outside the release's coverage is explicitly absent: no way is known there.
        if (input.ref.layer == kRoadGraphLayer && input.ref.key != request.target && !input.header) { absent_graph.push_back(input.ref.key); continue; }
        // Stage 12-1: an elev.base tile the release's coverage excludes is explicitly absent. The sampler reports it as missing,
        // and only the stretches (and completion walks) that need it decline; the rest of the tile builds. Inside coverage
        // an absent DEM tile stays a hard error (never a silently clipped profile from a store or timing gap).
        if (!input.header && input.outside_coverage && input.ref.layer == kElevBaseLayer) continue;
        if (!input.header) return make_error(ErrorCode::NotFound, "roads.geom: required dependency absent");
        if (input.header->key != input.ref.key || input.header->layer != input.ref.layer || input.header->layer_version != 1 || input.header->body_size != input.body.size() || input.header->body_hash != content_hash(input.body))
            return make_error(ErrorCode::Malformed, "roads.geom: dependency header mismatch");
        if (input.ref.layer == kRoadGraphLayer) {
            if (input.ref.key == request.target) continue;
            auto tile = decode_graph_input(input); if (!tile) return tile.error();
            const bool in_context = std::binary_search(context_refs.begin(), context_refs.end(), input.ref);
            if (std::binary_search(crossing_refs.begin(), crossing_refs.end(), input.ref)) crossing_tiles.push_back(in_context ? *tile : std::move(*tile));
            if (in_context) context_tiles.push_back(std::move(*tile));
            continue;
        }
        const VerticalDatum input_datum = input.header->datum;
        if (input_datum != VerticalDatum::DHHN2016 && input_datum != VerticalDatum::EGM2008 &&
            input_datum != VerticalDatum::Unspecified)
            return make_error(ErrorCode::Unsupported, "roads.geom: unknown elevation datum");
        if (input_datum != VerticalDatum::Unspecified) {
            if (known_datum && *known_datum != input_datum)
                return make_error(ErrorCode::Malformed, "roads.geom: mixed elevation datums");
            known_datum = input_datum;
        }
        if (!datum || input_datum == VerticalDatum::Unspecified)
            datum = input_datum;
        const auto body = decode_body(input.body); if (!body) return body.error();
        heights.emplace_back(); const auto decoded = decode_height_tile(*body, input.ref.key, heights.back()); if (!decoded) return decoded.error();
        for (auto& height : heights.back().h) if (height != kHeightNoData) {
            const auto adjusted = static_cast<std::int64_t>(height) + input.header->height_offset;
            if (adjusted <= std::numeric_limits<std::int32_t>::min() || adjusted > std::numeric_limits<std::int32_t>::max())
                return make_error(ErrorCode::LimitExceeded, "roads.geom: elevation offset overflow");
            height = static_cast<std::int32_t>(adjusted);
        }
    }
    st.emplace("derive.merge_graphs"); if (cancel_requested()) return cancelled_error();
    std::vector<const RoadGraph*> graphs{&graph->graph};
    for (const auto& tile : context_tiles) graphs.push_back(&tile.graph);
    const auto context = merge_road_graphs(graphs); if (!context) return context.error();
    // D57: the crossing graph, the tile graph plus every way crossing one of its segments (never part of the context).
    std::vector<const RoadGraph*> crossing_graphs{&graph->graph};
    for (const auto& tile : crossing_tiles) crossing_graphs.push_back(&tile.graph);
    const auto crossings = merge_road_graphs(crossing_graphs); if (!crossings) return crossings.error();
    RoadUnderpassOptions underpass; underpass.enabled = true; underpass.crossings = &*crossings;
    std::vector<const HeightTile*> views; for (const auto& height : heights) views.push_back(&height);
    st.emplace("derive.dem_sampler"); if (cancel_requested()) return cancelled_error();
    const auto dem = RoadDemSampler::make(views); if (!dem) return dem.error();
    RoadProfileLimits limits; limits.reference.allow_curvature_exceptions = true;
    std::sort(absent_graph.begin(), absent_graph.end());
    RoadLaneSurfaceOptions lanes; lanes.enabled = options_.lane_surfaces; lanes.absent_graph_tiles = absent_graph;
    st.emplace("derive.build_tile"); if (cancel_requested()) return cancelled_error();
    const auto geometry = build_road_geom_tile(*graph, *dem, limits, &*context, builtin_road_rules_de(), served_road_completion_options(),
        nullptr, underpass, lanes);
    if (!geometry) return geometry.error();
    st.emplace("derive.encode"); if (cancel_requested()) return cancelled_error();
    const auto body = encode_road_geom(*geometry); if (!body) return body.error();
    auto encoded = encode_body(*body); if (!encoded) return encoded.error();
    return DeriveResult{std::move(*encoded), datum.value_or(VerticalDatum::None), 0};
}
}
