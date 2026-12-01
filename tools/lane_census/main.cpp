// tools/lane_census/main.cpp - g2m_lane_census: read-only census of the street fidelity P3 lane graph (road_lane_graph.h, design
// docs/street_fidelity/p3_lane_surface_design.md, vault G2M-037). Diagnostics only; nothing served reads it.
//
//   g2m_lane_census --store DIR --scope SCOPE [--box E0 N0 E1 N1] [--node ID]... [--tmp DIR] [--quiet]
//
// Walks every level-2 tile of the UTM box (zone 32N; each node is counted in the tile that contains it), derives the roads.graph of
// the tile and its eight neighbours, merges them (world node degrees) and runs match_node_lanes on every node where at least two
// distinct ways meet. With --node only the named nodes are printed (the box must contain them). Prints
//
//   LG node E N class arms links roles cost runner_up margin flags
//      arms: in:way/ref,...|out:way/ref,... (each side left to right; at a degree-two node "d2:way,way"); links: from>to+kind per link,
//      a lane as way.counted (counted = index in its travel direction, left to right), "-" for the missing end of a Begin / End,
//      way.* for a Turn's arm; kind c continue, s split, j join, b begin, e end, t turn; roles: way=P|S per arm with a role;
//      margin = runner_up - cost (-1: no runner-up).
//   E10 node reason merge through single ramp kind | lg_primary lg_secondary lg_class e10_side lg_side verdict
//      at every degree-three node: diagnose_merge_node's answer (encoding 10, reason name, kind lane_add / taper / -) next to the
//      matcher's. e10_side: the side of the single arm on which encoding 10 adds the ramp's lanes (L / R, the ramp's side of the
//      through arm); lg_side: the side of the single arm's lanes the secondary arm's Continue/Split/Join links reach (L / R / -).
//      verdict: same / roles (other through arm) / side / kind (taper vs lane add) / - (encoding 10 refused).
//   --wide-lanes: instead, one line per way owned by the tile of its first node whose base cross-section has a counted band wider than
//   5000 mm (owner question, R1 M6):
//   WL way highway oneway max_width_mm width_provenance counted lanes=.. width=.. width:lanes=.. parking shoulder cycleway length_m
//   --surfaces (R2, design 2.3/2.5): one region-wide graph over every L2 tile of the box, plan_road_surfaces on it, raw records:
//   SI node E N secondary primary fork|merge L|R reached nose min_gap fit_failed no_partner sec_ways prim_ways same_way rejoin
//      rejoin_node rejoin_m sec_chain_m prim_chain_m sec_stop_node prim_stop_node sec_stop prim_stop proj_samples proj_invalid
//      bad_projection to_junction junction_node junction_m   (R2c: stop = limit / dead_end / at_grade / partner / missing;
//      R2d: to_junction = a chain stopped at an at-grade node before the nose) cos_node_valid cos_node angle_junction (ROADS P2:
//      the node sample's tangent cosine; angle_junction = below shared_min_cos, flagged a junction, interval kept)
//   OI way L|R from to nodes=a,b,..   (R2c, N1 rule 3: one merged open interval of a way, stations along its refs)
//   SW way highway length claim_start claim_end anchored lane_group truncated component; a claim is
//      relax/offset/nose/taper/claim/boundary_diff/width_diff/relax_zero
//   SC id ways nodes extent truncated min_x min_y max_x max_y ways=a,b,.. nodes=a,b,.. fallback
//   CY way,way,...   (a cycle of the secondary -> primary dependency)
//   FB node reason way   (R2b: a node built by the fallback: no_rejoin / cycle)
//   NODES_MATCHED n; FORK_MERGE_NODES n
//   --geom-box E0 N0 E1 N1 (with --surfaces): WG way highway x,y;x,y;... for every way with a node in that box.
//   --profiles (R3, design 2.4): the --surfaces graph and plan, then LaneProfileSolver::solve per component:
//   PC id ways nodes fallback fork_merge intervals rate_clamped max_knots split_exact i1_rate m1..m5 (margin, "-" unmeasured)
//      w1..w5 (worst way per invariant) shear (shear margin, "-" no shared-overlap stretch) junctions (intervals with outcome junction)
//      tangled (lanes in no group, rule 2) t1..t5 (where the worst value came from, InvariantReport::worst_tag) s1..s5 (station of it on the worst way)
//      order_cycle (the interval dependency order has a cycle) late_writes (parts placed on a way already read as a primary)
//      late_width_writes late_offset_writes (width / offset parts changed after rule 3 read them on a secondary leg)
//      i6_margin i6_tag (1 negative width, 2 fold) i6_way i6_s i6_negative i6_folds   (I6, ROADS V3: the drawn mesh)
//      outer_overlap_landings order_sweeps order_change_m (ROADS ruling V1: sweeps of an interval-order cycle, its last knot change) free_overlap_pairs (V2)
//      nose_moved nose_beyond_claim nose_beyond_claim_max_m (ROADS ruling Z4-claim)
//   PW way highway component max_slope offset_knots scale_start scale_end   (every way of a constructed component)
//   R4 marking table (design 2.6 / 2.7, road_marking_table.h), with --markings:
//   PM component way boundary from_mm to_mm kind row left right   (one marking run; left / right the side keys at its midpoint,
//      a side kind with +f when its change tag forbids crossing)
//   PG component node secondary widest_m hatched points   (one gore area)
//   always: MKSUM components fallback_components fallback_boundaries boundaries runs gaps unmatched open_not_none kind=count/metres...
//      gores hatched forbid_end   (gaps: boundaries whose runs do not tile [0, length]; unmatched: runs no row decided;
//      open_not_none: runs with an open side and a marking; slivers: none runs under 2 m between two runs of one kind);
//      MKFE way boundary   (ROADS ruling 2: up to 10 examples)
//      MKBULGE pre_nose_bulges max_gap_m, MKBX component node secondary_way station gap (the 10 largest; ROADS gore-start
//      ruling: a landing gap above overlap_tol before its monotone opening, an R3 solve defect); --markings: PB per bulge
//      MKSPLIT two_component_ways disagreeing_ways metres   (R5 D2, ROADS ruling 2026-11-25: an anchored way in two solved
//      components; its marking runs switch from the start side's classification to the end side's at the split; a disagreement is
//      the length inside the anchor gap where the two sides classify a boundary differently; gate: 0)
//      MKSPLITC highway ways metres   (by class)   MKSPLITX way highway boundaries metres   (the three worst ways)
//      MKSPLITS shifted_edge_ways N max_m X kind_change_ways N metres Y   (ROADS split47 ruling 2026-11-25: a boundary whose two
//      components give the same kind sequence over the WHOLE way, or the same after dropping an unmarked end run one of them has,
//      only shifts a run edge (C1, a known limitation); any other boundary is a kind change (listed, C2))
//      MKSPLITG shifted_max_m X limit_m Y pass|FAIL kind_change_ways N   (gate: X <= split_shifted_edge_max_mm of the lane-graph limits)
//      MKSPLITD way highway boundary metres gap_m shifted|kinds start_kinds/end_kinds   (every differing boundary)
//      MKSHARE ways_changed N boundaries N metres X start_side_m S end_side_m E   (ROADS C2 ruling 2026-11-26, A/B: the served runs
//      with the per-way gore / open lists against each component's own lists; start_side / end_side = the changed metres on
//      [0, split] / [split, L] of a two-component way, or the whole way of a one-component way under start_side)
//      MKSHAREW way highway components split_m boundary from_m to_m old_kinds/new_kinds   (every changed boundary, at most 200)
//      MKUNMARK landings N with_gore N changed N ways_changed N metres X   (ROADS C2 (ii) ruling 2026-11-26, A/B: the served runs with the table's
//      lane|gore row without if_unmarked against the shipped table; a landing changed when a changed interval overlaps one of its
//      gore samples' facing stations on either way, +-1 m)
//      MKUNMARKC class landings N changed N   (per secondary highway class, landings with gore samples)
//      MKUNMARKL node secondary_way primary_way class fork primary P lane_markings S/P   (every changed landing, at most 200)
//   --geom-out also writes M way boundary from_m to_m kind (the views colour the boundary between the two stations)
//   PI component way partner s partner_s margin highway partner_highway open_n partner_open_n length partner_length free_ov shared_pair (V2)
//      shared_node:r1_class:nonturn/turn:roles... (roles: the node is the start s / end e / middle m of the way, then of the partner)
//      (the closed-side abreast I1 worst pair)
//   PK component way part rule node end taper data_m block_m way_length s:v:d...   (--dump-component ID: every offset part's knots)
//   PT2 component node secondary dd s valid g_free g_cur g_solved d_shift a_sol cos parts v0 dv0 v1 dv1 d_last' d_lo   (--dump-component: the
//      landing trace every 0.25 m from min(d_lo, d_last' - 3) to L_ov + 1, census)
//   PL component node secondary primary fork|merge live node_valid gap_node centre gap_valid min_gap open max_gap invalid rate_clamped
//      nose_valid nose_residual nose_free nose_dshift max_gap_at max_gap_free max_gap_dshift lov_valid lov_i1_margin lov_at
//      (lov: the worst I1 margin over the last metre before L_ov, ruling d_last')   (ruling I5 (ii): a reached nose's
//      solved facing gap at its located open end minus nose_gap_m, the free gap and the primary edge shift there; the same two at
//      the station of max_gap)
//   PN component node secondary clamped need_rate class_rate node_target overlap_m cos_node_valid cos_node cos_last_valid cos_last
//      min_cos angle junction r1_class secondary_highway g_free0 open_m open_rate g_free_mean d_last d_last_loc push_coarse push_loc sec_dir n_arms single_ref
//      (sec_dir: +1 the secondary leaves the node, -1 enters, 0 two-way; single_ref: the single arm of three directional arms carries
//      a secondary ref 1 / not 0 / no single arm -1) ... g_max fo_end fp_end fp_v open_junction angle_junction (ROADS P2': the
//      junction cause, open rate (c) / the plan's node-angle flag) ramp_o ramp_p (ROADS S2: where each ramp-out went when the data
//      reached the chain end, see IntervalNote) cap_o cap_p (ROADS S3: the ramp-out ended at a node of degree >= 3)   (one per live interval rule 3 saw; junction: ruling c)
//   PS component node secondary way highway s_lo s_hi max_shear over_half_m max_edge_rate over_one_m   (one per shared-overlap stretch per way)
//   PT way highway band kind width_mm   (a counted non-parking band outside [min_lane_mm, max_lane_mm] by its own tags)
//   SUM class count; HIST margin bucket count; NEAR count (runner-up within margin_near_percent of the cost); E10SUM reason class count.
#include "g2m/core/det_math.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_graph_tile.h"
#include "g2m/layer/road_lane_graph.h"
#include "g2m/layer/road_lane_profile.h"
#include "g2m/layer/road_lane_serving.h"
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_surface_plan.h"
#include "g2m/server/tile_store.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/layer/tile_container.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/ticket.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <iostream>
#include <map>
#include <mutex>
#include <thread>
#include <atomic>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <string_view>
#include <tuple>
#include <vector>

using namespace g2m;

namespace {
// census only: --profile-rules FILE replaces the builtin lane profile rules (a sensitivity run reads its own copy of the rules file)
LaneProfileRules g_profile_rules;
bool g_profile_rules_set = false;
// census A/B (ROADS ruling B): --landing-old-node solves the gates mode's landings with the pre-B node slope 0; --landings-only skips the
// gates mode's tile loop (only the region solve's landing rows and gates are meaningful then)
bool g_fallback_report = false;   // ROADS R6 item 13: FBR lines per fallback component, report only
bool g_landing_old_node = false, g_landings_only = false, g_landing_no_arc = false, g_landing_free_node_zero = false;
std::int64_t g_find_way = 0;   // --find-way ID: print the first node position (UTM east/north) of that way and nothing else
std::set<std::int64_t> g_dump_components;   // --dump-component: PK knot lines for these components
std::vector<std::pair<std::int64_t, std::int64_t>> g_join_traces;
// census (ROADS R3 evidence): --geom-out FILE writes the new (solved profile) and old (encoding-10 resolve) lane boundaries of every
// component whose bbox meets --geom-box, 1 m samples in world E N; --s16 FILE reads the stage-16 RF lines and prints one SX line
// per landed node, old gore nose vs the new path's note
std::string g_geom_out;
bool g_markings = false;   // --markings: PM / PG lines
bool g_frame = false;      // --frame: R5 ruling 2 scratch census (FR / FRSUM lines)
std::set<std::int64_t> g_frame_dump;   // --frame-dump WAY: FD lines (OSM polyline, served and solver edges) for the DOP sheets
std::string g_s16_in;
std::set<std::int64_t> g_geom_comps;   // --geom-comp: also dump these components   // --join-trace A B: JT lines at the node the two ways share
Result<RoadGraph> derive_graph(TileStore& store, const char* scope, const TileKey& key) {
    RoadGraphDeriver deriver;
    std::vector<InputTile> inputs;
    for (const auto& ref : deriver.inputs_for(key)) {
        auto tile = store.get({scope, ref.layer, ref.key});
        if (!tile) return tile.error();
        InputTile input;
        input.ref = ref;
        if (*tile) { input.header = std::move((*tile)->header); input.body = std::move((*tile)->body); }
        inputs.push_back(std::move(input));
    }
    const auto derived = deriver.derive({key, 0, inputs});
    if (!derived) return derived.error();
    const auto body = decode_body(derived->body);
    if (!body) return body.error();
    auto tile = decode_road_graph(*body);
    if (!tile) return tile.error();
    return std::move(tile->graph);
}
char kind_letter(LaneLinkKind k) {
    switch (k) {
    case LaneLinkKind::Continue: return 'c';
    case LaneLinkKind::Split: return 's';
    case LaneLinkKind::Join: return 'j';
    case LaneLinkKind::Begin: return 'b';
    case LaneLinkKind::End: return 'e';
    case LaneLinkKind::Turn: return 't';
    }
    return '?';
}
std::string lane_text(const Lane& l) {
    if (l.way_id == 0) return "-";
    return std::to_string(l.way_id) + "." + (l.counted == kLaneWholeArm ? std::string("*") : std::to_string(l.counted));
}
std::string arms_text(const NodeLaneGraph& g) {
    std::string s;
    if (g.in_arms.empty() && g.out_arms.empty()) {
        s = "d2:";
        for (std::size_t i = 0; i < g.ends.size(); ++i) s += (i ? "," : "") + std::to_string(g.ends[i].way_id);
        return s;
    }
    s = "in:";
    for (std::size_t i = 0; i < g.in_arms.size(); ++i) s += (i ? "," : "") + std::to_string(g.in_arms[i].way_id) + "/" + std::to_string(g.in_arms[i].ref);
    s += "|out:";
    for (std::size_t i = 0; i < g.out_arms.size(); ++i) s += (i ? "," : "") + std::to_string(g.out_arms[i].way_id) + "/" + std::to_string(g.out_arms[i].ref);
    return s;
}
std::string links_text(const NodeLaneGraph& g) {
    std::string s;
    for (const auto& l : g.links) { if (!s.empty()) s += ' '; s += lane_text(l.from) + ">" + lane_text(l.to) + kind_letter(l.kind); }
    return s.empty() ? "-" : s;
}
std::string roles_text(const NodeLaneGraph& g) {
    std::string s;
    for (const auto& e : g.ends) {
        if (e.role == CarriagewayRole::None) continue;
        if (!s.empty()) s += ',';
        s += std::to_string(e.way_id) + "=" + (e.role == CarriagewayRole::Primary ? "P" : "S");
    }
    return s.empty() ? "-" : s;
}
std::string flags_text(std::uint16_t f) {
    static const char* n[] = {"at_grade", "arm_no_section", "arm_no_direction", "too_many_lanes", "one_side_empty", "pass_through", "not_shared"};
    std::string s;
    for (int i = 0; i < 7; ++i) if (f & (1u << i)) { if (!s.empty()) s += ','; s += n[i]; }
    return s.empty() ? "-" : s;
}
// The matcher's primary / secondary arm on the two-arm side of a fork or merge (0 when it has none).
void lg_pair(const NodeLaneGraph& g, std::int64_t& primary, std::int64_t& secondary, std::int64_t& single) {
    primary = secondary = single = 0;
    const bool fork = g.in_arms.size() == 1 && g.out_arms.size() == 2, merge = g.out_arms.size() == 1 && g.in_arms.size() == 2;
    if (!fork && !merge) return;
    single = fork ? g.in_arms[0].way_id : g.out_arms[0].way_id;
    for (const auto& e : fork ? g.out_arms : g.in_arms) {
        if (e.role == CarriagewayRole::Primary) primary = e.way_id;
        if (e.role == CarriagewayRole::Secondary) secondary = e.way_id;
    }
}
// Which side of the single arm's lanes the secondary arm's lanes link to: 'L' (all on the left half of the single arm's lanes,
// i.e. counted below every primary-linked lane), 'R', or '-' (no linked lane, or interleaved).
char lg_side(const NodeLaneGraph& g, std::int64_t single, std::int64_t primary, std::int64_t secondary) {
    int sec_min = 1000, sec_max = -1, pri_min = 1000, pri_max = -1;
    for (const auto& l : g.links) {
        if (l.kind == LaneLinkKind::Begin || l.kind == LaneLinkKind::End) continue;
        const Lane& other = l.from.way_id == single ? l.to : l.from;
        const Lane& mine = l.from.way_id == single ? l.from : l.to;
        if (mine.way_id != single) continue;
        if (other.way_id == secondary) { sec_min = std::min<int>(sec_min, mine.counted); sec_max = std::max<int>(sec_max, mine.counted); }
        if (other.way_id == primary) { pri_min = std::min<int>(pri_min, mine.counted); pri_max = std::max<int>(pri_max, mine.counted); }
    }
    if (sec_max < 0) return '-';
    if (pri_max < 0) return '?';
    if (sec_max <= pri_min) return 'L';
    if (sec_min >= pri_max) return 'R';
    return '-';
}
// Encoding 10's side of the ramp's lanes on the single arm: the ramp's position next to the through arm in the matcher's own
// left-to-right order of the two-arm side.
char e10_side(const NodeLaneGraph& g, std::int64_t through, std::int64_t ramp) {
    const auto& side = g.in_arms.size() == 2 ? g.in_arms : g.out_arms;
    if (side.size() != 2) return '?';
    if (side[0].way_id == ramp && side[1].way_id == through) return 'L';
    if (side[0].way_id == through && side[1].way_id == ramp) return 'R';
    return '?';
}

std::string tag_of(const RoadGraphWay& w, std::string_view key) {
    for (const auto& [k, v] : w.tags) if (k == key) return v;
    return "";
}
// 1 when any tag key starts with one of the prefixes (and its value is not "no"/"none").
int any_prefix(const RoadGraphWay& w, std::initializer_list<std::string_view> prefixes) {
    for (const auto& [k, v] : w.tags)
        for (const auto p : prefixes)
            if (std::string_view(k).substr(0, p.size()) == p && v != "no" && v != "none") return 1;
    return 0;
}
const char* prov_name(Provenance p) {
    switch (p) { case Provenance::Tagged: return "tagged"; case Provenance::Derived: return "derived"; case Provenance::Inferred: return "inferred"; case Provenance::Official: return "official"; }
    return "?";
}

std::string claim_text(const SurfaceEndClaim& c) {
    char buf[192];
    std::snprintf(buf, sizeof buf, "%.1f/%.3f/%.1f/%.1f/%.1f/%.4f/%.4f/%d", c.relax_m, c.relax_offset_m, c.nose_m, c.taper_m, c.claim_m,
                  c.boundary_diff_m, c.width_diff_m, c.relax_zero ? 1 : 0);
    return buf;
}
std::string ids_text(const std::vector<std::int64_t>& v) {
    std::string s;
    for (std::size_t i = 0; i < v.size(); ++i) s += (i ? "," : "") + std::to_string(v[i]);
    return s.empty() ? "-" : s;
}
void print_components(const char* tag, const std::vector<SurfaceComponent>& cs) {
    for (const auto& c : cs)
        std::printf("%s %lld %zu %zu %.1f %d %.1f %.1f %.1f %.1f ways=%s nodes=%s %s\n", tag, static_cast<long long>(c.id), c.ways.size(), c.nodes.size(),
                    c.extent_m, c.truncated ? 1 : 0, c.min_x, c.min_y, c.max_x, c.max_y, ids_text(c.ways).c_str(), ids_text(c.nodes).c_str(),
                    surface_fallback_name(c.fallback));
}
// R2: one graph over every L2 tile of the box (merged, world degrees inside it), the surface plan on it.
int run_surfaces(TileStore& store, const char* scope, const TileKey& k0, const TileKey& k1, const double* gbox) {
    std::vector<RoadGraph> graphs;
    for (std::int32_t ty = k0.y; ty <= k1.y; ++ty)
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
            TileKey key = k0; key.x = tx; key.y = ty;
            auto g = derive_graph(store, scope, key);
            if (g) graphs.push_back(std::move(*g));
        }
    std::vector<const RoadGraph*> ptrs;
    for (const auto& g : graphs) ptrs.push_back(&g);
    const auto merged = merge_road_graphs(ptrs);
    if (!merged) { std::cerr << "merge: " << merged.error().message << '\n'; return 1; }
    graphs.clear();
    const auto builder = RoadReferenceBuilder::make(*merged);
    if (!builder) { std::cerr << "builder: " << builder.error().message << '\n'; return 1; }
    std::fprintf(stderr, "graph: %zu nodes, %zu ways\n", merged->nodes.size(), merged->ways.size());
    const auto plan = plan_road_surfaces(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
    const auto node_at = [&](std::int64_t id) -> const RoadGraphNode* {
        const auto it = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), id, [](const RoadGraphNode& a, std::int64_t v) { return a.osm_id < v; });
        return it != merged->nodes.end() && it->osm_id == id ? &*it : nullptr;
    };
    const auto way_at = [&](std::int64_t id) -> const RoadGraphWay* {
        const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const RoadGraphWay& a, std::int64_t v) { return a.osm_id < v; });
        return it != merged->ways.end() && it->osm_id == id ? &*it : nullptr;
    };
    for (const auto& i : plan.intervals) {
        const auto* n = node_at(i.node_id);
        std::printf("SI %lld %.2f %.2f %lld %lld %s %c %d %.2f %.3f %d %d %s %s %d %d %lld %.0f %.0f %.0f %lld %lld %s %s %d %d %d %d %lld %.0f %d %.4f %d\n", static_cast<long long>(i.node_id),
                    n ? n->position.x / 1000.0 : 0.0, n ? n->position.y / 1000.0 : 0.0, static_cast<long long>(i.secondary.way_id),
                    static_cast<long long>(i.primary.way_id), i.fork ? "fork" : "merge", i.secondary_left ? 'L' : 'R', i.reached ? 1 : 0, i.nose_m,
                    i.min_gap_m, i.fit_failed ? 1 : 0, i.no_partner ? 1 : 0, ids_text(i.secondary_ways).c_str(), ids_text(i.primary_ways).c_str(),
                    i.same_way ? 1 : 0, i.rejoin ? 1 : 0, static_cast<long long>(i.rejoin_node), i.rejoin_m,
                    i.secondary_chain_m, i.primary_chain_m, static_cast<long long>(i.secondary_stop_node),
                    static_cast<long long>(i.primary_stop_node), chain_stop_name(i.secondary_stop), chain_stop_name(i.primary_stop),
                    i.projection_samples, i.projection_invalid, i.bad_projection ? 1 : 0, i.to_junction ? 1 : 0,
                    static_cast<long long>(i.junction_node), i.junction_m, i.cos_node_valid ? 1 : 0, i.cos_node, i.angle_junction ? 1 : 0);
    }
    for (const auto& w : plan.ways) {
        const auto* rw = way_at(w.way_id);
        std::printf("SW %lld %s %.1f %s %s %d %d %d %lld\n", static_cast<long long>(w.way_id), rw ? tag_of(*rw, "highway").c_str() : "?", w.length_m,
                    claim_text(w.start).c_str(), claim_text(w.end).c_str(), w.anchored ? 1 : 0, w.lane_group ? 1 : 0, w.truncated ? 1 : 0,
                    static_cast<long long>(w.component));
        for (const auto& o : w.open)
            std::printf("OI %lld %c %.1f %.1f nodes=%s\n", static_cast<long long>(w.way_id), o.left ? 'L' : 'R', o.from_m, o.to_m,
                        ids_text(o.nodes).c_str());
    }
    print_components("SC", plan.components);
    for (const auto& c : plan.cycles) std::printf("CY %s\n", ids_text(c).c_str());
    for (const auto& f : plan.fallback_nodes)
        std::printf("FB %lld %s %lld\n", static_cast<long long>(f.node_id), surface_fallback_name(f.reason), static_cast<long long>(f.way_id));
    std::printf("NODES_MATCHED %zu\nFORK_MERGE_NODES %zu\n", plan.nodes_matched, plan.fork_merge_nodes);
    if (gbox) {
        for (const auto& w : merged->ways) {
            bool in = false;
            std::string pts;
            for (const auto id : w.node_ids) {
                const auto* n = node_at(id);
                if (!n) continue;
                const double e = n->position.x / 1000.0, nn = n->position.y / 1000.0;
                in = in || (e >= gbox[0] && e <= gbox[2] && nn >= gbox[1] && nn <= gbox[3]);
                char b[64]; std::snprintf(b, sizeof b, "%s%.2f,%.2f", pts.empty() ? "" : ";", e, nn); pts += b;
            }
            if (in) std::printf("WG %lld %s %s %s %s\n", static_cast<long long>(w.osm_id), tag_of(w, "highway").c_str(),
                                tag_of(w, "oneway").empty() ? "-" : tag_of(w, "oneway").c_str(), tag_of(w, "lanes").empty() ? "-" : tag_of(w, "lanes").c_str(), pts.c_str());
        }
    }
    return 0;
}
// R3: the surface plan as run_surfaces, then the lane profile of every component.
int run_profiles(TileStore& store, const char* scope, const TileKey& k0, const TileKey& k1, const double* gbox) {
    std::vector<RoadGraph> graphs;
    for (std::int32_t ty = k0.y; ty <= k1.y; ++ty)
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
            TileKey key = k0; key.x = tx; key.y = ty;
            auto g = derive_graph(store, scope, key);
            if (g) graphs.push_back(std::move(*g));
        }
    std::vector<const RoadGraph*> ptrs;
    for (const auto& g : graphs) ptrs.push_back(&g);
    const auto merged = merge_road_graphs(ptrs);
    if (!merged) { std::cerr << "merge: " << merged.error().message << '\n'; return 1; }
    graphs.clear();
    const auto builder = RoadReferenceBuilder::make(*merged);
    if (!builder) { std::cerr << "builder: " << builder.error().message << '\n'; return 1; }
    const RoadRules& rr = builtin_road_rules_de();
    const LaneGraphRules& lg = builtin_lane_graph_rules_de();
    const SurfacePlanRules& sr = builtin_surface_plan_rules_de();
    LaneProfileRules pr = g_profile_rules_set ? g_profile_rules : builtin_lane_profile_rules_de();   // outlives the solver
    // the before/after flags of ruling B apply here too (the sheets' --geom-out runs this path)
    if (g_landing_old_node) { pr.landing_node_data_slope = false; pr.landing_arc = false; pr.landing_free_node_data_slope = false; }
    if (g_landing_free_node_zero) pr.landing_free_node_data_slope = false;
    if (g_landing_no_arc) pr.landing_arc = false;
    const auto plan = plan_road_surfaces(*builder, rr, lg, sr);
    std::fprintf(stderr, "graph: %zu nodes, %zu ways, %zu components\n", merged->nodes.size(), merged->ways.size(), plan.components.size());
    const auto way_at = [&](std::int64_t id) -> const RoadGraphWay* {
        const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const RoadGraphWay& a, std::int64_t v) { return a.osm_id < v; });
        return it != merged->ways.end() && it->osm_id == id ? &*it : nullptr;
    };
    // census (ROADS, the one-way branch question): the arms at a node - each way occurrence gives an arm before and after the
    // node; direction +1 travel leaves the node, -1 enters, 0 both ways
    std::unordered_map<std::int64_t, std::vector<std::pair<const RoadGraphWay*, int>>> arms;
    for (const auto& w : merged->ways) {
        const auto b = resolve_cross_section_base(w, rr);
        int ow = 0;
        if (b && b->xs) ow = (b->xs->flags & kXsReversedOneway) ? -1 : (b->xs->flags & kXsOneway) ? 1 : 0;
        for (std::size_t j = 0; j < w.node_ids.size(); ++j) {
            if (j > 0) arms[w.node_ids[j]].push_back({&w, -ow});
            if (j + 1 < w.node_ids.size()) arms[w.node_ids[j]].push_back({&w, ow});
        }
    }
    const auto has_ref = [](const std::string& refs, const std::string& r) {
        if (r.empty()) return false;
        std::size_t p = 0;
        while (p <= refs.size()) {
            const std::size_t q = refs.find(';', p);
            std::string t = refs.substr(p, q == std::string::npos ? std::string::npos : q - p);
            while (!t.empty() && t.front() == ' ') t.erase(t.begin());
            while (!t.empty() && t.back() == ' ') t.pop_back();
            if (t == r) return true;
            if (q == std::string::npos) break;
            p = q + 1;
        }
        return false;
    };
    // sec_dir: the secondary's arm direction (+1/-1/0, 9 none); n_arms; single: the single arm (the one arm whose direction differs
    // from the other two of three directional arms) carries one of the secondary's refs 1, does not 0, no single arm -1
    const auto arm_info = [&](std::int64_t node, std::int64_t sec, int& sec_dir, int& n_arms, int& single) {
        sec_dir = 9; n_arms = 0; single = -1;
        const auto it = arms.find(node);
        if (it == arms.end()) return;
        const auto& a = it->second;
        n_arms = static_cast<int>(a.size());
        for (const auto& [w, d] : a) if (w->osm_id == sec) sec_dir = d;
        if (a.size() != 3) return;
        for (const auto& [w, d] : a) if (d == 0) return;
        for (std::size_t k = 0; k < 3; ++k) {
            const int d = a[k].second;
            if (a[(k + 1) % 3].second == -d && a[(k + 2) % 3].second == -d) {
                if (a[k].first->osm_id == sec) return;
                const auto* sw = way_at(sec);
                const std::string sref = sw ? tag_of(*sw, "ref") : std::string();
                single = 0;
                std::size_t p = 0;
                while (p <= sref.size() && !sref.empty()) {
                    const std::size_t q = sref.find(';', p);
                    std::string t = sref.substr(p, q == std::string::npos ? std::string::npos : q - p);
                    while (!t.empty() && t.front() == ' ') t.erase(t.begin());
                    while (!t.empty() && t.back() == ' ') t.pop_back();
                    if (has_ref(tag_of(*a[k].first, "ref"), t)) { single = 1; break; }
                    if (q == std::string::npos) break;
                    p = q + 1;
                }
                return;
            }
        }
    };
    ReferenceFitLimits glim;
    glim.allow_curvature_exceptions = true;
    glim.chord_half_width_factor = static_cast<double>(rr.reference.chord_half_width_percent) / 100.0;
    glim.chord_margin_m = static_cast<double>(rr.reference.chord_margin_mm) / 1000.0;
    std::FILE* gf = nullptr;
    if (!g_geom_out.empty()) {
#ifdef _MSC_VER
        fopen_s(&gf, g_geom_out.c_str(), "w");
#else
        gf = std::fopen(g_geom_out.c_str(), "w");
#endif
    }
    const auto node_xy = [&](std::int64_t id, double& x, double& y) {
        const auto it = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), id, [](const RoadGraphNode& a, std::int64_t v) { return a.osm_id < v; });
        if (it == merged->nodes.end() || it->osm_id != id) return false;
        x = static_cast<double>(it->position.x) / 1000.0; y = static_cast<double>(it->position.y) / 1000.0;
        return true;
    };
    // the stage-16 landed nodes: node -> (S, T, R)
    struct S16 { std::int64_t s = 0, t = 0, r = 0; };
    std::map<std::int64_t, S16> s16;
    if (!g_s16_in.empty()) {
        std::ifstream in(g_s16_in);
        std::string line;
        while (std::getline(in, line)) {
            if (line.rfind("RF ", 0) != 0) continue;
            std::istringstream ls(line);
            std::string tag, reason; long long nd = 0, S = 0, T = 0, R = 0; int landed = 0; double e = 0, n = 0;
            if ((ls >> tag >> nd >> e >> n >> landed >> reason >> S >> T >> R) && landed == 1)
                s16[nd] = S16{S, T, R};
        }
        std::fprintf(stderr, "s16: %zu landed nodes\n", s16.size());
    }
    struct S16New { std::int64_t comp = 0; ProfileFallback fb = ProfileFallback::None; bool fm = false; bool note = false; std::int64_t sec = 0; bool junction = false; double open_m = -1, overlap_m = 0, full_m = -1; };
    std::map<std::int64_t, S16New> s16_new;
    LaneProfileSolver solver(*builder, rr, lg, sr, pr, plan);
    if (!g_dump_components.empty() || g_frame) solver.set_trace(true);   // --frame: the FR2JS row reads the landing traces
    // ROADS V1: a way in two or more components - its solved boundaries every 5 m per component, compared after the loop
    struct DupEntry { std::int64_t comp; ProfileFallback fb; double len; std::size_t nbd; std::vector<double> b; std::string parts; };
    std::map<std::int64_t, std::vector<DupEntry>> dup;
    // ROADS ruling Q2 (census, report only): every constructed way's served boundaries at 1 m stations, summed over its components as
    // the views draw them (F of the first component + sum_c (N_c - F_c)); BO / BOSUM lines after the loop
    struct BoWay { std::size_t nb = 0; double len = 0; std::size_t fc = 0, lc = 0; std::vector<float> b; std::vector<char> ok; };
    std::map<std::int64_t, BoWay> bo_ways;
    std::set<std::pair<std::int64_t, std::int64_t>> bo_landed;
    struct FrameCensus {
        std::size_t entries = 0, cand = 0, cand_multi = 0, errors = 0; std::vector<double> res;
        std::set<std::int64_t> seen;                       // each solved way once (a way appears in several tiles)
        std::size_t ways = 0, ways_multi = 0, int_total = 0, int_smooth = 0, int_broken = 0;   // AD
        std::vector<double> xt;                            // a: cross-track, served sample -> solver fit, every 1 m
        std::vector<double> dev_solver, dev_served;        // b: per way / per stretch, Hausdorff to the OSM polyline
        std::size_t dev_solver_over = 0, dev_served_over = 0;   // ... above the rank tolerance
        std::vector<double> dev_solver_ratio, dev_served_ratio; // ... divided by the tolerance
        std::vector<double> miss;                          // c: anchor node -> solver fit
        std::vector<double> head;                          // d: |heading| solver vs served stretch end, interior cuts
        std::vector<std::pair<double, std::int64_t>> top_xt, top_dev, top_miss, top_head;
        std::vector<double> hdiff; std::vector<std::pair<double, std::int64_t>> top_hdiff;   // ROADS gate condition 1
        // ROADS AD (e): solved boundaries that cross (self, non-adjacent segments, or another boundary of the same way)
        std::set<std::int64_t> bx_comps; std::size_t bx_ways = 0, bx_total = 0;
        std::set<std::int64_t> geometry_fallback;   // ROADS AD (b): components whose solved profile does not build
        // ROADS X3ts addition 3: per highway class, solved ways / ways with a curvature exception / ways with pieces below the
        // class min radius / such pieces / the largest fitted curvature (1/m)
        struct ClassCurv { std::size_t ways = 0, k_ways = 0, below_ways = 0, below_pieces = 0; double kmax = 0; std::size_t floor_arcs = 0, small_kept = 0, join_breaks = 0; };
        std::map<std::string, ClassCurv> curv;
        // ROADS S1 ruling, item 2: degree-2 way-end joins of solved ways (one road continuing, no junction). Per node the end
        // heading of each solved way's frame, for the X3ts frame (k = 1) and the base fit without the hard corridor (k = 0), and
        // whether that end segment is rounded-fallback shaped (a straight or a rounded-corner piece; a fitted clothoid end with
        // exactly zero curvature counts too, it is the straight chord either way).
        struct JoinEnd { std::int64_t way = 0; double heading[2] = {0, 0}; bool rounded[2] = {false, false}; std::string hw; RoadReferenceLine::JoinEnd x3ts; };
        std::map<std::int64_t, std::vector<JoinEnd>> join_ends;
        // ROADS join-heading ruling addition: landing traces crossing from one way to the next, (min way, max way) -> the larger
        // |g_solved| of the two samples either side of the crossing (worst over every trace crossing there)
        struct JoinG { double worst = -1; std::int64_t way_before = 0, way_after = 0; double g_before = 0, g_after = 0; };
        std::map<std::pair<std::int64_t, std::int64_t>, JoinG> join_g;
    } fr;
    const auto fr_way = [&](std::int64_t id) -> const RoadGraphWay* {
        const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const RoadGraphWay& a, std::int64_t v) { return a.osm_id < v; });
        return it != merged->ways.end() && it->osm_id == id ? &*it : nullptr;
    };
    // points of a fit every `step` m (last point at the end)
    const auto fr_samples = [](const RoadReferenceLine& L, double step, std::vector<std::array<double, 3>>& out) {
        out.clear();
        for (double t = 0;; t += step) {
            const double tt = std::min(t, L.length_m);
            const auto q = L.at(tt); if (!q) return false;
            out.push_back({q->x, q->y, tt});
            if (tt >= L.length_m) return true;
        }
    };
    // closest distance from (x, y) to the fit: best sample in [i0, i1), then a golden refinement around it
    const auto fr_closest = [](const RoadReferenceLine& L, const std::vector<std::array<double, 3>>& smp, double step, double x, double y,
                               std::size_t i0, std::size_t i1) {
        i1 = std::min(i1, smp.size());
        double best = 1e18; std::size_t bi = i0;
        for (std::size_t i = i0; i < i1; ++i) { const double d = (smp[i][0] - x) * (smp[i][0] - x) + (smp[i][1] - y) * (smp[i][1] - y); if (d < best) { best = d; bi = i; } }
        double a = std::max(0.0, smp[bi][2] - step), b = std::min(L.length_m, smp[bi][2] + step);
        const auto f = [&](double t) { const auto q = L.at(t); return q ? (q->x - x) * (q->x - x) + (q->y - y) * (q->y - y) : 1e18; };
        for (int it = 0; it < 40; ++it) { const double m1 = a + (b - a) * 0.382, m2 = a + (b - a) * 0.618; if (f(m1) < f(m2)) b = m2; else a = m1; }
        return std::sqrt(std::min(best, f(0.5 * (a + b))));
    };
    const auto fr_seg_dist = [](double x, double y, double ax, double ay, double bx, double by) {
        const double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        const double t = l2 > 0 ? std::clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0.0, 1.0) : 0.0;
        const double ex = ax + t * dx - x, ey = ay + t * dy - y;
        return std::sqrt(ex * ex + ey * ey);
    };
    // Hausdorff distance between a fit and the way's polyline refs [r0, r1]
    const auto fr_hausdorff = [&](const RoadReferenceLine& L, const std::vector<std::array<double, 3>>& smp, const RoadGraphWay& w,
                                  std::uint32_t r0, std::uint32_t r1) {
        std::vector<std::array<double, 2>> pl;
        for (std::uint32_t r = r0; r <= r1 && r < w.node_ids.size(); ++r) { double x, y; if (node_xy(w.node_ids[r], x, y)) pl.push_back({x, y}); }
        double h = 0;
        for (std::size_t i = 0; i + 1 < pl.size(); ++i) {   // AD: every 0.25 m of the OSM polyline, not only its vertices
            const double dx = pl[i + 1][0] - pl[i][0], dy = pl[i + 1][1] - pl[i][1];
            const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / 0.25)));
            for (int k = 0; k <= n; ++k) { const double t = static_cast<double>(k) / n; h = std::max(h, fr_closest(L, smp, 0.25, pl[i][0] + t * dx, pl[i][1] + t * dy, 0, smp.size())); }
        }
        if (pl.size() == 1) h = std::max(h, fr_closest(L, smp, 0.25, pl[0][0], pl[0][1], 0, smp.size()));
        for (const auto& q : smp) {
            double d = 1e18;
            for (std::size_t i = 0; i + 1 < pl.size(); ++i) d = std::min(d, fr_seg_dist(q[0], q[1], pl[i][0], pl[i][1], pl[i + 1][0], pl[i + 1][1]));
            if (pl.size() == 1) d = std::hypot(q[0] - pl[0][0], q[1] - pl[0][1]);
            h = std::max(h, d);
        }
        return h;
    };
    const auto fr_top = [](std::vector<std::pair<double, std::int64_t>>& v, double val, std::int64_t way) {
        v.push_back({val, way}); std::sort(v.begin(), v.end(), [](const auto& a, const auto& b) { return std::tie(b.first, a.second) < std::tie(a.first, b.second); });
        if (v.size() > 5) v.pop_back();
    };
    // ROADS ruling J2b: the final partition after merging conflicting components
    const MergedProfiles mp = solve_components(solver, plan, sr, pr);
    {
        std::map<std::int32_t, std::size_t> hist;
        std::size_t largest = 0, ge10 = 0;
        for (std::size_t i = 0; i < mp.components.size(); ++i) {
            ++hist[mp.merge_round[i]];
            largest = std::max(largest, mp.components[i].ways.size());
            if (mp.components[i].ways.size() >= 10) ++ge10;
        }
        std::printf("MRG components %zu rounds %d unresolved %zu parts_overlap_across_components %zu largest %zu ge10 %zu merged_per_round",
                    mp.components.size(), mp.rounds, mp.unresolved, mp.parts_overlap_across_components, largest, ge10);
        for (const auto n : mp.merged_per_round) std::printf(" %zu", n);
        std::printf(" final_by_round");
        for (const auto& [r, n] : hist) std::printf(" %d:%zu", r, n);
        std::printf("\n");
        {   // ROADS item 14: the residual class "capped landing" - rule-3 decay landings whose shift was cut to the class limit over the room left
            // CAPL comp way node end d_mm d_fit_mm gap_mm room_mm ; one row each, then the totals line (a residual, not a gate failure)
            std::size_t n_cap = 0, n_comp = 0; double gap_max = 0, gap_sum = 0;
            for (std::size_t i = 0; i < mp.profiles.size(); ++i) {
                if (!mp.profiles[i].capped_landings.empty()) ++n_comp;
                for (const auto& cl : mp.profiles[i].capped_landings) {
                    std::printf("CAPL %lld %lld %lld %d %.0f %.0f %.0f %.0f\n", static_cast<long long>(mp.components[i].id), static_cast<long long>(cl.way_id),
                                static_cast<long long>(cl.node_id), static_cast<int>(cl.end), cl.d_m * 1000.0, cl.d_fit_m * 1000.0, cl.gap_m * 1000.0, cl.room_m * 1000.0);
                    ++n_cap; gap_max = std::max(gap_max, cl.gap_m); gap_sum += cl.gap_m;
                }
            }
            std::printf("CAPLTOT capped_landings %zu components %zu gap_mm_max %.0f gap_mm_mean %.0f\n", n_cap, n_comp, gap_max * 1000.0, n_cap ? gap_sum * 1000.0 / static_cast<double>(n_cap) : 0.0);
        }
        {   // ROADS item 16: repaired rule-2 relax parts. RLXF comp way variant end d_mm len_before_mm len_after_mm slope_after ; then RLXFTOT
            std::size_t n_b = 0, n_c = 0, n_comp = 0;
            for (std::size_t i = 0; i < mp.profiles.size(); ++i) {
                if (!mp.profiles[i].relax_fixes.empty()) ++n_comp;
                for (const auto& rf : mp.profiles[i].relax_fixes) {
                    std::printf("RLXF %lld %lld %c %d %.0f %.0f %.0f %.4f\n", static_cast<long long>(mp.components[i].id), static_cast<long long>(rf.way_id), rf.variant,
                                static_cast<int>(rf.end), rf.d_m * 1000.0, rf.len_before_m * 1000.0, rf.len_after_m * 1000.0, rf.slope_after);
                    (rf.variant == 'B' ? n_b : n_c) += 1;
                }
            }
            std::printf("RLXFTOT variant_B %zu variant_C %zu components %zu\n", n_b, n_c, n_comp);
        }
        {   // ROADS item 15: corners accepted by the last-resort corner pass (corner_corridor_last_resort_m)
            // RELC comp way x_m y_m turn_deg deviation_m ; one row each, then the totals line
            std::size_t n_cor = 0, n_comp = 0; double dev_max = 0; std::vector<double> devs; std::set<long long> ways;
            for (std::size_t i = 0; i < mp.profiles.size(); ++i) {
                if (!mp.profiles[i].relaxed_corners.empty()) ++n_comp;
                for (const auto& rc : mp.profiles[i].relaxed_corners) {
                    std::printf("RELC %lld %lld %.2f %.2f %.1f %.3f\n", static_cast<long long>(mp.components[i].id), static_cast<long long>(rc.way_id), rc.x_m, rc.y_m, rc.turn_deg, rc.deviation_m);
                    ++n_cor; dev_max = std::max(dev_max, rc.deviation_m); devs.push_back(rc.deviation_m); ways.insert(static_cast<long long>(rc.way_id));
                }
            }
            std::sort(devs.begin(), devs.end());
            std::printf("RELCTOT corners %zu ways %zu components %zu deviation_m_median %.3f deviation_m_max %.3f\n", n_cor, ways.size(), n_comp, devs.empty() ? 0.0 : devs[devs.size() / 2], dev_max);
        }
        for (std::size_t i = 0; i < mp.components.size(); ++i)
            if (mp.merge_round[i] > 0) {
                std::printf("MRC %lld round %d ways %zu extent %.1f fallback %s nodes", static_cast<long long>(mp.components[i].id), mp.merge_round[i],
                            mp.components[i].ways.size(), mp.components[i].extent_m, profile_fallback_name(mp.profiles[i].fallback));
                for (const auto n : mp.components[i].nodes) std::printf(" %lld", static_cast<long long>(n));
                std::printf("\n");
            }
    }
    // R4: the marking table over every component
    const MarkingTable& mtab = builtin_marking_table_de();
    struct MkSum {
        std::size_t components = 0, fallback_components = 0, fallback_boundaries = 0, boundaries = 0, runs = 0, gaps = 0, unmatched = 0;
        std::size_t open_not_none = 0, gores = 0, hatched = 0, forbid_end = 0, slivers = 0;
        std::size_t by_kind[kMarkingKinds] = {};
        double metres[kMarkingKinds] = {};
        std::vector<std::pair<std::int64_t, std::uint16_t>> fe_examples;
        std::size_t bulges = 0;
        double bulge_max = 0;
        std::vector<std::pair<std::int64_t, ComponentMarkings::PreNoseBulge>> bulge_list;   // (component, bulge)
    } mk;
    const WayEdgeStretches shared_edges = way_edge_stretches(solver, mp, mtab);   // ROADS C2 (i): gore / open per way
    for (std::size_t i = 0; i < mp.components.size(); ++i) {
        const auto& c = mp.components[i];
        const ComponentProfile& cp = mp.profiles[i];
        const auto& r = cp.report;
        const ComponentMarkings cmk = solver.markings(c, cp, mtab, &shared_edges);
        {
            ++mk.components;
            if (cmk.fallback) { ++mk.fallback_components; mk.fallback_boundaries += cmk.fallback_boundaries; }
            const auto side = [](MarkingSide x) { return std::string(marking_side_kind_name(x.kind)) + (x.forbid ? "+f" : ""); };
            for (const auto& bm : cmk.boundaries) {
                ++mk.boundaries;
                double len = 0;
                for (const auto& p : cp.ways) if (p.way_id == bm.way_id) len = p.length_m;
                const std::int64_t len_mm = std::llround(len * 1000.0);
                bool tiled = !bm.runs.empty() && bm.runs.front().from_mm == 0 && bm.runs.back().to_mm == len_mm;
                for (std::size_t k = 0; k < bm.runs.size(); ++k) {
                    const MarkingRun& run = bm.runs[k];
                    ++mk.runs;
                    ++mk.by_kind[static_cast<int>(run.kind)];
                    mk.metres[static_cast<int>(run.kind)] += static_cast<double>(run.to_mm - run.from_mm) / 1000.0;
                    if (run.from_mm >= run.to_mm) tiled = false;
                    if (k > 0 && (bm.runs[k - 1].to_mm != run.from_mm || bm.runs[k - 1].kind == run.kind)) tiled = false;
                    if (run.row < 0) ++mk.unmatched;
                    if (k > 0 && k + 1 < bm.runs.size() && run.kind == MarkingKind::None && run.to_mm - run.from_mm < 2000 &&
                        bm.runs[k - 1].kind == bm.runs[k + 1].kind) ++mk.slivers;
                    if ((run.left.kind == MarkingSideKind::Open || run.right.kind == MarkingSideKind::Open) && run.kind != MarkingKind::None) ++mk.open_not_none;
                    if (g_markings)
                        std::printf("PM %lld %lld %u %lld %lld %s %d %s %s\n", static_cast<long long>(c.id), static_cast<long long>(bm.way_id),
                                    static_cast<unsigned>(bm.boundary), static_cast<long long>(run.from_mm), static_cast<long long>(run.to_mm),
                                    marking_kind_name(run.kind), run.row, side(run.left).c_str(), side(run.right).c_str());
                }
                if (!tiled) ++mk.gaps;
            }
            for (const auto& g : cmk.gores) {
                ++mk.gores;
                if (g.hatched) ++mk.hatched;
                if (g_markings)
                    std::printf("PG %lld %lld %lld %.3f %d %zu\n", static_cast<long long>(c.id), static_cast<long long>(g.node_id),
                                static_cast<long long>(g.secondary_way), g.widest_m, g.hatched ? 1 : 0, g.polygon.size());
            }
            mk.forbid_end += cmk.forbid_end;
            for (const auto& e : cmk.forbid_end_examples) if (mk.fe_examples.size() < 10) mk.fe_examples.push_back(e);
            for (const auto& b : cmk.bulges) {
                ++mk.bulges; mk.bulge_max = std::max(mk.bulge_max, b.gap_m); mk.bulge_list.push_back({c.id, b});
                if (g_markings)
                    std::printf("PB %lld %lld %lld %.3f %.3f\n", static_cast<long long>(c.id), static_cast<long long>(b.node_id),
                                static_cast<long long>(b.secondary_way), b.secondary_s, b.gap_m);
            }
        }
        if (g_frame) {   // R5 ruling 2 (scratch census): option (b) re-maps the solver's knots per served stretch by its start station
            for (const auto& ld : cp.landings)   // FR2JS: the trace samples either side of a way change
                for (std::size_t i2 = 1; i2 < ld.trace.size(); ++i2) {
                    const auto& a = ld.trace[i2 - 1]; const auto& b = ld.trace[i2];
                    if (!a.valid || !b.valid || a.way_id == 0 || b.way_id == 0 || a.way_id == b.way_id) continue;
                    auto& v = fr.join_g[{std::min(a.way_id, b.way_id), std::max(a.way_id, b.way_id)}];
                    const double worst = std::max(std::abs(a.g_solved), std::abs(b.g_solved));
                    if (worst > v.worst) v = {worst, a.way_id, b.way_id, a.g_solved, b.g_solved};
                }
            const std::vector<std::int64_t> closed_fr = solver.junction_nodes(cp);
            for (const auto& p : cp.ways) {
                const auto sts = builder->stretches(p.way_id);
                if (!sts) { ++fr.errors; continue; }
                const bool multi = sts->size() > 1;
                fr.entries += sts->size();
                if (cp.fallback != ProfileFallback::None) continue;
                fr.cand += sts->size();
                if (!multi) continue;
                fr.cand_multi += sts->size();
                const auto whole = builder->fit(p.way_id, lane_profile_fit_limits(rr, pr));
                if (!whole || whole->anchors.size() != sts->size() + 1) { fr.errors += sts->size(); continue; }
                const std::size_t nb = p.free.bands.size() + 1;
                std::vector<double> bd(nb);
                for (std::size_t k = 0; k < sts->size(); ++k) {
                    const auto served = builder->fit_stretch(p.way_id, (*sts)[k], glim);
                    if (!served) { ++fr.errors; continue; }
                    const double s0 = whole->anchors[k].station_m, lw = whole->anchors[k + 1].station_m - s0, ls = served->length_m;
                    double worst = 0, worst_t = 0;
                    for (double t = 0;; t += 1.0) {
                        const double tt = std::min(t, ls);
                        const auto pw = whole->at(std::min(s0 + tt, whole->length_m));
                        const auto ps = served->at(tt);
                        if (!pw || !ps) { worst = 1e9; break; }
                        double sw, cw, ss, cs; det::sincos(pw->heading, sw, cw); det::sincos(ps->heading, ss, cs);
                        const bool okb = solver.served_boundaries(p.way_id, &p, closed_fr, std::min(s0 + tt, p.length_m), std::span<double>(bd));
                        const auto upd = [&](double b) {
                            const double dx = (pw->x - sw * b) - (ps->x - ss * b), dy = (pw->y + cw * b) - (ps->y + cs * b);
                            const double r = std::sqrt(dx * dx + dy * dy);
                            if (r > worst) { worst = r; worst_t = tt; }
                        };
                        upd(0.0);
                        if (okb) for (const double b : bd) upd(b);
                        if (tt >= ls) break;
                    }
                    fr.res.push_back(worst);
                    (void)lw; (void)worst_t;
                }
            }
            for (const auto& p : cp.ways) {   // ROADS frame ruling: a-d, each solved way once
                if (cp.fallback != ProfileFallback::None || !fr.seen.insert(p.way_id).second) continue;
                const auto sts = builder->stretches(p.way_id);
                const auto* w = fr_way(p.way_id);
                const auto whole = builder->fit(p.way_id, lane_profile_fit_limits(rr, pr));
                if (!sts || !w || !whole || whole->anchors.size() != sts->size() + 1) { ++fr.errors; continue; }
                ++fr.ways;
                const double tol = w->rank >= 5 ? 0.5 : 3.0;   // fit_stretch's class policy (both limit sets leave max_deviation_m 0)
                std::vector<std::array<double, 3>> ws;
                if (!fr_samples(*whole, 0.25, ws)) { ++fr.errors; continue; }
                {   // b, solver
                    const double h = fr_hausdorff(*whole, ws, *w, 0, static_cast<std::uint32_t>(w->node_ids.size() - 1));
                    fr.dev_solver.push_back(h); fr.dev_solver_ratio.push_back(h / tol); if (h > tol) ++fr.dev_solver_over;
                    std::size_t below = 0; double kmax = 0;
                    for (const auto& sg : whole->segments) {
                        const double k = std::max(std::abs(sg.curve.curvature0), std::abs(sg.curve.curvature0 + sg.curve.curvature_rate * sg.curve.length));
                        kmax = std::max(kmax, k); if (whole->requested_min_radius_m > 0 && k > 1.0 / whole->requested_min_radius_m + 1e-9) ++below;
                    }
                    std::printf("FRB %lld %d %.4f %zu %d %d %.3f %.3f %zu %.6f %s\n", static_cast<long long>(p.way_id), w->rank, h, whole->segments.size(),
                                whole->curvature_exception ? 1 : 0, whole->chord_bound_relaxed ? 1 : 0, whole->requested_min_radius_m, whole->fitted_min_radius_m,
                                below, kmax, tag_of(*w, "highway").c_str());
                    auto& cc = fr.curv[tag_of(*w, "highway")];
                    ++cc.ways; if (whole->curvature_exception) ++cc.k_ways; if (below) ++cc.below_ways;
                    cc.below_pieces += below; cc.kmax = std::max(cc.kmax, kmax);
                    for (const auto& je : whole->join_end)   // ROADS ruling 2026-11-25: join transitions below the class radius
                        if (je.transition_length_m > 0 && je.transition_radius_m > 0 && je.transition_radius_m < whole->requested_min_radius_m - 1e-9) ++cc.floor_arcs;
                    cc.small_kept += whole->join_small_breaks_kept; cc.join_breaks += whole->join_heading_breaks;
                    fr_top(fr.top_dev, h, p.way_id);
                }
                {   // ROADS S1 ruling, item 2: end headings at way-end nodes for the join heading-break row
                    auto base_lim = lane_profile_fit_limits(rr, pr); base_lim.hard_corridor_m = 0;
                    const auto base = builder->fit(p.way_id, base_lim);
                    const RoadReferenceLine* fits[2] = {base ? &*base : nullptr, &*whole};
                    for (const bool at_end : {false, true}) {
                        FrameCensus::JoinEnd je; je.way = p.way_id; je.hw = tag_of(*w, "highway"); je.x3ts = whole->join_end[at_end ? 1 : 0];
                        bool ok = true;
                        for (int k = 0; k < 2; ++k) {
                            const auto* L = fits[k];
                            if (!L || L->segments.empty()) { ok = false; break; }
                            const auto q = L->at(at_end ? L->length_m : 0.0);
                            if (!q) { ok = false; break; }
                            je.heading[k] = q->heading;
                            const auto& sg = at_end ? L->segments.back() : L->segments.front();
                            je.rounded[k] = sg.piece_index == 1 || (sg.curve.curvature0 == 0 && sg.curve.curvature_rate == 0);
                        }
                        if (ok) fr.join_ends[at_end ? w->node_ids.back() : w->node_ids.front()].push_back(je);
                    }
                }
                {   // AD (e): boundary crossings of the solved way, edges every 0.5 m
                    std::vector<double> bb(p.free.bands.size() + 1);
                    std::vector<std::vector<std::array<double, 2>>> E(bb.size());
                    for (double t = 0;; t += 0.5) {
                        const double tt = std::min(t, whole->length_m);
                        const auto q = whole->at(tt);
                        if (q && solver.served_boundaries(p.way_id, &p, closed_fr, std::min(tt, p.length_m), std::span<double>(bb))) {
                            double sn, cs; det::sincos(q->heading, sn, cs);
                            for (std::size_t b = 0; b < bb.size(); ++b) E[b].push_back({q->x - sn * bb[b], q->y + cs * bb[b]});
                        }
                        if (tt >= whole->length_m) break;
                    }
                    struct Sg { double x0, y0, x1, y1; std::size_t b, i; };
                    std::vector<Sg> sg;
                    for (std::size_t b = 0; b < E.size(); ++b)
                        for (std::size_t i2 = 0; i2 + 1 < E[b].size(); ++i2) sg.push_back({E[b][i2][0], E[b][i2][1], E[b][i2 + 1][0], E[b][i2 + 1][1], b, i2});
                    std::sort(sg.begin(), sg.end(), [](const Sg& a, const Sg& c) { return std::tie(std::min(a.x0, a.x1), a.b, a.i) < std::tie(std::min(c.x0, c.x1), c.b, c.i); });
                    const auto orient = [](double ax, double ay, double bx, double by, double cx, double cy) { return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax); };
                    std::size_t n = 0;
                    for (std::size_t u = 0; u < sg.size(); ++u)
                        for (std::size_t v = u + 1; v < sg.size() && std::min(sg[v].x0, sg[v].x1) <= std::max(sg[u].x0, sg[u].x1); ++v) {
                            const auto& A = sg[u]; const auto& B = sg[v];
                            if (A.b == B.b && (A.i + 1 == B.i || B.i + 1 == A.i || A.i == B.i)) continue;
                            const double d1 = orient(B.x0, B.y0, B.x1, B.y1, A.x0, A.y0), d2 = orient(B.x0, B.y0, B.x1, B.y1, A.x1, A.y1);
                            const double d3 = orient(A.x0, A.y0, A.x1, A.y1, B.x0, B.y0), d4 = orient(A.x0, A.y0, A.x1, A.y1, B.x1, B.y1);
                            if (d1 * d2 < 0 && d3 * d4 < 0) ++n;
                        }
                    if (n) { ++fr.bx_ways; fr.bx_total += n; fr.bx_comps.insert(cp.id); std::printf("BX %lld %lld %zu\n", static_cast<long long>(cp.id), static_cast<long long>(p.way_id), n); }
                }
                for (const auto& a : whole->anchors) {   // c
                    double x, y; if (!node_xy(a.node_id, x, y)) { ++fr.errors; continue; }
                    const auto c2 = static_cast<std::size_t>(a.station_m / 0.25);
                    const double d = fr_closest(*whole, ws, 0.25, x, y, c2 > 200 ? c2 - 200 : 0, c2 + 200);
                    fr.miss.push_back(d); fr_top(fr.top_miss, d, p.way_id);
                }
                if (sts->size() > 1) ++fr.ways_multi;
                for (std::size_t k = 1; k + 1 < whole->anchors.size(); ++k) {   // AD: interior stretch boundaries, smoothed or broken
                    const double s = whole->anchors[k].station_m;
                    const auto hi = whole->at(std::max(0.0, s - 1e-4)), ho = whole->at(std::min(whole->length_m, s + 1e-4));
                    ++fr.int_total;
                    if (hi && ho && std::abs(std::remainder(hi->heading - ho->heading, 2 * 3.14159265358979323846)) < 1e-5) ++fr.int_smooth; else ++fr.int_broken;
                }
                std::vector<std::array<double, 3>> ss;
                const double h_solver = fr.dev_solver.back();
                double h_served_max = 0;
                const bool dump = g_frame_dump.count(p.way_id) != 0;
                std::vector<double> db(p.free.bands.size() + 1);
                const auto dump_edges = [&](const char* tag, std::size_t k, const RoadReferenceLine& L, double s_off, bool solver_frame) {
                    for (std::size_t b = 0; b < db.size(); ++b) {
                        std::printf("%s %lld %zu %zu", tag, static_cast<long long>(p.way_id), k, b);
                        for (double t = 0;; t += 0.5) {
                            const double tt = std::min(t, L.length_m);
                            const auto q = L.at(tt);
                            const bool ok = solver_frame ? solver.served_boundaries(p.way_id, &p, closed_fr, std::min(s_off + tt, p.length_m), std::span<double>(db))
                                                         : p.free.boundaries_at(tt, std::span<double>(db));
                            if (q && ok) { double sn, cs; det::sincos(q->heading, sn, cs); std::printf(" %.3f,%.3f", q->x - sn * db[b], q->y + cs * db[b]); }
                            if (tt >= L.length_m) break;
                        }
                        std::printf("\n");
                    }
                };
                if (dump) {
                    std::printf("FDO %lld %d", static_cast<long long>(p.way_id), w->rank);
                    for (const auto n : w->node_ids) { double x, y; if (node_xy(n, x, y)) std::printf(" %.3f,%.3f", x, y); }
                    std::printf("\n");
                    dump_edges("FDW", 0, *whole, 0.0, true);
                }
                for (std::size_t k = 0; k < sts->size(); ++k) {
                    const auto served = builder->fit_stretch(p.way_id, (*sts)[k], glim);
                    if (!served || !fr_samples(*served, 0.25, ss)) { ++fr.errors; continue; }
                    {   // b, served
                        const double h = fr_hausdorff(*served, ss, *w, (*sts)[k].start_ref, (*sts)[k].end_ref);
                        fr.dev_served.push_back(h); fr.dev_served_ratio.push_back(h / tol); if (h > tol) ++fr.dev_served_over;
                        h_served_max = std::max(h_served_max, h);
                    }
                    if (dump) dump_edges("FDS", k, *served, 0.0, false);
                    if (sts->size() == 1) continue;
                    const double s0 = whole->anchors[k].station_m;
                    for (double t = 0;; t += 1.0) {   // a
                        const double tt = std::min(t, served->length_m);
                        const auto q = served->at(tt); if (!q) { ++fr.errors; break; }
                        const auto c2 = static_cast<std::size_t>((s0 + tt) / 0.25);
                        const double d = fr_closest(*whole, ws, 0.25, q->x, q->y, c2 > 200 ? c2 - 200 : 0, c2 + 200);
                        fr.xt.push_back(d); fr_top(fr.top_xt, d, p.way_id);
                        if (tt >= served->length_m) break;
                    }
                    const auto wrap = [](double a) { while (a > 3.14159265358979) a -= 6.28318530717959; while (a < -3.14159265358979) a += 6.28318530717959; return std::abs(a); };
                    if (k > 0) {   // d: start of stretch k at cut k
                        const auto hw = whole->at(s0); const auto hs = served->at(0.0);
                        if (hw && hs) { const double d = wrap(hw->heading - hs->heading); fr.head.push_back(d); fr_top(fr.top_head, d, p.way_id); }
                    }
                    if (k + 1 < sts->size()) {   // d: end of stretch k at cut k+1
                        const auto hw = whole->at(whole->anchors[k + 1].station_m); const auto hs = served->at(served->length_m);
                        if (hw && hs) { const double d = wrap(hw->heading - hs->heading); fr.head.push_back(d); fr_top(fr.top_head, d, p.way_id); }
                    }
                }
                if (sts->size() > 1) {
                    const double d = h_solver - h_served_max;
                    fr.hdiff.push_back(d);
                    fr.top_hdiff.push_back({d, p.way_id});
                    std::sort(fr.top_hdiff.begin(), fr.top_hdiff.end(), [](const auto& a, const auto& b) { return std::tie(b.first, a.second) < std::tie(a.first, b.second); });
                    if (fr.top_hdiff.size() > 10) fr.top_hdiff.pop_back();
                    if (dump) std::printf("FDH %lld %.4f %.4f %.4f\n", static_cast<long long>(p.way_id), h_solver, h_served_max, d);
                }
            }
        }
        if (!cp.ways.empty()) {   // ROADS ruling Q2 (census): served boundaries for the band-overlap count
            const std::vector<std::int64_t> closed_bo = solver.junction_nodes(cp);
            for (const auto& ld : cp.landings)
                if (ld.primary_way != 0) bo_landed.insert({std::min(ld.secondary_way, ld.primary_way), std::max(ld.secondary_way, ld.primary_way)});
            for (const auto& p : cp.ways) {
                const std::size_t nb = p.free.bands.size() + 1;
                std::size_t fc = nb, lc = 0;
                for (std::size_t k = 0; k < p.free.bands.size(); ++k)
                    if (p.free.bands[k].counted) { fc = std::min(fc, k); lc = k; }
                if (fc == nb) continue;
                const std::size_t n = static_cast<std::size_t>(p.length_m) + 2;   // stations 0, 1, .., floor(len), len
                auto& bw = bo_ways[p.way_id];
                const bool first = bw.nb == 0;
                if (first) { bw.nb = nb; bw.len = p.length_m; bw.fc = fc; bw.lc = lc; bw.b.assign(n * nb, 0.0f); bw.ok.assign(n, 1); }
                if (bw.nb != nb || bw.ok.size() != n) continue;
                std::vector<double> tn(nb), tf(nb);
                for (std::size_t i2 = 0; i2 < n; ++i2) {
                    const double st = i2 + 1 < n ? std::min(static_cast<double>(i2), p.length_m) : p.length_m;
                    if (!solver.served_boundaries(p.way_id, &p, closed_bo, st, std::span<double>(tn)) ||
                        !solver.served_boundaries(p.way_id, nullptr, closed_bo, st, std::span<double>(tf))) { bw.ok[i2] = 0; continue; }
                    for (std::size_t k = 0; k < nb; ++k) bw.b[i2 * nb + k] += static_cast<float>((first ? tf[k] : 0.0) + tn[k] - tf[k]);
                }
            }
        }
        std::string m, w;
        for (int k = 0; k < 5; ++k) {
            char b[64];
            if (r.measured[k]) std::snprintf(b, sizeof b, " %.4f", r.margin[k]); else std::snprintf(b, sizeof b, " -");
            m += b;
            w += " " + std::to_string(r.worst_way[k]);
        }
        char i6m[32] = "-";
        if (r.i6_measured) std::snprintf(i6m, sizeof i6m, "%.4f", r.i6_margin);
        char shear[32] = "-";
        if (r.shear_measured) std::snprintf(shear, sizeof shear, "%.4f", r.shear_margin);
        std::printf("PC %lld %zu %zu %s %d %zu %d %zu %d %d%s%s %s %zu %zu %d %d %d %d %d %.1f %.1f %.1f %.1f %.1f %d %zu %zu %zu %s %d %lld %.1f %zu %zu %zu %zu %.6g %zu %zu %zu %.4f\n", static_cast<long long>(c.id), c.ways.size(), c.nodes.size(),
                    profile_fallback_name(cp.fallback), cp.fork_merge ? 1 : 0, cp.intervals, cp.rate_clamped ? 1 : 0, cp.max_offset_knots,
                    r.split_sum_exact ? 1 : 0, r.i1_rate ? 1 : 0, m.c_str(), w.c_str(), shear, cp.junctions, cp.tangled, r.worst_tag[0], r.worst_tag[1], r.worst_tag[2], r.worst_tag[3], r.worst_tag[4],
                    r.worst_s[0], r.worst_s[1], r.worst_s[2], r.worst_s[3], r.worst_s[4], cp.order_cycle ? 1 : 0, cp.late_writes, cp.late_width_writes, cp.late_offset_writes, i6m, r.i6_worst_tag, static_cast<long long>(r.i6_worst_way), r.i6_worst_s, r.i6_negative, r.i6_folds, cp.outer_overlap_landings, cp.order_sweeps, cp.order_change_m, r.free_overlap_pairs, cp.nose_moved, cp.nose_beyond_claim, cp.nose_beyond_claim_max_m);
        if (g_fallback_report && cp.fallback == ProfileFallback::I3 && r.worst_way[2] != 0) {
            // ROADS R6 item 13 step A: the I3 worst point re-measured as the checker does (band width outside a taper, bound = distance to the
            // nearer band edge, widened to the free width) - I3D comp way highway len band bands counted kind free_mm ramp_start_mm ramp_end_mm
            //   w_mm lo_mm hi_mm s in_taper end_role parts tapers | the way's Begin/End records (end/band/degree/via) | every band's w at s
            for (const auto& p : cp.ways) {
                if (p.way_id != r.worst_way[2]) continue;
                double best = 1e18, bs = 0, bw = 0, blo = 0, bhi = 0; std::size_t bb = 0;
                for (std::size_t band = 0; band < p.width.size(); ++band) {
                    if (p.width[band].empty()) continue;
                    const double fw = static_cast<double>(p.free.bands[band].width_mm) / 1000.0;
                    const double lo = std::min(static_cast<double>(pr.min_lane_mm) / 1000.0, fw), hi = std::max(static_cast<double>(pr.max_lane_mm) / 1000.0, fw);
                    for (double s = 0.0; s <= p.length_m; s += 1.0) {
                        if (p.in_taper(band, s)) continue;
                        const double wd = p.band_width_m(band, s), mg = std::min(wd - lo, hi - wd);
                        if (mg < best) { best = mg; bs = s; bw = wd; blo = lo; bhi = hi; bb = band; }
                    }
                }
                const auto& fb = p.free.bands[bb];
                std::size_t tp = 0, np = p.width[bb].size();
                for (const auto& part : p.width[bb]) if (part.taper) ++tp;
                const char* role = bs <= 0.5 ? "start" : (bs >= p.length_m - 1.5 ? "end" : "inner");
                std::string be, ws;
                for (const auto& x : cp.begin_ends)
                    if (x.way_id == p.way_id) be += " e" + std::to_string(static_cast<int>(x.end)) + "/b" + std::to_string(static_cast<int>(x.band)) + "/d" + std::to_string(x.degree) + "/v" + std::to_string(static_cast<int>(x.via));
                for (std::size_t k2 = 0; k2 < p.width.size(); ++k2) { char t[48]; std::snprintf(t, sizeof t, " %.2f%s", p.band_width_m(k2, bs), p.in_taper(k2, bs) ? "T" : ""); ws += t; }
                std::string pp;   // the failing band's width parts: rule / end / taper / node / station span / value span
                for (const auto& pt : p.width[bb]) {
                    if (pt.f.knots.empty()) continue;
                    char t[200];
                    std::snprintf(t, sizeof t, " [r%d e%d t%d n%lld %.1f-%.1f v%.3f>%.3f]", static_cast<int>(pt.rule), static_cast<int>(pt.end), pt.taper ? 1 : 0, static_cast<long long>(pt.node_id),
                                  pt.f.knots.front().s_m, pt.f.knots.back().s_m, pt.f.knots.front().v_m, pt.f.knots.back().v_m);
                    pp += t;
                }
                std::string pw;   // the other ways of the component through the nodes of the failing band's parts: their counted band widths (mm)
                for (const auto& pt : p.width[bb]) {
                    if (pt.f.knots.empty()) continue;
                    for (const auto& q : cp.ways) {
                        if (q.way_id == p.way_id) continue;
                        const auto* qy = way_at(q.way_id);
                        if (!qy || std::find(qy->node_ids.begin(), qy->node_ids.end(), pt.node_id) == qy->node_ids.end()) continue;
                        pw += " " + std::to_string(q.way_id) + ":";
                        for (const auto& qb : q.free.bands) if (qb.counted) pw += std::to_string(qb.width_mm) + "/";
                    }
                }
                const auto* wy = way_at(p.way_id);
                std::printf("I3D %lld %lld %s %.1f %zu %zu %d %d %d %d %d %.0f %.0f %.0f %.1f %d %s %zu %zu | %s | %s | %s | %s\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id),
                            wy ? tag_of(*wy, "highway").c_str() : "?", p.length_m, bb, p.width.size(), fb.counted ? 1 : 0, static_cast<int>(fb.kind), fb.width_mm,
                            fb.start.length_mm, fb.end.length_mm, bw * 1000.0, blo * 1000.0, bhi * 1000.0, bs, p.in_taper(bb, bs) ? 1 : 0, role, np, tp,
                            be.empty() ? "-" : be.c_str(), ws.c_str(), pp.c_str(), pw.empty() ? "-" : pw.c_str());
            }
        }
        if (g_fallback_report && cp.fallback == ProfileFallback::I4 && r.worst_way[3] != 0) {
            // ROADS R6 item 13 step B: the I4 worst point and every offset part of the worst way - I4D comp way highway len tag s total_slope
            //   scale_start scale_end nparts | per part: rule/end/transition/data_m/ramp_shift s_first s_last v_first v_last slope_at_s
            for (const auto& p : cp.ways) {
                if (p.way_id != r.worst_way[3]) continue;
                const auto* wy = way_at(p.way_id);
                const double s = r.worst_s[3];
                std::string parts;
                for (const auto& pt : p.offset) {
                    if (pt.f.knots.empty()) continue;
                    char t[220];
                    std::snprintf(t, sizeof t, " [r%d e%d t%d d%.1f rs%.2f n%lld %.1f-%.1f v%.3f>%.3f sl%.3f]", static_cast<int>(pt.rule), static_cast<int>(pt.end), pt.transition ? 1 : 0, pt.data_m,
                                  pt.ramp_shift, static_cast<long long>(pt.node_id), pt.f.knots.front().s_m, pt.f.knots.back().s_m, pt.f.knots.front().v_m, pt.f.knots.back().v_m, pt.f.slope_at_or_knot(s));
                    parts += t;
                }
                // the far end of the way (the end its main rule-3 part does not anchor at): how many ways end there, how many pass through it
                static std::unordered_map<std::int64_t, std::pair<int, int>> far_counts;
                if (far_counts.empty())
                    for (const auto& mw : merged->ways)
                        for (std::size_t q = 0; q < mw.node_ids.size(); ++q) {
                            auto& e = far_counts[mw.node_ids[q]];
                            if (q == 0 || q + 1 == mw.node_ids.size()) ++e.first; else ++e.second;
                        }
                int far_end_i = 0; double far_slope = -1;
                for (const auto& pt : p.offset) if (!pt.f.knots.empty() && std::abs(pt.f.slope_at_or_knot(s)) > far_slope) { far_slope = std::abs(pt.f.slope_at_or_knot(s)); far_end_i = pt.end; }
                std::int64_t far_node = 0; int far_e = -1, far_t = -1, far_linked = 0;
                if (wy && !wy->node_ids.empty() && (far_end_i == 0 || far_end_i == 1)) {
                    far_node = far_end_i == 0 ? wy->node_ids.back() : wy->node_ids.front();
                    if (const auto fc = far_counts.find(far_node); fc != far_counts.end()) { far_e = fc->second.first; far_t = fc->second.second; }
                    far_linked = std::binary_search(c.nodes.begin(), c.nodes.end(), far_node) ? 1 : 0;
                }
                parts += " far " + std::to_string(far_node) + " ends " + std::to_string(far_e) + " thru " + std::to_string(far_t) + " linked " + std::to_string(far_linked);
                std::printf("I4D %lld %lld %s %.1f %d %.1f %.3f %.3f %.3f %zu |%s\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id), wy ? tag_of(*wy, "highway").c_str() : "?",
                            p.length_m, r.worst_tag[3], s, p.offset_slope(s), p.scale_start, p.scale_end, p.offset.size(), parts.c_str());
            }
        }
        if (cp.fallback == ProfileFallback::Geometry) fr.geometry_fallback.insert(c.id);
        if (cp.fallback == ProfileFallback::Geometry)   // AD (d): why the solved profile does not build - FGE comp way rank error sharpest_turn_deg shortest_seg_m
            for (const auto wid : c.ways) {
                const auto fit = builder->fit(wid, lane_profile_fit_limits(rr, pr));
                const auto* wy = way_at(wid);
                double turn = 0, seg = 1e9;
                if (wy) {
                    std::vector<std::array<double, 2>> q;
                    for (const auto n : wy->node_ids) { double x, y; if (node_xy(n, x, y) && (q.empty() || x != q.back()[0] || y != q.back()[1])) q.push_back({x, y}); }
                    for (std::size_t i2 = 0; i2 + 1 < q.size(); ++i2) seg = std::min(seg, std::hypot(q[i2 + 1][0] - q[i2][0], q[i2 + 1][1] - q[i2][1]));
                    for (std::size_t i2 = 1; i2 + 1 < q.size(); ++i2) {
                        const double ax = q[i2][0] - q[i2 - 1][0], ay = q[i2][1] - q[i2 - 1][1], bx = q[i2 + 1][0] - q[i2][0], by = q[i2 + 1][1] - q[i2][1];
                        turn = std::max(turn, std::abs(std::atan2(ax * by - ay * bx, ax * bx + ay * by)) * 180.0 / 3.14159265358979323846);
                    }
                }
                std::printf("FGE %lld %lld %d %s %.1f %.2f %s\n", static_cast<long long>(c.id), static_cast<long long>(wid), wy ? wy->rank : -1,
                            fit ? "ok" : "fail", turn, seg, fit ? "-" : ("\"" + fit.error().message + "\"").c_str());
            }
        // ROADS ruling Q1 (census): BE comp way end band node degree via (0 shared, 1 continue, 2 group, -1 none: no taper)
        for (const auto& x : cp.begin_ends)
            std::printf("BE %lld %lld %d %d %lld %u %d\n", static_cast<long long>(c.id), static_cast<long long>(x.way_id), x.end, x.band,
                        static_cast<long long>(x.node_id), x.degree, x.via);
        // ROADS ruling R-4 (census, report only): the peak |d(width)/ds| of every counted lane with width parts in a fork / merge
        // component, and the part that dominates there - WR comp way band peak s kind class_width_change_m
        // (kind: group rule-2 group share, be Begin/End taper, a2 rule-3 Begin/End in a shared interval, r3w other rule-3 width, relax)
        if (cp.fork_merge)
            for (const auto& p : cp.ways) {
                const auto* wy = way_at(p.way_id);
                double wcm = -1;
                if (wy)
                    for (const auto& [k, v] : wy->tags)
                        if (k == "highway")
                            if (const auto* cl = rr.find_class(v)) wcm = static_cast<double>(cl->taper.width_change_m);
                for (std::size_t b = 0; b < p.free.bands.size() && b < p.width.size(); ++b) {
                    if (!p.free.bands[b].counted || p.width[b].empty()) continue;
                    double peak = 0, ps = 0;
                    for (double s = 0.0;; s += 0.5) {
                        const double st = std::min(s, p.length_m);
                        const double v = std::abs(p.band_width_slope(b, st));
                        if (v > peak) { peak = v; ps = st; }
                        if (st >= p.length_m) break;
                    }
                    const ProfilePart* dom = nullptr;
                    double dv = 0;
                    for (const auto& part : p.width[b]) {
                        if (part.f.knots.empty()) continue;
                        const double v = std::abs(part.f.slope(ps));
                        if (!dom || v > dv) { dom = &part; dv = v; }
                    }
                    const char* kind = "none";
                    if (dom) {
                        const double fw = static_cast<double>(p.free.bands[b].width_mm) / 1000.0;
                        const double at_node = dom->end == 1 ? dom->f.at(p.length_m) : dom->f.at(0.0);
                        const bool from_zero = std::abs(at_node + fw) < 0.002;
                        if (!dom->taper) kind = "relax";
                        else if (from_zero) kind = dom->rule == ProfileRule::Secondary ? "a2" : "be";
                        else kind = dom->rule == ProfileRule::Relax ? "group" : "r3w";
                    }
                    std::printf("WR %lld %lld %zu %.4f %.1f %s %.0f\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id), b, peak,
                                ps, kind, wcm);
                }
            }
        // census (ROADS, closed-side abreast I1): the pair, their shared nodes with R1 class and whether a non-Turn link joins them
        // there (n nonturn/turn), and each way's open-interval count in the surface plan
        if (r.worst_tag[0] == 2 && r.i1_partner_way != 0) {
            const auto* wa = way_at(r.worst_way[0]);
            const auto* wb = way_at(r.i1_partner_way);
            std::string shared;
            if (wa && wb)
                for (const auto na : wa->node_ids) {
                    if (std::find(wb->node_ids.begin(), wb->node_ids.end(), na) == wb->node_ids.end()) continue;
                    const auto lgn = match_node_lanes(*builder, na, rr, lg);
                    int nt = 0, tu = 0;
                    for (const auto& lk : lgn.links) {
                        const bool ab = (lk.from.way_id == wa->osm_id && lk.to.way_id == wb->osm_id) || (lk.from.way_id == wb->osm_id && lk.to.way_id == wa->osm_id);
                        if (!ab) continue;
                        if (lk.kind == LaneLinkKind::Turn) ++tu; else ++nt;
                    }
                    const auto role = [&](const auto& wy) {
                        return na == wy->node_ids.front() ? std::string("s") : na == wy->node_ids.back() ? std::string("e") : std::string("m");
                    };
                    shared += " " + std::to_string(na) + ":" + lane_graph_class_name(lgn) + ":" + std::to_string(nt) + "/" + std::to_string(tu) + ":" + role(wa) + role(wb);
                }
            const auto open_n = [&](std::int64_t id) {
                const auto it = std::lower_bound(plan.ways.begin(), plan.ways.end(), id, [](const SurfaceWay& a, std::int64_t v) { return a.way_id < v; });
                return it != plan.ways.end() && it->way_id == id ? static_cast<int>(it->open.size()) : -1;
            };
            const auto len_of = [&](std::int64_t id) {
                for (const auto& p : cp.ways) if (p.way_id == id) return p.length_m;
                return -1.0;
            };
            std::printf("PI %lld %lld %lld %.1f %.1f %.4f %s %s %d %d %.1f %.1f %.4f %d%s\n", static_cast<long long>(c.id), static_cast<long long>(r.worst_way[0]),
                        static_cast<long long>(r.i1_partner_way), r.worst_s[0], r.i1_partner_s, r.margin[0], wa ? tag_of(*wa, "highway").c_str() : "?",
                        wb ? tag_of(*wb, "highway").c_str() : "?", open_n(r.worst_way[0]), open_n(r.i1_partner_way), len_of(r.worst_way[0]), len_of(r.i1_partner_way), r.i1_free_ov, r.i1_shared_pair ? 1 : 0, shared.empty() ? " -" : shared.c_str());
        }
        // census (ROADS item-3 trace): at the node two ways of this component share, the R1 links and roles, each way's free bands,
        // its parts, and its boundaries at the node station free / without the rule-3 parts / solved, in the ref frame and in world E N
        for (const auto& [ja, jb] : g_join_traces) {
            if (!std::binary_search(c.ways.begin(), c.ways.end(), ja) || !std::binary_search(c.ways.begin(), c.ways.end(), jb)) continue;
            const auto* wa = way_at(ja);
            const auto* wb = way_at(jb);
            if (!wa || !wb) continue;
            for (const auto na : wa->node_ids) {
                if (std::find(wb->node_ids.begin(), wb->node_ids.end(), na) == wb->node_ids.end()) continue;
                const auto g = match_node_lanes(*builder, na, rr, lg);
                std::printf("JT %lld %lld %lld %lld %s %s links=%s roles=%s flags=%s\n", static_cast<long long>(c.id), static_cast<long long>(na),
                            static_cast<long long>(ja), static_cast<long long>(jb), lane_graph_class_name(g).c_str(), arms_text(g).c_str(),
                            links_text(g).c_str(), roles_text(g).c_str(), flags_text(g.flags).c_str());
                for (const auto wid : {ja, jb}) {
                    const auto* rw = way_at(wid);
                    const WayProfile* p = nullptr;
                    for (const auto& q : cp.ways) if (q.way_id == wid) p = &q;
                    if (!p) continue;
                    ReferenceFitLimits lim;
                    lim.allow_curvature_exceptions = true;
                    lim.chord_half_width_factor = static_cast<double>(rr.reference.chord_half_width_percent) / 100.0;
                    lim.chord_margin_m = static_cast<double>(rr.reference.chord_margin_mm) / 1000.0;
                    const auto ref = builder->fit(wid, lim);
                    if (!ref) continue;
                    const bool at_start = rw->node_ids.front() == na;
                    const double s = at_start ? 0.0 : p->length_m;
                    std::string bands;
                    for (std::size_t k = 0; k < p->free.bands.size(); ++k) {
                        const auto& bd = p->free.bands[k];
                        char b[128];
                        std::snprintf(b, sizeof b, " %zu:k%d:d%d:c%d:%d:s%d/%d:e%d/%d", k, static_cast<int>(bd.kind), static_cast<int>(bd.direction), bd.counted ? 1 : 0,
                                      bd.width_mm, bd.start.length_mm, bd.start.from_width_mm, bd.end.length_mm, bd.end.from_width_mm);
                        bands += b;
                    }
                    std::printf("JTW %lld %lld %s s=%.3f len=%.3f oneway=%s lanes=%s anchor=%d/%d/%d offset_mode=%d flags=%u%s\n", static_cast<long long>(wid),
                                static_cast<long long>(na), tag_of(*rw, "highway").c_str(), s, p->length_m, tag_of(*rw, "oneway").c_str(), tag_of(*rw, "lanes").c_str(),
                                static_cast<int>(p->free.anchor.band), static_cast<int>(p->free.anchor.edge), static_cast<int>(p->free.anchor.source),
                                static_cast<int>(p->free.offset.mode), static_cast<unsigned>(p->free.flags), bands.c_str());
                    for (std::size_t q = 0; q < p->offset.size(); ++q) {
                        const auto& part = p->offset[q];
                        std::string kn;
                        for (const auto& k : part.f.knots) { char b[96]; std::snprintf(b, sizeof b, " %.3f:%.4f", k.s_m, k.v_m); kn += b; }
                        std::printf("JTP %lld off %zu rule%d node %lld end %d taper %d v@s %.4f%s\n", static_cast<long long>(wid), q, static_cast<int>(part.rule),
                                    static_cast<long long>(part.node_id), static_cast<int>(part.end), part.taper ? 1 : 0, part.f.at(s), kn.c_str());
                    }
                    for (std::size_t band = 0; band < p->width.size(); ++band)
                        for (std::size_t q = 0; q < p->width[band].size(); ++q) {
                            const auto& part = p->width[band][q];
                            std::string kn;
                            for (const auto& k : part.f.knots) { char b[96]; std::snprintf(b, sizeof b, " %.3f:%.4f", k.s_m, k.v_m); kn += b; }
                            std::printf("JTP %lld width%zu %zu rule%d node %lld end %d taper %d v@s %.4f%s\n", static_cast<long long>(wid), band, q, static_cast<int>(part.rule),
                                        static_cast<long long>(part.node_id), static_cast<int>(part.end), part.taper ? 1 : 0, part.f.at(s), kn.c_str());
                        }
                    WayProfile no3 = *p;
                    no3.offset.erase(std::remove_if(no3.offset.begin(), no3.offset.end(), [](const ProfilePart& x) { return x.rule == ProfileRule::Secondary; }), no3.offset.end());
                    for (auto& wv : no3.width)
                        wv.erase(std::remove_if(wv.begin(), wv.end(), [](const ProfilePart& x) { return x.rule == ProfileRule::Secondary; }), wv.end());
                    const auto pose = ref->at(s);
                    if (!pose) continue;
                    double sn, cs; det::sincos(pose->heading, sn, cs);
                    const auto line = [&](const char* tag, auto&& fill) {
                        std::vector<double> t(p->free.bands.size() + 1);
                        if (!fill(std::span<double>(t))) return;
                        std::string out;
                        for (const auto x : t) { char b[96]; std::snprintf(b, sizeof b, " %.4f@%.3f,%.3f", x, pose->x - x * sn, pose->y + x * cs); out += b; }
                        std::printf("JTB %lld %s heading=%.5f ref=%.3f,%.3f%s\n", static_cast<long long>(wid), tag, pose->heading, pose->x, pose->y, out.c_str());
                    };
                    line("free", [&](std::span<double> t) { return p->free.boundaries_at(s, t); });
                    line("no_r3", [&](std::span<double> t) { return no3.boundaries_at(s, t); });
                    line("solved", [&](std::span<double> t) { return p->boundaries_at(s, t); });
                }
            }
        }
        if (g_dump_components.count(c.id))
            for (const auto& l : cp.landings)
                for (const auto& ts : l.trace)
                    std::printf("PT2 %lld %lld %lld %.2f %.2f %d %.4f %.4f %.4f %.4f %.3f %.4f %d %.4f %.4f %.4f %.4f %.1f %.1f\n", static_cast<long long>(c.id),
                                static_cast<long long>(l.node_id), static_cast<long long>(l.secondary_way), ts.dd, ts.s, ts.valid ? 1 : 0, ts.g_free, ts.g_cur,
                                ts.g_solved, ts.d_shift, ts.a_sol, ts.cos_theta, ts.parts, ts.v[0], ts.dv[0], ts.v[1], ts.dv[1], l.trace_d_last_m, l.trace_d_lo_m);
        if (g_dump_components.count(c.id))   // PE component way length start_node end_node (I4 census: the chain room)
            for (const auto& p : cp.ways)
                if (const auto* rw = way_at(p.way_id); rw && !rw->node_ids.empty())
                    std::printf("PE %lld %lld %.2f %lld %lld\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id), p.length_m,
                                static_cast<long long>(rw->node_ids.front()), static_cast<long long>(rw->node_ids.back()));
        if (g_dump_components.count(c.id))
            for (const auto& p : cp.ways)
                for (std::size_t q = 0; q < p.offset.size(); ++q) {
                    const auto& part = p.offset[q];
                    std::string kn;
                    for (const auto& k : part.f.knots) { char b[96]; std::snprintf(b, sizeof b, " %.3f:%.4f:%.4f", k.s_m, k.v_m, k.d_m); kn += b; }
                    std::printf("PK %lld %lld %zu %d %lld %d %d %.2f %.2f %.2f %s\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id), q,
                                static_cast<int>(part.rule), static_cast<long long>(part.node_id), static_cast<int>(part.end), part.taper ? 1 : 0, part.data_m, part.block_m,
                                p.length_m, kn.c_str());
                }
        for (const auto& p : cp.ways) {
            DupEntry de{c.id, cp.fallback, p.length_m, p.free.bands.size() + 1, {}, {}};
            {   // ROADS R-5 (census): every part of this component on the way - o|w<band>:rule:node:end:taper:from-to:max|v|
                const auto add = [&](const ProfilePart& part, const std::string& tag) {
                    if (part.f.knots.empty()) return;
                    double mx = 0;
                    for (const auto& k : part.f.knots) mx = std::max(mx, std::fabs(k.v_m));
                    char b[160];
                    std::snprintf(b, sizeof b, " %s:%d:%lld:%d:%d:%.1f-%.1f:%.3f", tag.c_str(), static_cast<int>(part.rule),
                                  static_cast<long long>(part.node_id), static_cast<int>(part.end), part.taper ? 1 : 0,
                                  part.f.knots.front().s_m, part.f.knots.back().s_m, mx);
                    de.parts += b;
                };
                for (const auto& part : p.offset) add(part, "o");
                for (std::size_t bd = 0; bd < p.width.size(); ++bd) for (const auto& part : p.width[bd]) add(part, "w" + std::to_string(bd));
            }
            std::vector<double> t(p.free.bands.size() + 1), f0(p.free.bands.size() + 1);
            for (double s = 0;; s += 1) {   // per station: the largest |solved - free| boundary move of this component
                const double ss = s < p.length_m ? s : p.length_m;
                double mv = 0;
                if (p.boundaries_at(ss, std::span<double>(t)) && p.free.boundaries_at(ss, std::span<double>(f0)))
                    for (std::size_t k = 0; k < t.size(); ++k) mv = std::max(mv, std::fabs(t[k] - f0[k]));
                de.b.push_back(mv);
                if (ss >= p.length_m) break;
            }
            dup[p.way_id].push_back(std::move(de));
        }
        if (g_dump_components.count(c.id))
            for (const auto& p : cp.ways)
                for (std::size_t b = 0; b < p.width.size(); ++b)
                    for (std::size_t q = 0; q < p.width[b].size(); ++q) {
                        const auto& part = p.width[b][q];
                        std::string kn;
                        for (const auto& k : part.f.knots) { char bb[96]; std::snprintf(bb, sizeof bb, " %.3f:%.4f:%.4f", k.s_m, k.v_m, k.d_m); kn += bb; }
                        std::printf("PKW %lld %lld %zu %zu %d %lld %d %d %d %.2f%s\n", static_cast<long long>(c.id), static_cast<long long>(p.way_id), b, q,
                                    static_cast<int>(part.rule), static_cast<long long>(part.node_id), static_cast<int>(part.end), part.taper ? 1 : 0, part.read ? 1 : 0,
                                    p.length_m, kn.c_str());
                    }
        for (const auto& p : cp.ways) {
            const auto* rw = way_at(p.way_id);
            std::printf("PW %lld %s %lld %.5f %zu %.4f %.4f\n", static_cast<long long>(p.way_id), rw ? tag_of(*rw, "highway").c_str() : "?",
                        static_cast<long long>(c.id), p.max_offset_slope(), p.offset_knots(), p.scale_start, p.scale_end);
        }
        for (const auto& nt : cp.notes) {
            const auto* sw = way_at(nt.secondary_way);
            const std::string r1 = lane_graph_class_name(match_node_lanes(*builder, nt.node_id, rr, lg));
            int sec_dir = 9, n_arms = 0, single = -1;
            arm_info(nt.node_id, nt.secondary_way, sec_dir, n_arms, single);
            std::printf("PN %lld %lld %lld %d %.5f %.5f %d %.1f %d %.5f %d %.5f %.5f %d %d %s %s %.4f %.3f %.5f %.4f %.1f %.1f %.4f %.4f %d %d %d %.4f %.2f %.2f %.4f %d %d %d %d %d %d\n", static_cast<long long>(c.id), static_cast<long long>(nt.node_id),
                        static_cast<long long>(nt.secondary_way), nt.clamped ? 1 : 0, nt.need_rate, nt.class_rate, nt.node_target ? 1 : 0,
                        nt.overlap_m, nt.cos_node_valid ? 1 : 0, nt.cos_node, nt.cos_last_valid ? 1 : 0, nt.cos_last, nt.min_cos, nt.angle ? 1 : 0,
                        nt.junction ? 1 : 0, r1.c_str(), sw ? tag_of(*sw, "highway").c_str() : "?", nt.g_free0, nt.open_m, nt.open_rate, nt.g_free_mean,
                        nt.d_last_coarse, nt.d_last_loc, nt.push_coarse, nt.push_loc, sec_dir, n_arms, single, nt.g_max, nt.fo_end, nt.fp_end, nt.fp_v,
                        nt.open_junction ? 1 : 0, nt.angle_junction ? 1 : 0, nt.ramp_o, nt.ramp_p, nt.cap_o, nt.cap_p);
        }
        for (const auto& ss : cp.stretches) {
            const auto* sw = way_at(ss.way_id);
            std::printf("PS %lld %lld %lld %lld %s %.2f %.2f %.5f %.1f %.5f %.1f\n", static_cast<long long>(c.id), static_cast<long long>(ss.node_id),
                        static_cast<long long>(ss.secondary_way), static_cast<long long>(ss.way_id), sw ? tag_of(*sw, "highway").c_str() : "?",
                        ss.s_lo, ss.s_hi, ss.max_shear, ss.over_half_m, ss.max_edge_rate, ss.over_one_m);
        }
        for (const auto& l : cp.landings)
            std::printf("PL %lld %lld %lld %lld %s %d %d %.4f %.4f %d %.4f %.2f %.4f %zu %d %d %.4f %.4f %.4f %.2f %.4f %.4f %d %.4f %.2f %d %.4f %.2f %zu %.2f %.3f\n", static_cast<long long>(c.id), static_cast<long long>(l.node_id),
                        static_cast<long long>(l.secondary_way), static_cast<long long>(l.primary_way), l.fork ? "fork" : "merge", l.live ? 1 : 0,
                        l.node_valid ? 1 : 0, l.gap_node_m, l.centre_m, l.gap_valid ? 1 : 0, l.min_gap_m, l.open_m, l.max_gap_m, l.invalid, l.rate_clamped ? 1 : 0,
                        l.nose_valid ? 1 : 0, l.nose_residual_m, l.nose_free_m, l.nose_dshift_m,
                        l.max_gap_at_m, l.max_gap_free_m, l.max_gap_dshift_m, l.lov_valid ? 1 : 0, l.lov_i1_margin_m, l.lov_at_m,
                        l.outer_valid ? 1 : 0, l.outer_min_m, l.outer_at_m, l.outer_overs, l.full_m, l.full_wsum_m);
        if (!s16.empty())
            for (const auto nd : c.nodes) {
                if (!s16.count(nd)) continue;
                S16New v; v.comp = c.id; v.fb = cp.fallback; v.fm = cp.fork_merge;
                for (const auto& nt : cp.notes) {
                    if (nt.node_id != nd) continue;
                    if (v.note && nt.secondary_way != s16[nd].r) continue;
                    v.note = true; v.sec = nt.secondary_way; v.junction = nt.junction; v.open_m = nt.open_m; v.overlap_m = nt.overlap_m;
                }
                for (const auto& l : cp.landings) if (l.node_id == nd && l.secondary_way == v.sec) v.full_m = l.full_m;
                s16_new[nd] = v;
            }
        if (gf && (g_geom_comps.count(c.id) || (gbox && c.max_x >= gbox[0] && c.min_x <= gbox[2] && c.max_y >= gbox[1] && c.min_y <= gbox[3]))) {
            double cx = 0, cy = 0;
            node_xy(c.id, cx, cy);
            std::fprintf(gf, "C %lld %s %d %.3f %.3f\n", static_cast<long long>(c.id), profile_fallback_name(cp.fallback), cp.fork_merge ? 1 : 0, cx, cy);
            const std::vector<std::int64_t> closed = solver.junction_nodes(cp);
            for (const auto& l : cp.landings) {
                if (l.gore.size() < 3) continue;
                std::fprintf(gf, "G %lld %lld %lld", static_cast<long long>(c.id), static_cast<long long>(l.node_id), static_cast<long long>(l.secondary_way));
                for (const auto& [x, y] : l.gore) std::fprintf(gf, " %.3f,%.3f", x, y);
                std::fprintf(gf, "\n");
            }
            for (const auto& nt : cp.notes) {
                double x = 0, y = 0;
                if (node_xy(nt.node_id, x, y))
                    std::fprintf(gf, "P %lld %lld %lld %.3f %.3f %d\n", static_cast<long long>(c.id), static_cast<long long>(nt.node_id), static_cast<long long>(nt.secondary_way), x, y, nt.junction ? 1 : 0);
            }
            const auto emit = [&](const char* tag, std::int64_t way, int k, const RoadReferenceLine& ref, double len, auto&& bnd, std::size_t nb) {
                std::vector<double> t(nb + 1);
                const int n = static_cast<int>(len) + 1;
                for (int i = 0; i <= n; ++i) {
                    const double s = i < n ? static_cast<double>(i) : len;
                    if (s > len) continue;
                    if (!bnd(s, std::span<double>(t))) continue;
                    const auto pose = ref.at(s);
                    if (!pose) continue;
                    double sn, cs; det::sincos(pose->heading, sn, cs);
                    std::fprintf(gf, "%s %lld %d %.3f", tag, static_cast<long long>(way), k, s);
                    for (const auto x : t) std::fprintf(gf, " %.3f,%.3f", pose->x - x * sn, pose->y + x * cs);
                    std::fprintf(gf, "\n");
                }
            };
            for (const auto& bm : cmk.boundaries)
                for (const auto& run : bm.runs)
                    std::fprintf(gf, "M %lld %u %.3f %.3f %s\n", static_cast<long long>(bm.way_id), static_cast<unsigned>(bm.boundary),
                                 static_cast<double>(run.from_mm) / 1000.0, static_cast<double>(run.to_mm) / 1000.0, marking_kind_name(run.kind));
            for (const auto& g : cmk.gores)
                std::fprintf(gf, "MG %lld %lld %.3f %d\n", static_cast<long long>(g.node_id), static_cast<long long>(g.secondary_way), g.widest_m, g.hatched ? 1 : 0);
            for (const auto& p : cp.ways) {
                const auto ref = builder->fit(p.way_id, glim);
                if (!ref) continue;
                std::fprintf(gf, "W %lld %lld %.3f %zu", static_cast<long long>(c.id), static_cast<long long>(p.way_id), p.length_m, p.free.bands.size());
                for (const auto& bd : p.free.bands) std::fprintf(gf, " %d:%d", static_cast<int>(bd.kind), bd.counted ? 1 : 0);
                std::fprintf(gf, "\n");
                // ROADS V2 option b: NEW draws what R5 serves - facing non-counted bands absent on open sides (F: the free profile served)
                emit("N", p.way_id, 0, *ref, p.length_m, [&](double s, std::span<double> t) { return solver.served_boundaries(p.way_id, &p, closed, s, t); }, p.free.bands.size());
                emit("F", p.way_id, 0, *ref, p.length_m, [&](double s, std::span<double> t) { return solver.served_boundaries(p.way_id, nullptr, closed, s, t); }, p.free.bands.size());
                // old: encoding 10, one cross-section per stretch on the stretch's own reference
                const auto sts = builder->stretches(p.way_id);
                if (!sts) continue;
                for (std::size_t k = 0; k < sts->size(); ++k) {
                    const auto f = builder->fit_stretch(p.way_id, (*sts)[k], glim);
                    if (!f) continue;
                    CrossSectionTrace tr;
                    const auto xs = resolve_cross_section(*builder, p.way_id, (*sts)[k], f->length_m, rr, &tr, &glim);
                    if (!xs || !xs->xs) continue;
                    const auto& X = *xs->xs;
                    std::fprintf(gf, "OW %lld %lld %zu %.3f %zu", static_cast<long long>(c.id), static_cast<long long>(p.way_id), k, f->length_m, X.bands.size());
                    for (const auto& bd : X.bands) std::fprintf(gf, " %d:%d", static_cast<int>(bd.kind), bd.counted ? 1 : 0);
                    std::fprintf(gf, " notes=%s/%s\n", cross_section_end_note_name(tr.ends[0].note), cross_section_end_note_name(tr.ends[1].note));
                    emit("O", p.way_id, static_cast<int>(k), *f, f->length_m, [&](double s, std::span<double> t) { return X.boundaries_at(s, t); }, X.bands.size());
                }
            }
        }
    }
    if (gf) std::fclose(gf);
    std::printf("MKSUM components %zu fallback_components %zu fallback_boundaries %zu boundaries %zu runs %zu gaps %zu unmatched %zu open_not_none %zu",
                mk.components, mk.fallback_components, mk.fallback_boundaries, mk.boundaries, mk.runs, mk.gaps, mk.unmatched, mk.open_not_none);
    for (int k = 0; k < kMarkingKinds; ++k) std::printf(" %s=%zu/%.1f", marking_kind_name(static_cast<MarkingKind>(k)), mk.by_kind[k], mk.metres[k]);
    std::printf(" gores %zu hatched %zu forbid_end %zu slivers %zu\n", mk.gores, mk.hatched, mk.forbid_end, mk.slivers);
    for (const auto& [w, b] : mk.fe_examples) std::printf("MKFE %lld %u\n", static_cast<long long>(w), static_cast<unsigned>(b));
    // ROADS gore-start ruling: the pre-nose bulges, the 10 largest gaps (ties by component, node, way)
    std::sort(mk.bulge_list.begin(), mk.bulge_list.end(), [](const auto& a, const auto& b) {
        return std::tie(b.second.gap_m, a.first, a.second.node_id, a.second.secondary_way) < std::tie(a.second.gap_m, b.first, b.second.node_id, b.second.secondary_way); });
    if (g_frame) {
        auto r = fr.res; std::sort(r.begin(), r.end());
        const auto q = [&](double f) { return r.empty() ? 0.0 : r[std::min(r.size() - 1, static_cast<std::size_t>(f * static_cast<double>(r.size())))]; };
        std::size_t g1 = 0, g10 = 0; for (const double v : r) { if (v > 0.001) ++g1; if (v > 0.010) ++g10; }
        std::printf("FRSUM entries %zu kind1_candidates %zu on_multi_stretch_ways %zu measured %zu errors %zu max %.6f p50 %.6f p99 %.6f over_1mm %zu over_10mm %zu\n",
                    fr.entries, fr.cand, fr.cand_multi, r.size(), fr.errors, r.empty() ? 0.0 : r.back(), q(0.5), q(0.99), g1, g10);
        const auto stats = [](const char* name, std::vector<double> v, double c1, double c2) {
            std::sort(v.begin(), v.end());
            const auto qq = [&](double f) { return v.empty() ? 0.0 : v[std::min(v.size() - 1, static_cast<std::size_t>(f * static_cast<double>(v.size())))]; };
            std::size_t n1 = 0, n2 = 0; for (const double x : v) { if (x > c1) ++n1; if (x > c2) ++n2; }
            std::printf("FR2 %s n %zu p50 %.4f p99 %.4f max %.4f over_%g %zu over_%g %zu\n", name, v.size(), qq(0.5), qq(0.99), v.empty() ? 0.0 : v.back(), c1, n1, c2, n2);
        };
        std::printf("FR2 ways %zu multi_stretch %zu errors %zu\n", fr.ways, fr.ways_multi, fr.errors);
        std::printf("FR2 interior_nodes total %zu smoothed %zu broken %zu\n", fr.int_total, fr.int_smooth, fr.int_broken);
        stats("a_cross_track_m", fr.xt, 0.1, 0.5);
        stats("b_dev_solver_m", fr.dev_solver, 0.5, 3.0);
        {   // ROADS AD (b): the absolute row, every solved way's two-sided Hausdorff to its raw OSM polyline (gate: over_0.5 == 0)
            auto v = fr.dev_solver; std::sort(v.begin(), v.end());
            const auto qq = [&](double f) { return v.empty() ? 0.0 : v[std::min(v.size() - 1, static_cast<std::size_t>(f * static_cast<double>(v.size())))]; };
            std::size_t a = 0, b = 0, c3 = 0; for (const double x : v) { if (x > 0.5) ++a; if (x > 1.0) ++b; if (x > 3.0) ++c3; }
            std::printf("FR2 abs_hausdorff_osm_m n %zu p50 %.4f p99 %.4f max %.4f over_0.5 %zu over_1 %zu over_3 %zu\n", v.size(), qq(0.5), qq(0.99),
                        v.empty() ? 0.0 : v.back(), a, b, c3);
            std::printf("FR2 geometry_fallback components %zu\n", fr.geometry_fallback.size());
            std::printf("FR2 boundary_crossings components %zu ways %zu total %zu\n", fr.bx_comps.size(), fr.bx_ways, fr.bx_total);
            for (const auto& [hw, cc] : fr.curv)   // ROADS X3ts addition 3, no gate yet
                std::printf("FR2C %s ways %zu k_ways %zu below_ways %zu below_pieces %zu min_radius_m %.1f floor_arcs %zu small_breaks_kept %zu join_breaks %zu\n", hw.c_str(), cc.ways,
                            cc.k_ways, cc.below_ways, cc.below_pieces, cc.kmax > 0 ? 1.0 / cc.kmax : 0.0, cc.floor_arcs, cc.small_kept, cc.join_breaks);
            {   // ROADS S1 ruling, item 2: heading break at degree-2 way-end joins of solved ways, base and X3ts frame, by cause
                std::map<std::int64_t, std::pair<std::size_t, std::size_t>> deg;   // node -> (way ends, interior uses), whole graph
                for (const auto& gw : merged->ways)
                    for (std::size_t i = 0; i < gw.node_ids.size(); ++i) {
                        if (!fr.join_ends.count(gw.node_ids[i])) continue;
                        auto& d = deg[gw.node_ids[i]];
                        if (i == 0 || i + 1 == gw.node_ids.size()) ++d.first; else ++d.second;
                    }
                // new_*: joins the base fit runs through (break <= 1 deg) that the X3ts frame breaks by more than 3 deg; base breaks are
                // OSM corners the reference fit already keeps. chord: the X3ts end segment on either side is straight or a
                // rounded-corner piece, the rounded fallback's shape.
                struct JoinRow { std::size_t n = 0, o1 = 0, o3 = 0, o5 = 0, n3 = 0, n3c = 0; double mx = 0, nmx = 0; };
                std::map<std::string, JoinRow> rows[2];
                const double deg1 = 3.14159265358979323846 / 180.0;
                for (const auto& [node, ends] : fr.join_ends) {
                    const auto d = deg.find(node);
                    if (ends.size() != 2 || d == deg.end() || d->second.first != 2 || d->second.second != 0 || ends[0].way == ends[1].way) continue;
                    const std::string hw = ends[0].hw == ends[1].hw ? ends[0].hw : std::min(ends[0].hw, ends[1].hw) + "|" + std::max(ends[0].hw, ends[1].hw);
                    double r2[2];
                    for (int k = 0; k < 2; ++k) r2[k] = std::abs(std::remainder(ends[0].heading[k] - ends[1].heading[k], 3.14159265358979323846));   // direction-free
                    const bool fresh = r2[0] <= deg1 && r2[1] > 3 * deg1, chord = ends[0].rounded[1] || ends[1].rounded[1];
                    for (int k = 0; k < 2; ++k)
                        for (auto* row : {&rows[k][hw], &rows[k]["all"]}) {
                            ++row->n; row->mx = std::max(row->mx, r2[k]);
                            if (r2[k] > deg1) ++row->o1;
                            if (r2[k] > 3 * deg1) ++row->o3;
                            if (r2[k] > 5 * deg1) ++row->o5;
                            if (k == 1 && fresh) { ++row->n3; if (chord) ++row->n3c; row->nmx = std::max(row->nmx, r2[1]); }
                        }
                    if (fresh)
                        std::printf("FRJ %lld %lld %lld %.4f %.4f %d %s\n", static_cast<long long>(node), static_cast<long long>(ends[0].way),
                                    static_cast<long long>(ends[1].way), r2[0] / deg1, r2[1] / deg1, chord ? 1 : 0, hw.c_str());
                }
                for (int k = 0; k < 2; ++k)
                    for (const auto& [hw, row] : rows[k])
                        std::printf("FR2J %s %s joins %zu over_1deg %zu over_3deg %zu over_5deg %zu max_deg %.2f new_over_3deg %zu new_chord %zu new_other %zu new_max_deg %.2f\n",
                                    k ? "x3ts" : "base", hw.c_str(), row.n, row.o1, row.o3, row.o5, row.mx / deg1, row.n3, row.n3c, row.n3 - row.n3c, row.nmx / deg1);
                {   // ROADS join-heading ruling addition: the one-sided row. FR2J joins a landing trace crosses; per join the larger
                    // |g_solved| either side; over: above shared_fit_tol, over2: above 2 x shared_fit_tol
                    const double tol = pr.shared_fit_tol_mm / 1000.0;
                    std::map<std::string, std::vector<double>> by;
                    for (const auto& [wp, jg] : fr.join_g) {
                        const double gmax = jg.worst;
                        const auto* wa = fr_way(wp.first); const auto* wb = fr_way(wp.second);
                        if (!wa || !wb || wa->node_ids.empty() || wb->node_ids.empty()) continue;
                        std::int64_t node = 0;
                        for (const std::int64_t x : {wa->node_ids.front(), wa->node_ids.back()})
                            if (x == wb->node_ids.front() || x == wb->node_ids.back()) node = x;
                        const auto je = fr.join_ends.find(node);
                        const auto d = deg.find(node);
                        if (node == 0 || je == fr.join_ends.end() || je->second.size() != 2 || d == deg.end() || d->second.first != 2 || d->second.second != 0) continue;
                        const auto& ends = je->second;
                        const std::string hw = ends[0].hw == ends[1].hw ? ends[0].hw : std::min(ends[0].hw, ends[1].hw) + "|" + std::max(ends[0].hw, ends[1].hw);
                        by[hw].push_back(gmax); by["all"].push_back(gmax);
                        // ROADS ruling 2026-11-25: per traced join, each side's frame end (rounded fallback, pre-transition break,
                        // transition length and radius) and g_solved either side
                        std::printf("FR2JT %lld %s", static_cast<long long>(node), hw.c_str());
                        for (const std::int64_t wy : {jg.way_before, jg.way_after}) {
                            const FrameCensus::JoinEnd* e = ends[0].way == wy ? &ends[0] : ends[1].way == wy ? &ends[1] : nullptr;
                            const double g = wy == jg.way_before ? jg.g_before : jg.g_after;
                            if (!e) { std::printf(" | %lld ? g %.4f", static_cast<long long>(wy), g); continue; }
                            std::printf(" | %lld fb %d join_deg %.3f break_deg %.3f trans %d len %.3f r %.1f g %.4f", static_cast<long long>(wy), e->x3ts.join ? 1 : 0,
                                        e->x3ts.join_break_rad * 180.0 / 3.14159265358979323846,
                                        e->x3ts.break_rad * 180.0 / 3.14159265358979323846, e->x3ts.transition_length_m > 0 ? 1 : 0,
                                        e->x3ts.transition_length_m, e->x3ts.transition_radius_m, g);
                        }
                        std::printf("\n");
                    }
                    for (auto& [hw, v2] : by) {
                        std::sort(v2.begin(), v2.end());
                        std::size_t o1 = 0, o2 = 0; for (const double x : v2) { if (x > tol + 1e-9) ++o1; if (x > 2 * tol + 1e-9) ++o2; }
                        std::printf("FR2JS %s joins_traced %zu over_tol %zu over_2tol %zu p99 %.4f max %.4f tol %.4f\n", hw.c_str(), v2.size(), o1, o2,
                                    v2[std::min(v2.size() - 1, static_cast<std::size_t>(0.99 * static_cast<double>(v2.size())))], v2.back(), tol);
                    }
                }
            }
        }
        stats("b_dev_served_m", fr.dev_served, 0.5, 3.0);
        stats("b_dev_solver_over_tol", fr.dev_solver_ratio, 1.0, 2.0);
        stats("b_dev_served_over_tol", fr.dev_served_ratio, 1.0, 2.0);
        std::printf("FR2 b_over_tolerance solver %zu served %zu\n", fr.dev_solver_over, fr.dev_served_over);
        stats("c_node_miss_m", fr.miss, 0.05, 0.5);
        stats("d_heading_rad", fr.head, 0.01, 0.05);
        const auto tops = [](const char* name, const std::vector<std::pair<double, std::int64_t>>& v) {
            for (const auto& [val, way] : v) std::printf("FR2TOP %s %.4f way %lld\n", name, val, static_cast<long long>(way));
        };
        {
            auto v = fr.hdiff; std::sort(v.begin(), v.end());
            const auto qq = [&](double f) { return v.empty() ? 0.0 : v[std::min(v.size() - 1, static_cast<std::size_t>(f * static_cast<double>(v.size())))]; };
            std::size_t n5 = 0, nneg = 0; for (const double x : v) { if (x > 0.5) ++n5; if (x < -0.5) ++nneg; }
            std::printf("FR2 h_diff_solver_minus_served_m n %zu p50 %.4f p99 %.4f max %.4f min %.4f over_0.5 %zu under_-0.5 %zu\n", v.size(), qq(0.5), qq(0.99),
                        v.empty() ? 0.0 : v.back(), v.empty() ? 0.0 : v.front(), n5, nneg);
            tops("h_diff", fr.top_hdiff);
        }
        tops("a", fr.top_xt); tops("b_solver", fr.top_dev); tops("c", fr.top_miss); tops("d", fr.top_head);
    }
    std::printf("MKBULGE pre_nose_bulges %zu max_gap_m %.3f\n", mk.bulges, mk.bulge_max);
    {   // R5 D2: split disagreements of ways in two solved components, through the serving pass itself
        LaneSurfaceRules lsr; lsr.lane_graph = &lg; lsr.surface = &sr; lsr.profile = &pr;
        const auto served = solve_lane_surfaces(*builder, rr, lsr);
        if (!served) std::printf("MKSPLIT error %s\n", served.error().message.c_str());
        else {
            std::int64_t total_mm = 0;
            std::map<std::string, std::pair<std::size_t, std::int64_t>> by_class;
            for (const auto& d : served->split_disagreements) {
                const auto* w = way_at(d.way_id);
                auto& c = by_class[w ? tag_of(*w, "highway") : std::string("?")];
                ++c.first; c.second += d.length_mm; total_mm += d.length_mm;
            }
            std::printf("MKSPLIT two_component_ways %zu disagreeing_ways %zu metres %.3f\n", served->two_component_ways,
                        served->split_disagreements.size(), static_cast<double>(total_mm) / 1000.0);
            for (const auto& [hw, c] : by_class) std::printf("MKSPLITC %s %zu %.3f\n", hw.c_str(), c.first, static_cast<double>(c.second) / 1000.0);
            auto worst = served->split_disagreements;
            std::sort(worst.begin(), worst.end(), [](const SplitDisagreement& a, const SplitDisagreement& b) {
                return a.length_mm != b.length_mm ? a.length_mm > b.length_mm : a.way_id < b.way_id; });
            std::size_t shifted_ways = 0, change_ways = 0; std::int64_t shifted_max = 0, change_mm = 0;
            const auto kinds = [](const std::vector<MarkingKind>& ks) {
                std::string s; for (const auto k : ks) { if (!s.empty()) s += ','; s += marking_kind_name(k); } return s.empty() ? std::string("-") : s; };
            for (const auto& d : served->split_disagreements) {
                bool change = false;
                for (const auto& b : d.detail) {
                    if (b.shifted_edge()) shifted_max = std::max(shifted_max, b.length_mm); else { change = true; change_mm += b.length_mm; }
                    const auto* w = way_at(d.way_id);
                    std::printf("MKSPLITD %lld %s %u %.3f %.3f %s %s/%s\n", static_cast<long long>(d.way_id), w ? tag_of(*w, "highway").c_str() : "?",
                                static_cast<unsigned>(b.boundary), static_cast<double>(b.length_mm) / 1000.0,
                                static_cast<double>(d.gap_to_mm - d.gap_from_mm) / 1000.0, b.shifted_edge() ? "shifted" : "kinds",
                                kinds(b.start_kinds).c_str(), kinds(b.end_kinds).c_str());
                }
                ++(change ? change_ways : shifted_ways);
            }
            std::printf("MKSPLITS shifted_edge_ways %zu max_m %.3f kind_change_ways %zu metres %.3f\n", shifted_ways,
                        static_cast<double>(shifted_max) / 1000.0, change_ways, static_cast<double>(change_mm) / 1000.0);
            std::printf("MKSPLITG shifted_max_m %.3f limit_m %.3f %s kind_change_ways %zu\n", static_cast<double>(shifted_max) / 1000.0,
                        static_cast<double>(pr.split_shifted_edge_max_mm) / 1000.0, shifted_max <= pr.split_shifted_edge_max_mm ? "pass" : "FAIL",
                        change_ways);
            for (std::size_t i = 0; i < worst.size() && i < 3; ++i) {
                const auto* w = way_at(worst[i].way_id);
                std::printf("MKSPLITX %lld %s %u %.3f\n", static_cast<long long>(worst[i].way_id), w ? tag_of(*w, "highway").c_str() : "?",
                            static_cast<unsigned>(worst[i].boundaries), static_cast<double>(worst[i].length_mm) / 1000.0);
            }
        }
    }
    {   // ROADS C2 (ii) A/B: the lane|gore row without its if_unmarked (the table before the ruling) against the shipped table
        MarkingTable old_tab = builtin_marking_table_de();
        std::size_t gore_rows = 0;
        for (auto& r : old_tab.rows)
            if (r.left == MarkingSidePattern::Lane && r.right == MarkingSidePattern::Gore) { r.has_unmarked = false; ++gore_rows; }
        LaneSurfaceRules nw; nw.lane_graph = &lg; nw.surface = &sr; nw.profile = &pr;
        LaneSurfaceRules od = nw; od.markings = &old_tab;
        const auto a = solve_lane_surfaces(*builder, rr, od);
        const auto b = solve_lane_surfaces(*builder, rr, nw);
        if (gore_rows != 1 || !a || !b || a->ways.size() != b->ways.size()) std::printf("MKUNMARK error\n");
        else {
            // changed intervals per way, mm
            struct Chg { std::int64_t lo, hi; std::size_t boundary; int kind_old, kind_new; };
            std::map<std::int64_t, std::vector<Chg>> chg;
            std::int64_t tot = 0;
            for (std::size_t i = 0; i < a->ways.size(); ++i) {
                const auto& wa = a->ways[i];
                const auto& wb = b->ways[i];
                if (wa.boundaries == wb.boundaries) continue;
                for (std::size_t k = 0; k < wa.boundaries.size() && k < wb.boundaries.size(); ++k) {
                    const auto& ba = wa.boundaries[k];
                    const auto& bb = wb.boundaries[k];
                    if (ba == bb) continue;
                    std::vector<std::int64_t> ev;
                    for (const auto* bm : {&ba, &bb}) for (const auto& r : bm->runs) { ev.push_back(r.from_mm); ev.push_back(r.to_mm); }
                    std::sort(ev.begin(), ev.end());
                    ev.erase(std::unique(ev.begin(), ev.end()), ev.end());
                    const auto kind_at = [](const BoundaryMarkings& bm, std::int64_t st) {
                        for (const auto& r : bm.runs) if (st >= r.from_mm && st < r.to_mm) return static_cast<int>(r.kind);
                        return -1;
                    };
                    for (std::size_t e = 0; e + 1 < ev.size(); ++e) {
                        const std::int64_t m0 = ev[e], m1 = ev[e + 1];
                        const int ko = kind_at(ba, m0 + (m1 - m0) / 2), kn = kind_at(bb, m0 + (m1 - m0) / 2);
                        if (ko == kn) continue;
                        tot += m1 - m0;
                        chg[wa.way_id].push_back({m0, m1, k, ko, kn});
                    }
                }
            }
            const auto hit = [&](std::int64_t w, double st) -> const Chg* {
                const auto it = chg.find(w);
                if (it == chg.end()) return nullptr;
                const auto mm = static_cast<std::int64_t>(std::llround(st * 1000.0));
                for (const auto& c : it->second) if (mm >= c.lo - 1000 && mm <= c.hi + 1000) return &c;
                return nullptr;
            };
            std::map<std::string, std::pair<std::size_t, std::size_t>> per_class;
            std::size_t landings = 0, with_gore = 0, changed = 0, printed = 0;
            for (std::size_t i = 0; i < mp.components.size(); ++i) {
                const auto& cp = mp.profiles[i];
                if (cp.fallback != ProfileFallback::None) continue;
                for (const auto& l : cp.landings) {
                    ++landings;
                    if (l.gore_samples.empty()) continue;
                    ++with_gore;
                    bool c = false;
                    std::vector<std::tuple<const char*, std::int64_t, double, const Chg*>> hits;   // MKUNMARKH: what the landing was attributed by
                    for (const auto& g : l.gore_samples) {
                        // only the landing's own ways count: a gore sample can also carry a neighbouring way (a service road at the
                        // gore), whose change is not this landing's (ROADS check 2: 4 motorway_link landings were attributed that way)
                        if (g.secondary_way == l.secondary_way)
                            if (const auto* h = hit(g.secondary_way, g.secondary_s)) { c = true; hits.emplace_back("sec", g.secondary_way, g.secondary_s, h); }
                        if (g.primary_valid && g.primary_way == l.primary_way)
                            if (const auto* h = hit(g.primary_way, g.primary_s)) { c = true; hits.emplace_back("pri", g.primary_way, g.primary_s, h); }
                    }
                    const auto* w = way_at(l.secondary_way);
                    const std::string cls = w ? tag_of(*w, "highway") : "?";
                    auto& pc = per_class[cls];
                    ++pc.first;
                    if (!c) continue;
                    ++changed; ++pc.second;
                    if (printed++ < 200) {
                        const auto* pw = way_at(l.primary_way);
                        const auto lm = [](const RoadGraphWay* x) { const std::string v = x ? tag_of(*x, "lane_markings") : std::string(); return v.empty() ? std::string("-") : v; };
                        std::printf("MKUNMARKL %lld %lld %lld %s %s primary %s lane_markings %s/%s\n", static_cast<long long>(l.node_id),
                                    static_cast<long long>(l.secondary_way), static_cast<long long>(l.primary_way), cls.c_str(), l.fork ? "fork" : "merge",
                                    pw ? tag_of(*pw, "highway").c_str() : "?", lm(w).c_str(), lm(pw).c_str());
                        std::set<std::tuple<std::int64_t, std::size_t, std::int64_t>> seen;
                        for (const auto& [side, hw, st, h] : hits) {
                            if (!seen.insert({hw, h->boundary, h->lo}).second) continue;
                            const auto* x = way_at(hw);
                            std::printf("MKUNMARKH %lld %lld %s way %lld %s lane_markings %s at %.2f boundary %zu %.3f-%.3f kind %d -> %d\n",
                                        static_cast<long long>(l.node_id), static_cast<long long>(l.secondary_way), side, static_cast<long long>(hw),
                                        x ? tag_of(*x, "highway").c_str() : "?", lm(x).c_str(), st, h->boundary, static_cast<double>(h->lo) / 1000.0,
                                        static_cast<double>(h->hi) / 1000.0, h->kind_old, h->kind_new);
                        }
                    }
                }
            }
            for (const auto& [cls, n] : per_class) std::printf("MKUNMARKC %s landings %zu changed %zu\n", cls.c_str(), n.first, n.second);
            std::printf("MKUNMARK landings %zu with_gore %zu changed %zu ways_changed %zu metres %.3f\n", landings, with_gore, changed, chg.size(),
                        static_cast<double>(tot) / 1000.0);
        }
    }
    {   // ROADS C2 A/B: served runs with the per-way lists against each component's own
        LaneSurfaceRules on; on.lane_graph = &lg; on.surface = &sr; on.profile = &pr;
        LaneSurfaceRules off = on; off.share_way_edges = false;
        const auto a = solve_lane_surfaces(*builder, rr, off);
        const auto b = solve_lane_surfaces(*builder, rr, on);
        if (!a || !b) std::printf("MKSHARE error\n");
        else if (a->ways.size() != b->ways.size()) std::printf("MKSHARE error way_count %zu %zu\n", a->ways.size(), b->ways.size());
        else {
            std::size_t ways = 0, bnds = 0, printed = 0;
            std::int64_t tot = 0, start_mm = 0, end_mm = 0;
            const auto kinds = [](const BoundaryMarkings& bm, std::int64_t lo, std::int64_t hi) {
                std::string s;
                for (const auto& r : bm.runs) {
                    if (r.to_mm <= lo || r.from_mm >= hi) continue;
                    if (!s.empty()) s += ',';
                    s += marking_kind_name(r.kind);
                }
                return s;
            };
            for (std::size_t i = 0; i < a->ways.size(); ++i) {
                const auto& wa = a->ways[i];
                const auto& wb = b->ways[i];
                if (wa.boundaries == wb.boundaries) continue;
                ++ways;
                const std::int64_t split = wa.split_mm;
                for (std::size_t k = 0; k < wa.boundaries.size() && k < wb.boundaries.size(); ++k) {
                    const auto& ba = wa.boundaries[k];
                    const auto& bb = wb.boundaries[k];
                    if (ba == bb) continue;
                    ++bnds;
                    // the stations where the kinds differ
                    std::vector<std::int64_t> ev;
                    for (const auto* bm : {&ba, &bb}) for (const auto& r : bm->runs) { ev.push_back(r.from_mm); ev.push_back(r.to_mm); }
                    if (split >= 0) ev.push_back(split);
                    std::sort(ev.begin(), ev.end());
                    ev.erase(std::unique(ev.begin(), ev.end()), ev.end());
                    const auto kind_at = [](const BoundaryMarkings& bm, std::int64_t s) {
                        for (const auto& r : bm.runs) if (s >= r.from_mm && s < r.to_mm) return static_cast<int>(r.kind);
                        return -1;
                    };
                    std::int64_t lo = -1, hi = -1;
                    for (std::size_t e = 0; e + 1 < ev.size(); ++e) {
                        const std::int64_t m0 = ev[e], m1 = ev[e + 1];
                        const std::int64_t mid = m0 + (m1 - m0) / 2;
                        if (kind_at(ba, mid) == kind_at(bb, mid)) continue;
                        tot += m1 - m0;
                        if (split >= 0 && m0 >= split) end_mm += m1 - m0; else start_mm += m1 - m0;
                        if (lo < 0) lo = m0;
                        hi = m1;
                    }
                    if (printed < 200) {
                        ++printed;
                        const auto* w = way_at(wa.way_id);
                        std::printf("MKSHAREW %lld %s %zu %.3f %u %.3f %.3f %s/%s\n", static_cast<long long>(wa.way_id),
                                    w ? tag_of(*w, "highway").c_str() : "?", wa.components.size(), static_cast<double>(split) / 1000.0,
                                    static_cast<unsigned>(ba.boundary), static_cast<double>(lo) / 1000.0, static_cast<double>(hi) / 1000.0,
                                    kinds(ba, lo, hi).c_str(), kinds(bb, lo, hi).c_str());
                    }
                }
            }
            std::printf("MKSHARE ways_changed %zu boundaries %zu metres %.3f start_side_m %.3f end_side_m %.3f\n", ways, bnds,
                        static_cast<double>(tot) / 1000.0, static_cast<double>(start_mm) / 1000.0, static_cast<double>(end_mm) / 1000.0);
        }
    }
    for (std::size_t i = 0; i < mk.bulge_list.size() && i < 10; ++i) {
        const auto& [cid, b] = mk.bulge_list[i];
        std::printf("MKBX %lld %lld %lld %.3f %.3f\n", static_cast<long long>(cid), static_cast<long long>(b.node_id),
                    static_cast<long long>(b.secondary_way), b.secondary_s, b.gap_m);
    }
    {
        std::size_t multi = 0, differ = 0; double worst = 0; std::int64_t worst_way = 0;
        for (const auto& [way, v] : dup) {
            if (v.size() < 2) continue;
            ++multi;
            // V1: two components both moving the same station (their parts would add up in a served profile); the overlap at a
            // station is the second-largest move among the components there
            double md = 0; double at = -1;
            std::size_t n = v[0].b.size();
            for (const auto& e : v) n = std::min(n, e.b.size());
            for (std::size_t k = 0; k < n; ++k) {
                double m1 = 0, m2 = 0;
                for (const auto& e : v) { const double x = e.b[k]; if (x > m1) { m2 = m1; m1 = x; } else if (x > m2) m2 = x; }
                if (m2 > md) { md = m2; at = static_cast<double>(k); }
            }
            if (md > 0.001) ++differ;
            if (md > worst) { worst = md; worst_way = way; }
            std::string cl;
            for (const auto& e : v) cl += " " + std::to_string(e.comp) + ":" + profile_fallback_name(e.fb);
            std::printf("DW %lld %zu %.4f %.1f%s\n", static_cast<long long>(way), v.size(), md, at, cl.c_str());
            if (md > 0.001) {   // ROADS R-5: the way's claims and each component's parts
                const auto it = std::lower_bound(plan.ways.begin(), plan.ways.end(), way, [](const SurfaceWay& a, std::int64_t x) { return a.way_id < x; });
                if (it != plan.ways.end() && it->way_id == way)
                    std::printf("DC %lld poly %.2f anchored %d group %d start relax %.2f nose %.2f taper %.2f claim %.2f end relax %.2f nose %.2f taper %.2f claim %.2f\n",
                                static_cast<long long>(way), it->length_m, it->anchored ? 1 : 0, it->lane_group ? 1 : 0, it->start.relax_m, it->start.nose_m,
                                it->start.taper_m, it->start.claim_m, it->end.relax_m, it->end.nose_m, it->end.taper_m, it->end.claim_m);
                for (const auto& e : v) std::printf("DP %lld %lld %.2f%s\n", static_cast<long long>(way), static_cast<long long>(e.comp), e.len, e.parts.c_str());
            }
        }
        std::printf("DWSUM ways_in_several_components %zu parts_overlap_over_1mm %zu worst %.4f way %lld\n", multi, differ, worst, static_cast<long long>(worst_way));
    }
    {   // ROADS ruling Q2 (census, report only): way pairs whose non-counted bands overlap. A way's outer edge point on a side with a
        // non-counted strip (wider than overlap_tol) that lies inside another way's non-counted strip (between its counted edge and its
        // outer edge, at the nearest station of the other way, |along| <= 0.6 m) counts with depth min(depth past the other's outer edge,
        // own strip width). Skipped: the own counted edge on that side inside the other's counted lanes (a crossing or junction core),
        // pairs on different layer / bridge / tunnel tags, and for pairs that share a node the points within the two ways' largest
        // half widths of a shared node. Classes: landed (a landing's secondary / primary pair in any component), shared (a shared
        // node), other.
        //   BO a b class depth way s E N   (the pair's deepest point, depth > overlap_tol)
        //   BOSUM class pairs_over_tol worst
        struct Smp { float x, y, sn, cs, omin, omax, cmin, cmax; std::uint32_t w; };
        std::vector<Smp> smp;
        std::vector<std::int64_t> wid;
        std::vector<float> whw;   // largest half width per way
        std::vector<std::pair<std::size_t, std::size_t>> wrange;
        for (const auto& [way, bw] : bo_ways) {
            const auto ref = builder->fit(way, glim);
            if (!ref) continue;
            const std::uint32_t wi = static_cast<std::uint32_t>(wid.size());
            wid.push_back(way);
            float hw = 0;
            const std::size_t begin = smp.size();
            const std::size_t n = bw.ok.size();
            for (std::size_t i = 0; i < n; ++i) {
                if (!bw.ok[i]) continue;
                const double st = i + 1 < n ? std::min(static_cast<double>(i), bw.len) : bw.len;
                const auto pose = ref->at(st);
                if (!pose) continue;
                double sn, cs; det::sincos(pose->heading, sn, cs);
                const float* t = &bw.b[i * bw.nb];
                float omin = t[0], omax = t[0];
                for (std::size_t k = 1; k < bw.nb; ++k) { omin = std::min(omin, t[k]); omax = std::max(omax, t[k]); }
                const float c0 = t[bw.fc], c1 = t[bw.lc + 1];
                smp.push_back({static_cast<float>(pose->x), static_cast<float>(pose->y), static_cast<float>(sn), static_cast<float>(cs), omin, omax,
                               std::min(c0, c1), std::max(c0, c1), wi});
                hw = std::max(hw, std::max(std::abs(omin), std::abs(omax)));
            }
            whw.push_back(hw);
            wrange.push_back({begin, smp.size()});
        }
        const double cell = 16.0;
        std::unordered_map<std::int64_t, std::vector<std::uint32_t>> grid;
        const auto key = [&](double x, double y) {
            return (static_cast<std::int64_t>(std::floor(x / cell)) << 32) ^ (static_cast<std::int64_t>(std::floor(y / cell)) & 0xffffffffLL);
        };
        for (std::uint32_t i = 0; i < smp.size(); ++i) grid[key(smp[i].x, smp[i].y)].push_back(i);
        const auto tag_or = [&](std::int64_t w, const char* k) { const auto* rw = way_at(w); return rw ? tag_of(*rw, k) : std::string(); };
        const auto layer_of = [&](std::int64_t w) { return tag_or(w, "layer") + "|" + tag_or(w, "bridge") + "|" + tag_or(w, "tunnel"); };
        std::vector<std::string> lay(wid.size());
        std::vector<std::vector<std::int64_t>> nodes_of(wid.size());
        for (std::size_t i = 0; i < wid.size(); ++i) {
            lay[i] = layer_of(wid[i]);
            if (const auto* rw = way_at(wid[i])) { nodes_of[i] = rw->node_ids; std::sort(nodes_of[i].begin(), nodes_of[i].end()); }
        }
        const double tol = static_cast<double>(pr.overlap_tol_mm) / 1000.0;
        struct Hit { double depth = 0; std::int64_t way = 0; double s = 0, x = 0, y = 0; };
        std::map<std::pair<std::int64_t, std::int64_t>, Hit> hits;
        std::size_t layer_skipped = 0;
        std::vector<std::pair<std::uint32_t, std::uint32_t>> best;   // per other way: (way, nearest sample)
        std::vector<float> bestd;
        for (std::uint32_t wa = 0; wa < wid.size(); ++wa) {
            for (std::size_t ia = wrange[wa].first; ia < wrange[wa].second; ++ia) {
                const Smp& A = smp[ia];
                const double st = static_cast<double>(ia - wrange[wa].first);   // station index (approximate for skipped samples)
                for (int side = 0; side < 2; ++side) {
                    const double o = side ? A.omax : A.omin, c = side ? A.cmax : A.cmin;
                    const double wa_strip = std::abs(o - c);
                    if (wa_strip <= tol) continue;
                    const double px = A.x - o * A.sn, py = A.y + o * A.cs;
                    const double qx = A.x - c * A.sn, qy = A.y + c * A.cs;
                    best.clear(); bestd.clear();
                    const auto cx = static_cast<std::int64_t>(std::floor(px / cell)), cy = static_cast<std::int64_t>(std::floor(py / cell));
                    for (std::int64_t dx = -2; dx <= 2; ++dx)
                        for (std::int64_t dy = -2; dy <= 2; ++dy) {
                            const auto it = grid.find(((cx + dx) << 32) ^ ((cy + dy) & 0xffffffffLL));
                            if (it == grid.end()) continue;
                            for (const auto j : it->second) {
                                const Smp& Bs = smp[j];
                                if (Bs.w == wa) continue;
                                const float d2 = static_cast<float>((px - Bs.x) * (px - Bs.x) + (py - Bs.y) * (py - Bs.y));
                                std::size_t k = 0;
                                while (k < best.size() && best[k].first != Bs.w) ++k;
                                if (k == best.size()) { best.push_back({Bs.w, j}); bestd.push_back(d2); }
                                else if (d2 < bestd[k] || (d2 == bestd[k] && j < best[k].second)) { best[k].second = j; bestd[k] = d2; }
                            }
                        }
                    for (const auto& [wb, j] : best) {
                        const Smp& Bs = smp[j];
                        const double along = (px - Bs.x) * Bs.cs + (py - Bs.y) * Bs.sn;
                        if (std::abs(along) > 0.6) continue;
                        const double lat = -(px - Bs.x) * Bs.sn + (py - Bs.y) * Bs.cs;
                        if (lat < Bs.omin || lat > Bs.omax) continue;
                        if (lat >= Bs.cmin - tol && lat <= Bs.cmax + tol) continue;
                        const double qlat = -(qx - Bs.x) * Bs.sn + (qy - Bs.y) * Bs.cs;
                        const double qalong = (qx - Bs.x) * Bs.cs + (qy - Bs.y) * Bs.sn;
                        if (std::abs(qalong) < 2.0 && qlat > Bs.cmin && qlat < Bs.cmax) continue;   // crossing / junction core
                        const double dB = lat > Bs.cmax ? Bs.omax - lat : lat - Bs.omin;
                        const double depth = std::min(dB, wa_strip);
                        if (depth <= tol) continue;
                        if (lay[wa] != lay[wb]) { ++layer_skipped; continue; }
                        // a shared node: skip points near it
                        bool near_shared = false;
                        for (const auto nd : nodes_of[wa]) {
                            if (!std::binary_search(nodes_of[wb].begin(), nodes_of[wb].end(), nd)) continue;
                            double nx = 0, ny = 0;
                            if (!node_xy(nd, nx, ny)) continue;
                            const double rr2 = static_cast<double>(whw[wa]) + static_cast<double>(whw[wb]);
                            if ((px - nx) * (px - nx) + (py - ny) * (py - ny) < rr2 * rr2) { near_shared = true; break; }
                        }
                        if (near_shared) continue;
                        const std::pair<std::int64_t, std::int64_t> pk{std::min(wid[wa], wid[wb]), std::max(wid[wa], wid[wb])};
                        auto& h = hits[pk];
                        if (depth > h.depth) h = {depth, wid[wa], st, px, py};
                    }
                }
            }
        }
        std::map<std::string, std::pair<std::size_t, double>> sum;
        for (const auto& [pk, h] : hits) {
            bool shared = false;
            std::size_t ia = 0, ib = 0;
            while (ia < wid.size() && wid[ia] != pk.first) ++ia;
            while (ib < wid.size() && wid[ib] != pk.second) ++ib;
            if (ia < wid.size() && ib < wid.size())
                for (const auto nd : nodes_of[ia]) if (std::binary_search(nodes_of[ib].begin(), nodes_of[ib].end(), nd)) { shared = true; break; }
            const char* cl = bo_landed.count(pk) ? "landed" : shared ? "shared" : "other";
            std::printf("BO %lld %lld %s %.3f %lld %.0f %.2f %.2f\n", static_cast<long long>(pk.first), static_cast<long long>(pk.second), cl, h.depth,
                        static_cast<long long>(h.way), h.s, h.x, h.y);
            auto& sm = sum[cl];
            ++sm.first;
            sm.second = std::max(sm.second, h.depth);
        }
        for (const auto& [cl, sm] : sum) std::printf("BOSUM %s %zu %.3f\n", cl.c_str(), sm.first, sm.second);
        std::printf("BOSUM ways %zu samples %zu layer_skipped %zu\n", wid.size(), smp.size(), layer_skipped);
    }
    for (const auto& [nd, r] : s16) {
        // old: the ramp's stretch ending at the node, fitted with the served limits, resolved with the trace (as refusals.cpp)
        const auto* w = way_at(r.r);
        std::string note = "-";
        bool gore = false, reached = false; std::int32_t nose = 0, landing = 0;
        if (w)
            if (const auto sts = builder->stretches(r.r))
                for (const auto& x : *sts)
                    for (int e = 0; e < 2; ++e) {
                        const std::uint32_t ri = e ? x.end_ref : x.start_ref;
                        if (ri >= w->node_ids.size() || w->node_ids[ri] != nd) continue;
                        const auto f = builder->fit_stretch(r.r, x, glim);
                        if (!f) continue;
                        CrossSectionTrace tr;
                        if (!resolve_cross_section(*builder, r.r, x, f->length_m, rr, &tr, &glim)) continue;
                        const auto& t = tr.ends[e];
                        note = cross_section_end_note_name(t.note);
                        gore = t.gore; reached = t.gore_nose_reached; nose = t.gore_nose_mm; landing = t.landing_final_mm;
                    }
        const auto it = s16_new.find(nd);
        if (it == s16_new.end()) { std::printf("SX %lld %lld %lld %s %d %d %d %d nocomp\n", static_cast<long long>(nd), static_cast<long long>(r.r), static_cast<long long>(r.t), note.c_str(), gore ? 1 : 0, nose, reached ? 1 : 0, landing); continue; }
        const auto& v = it->second;
        std::printf("SX %lld %lld %lld %s %d %d %d %d %lld %s %d %d %lld %d %.3f %.3f %.3f\n", static_cast<long long>(nd), static_cast<long long>(r.r), static_cast<long long>(r.t), note.c_str(),
                    gore ? 1 : 0, nose, reached ? 1 : 0, landing, static_cast<long long>(v.comp), profile_fallback_name(v.fb), v.fm ? 1 : 0, v.note ? 1 : 0,
                    static_cast<long long>(v.sec), v.junction ? 1 : 0, v.open_m, v.overlap_m, v.full_m);
    }
    for (const auto& sw : plan.ways) {
        const auto* rw = way_at(sw.way_id);
        if (!rw) continue;
        const auto base = resolve_cross_section_base(*rw, rr);
        if (!base || !base->xs) continue;
        for (std::size_t b = 0; b < base->xs->bands.size(); ++b) {
            const auto& bd = base->xs->bands[b];
            if (!bd.counted || bd.kind == LaneKind::Parking) continue;
            if (bd.width_mm >= pr.min_lane_mm && bd.width_mm <= pr.max_lane_mm) continue;
            std::printf("PT %lld %s %zu %d %d\n", static_cast<long long>(sw.way_id), tag_of(*rw, "highway").c_str(), b, static_cast<int>(bd.kind),
                        static_cast<int>(bd.width_mm));
        }
    }
    return 0;
}
} // namespace

// R5 plan item 6 (--gates DERIVED_DIR): every level-2 tile of the box through two TerrainServices on the --store source scope,
// g2m.roads.geom with lane surfaces off (encoding 10) and on (encoding 11), derived stores DERIVED_DIR/off and DERIVED_DIR/on.
// Reference: solve_lane_surfaces over the region graph of the box (the --profiles graph). Tiles within --gate-margin tiles of the
// box edge (default 4) count only in the "all" columns: their components may reach beyond the box, which the region graph lacks.
// Lines:
//   GT tile kind1 kind0 bytes_off bytes_on jdecl_off jdecl_on   (per tile, --gate-tiles only)
//   GW way stretch_from stretch_to max_mm samples_over         (the 20 worst served-vs-solver entries)
//   GR way what                                                (records that differ from the region rebuild, first 20)
//   GSUM key value                                             (the gate numbers)
int g_gate_margin = 4;   // ROADS ruling 2026-11-25 (2a): 3 let a box run gate a tile whose ring reached past the box
bool g_gate_tiles = false;
// The first field two reference lines differ in ("" when equal bit for bit): tile independence (ROADS ruling 2026-11-25).
// Gate (2), the station half of section 9's reconstruction bound: the largest |dv/ds| of the segment of `part` that holds s
// (analytic: a smooth step peaks at 2 dv/ds over its segment, a Hermite cubic at its slope polynomial's extremum on [0, 1]); 0
// outside the knots, where the part is constant.
double segment_max_slope(const LanePartRecord& part, double s_mm) {
    const auto& ks = part.knots;
    if (ks.size() < 2 || s_mm < static_cast<double>(ks.front().s_mm) || s_mm > static_cast<double>(ks.back().s_mm)) return 0.0;
    std::size_t i = 1;
    while (i + 1 < ks.size() && static_cast<double>(ks[i].s_mm) < s_mm) ++i;
    const auto &a = ks[i - 1], &b = ks[i];
    const double h = static_cast<double>(b.s_mm - a.s_mm);
    if (!(h > 0)) return 0.0;
    const double dv = static_cast<double>(b.v_mm - a.v_mm);
    if (part.kind == KnotKind::Step) return 2.0 * std::abs(dv) / h;
    const double da = static_cast<double>(a.d_nm_per_m) * 1e-9, db = static_cast<double>(b.d_nm_per_m) * 1e-9;   // m/m = mm/mm
    const double D = -dv / h, A = 6.0 * D + 3.0 * da + 3.0 * db, B = -6.0 * D - 4.0 * da - 2.0 * db, C = da;
    const auto f = [&](double x) { return std::abs((A * x + B) * x + C); };
    double m = std::max(f(0.0), f(1.0));
    if (A != 0) { const double x = -B / (2.0 * A); if (x > 0 && x < 1) m = std::max(m, f(x)); }
    return m;
}
std::string reference_difference(const RoadReferenceLine& a, const RoadReferenceLine& b) {
    if (a.length_m != b.length_m) return "length";
    if (a.anchors.size() != b.anchors.size()) return "anchor_count";
    for (std::size_t i = 0; i < a.anchors.size(); ++i)
        if (a.anchors[i].node_id != b.anchors[i].node_id || a.anchors[i].station_m != b.anchors[i].station_m) return "anchor";
    // join_end is construction data, not stored in roads.geom: a decoded tile reference never carries it
    if (a.segments.size() != b.segments.size()) return "segment_count";
    for (std::size_t i = 0; i < a.segments.size(); ++i) {
        const auto &x = a.segments[i], &y = b.segments[i];
        const auto &c = x.curve, &d = y.curve;
        if (x.original_pair_index != y.original_pair_index || x.station_m != y.station_m || x.piece_index != y.piece_index ||
            x.break_before != y.break_before || c.x0 != d.x0 || c.y0 != d.y0 || c.heading0 != d.heading0 || c.length != d.length ||
            c.curvature0 != d.curvature0 || c.curvature_rate != d.curvature_rate) return "segment";
    }
    if (a.fitted_min_radius_m != b.fitted_min_radius_m || a.requested_min_radius_m != b.requested_min_radius_m ||
        a.curvature_exception != b.curvature_exception) return "radius";
    return "";
}
int run_gates(TileStore& store, const std::string& store_dir, const char* scope, const TileKey& k0, const TileKey& k1, const std::string& derived) {
    using namespace g2m::world;
    using Clock = std::chrono::steady_clock;
    const auto t_start = Clock::now();
    const auto open_service = [&](bool lanes) {
        TerrainServiceConfig cfg;
        cfg.stores.source_dir = store_dir;
        cfg.stores.source_scope = scope;
        cfg.stores.source_read_only = true;
        cfg.stores.derived_dir = derived + (lanes ? "/on" : "/off");
        cfg.layers.lane_surfaces = lanes;
        cfg.zone = k0.zone;
        return TerrainService::open(cfg);
    };
    auto off_svc = open_service(false);
    if (!off_svc) { std::cerr << "open off: " << off_svc.error().message << '\n'; return 1; }
    auto on_svc = open_service(true);
    if (!on_svc) { std::cerr << "open on: " << on_svc.error().message << '\n'; return 1; }
    // the reference: the region graph and its lane-surface solve. A box tile outside the release's roads.graph coverage is absent
    // there, as in served derivation (ROADS ruling 2026-11-25, 2b: coverage edge)
    const auto* graph_layer = (*on_svc)->manifest().find_layer(std::string(kRoadGraphLayer));
    std::vector<TileKey> absent_graph;
    std::vector<RoadGraph> graphs;
    for (std::int32_t ty = k0.y; ty <= k1.y; ++ty)
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
            TileKey key = k0; key.x = tx; key.y = ty;
            if (graph_layer && !graph_layer->coverage.covers(key)) { absent_graph.push_back(key); continue; }
            auto g = derive_graph(store, scope, key);
            if (g) graphs.push_back(std::move(*g));
        }
    std::sort(absent_graph.begin(), absent_graph.end());
    std::vector<const RoadGraph*> ptrs;
    for (const auto& g : graphs) ptrs.push_back(&g);
    const auto merged = merge_road_graphs(ptrs);
    if (!merged) { std::cerr << "merge: " << merged.error().message << '\n'; return 1; }
    graphs.clear();
    const auto builder = RoadReferenceBuilder::make(*merged);
    if (!builder) { std::cerr << "builder: " << builder.error().message << '\n'; return 1; }
    const RoadRules& rr = builtin_road_rules_de();
    const LaneSurfaceRules lane_rules{};
    const auto served = solve_lane_surfaces(*builder, rr, lane_rules, absent_graph);
    if (!served) { std::cerr << "solve_lane_surfaces: " << served.error().message << '\n'; return 1; }
    auto plan = plan_road_surfaces(*builder, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), absent_graph);
    apply_open_extensions(plan, served->open_extensions);   // ROADS rule c: the census solver reads the served open intervals
    // ROADS ruling 2026-11-25 (2b, condition 4): the components falling back at the coverage edge, their ways by class, the nodes,
    // and how far inside the coverage each such way reaches (tiles, Chebyshev, from its nearest tile to the nearest absent one)
    {
        std::size_t comps = 0, ways = 0;
        std::map<std::string, std::size_t> by_class;
        std::int64_t depth_max = 0, way_at = 0;
        std::size_t deep = 0;
        const std::int64_t size = k0.size_m() * 1000;
        const auto node_tile = [&](std::int64_t id) -> std::optional<std::pair<std::int64_t, std::int64_t>> {
            const auto it = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), id, [](const auto& n, std::int64_t v) { return n.osm_id < v; });
            if (it == merged->nodes.end() || it->osm_id != id) return std::nullopt;
            return std::pair{floor_div(it->position.x, size), floor_div(it->position.y, size)};
        };
        for (const auto& c : plan.components) {
            if (!c.outside_coverage) continue;
            ++comps;
            for (const auto id : c.ways) {
                const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const auto& w, std::int64_t v) { return w.osm_id < v; });
                if (it == merged->ways.end() || it->osm_id != id) continue;
                ++ways; ++by_class[tag_of(*it, "highway")];
                std::int64_t near = std::numeric_limits<std::int64_t>::max();   // the way's own distance: its nearest node tile
                for (const auto n : it->node_ids) {
                    const auto nt = node_tile(n);
                    if (!nt) continue;
                    std::int64_t d = std::numeric_limits<std::int64_t>::max();
                    for (const auto& a : absent_graph) d = std::min(d, std::max(std::abs(nt->first - a.x), std::abs(nt->second - a.y)));
                    near = std::min(near, d);
                }
                if (near == std::numeric_limits<std::int64_t>::max()) continue;
                if (near > 2) ++deep;
                if (near > depth_max) { depth_max = near; way_at = id; }
            }
        }
        std::printf("GSUM coverage_edge_absent_graph_tiles %zu nodes %zu components %zu ways %zu\n", absent_graph.size(),
                    plan.outside_coverage_nodes.size(), comps, ways);
        for (const auto& [hw, n] : by_class) std::printf("GSUM coverage_edge_ways.%s %zu\n", hw.c_str(), n);
        std::printf("GSUM coverage_edge_depth_max_tiles %lld (way %lld) ways_deeper_than_2 %zu%s\n", static_cast<long long>(depth_max),
                    static_cast<long long>(way_at), deep, deep ? " STOP: more than a coverage-edge fringe" : "");
    }
    // ROADS R6 item 9 (census only): the aux-lane widths. One AX row per band of a served way whose solver free width differs from
    // resolve_cross_section_base (no aux rule): AX way highway band kind before_mm after_mm start_free end_free. One AXF row per free
    // end of such a way where a band differs (AXC: the way's solved components): AXF way start|end band d_mm enc10_ramp_mm ramp_mm entry_mm capped (the kept ramp of
    // the ruling 1 amendment: encoding 10's length, else relax_m_per_m |d| clamped, capped by the end entry's length).
    {
        const auto& sr9 = builtin_surface_plan_rules_de();
        const auto fit9 = lane_profile_fit_limits(rr, builtin_lane_profile_rules_de());
        std::size_t ax_ways = 0, ax_bands = 0, ax_free = 0, ax_capped = 0;
        std::map<std::string, std::size_t> ax_by_class;
        for (const auto& sw : served->ways) {
            const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), sw.way_id, [](const auto& w, std::int64_t v) { return w.osm_id < v; });
            if (it == merged->ways.end() || it->osm_id != sw.way_id) continue;
            const auto base = resolve_cross_section_base(*it, rr);
            if (!base || !base->xs || base->xs->bands.size() != sw.profile.free.bands.size()) continue;
            const auto& b0 = base->xs->bands; const auto& b1 = sw.profile.free.bands;
            bool any = false;
            for (std::size_t k = 0; k < b0.size(); ++k) {
                if (b0[k].width_mm == b1[k].width_mm) continue;
                any = true; ++ax_bands;
                std::printf("AX %lld %s %zu %d %d %d %d %d\n", static_cast<long long>(sw.way_id), tag_of(*it, "highway").c_str(), k,
                            static_cast<int>(b0[k].kind), b0[k].width_mm, b1[k].width_mm, sw.start_free ? 1 : 0, sw.end_free ? 1 : 0);
            }
            if (!any) continue;
            ++ax_ways; ++ax_by_class[tag_of(*it, "highway")];
            std::printf("AXC %lld", static_cast<long long>(sw.way_id));   // its solved components
            for (const auto c : sw.components) std::printf(" %lld", static_cast<long long>(c));
            std::printf("\n");
            if (!sw.start_free && !sw.end_free) continue;
            const auto fits = builder->fit_stretches(sw.way_id, fit9);
            if (!fits || fits->empty()) continue;
            for (const bool start : {true, false}) {
                if (!(start ? sw.start_free : sw.end_free)) continue;
                const auto& f = start ? fits->front() : fits->back();
                if (!f.reference) continue;
                const double len = f.reference->length_m;
                const auto ramped = resolve_cross_section(*builder, sw.way_id, f.stretch, len, rr, nullptr, &fit9);
                if (!ramped || !ramped->xs || ramped->xs->bands.size() != b1.size()) continue;
                const std::int64_t len_mm = std::llround(len * 1000.0 / 10.0) * 10;   // the station grid is coarser; a bound only
                for (std::size_t k = 0; k < b1.size(); ++k) {
                    const auto& rb = ramped->xs->bands[k];
                    if (rb.width_mm == b1[k].width_mm) continue;
                    const auto& r = start ? rb.start : rb.end;
                    const std::int64_t e = r.length_mm > 0 ? r.from_width_mm : rb.width_mm;
                    const std::int64_t d = e - b1[k].width_mm;
                    if (d == 0) continue;
                    std::int64_t a = r.length_mm;
                    if (a <= 0) a = std::clamp<std::int64_t>(static_cast<std::int64_t>(sr9.relax_m_per_m) * std::abs(d),
                                                             static_cast<std::int64_t>(sr9.relax_min_m) * 1000, static_cast<std::int64_t>(sr9.relax_max_m) * 1000);
                    const bool capped = a > len_mm;
                    ++ax_free; ax_capped += capped;
                    std::printf("AXF %lld %s %zu %lld %d %lld %lld %d\n", static_cast<long long>(sw.way_id), start ? "start" : "end", k,
                                static_cast<long long>(d), r.length_mm, static_cast<long long>(capped ? len_mm : a), static_cast<long long>(len_mm), capped ? 1 : 0);
                }
            }
        }
        std::printf("GSUM aux_lane ways %zu bands %zu free_end_ramps %zu capped %zu\n", ax_ways, ax_bands, ax_free, ax_capped);
        for (const auto& [hw, n] : ax_by_class) std::printf("GSUM aux_lane_ways.%s %zu\n", hw.c_str(), n);
    }
    LaneProfileRules solver_profile_rules = builtin_lane_profile_rules_de();   // outlives the solver (held by reference)
    if (g_landing_old_node) {
        solver_profile_rules.landing_node_data_slope = false; solver_profile_rules.landing_arc = false;
        solver_profile_rules.landing_free_node_data_slope = false;
    }
    if (g_landing_free_node_zero) solver_profile_rules.landing_free_node_data_slope = false;
    if (g_landing_no_arc) solver_profile_rules.landing_arc = false;
    const LaneProfileSolver solver(*builder, rr, builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de(), solver_profile_rules, plan);
    const LaneSurfaceLimits& L = lane_rules.surface_limits();
    std::size_t fallback_components = 0, solved_components = 0;
    // plan item 6 gate "fallback components = census": the region's fallback components by reason, coverage-edge ones (ROADS 2b) apart
    std::map<std::string, std::size_t> fallback_by_reason;
    for (const auto& c : served->components) {
        (c.fallback == ProfileFallback::None ? solved_components : fallback_components)++;
        if (c.fallback == ProfileFallback::None) continue;
        const auto pc = std::lower_bound(plan.components.begin(), plan.components.end(), c.id, [](const SurfaceComponent& s, std::int64_t id) { return s.id < id; });
        const bool edge = pc != plan.components.end() && pc->id == c.id && pc->outside_coverage;
        std::string key = std::string(edge ? "coverage_edge." : "inner.") + profile_fallback_name(c.fallback);
        if (pc != plan.components.end() && pc->id == c.id && pc->fallback != SurfaceFallback::None) key += std::string(".") + surface_fallback_name(pc->fallback);
        ++fallback_by_reason[key];
        if (g_fallback_report && pc != plan.components.end() && pc->id == c.id) {   // FBR comp profile_reason plan_reason edge ways nodes extent bbox ways=id:highway:length_m,..
            std::string wl; double tot = 0;
            for (const auto wid : pc->ways) {
                const auto pw = std::lower_bound(plan.ways.begin(), plan.ways.end(), wid, [](const SurfaceWay& a, std::int64_t id) { return a.way_id < id; });
                const double len = pw != plan.ways.end() && pw->way_id == wid ? pw->length_m : 0.0;
                const auto rwi = std::lower_bound(merged->ways.begin(), merged->ways.end(), wid, [](const RoadGraphWay& x, std::int64_t v) { return x.osm_id < v; });
                const auto* rw = rwi != merged->ways.end() && rwi->osm_id == wid ? &*rwi : nullptr;
                tot += len;
                wl += (wl.empty() ? "" : ",") + std::to_string(wid) + ":" + (rw ? tag_of(*rw, "highway") : std::string("?")) + ":" + std::to_string(static_cast<long long>(len + 0.5)) + ":";
                if (rw) {   // the component's linked nodes this way touches (adjacency of ways inside the component)
                    bool first_n = true;
                    for (const auto nid : rw->node_ids)
                        if (std::binary_search(pc->nodes.begin(), pc->nodes.end(), nid)) { wl += (first_n ? "" : "/") + std::to_string(nid); first_n = false; }
                    if (first_n) wl += "-";
                } else wl += "-";
            }
            std::printf("FBR %lld %s %s %d %zu %zu %.1f %.1f %.1f %.1f %.1f %.1f ways=%s\n", static_cast<long long>(c.id), profile_fallback_name(c.fallback),
                        pc != plan.components.end() && pc->id == c.id ? surface_fallback_name(pc->fallback) : "-", edge ? 1 : 0, pc->ways.size(), pc->nodes.size(),
                        pc != plan.components.end() && pc->id == c.id ? pc->extent_m : 0.0, tot,
                        pc != plan.components.end() && pc->id == c.id ? pc->min_x : 0.0, pc != plan.components.end() && pc->id == c.id ? pc->min_y : 0.0,
                        pc != plan.components.end() && pc->id == c.id ? pc->max_x : 0.0, pc != plan.components.end() && pc->id == c.id ? pc->max_y : 0.0, wl.c_str());
        }
    }
    std::fprintf(stderr, "region: %zu ways, %zu solved / %zu fallback components, %.1f s\n", merged->ways.size(), solved_components,
                 fallback_components, std::chrono::duration<double>(Clock::now() - t_start).count());
    if (g_fallback_report) {   // item 13: the list only, no tile pass
        double all_m = 0, solved_m = 0; std::size_t ways_n = 0;
        for (const auto& pw : plan.ways) { all_m += pw.length_m; ++ways_n; }
        std::set<std::int64_t> fb_ids;
        for (const auto& c : served->components) if (c.fallback != ProfileFallback::None) fb_ids.insert(c.id);
        for (const auto& pw : plan.ways) if (!fb_ids.count(pw.component)) solved_m += pw.length_m;
        std::printf("FBT plan_ways %zu plan_way_m %.1f solved_way_m %.1f solved_components %zu\n", ways_n, all_m, solved_m, solved_components);
        std::fflush(stdout);
        return 0;
    }
    // ROADS 2026-11-25 (fork-landing finding): every rule-3 landing - its largest shift, the return length (node to where both ramp-outs
    // end), rate = shift / return length against the class rate, the clamped flag. Report only, no gate.
    struct LandingRow { std::int64_t comp, node, way; std::string cls; bool fork; double shift, ret, rate, class_rate, need; bool clamped; double need_len, way_len; double fork_deg, brk_deg, brk_at, head0, dlast;
                       double g1, g1_at, g2, g2_at, g3, g2_sec, fa_max; double clip_rem = 0;
                       double brk_node = 0, brk_far = 0, h0 = -1, nslope = 0, nwant = 0; int nsrc = 0;
                       int arc = 0; double arc_brk = 0, arc_t = 0, arc_r = 0, arc_turn = 0, arc_dev = 0, arc_tol = 0, g1_arc = 0, g1_arc_at = 0;
                       double far_off = 0, excess = 0; int rule_a = 0; };
    std::vector<LandingRow> landing_rows;
    bool landing_gates_ok = true;
    const MergedProfiles mp = solve_components(solver, plan, lane_rules.surface_rules(), lane_rules.profile_rules());
    {   // R6 list: fallback `plan` by its source (PlanFallbackSource), all components incl. the coverage edge
        std::map<std::string, std::size_t> by_source;
        for (const auto& cp : mp.profiles)
            if (cp.fallback == ProfileFallback::Plan) ++by_source[plan_fallback_source_name(cp.plan_source)];
        for (const auto& [name, n] : by_source) std::printf("GSUM plan_fallback.%s %zu\n", name.c_str(), n);
    }
    const auto way_length = [&](std::int64_t id) {
        const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const auto& w, std::int64_t v) { return w.osm_id < v; });
        if (it == merged->ways.end() || it->osm_id != id) return -1.0;
        double len = 0, px = 0, py = 0;
        bool first = true;
        for (const auto n : it->node_ids) {
            const auto nt = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), n, [](const auto& x, std::int64_t v) { return x.osm_id < v; });
            if (nt == merged->nodes.end() || nt->osm_id != n) continue;
            const double x = static_cast<double>(nt->position.x) / 1000.0, y = static_cast<double>(nt->position.y) / 1000.0;
            if (!first) len += std::hypot(x - px, y - py);
            px = x; py = y; first = false;
        }
        return len;
    };
    {
        for (std::size_t i = 0; i < mp.components.size(); ++i) {
            const auto& cp = mp.profiles[i];
            if (cp.fallback != ProfileFallback::None) continue;
            for (const auto& nt : cp.notes) {
                if (nt.junction) continue;
                bool fork = false, found = false;
                for (const auto& l : cp.landings) if (l.node_id == nt.node_id && l.secondary_way == nt.secondary_way) { fork = l.fork; found = true; }
                if (!found) continue;
                const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), nt.secondary_way, [](const auto& w, std::int64_t v) { return w.osm_id < v; });
                const std::string cls = it != merged->ways.end() && it->osm_id == nt.secondary_way ? tag_of(*it, "highway") : "?";
                const double ret = std::max(nt.fo_end, nt.fp_end);
                landing_rows.push_back({mp.components[i].id, nt.node_id, nt.secondary_way, cls, fork, nt.max_shift, ret, ret > 0 ? nt.max_shift / ret : 0.0,
                                        nt.class_rate, nt.need_rate, nt.clamped, nt.class_rate > 0 ? nt.max_shift / nt.class_rate : 0.0, way_length(nt.secondary_way),
                                        nt.cos_node_valid ? det::acos(std::clamp(nt.cos_node, -1.0, 1.0)) * 180.0 / 3.14159265358979323846 : -1.0,
                                        nt.brk_deg, nt.brk_at_m, nt.head0_deg, nt.d_last_loc, nt.g1_dev_m, nt.g1_at_m, nt.g2_short_m, nt.g2_at_m,
                                        nt.g3_resid_m, nt.g2_sec_m, nt.fa_max_m});
                auto& lr = landing_rows.back();
                lr.brk_node = nt.brk_node_deg; lr.brk_far = nt.brk_far_deg; lr.h0 = nt.h0_deg; lr.nslope = nt.node_slope; lr.nwant = nt.node_slope_want; lr.nsrc = nt.node_slope_source;
                lr.arc = nt.arc_status; lr.arc_brk = nt.arc_break_deg; lr.arc_t = nt.arc_t_m; lr.arc_r = nt.arc_r_m; lr.arc_turn = nt.arc_turn_deg;
                lr.arc_dev = nt.arc_dev_m; lr.arc_tol = nt.arc_tol_m; lr.g1_arc = nt.g1_arc_m; lr.g1_arc_at = nt.g1_arc_at_m;
                lr.far_off = nt.far_off_m; lr.excess = nt.excess_m; lr.rule_a = nt.rule_a;
            }
        }
        for (const auto& r : landing_rows)
            std::printf("LANDING %lld %lld %lld %s %s shift %.3f return %.2f rate %.4f class_rate %.4f need_rate %.4f clamped %d class_return %.1f way_length %.1f fork_deg %.2f head0_deg %.2f brk_deg %.2f brk_at %.2f d_last %.2f g1 %.4f at %.2f g2 %.3f at %.2f g3 %.3f brk_node %.2f brk_far %.2f h0 %.3f node_slope %.5f want %.5f src %d arc %d arc_brk %.2f arc_t %.2f arc_r %.2f arc_turn %.2f arc_dev %.3f arc_tol %.3f g1_arc %.4f at %.2f far_off %.3f excess %.3f rule_a %d\n",
                        static_cast<long long>(r.comp), static_cast<long long>(r.node), static_cast<long long>(r.way), r.cls.c_str(), r.fork ? "fork" : "merge",
                        r.shift, r.ret, r.rate, r.class_rate, r.need, r.clamped ? 1 : 0, r.need_len, r.way_len, r.fork_deg, r.head0, r.brk_deg, r.brk_at, r.dlast, r.g1, r.g1_at, r.g2,
                        r.g2_at, r.g3, r.brk_node, r.brk_far, r.h0, r.nslope, r.nwant, r.nsrc, r.arc, r.arc_brk, r.arc_t, r.arc_r, r.arc_turn,
                        r.arc_dev, r.arc_tol, r.g1_arc, r.g1_arc_at, r.far_off, r.excess, r.rule_a);
    }


    struct Col {
        std::size_t tiles = 0, kind1 = 0, kind0 = 0, jbuilt_off = 0, jbuilt_on = 0, jdecl_off = 0, jdecl_on = 0;
        std::uint64_t bytes_off = 0, bytes_on = 0;
    };
    using Key = std::tuple<std::int64_t, std::uint32_t, std::uint32_t>;
    Col all, inner;
    std::size_t roundtrip_bad = 0, tiles_missing = 0, encode_fail = 0, tile_messages = 0;
    // ROADS R6 bake (2026-11-27): a tile served on one side only, or failing on both for a reason other than coverage, is named
    // (GFAIL) and the on side's failures are a hard gate; before, tiles_missing_one_side only counted them
    std::size_t on_failed = 0, off_failed = 0;
    std::map<Key, LaneSurfaceRecord> first_record;   // one way's record in every tile: the first one seen
    std::size_t record_checks = 0, record_mismatch = 0;
    std::set<Key> compared;                          // served vs solver once per (way, stretch)
    struct Worst { double mm; std::int64_t way; std::uint32_t a, b; std::size_t over; };
    std::vector<Worst> worst;
    std::size_t entries_compared = 0, inner_compared = 0, samples = 0, samples_over = 0, inner_over = 0, no_reference = 0, declined_before = 0;
    double max_mm = 0, inner_max_mm = 0;
    // ROADS ruling 2026-11-25 (2): offset and band parts carry their own knot stations, so the boundaries cannot be quantised
    // cumulatively without new knots; boundary k may then miss the solver by n_k half value steps, n_k = the parts summed into it
    // (offset parts, the anchor band's parts at their anchor weight, the parts of every band between the anchor and k), read from the record.
    std::size_t n_over = 0, inner_n_over = 0;
    double max_n_ratio = 0, inner_max_n_ratio = 0, max_n = 0;
    // the record rebuilt from the region solve (lane_surface_record + keep_join_ramps on the encoding-10 entry's cross-section)
    std::size_t rebuild_checks = 0, rebuild_mismatch = 0, rebuild_no_off = 0, inner_rebuild_mismatch = 0;
    // tile independence: every tile entry's reference vs the region builder's fit of the same stretch
    std::size_t ref_checks = 0, ref_diff = 0, ref_inner_checks = 0, ref_inner_diff = 0, ref_region_fail = 0;
    std::set<std::int64_t> ref_diff_ways, ref_inner_diff_ways;
    std::map<std::string, std::size_t> ref_diff_field;
    std::vector<std::string> ref_lines;
    std::vector<std::string> gate_lines;   // every hard-gate case (GC cross-tile, GF inner reference, G2I inner bound), uncapped
    RoadProfileLimits plain_limits; plain_limits.reference.allow_curvature_exceptions = true;
    // the deriver's plain reference limits: the chord bound comes from the rules (road_geom_tile.cpp, G2M-024)
    plain_limits.reference.chord_half_width_factor = static_cast<double>(rr.reference.chord_half_width_percent) / 100.0;
    plain_limits.reference.chord_margin_m = static_cast<double>(rr.reference.chord_margin_mm) / 1000.0;
    // cross-tile: the first tile's reference of each (way, stretch); every later tile must hold the same bytes
    std::map<Key, RoadReferenceLine> first_ref;
    std::size_t cross_checks = 0, cross_diff = 0, solved_mismatch = 0;
    std::set<std::int64_t> cross_diff_ways, cross_multi_ways;
    const auto lane_fit = lane_profile_fit_limits(rr, builtin_lane_profile_rules_de());
    std::vector<std::string> rebuild_lines;
    KeptJoinRamps kept_total;
    // ROADS ruling 2026-11-25 (3): each free end's Hold / Transition offset, by where it lies: wholly outside the record's open
    // intervals (covered by solved parts: dropped), wholly inside (kept), or both (clipped to the open pieces)
    std::map<std::string, std::array<std::size_t, 3>> free_class;
    std::vector<std::string> free_lines;
    std::size_t free_class_disagree = 0;
    double dropped_centre_diff = 0, kept_surface_diff = 0;
    // ROADS ruling B1: a clipped free end - inside its open pieces the centre is encoding 10's (gate: one value step), on the solved
    // stretch the solver's (gate: 0, outside the one station step beyond each clip point); the step in served centre at each clip
    // point inside the entry is reported, and every way over 10 mm listed
    double clipped_open_diff = 0, clipped_solved_diff = 0, clip_step_max = 0;
    std::size_t clip_points = 0, clip_step_over = 0, blend_n = 0, blend_refused_n = 0;
    double blend_slope_max = 0, blend_diff_max = 0;
    // ROADS ruling 2026-11-25 (1, C): a kept / clipped offset's open pieces - the shift kept only where the solver's offset is
    // identically zero, else the piece is the solver's (centre == solver, gate 0). Per class: the solver-owned pieces and the largest
    // |encoding-10 shift - solver offset| inside them; the census re-decides each piece from samples (disagreements are a hard gate).
    double owned_piece_diff = 0;
    std::size_t piece_disagree = 0;
    std::map<std::string, std::pair<std::size_t, double>> owned_class;
    std::vector<std::string> clip_lines;
    std::size_t free_ends = 0;
    std::set<std::int64_t> tile_fallback_components;
    // ROADS 2026-11-25 fallback gate (a): every component record a tile's lane-surface pass wrote, its reason by id (a conflict between
    // two tiles is counted), compared with the region solve at the end
    std::map<std::int64_t, ProfileFallback> tile_reason;
    std::size_t tile_reason_conflict = 0, tile_comp_records = 0;
    for (std::int32_t ty = k0.y; !g_landings_only && ty <= k1.y; ++ty) {
        std::vector<Ticket<RoadGeomTile>> offs, ons;
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
            TileKey key = k0; key.x = tx; key.y = ty;
            offs.push_back((*off_svc)->road_geom(key, Priority::Render));
            ons.push_back((*on_svc)->road_geom(key, Priority::Render));
        }
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
            const std::size_t i = static_cast<std::size_t>(tx - k0.x);
            offs[i].wait_for(std::chrono::minutes(60));
            ons[i].wait_for(std::chrono::minutes(60));
            const auto off = offs[i].value(), on = ons[i].value();
            if (!off || !on) {
                if (bool(off) != bool(on)) ++tiles_missing;
                const auto failed = [](auto& t, bool ok) { return !ok && t.message() != "outside coverage"; };
                const bool fail_off = failed(offs[i], bool(off)), fail_on = failed(ons[i], bool(on));
                if (fail_off) ++off_failed;
                if (fail_on) ++on_failed;
                if (fail_off || fail_on)
                    std::printf("GFAIL %d/%d off \"%s\" on \"%s\"\n", tx, ty, off ? "ok" : offs[i].message().c_str(), on ? "ok" : ons[i].message().c_str());
                if (tile_messages < 5)   // the first few reasons, so an empty release is not silent
                    std::fprintf(stderr, "tile %d/%d: off state %d \"%s\", on state %d \"%s\"\n", tx, ty, static_cast<int>(offs[i].state()),
                                 offs[i].message().c_str(), static_cast<int>(ons[i].state()), ons[i].message().c_str());
                ++tile_messages;
                continue;
            }
            const bool in = tx - k0.x >= g_gate_margin && k1.x - tx >= g_gate_margin && ty - k0.y >= g_gate_margin && k1.y - ty >= g_gate_margin;
            Col tc;
            tc.tiles = 1;
            const auto eoff = encode_road_geom(*off), eon = encode_road_geom(*on);
            if (!eoff || !eon) { ++encode_fail; continue; }
            const auto boff = encode_body(*eoff), bon = encode_body(*eon);   // the stored body size (sections compressed)
            if (!boff || !bon) { ++encode_fail; continue; }
            tc.bytes_off = boff->size();
            tc.bytes_on = bon->size();
            {   // decode(encode) bytes identical
                const auto dec = decode_road_geom(*eon);
                bool same = false;
                if (dec) { const auto again = encode_road_geom(*dec); same = again && *again == *eon; }
                if (!same) ++roundtrip_bad;
            }
            for (const auto& j : off->junctions) { ++tc.jbuilt_off; if (j.decline != JunctionDecline::None) ++tc.jdecl_off; }
            for (const auto& j : on->junctions) { ++tc.jbuilt_on; if (j.decline != JunctionDecline::None) ++tc.jdecl_on; }
            for (const auto& c : on->lane_surfaces.components) {
                if (c.fallback != ProfileFallback::None) tile_fallback_components.insert(c.id);
                if (!in) continue;   // an edge tile's ring reaches past the region solve (the inner-tile rule of the other gates)
                ++tile_comp_records;
                const auto [it, fresh] = tile_reason.emplace(c.id, c.fallback);
                if (!fresh && it->second != c.fallback) ++tile_reason_conflict;
            }
            std::map<Key, std::size_t> off_index;   // the encoding-10 entry of each (way, stretch)
            for (std::size_t e = 0; e < off->entries.size(); ++e)
                off_index[Key{off->entries[e].way_id, off->entries[e].stretch.start_ref, off->entries[e].stretch.end_ref}] = e;
            for (std::size_t e = 0; e < on->entries.size(); ++e) {
                const auto& entry = on->entries[e];
                const LaneSurfaceRecord* rec = lane_record_of(*on, e);
                if (entry.profile) {   // tile independence of the reference line
                    const Key rk{entry.way_id, entry.stretch.start_ref, entry.stretch.end_ref};
                    const auto [fr, fresh_ref] = first_ref.try_emplace(rk, entry.profile->reference);
                    if (!fresh_ref) {
                        ++cross_checks; cross_multi_ways.insert(entry.way_id);
                        const auto what = reference_difference(entry.profile->reference, fr->second);
                        if (!what.empty()) {
                            ++cross_diff; cross_diff_ways.insert(entry.way_id);
                            char buf[256];
                            std::snprintf(buf, sizeof buf, "GC %lld %u-%u %s tile %d/%d len %.4f first %.4f %s", static_cast<long long>(entry.way_id),
                                          entry.stretch.start_ref, entry.stretch.end_ref, what.c_str(), tx, ty, entry.profile->reference.length_m,
                                          fr->second.length_m, in ? "inner" : "edge");
                            gate_lines.push_back(buf);
                        }
                    }
                    // the deriver fits a solved way's strict entries on the lane limits; the completion tier rebuilds a declined one on the plain limits
                    const bool strict_entry = on->origins.empty() || on->origins[e].provenance == ProfileProvenance::Strict;
                    const bool region_solved = served->find(entry.way_id) != nullptr && strict_entry;
                    if (region_solved != (rec != nullptr) && rec) ++solved_mismatch;   // a record from a tile the region does not solve
                    const auto region = builder->fit_stretch(entry.way_id, entry.stretch, region_solved ? lane_fit : plain_limits.reference);
                    if (!region) ++ref_region_fail;
                    else {
                        auto what = reference_difference(entry.profile->reference, *region);
                        if (!what.empty()) {   // which limits reproduce the stored reference (the tile solves the way, the region not, or the reverse)
                            const auto alt = builder->fit_stretch(entry.way_id, entry.stretch, region_solved ? plain_limits.reference : lane_fit);
                            if (alt && reference_difference(entry.profile->reference, *alt).empty()) what += region_solved ? "@plain_limits" : "@lane_limits";
                        }
                        ++ref_checks; if (in) ++ref_inner_checks;
                        if (!what.empty()) {
                            ++ref_diff; ref_diff_ways.insert(entry.way_id); ++ref_diff_field[what];
                            if (in) { ++ref_inner_diff; ref_inner_diff_ways.insert(entry.way_id); }
                            if (ref_lines.size() < 30 || in) {
                                char buf[256];
                                std::snprintf(buf, sizeof buf, "GF %lld %u-%u %s %s tile %d/%d len %.4f region %.4f", static_cast<long long>(entry.way_id),
                                              entry.stretch.start_ref, entry.stretch.end_ref, rec ? "kind1" : "kind0", what.c_str(), tx, ty,
                                              entry.profile->reference.length_m, region->length_m);
                                (in ? gate_lines : ref_lines).push_back(std::string(buf) + (in ? " inner" : " edge"));
                            }
                        }
                    }
                }
                if (!rec) { if (entry.profile) ++tc.kind0; continue; }
                ++tc.kind1;
                const Key key{entry.way_id, entry.stretch.start_ref, entry.stretch.end_ref};
                const auto [it, fresh] = first_record.try_emplace(key, *rec);
                if (!fresh) { ++record_checks; if (!(it->second == *rec)) ++record_mismatch; }
                if (!compared.insert(key).second) continue;
                const auto* sw = served->find(entry.way_id);
                if (!sw) { ++no_reference; continue; }
                // the cut: the way's earlier entries in this tile (a tile holds every stretch of its ways)
                // as build_road_geom_tile: a strict profile's length, else (declined, or rebuilt by the completion tier on the
                // plain limits) the lane fit of the stretch
                double cut = 0;
                bool ok = true;
                for (std::size_t j = 0; j < e; ++j) {
                    const auto& ej = on->entries[j];
                    if (ej.way_id != entry.way_id) continue;
                    const bool strict = ej.profile && (on->origins.empty() || on->origins[j].provenance == ProfileProvenance::Strict);
                    if (strict) { cut += ej.profile->reference.length_m; continue; }
                    const auto f = builder->fit_stretch(ej.way_id, ej.stretch, lane_fit);
                    if (!f) { ok = false; break; }
                    cut += f->length_m;
                }
                if (!ok) { ++declined_before; continue; }
                const bool first = e == 0 || on->entries[e - 1].way_id != entry.way_id;
                const bool last = e + 1 == on->entries.size() || on->entries[e + 1].way_id != entry.way_id;
                const bool at_start = first && sw->start_free, at_end = last && sw->end_free;
                const double len = entry.profile->reference.length_m;
                // rebuild the record from the region solve
                auto rebuilt = lane_surface_record(*sw, cut, len, L);
                ++rebuild_checks;
                std::string what;
                if (!rebuilt) what = "record_failed";
                else {
                    if (at_start || at_end) {
                        ++free_ends;
                        const auto oi = off_index.find(key);
                        if (oi == off_index.end() || !off->entries[oi->second].cross_section) ++rebuild_no_off;
                        else {
                            const LaneSurfaceRecord solver_cut = *rebuilt;
                            const auto k = keep_join_ramps(*rebuilt, *off->entries[oi->second].cross_section, at_start, at_end, sw->start_node,
                                                           sw->end_node, len, L, entry.cross_section ? &*entry.cross_section : nullptr,
                                                           &lane_rules.surface_rules(), lane_rules.profile_rules().max_shared_shift_per_m);
                            kept_total.offset_ramps += k.offset_ramps;
                            kept_total.width_ramps += k.width_ramps;
                            kept_total.untranslated_offsets += k.untranslated_offsets;
                            kept_total.band_mismatches += k.band_mismatches;
                            kept_total.aux_ramps += k.aux_ramps;
                            kept_total.aux_capped += k.aux_capped;
                            const auto& oxs = *off->entries[oi->second].cross_section;
                            if (oxs.offset.mode == OffsetMode::Hold || oxs.offset.mode == OffsetMode::Transition) {
                                const std::int64_t len_mm = std::llround(len * 1000.0);
                                std::vector<std::pair<std::int64_t, std::int64_t>> cover;
                                for (const auto& o : rec->open) {
                                    const auto f = std::max<std::int64_t>(o.from_mm, 0), to = std::min<std::int64_t>(o.to_mm, len_mm);
                                    if (to > f) cover.push_back({f, to});
                                }
                                std::sort(cover.begin(), cover.end());
                                std::int64_t covered = 0, reach = 0;
                                for (const auto& [f, to] : cover) { const auto a = std::max(f, reach); if (to > a) { covered += to - a; reach = to; } }
                                double solver_off = 0;
                                for (double s = 0; s <= len + 1e-9; s += 1.0) {
                                    double v = 0; for (const auto& part : rec->offset) v += lane_part_value(part, s);
                                    solver_off = std::max(solver_off, std::abs(v) * 1000.0);
                                }
                                const int cls = covered == 0 ? 0 : covered >= len_mm ? 1 : 2;
                                if ((cls == 0) != (k.dropped_offsets == 1) || (cls == 1) != (k.kept_offsets == 1) || (cls == 2) != (k.clipped_offsets == 1))
                                    ++free_class_disagree;
                                const auto sum = [](const LaneSurfaceRecord& r, double s) { double v = 0; for (const auto& p : r.offset) v += lane_part_value(p, s); return v; };
                                const double st = static_cast<double>(L.station_step_mm) / 1000.0;
                                std::size_t owned_here = 0;
                                double owned_shift = 0;
                                if (cls != 0) {
                                    std::vector<std::pair<std::int64_t, std::int64_t>> pieces;
                                    for (const auto& [f, to] : cover) {
                                        if (!pieces.empty() && f <= pieces.back().second) pieces.back().second = std::max(pieces.back().second, to);
                                        else pieces.push_back({f, to});
                                    }
                                    if (pieces.size() != k.pieces.size()) ++piece_disagree;
                                    // 1 kept piece, 2 solver-owned piece, 0 solved stretch, -1 within one station step beyond a kept piece's clip
                                    // 3: a blended piece (rule A) or its blend region - the centre is the solver's plus d (1 - S(u))
                                    const auto blend_at = [&](double s) {
                                        double v = 0;
                                        for (const auto& p : k.pieces) {
                                            if (p.blend_mm <= 0) continue;
                                            const double n0 = at_start ? 0.0 : len, a = static_cast<double>(p.blend_mm) / 1000.0;
                                            const double u = std::abs(s - n0) / a;
                                            if (u < 1.0) v += static_cast<double>(p.blend_d_mm) / 1000.0 * (1.0 - road_smooth_step(u));
                                        }
                                        return v;
                                    };
                                    const auto where = [&](double s) {
                                        for (const auto& p : k.pieces) {
                                            const double a = static_cast<double>(p.from_mm) / 1000.0, b = static_cast<double>(p.to_mm) / 1000.0;
                                            if (p.blend_mm > 0) {
                                                const double bl = static_cast<double>(p.blend_mm) / 1000.0;
                                                if ((s >= a && s <= b) || (at_start ? s <= bl : s >= len - bl)) return 3;
                                                continue;
                                            }
                                            if (s >= a && s <= b) return p.kept ? 1 : 2;
                                            if (p.kept && ((p.from_mm > 0 && s > a - st && s < a) || (p.to_mm < len_mm && s > b && s < b + st))) return -1;
                                        }
                                        return 0;
                                    };
                                    for (std::size_t pi = 0; pi < k.pieces.size(); ++pi) {
                                        const auto& p = k.pieces[pi];
                                        if (pi < pieces.size() && (pieces[pi].first != p.from_mm || pieces[pi].second != p.to_mm)) ++piece_disagree;
                                        // the census's own decision: the solver's offset sampled over the piece
                                        double solver_max = 0, shift_gap = 0;
                                        for (double s = static_cast<double>(p.from_mm) / 1000.0; s <= static_cast<double>(p.to_mm) / 1000.0 + 1e-9; s += 0.125) {
                                            solver_max = std::max(solver_max, std::abs(sum(solver_cut, s)));
                                            shift_gap = std::max(shift_gap, std::abs(oxs.offset_m(s) - sum(solver_cut, s)) * 1000.0);
                                        }
                                        if ((solver_max == 0.0) != p.kept) ++piece_disagree;
                                        if (!p.kept) { ++owned_here; owned_shift = std::max(owned_shift, shift_gap); }
                                    }
                                    for (double s = 0; s <= len + 1e-9; s += 0.125) {
                                        const int w = where(s);
                                        if (w == 1) clipped_open_diff = std::max(clipped_open_diff, std::abs(sum(*rebuilt, s) - oxs.offset_m(s)) * 1000.0);
                                        else if (w == 3) blend_diff_max = std::max(blend_diff_max, std::abs(sum(*rebuilt, s) - sum(solver_cut, s) - blend_at(s)) * 1000.0);
                                        else if (w == 2) owned_piece_diff = std::max(owned_piece_diff, std::abs(sum(*rebuilt, s) - sum(solver_cut, s)) * 1000.0);
                                        else if (w == 0) clipped_solved_diff = std::max(clipped_solved_diff, std::abs(sum(*rebuilt, s) - sum(solver_cut, s)) * 1000.0);
                                    }
                                    for (const auto& p : k.pieces) {
                                        if (p.blend_mm > 0) { ++blend_n; blend_slope_max = std::max(blend_slope_max, p.blend_slope); }
                                        if (p.blend_refused) ++blend_refused_n;
                                        if (!p.kept || p.blend_mm > 0) continue;
                                        for (const auto [c, out] : {std::pair{p.from_mm, p.from_mm - L.station_step_mm}, std::pair{p.to_mm, p.to_mm + L.station_step_mm}}) {
                                            if (c <= 0 || c >= len_mm) continue;
                                            ++clip_points;
                                            const double step = std::abs(sum(*rebuilt, static_cast<double>(c) / 1000.0) - sum(*rebuilt, static_cast<double>(out) / 1000.0)) * 1000.0;
                                            clip_step_max = std::max(clip_step_max, step);
                                            const bool over = step > static_cast<double>(L.value_step_mm + kClipStepSlackMm);
                                            if (over) ++clip_step_over;
                                            char cb[192];
                                            std::snprintf(cb, sizeof cb, "CLIP %lld %u-%u at %lld mm step %.1f mm solver %.1f mm encoding10 %.1f mm%s", static_cast<long long>(entry.way_id),
                                                          entry.stretch.start_ref, entry.stretch.end_ref, static_cast<long long>(c), step,
                                                          sum(solver_cut, static_cast<double>(c) / 1000.0) * 1000.0, oxs.offset_m(static_cast<double>(c) / 1000.0) * 1000.0,
                                                          over ? " OVER_GATE" : "");
                                            clip_lines.push_back(cb);
                                        }
                                    }
                                }
                                if (cls == 0) {   // dropped: the served centre must be the solver's, to the bit
                                    for (double s = 0; s <= len + 1e-9; s += 0.5) {
                                        double a = 0, b = 0;
                                        for (const auto& part : rec->offset) a += lane_part_value(part, s);
                                        for (const auto& part : solver_cut.offset) b += lane_part_value(part, s);
                                        dropped_centre_diff = std::max(dropped_centre_diff, std::abs(a - b) * 1000.0);
                                    }
                                }
                                if (cls == 1 && k.pieces.size() == 1 && k.pieces[0].kept) {   // kept whole entry: lanes-on vs the encoding-10 surface
                                    const auto& exs = *off->entries[oi->second].cross_section;
                                    std::vector<double> bon2(exs.bands.size() + 1), boff2(exs.bands.size() + 1);
                                    for (double s = 0; s <= len + 1e-9; s += 0.5) {
                                        if (!lane_surface_boundaries(exs, *rec, s, bon2) || !exs.boundaries_at(s, boff2)) continue;
                                        for (std::size_t i2 = 0; i2 < bon2.size(); ++i2) kept_surface_diff = std::max(kept_surface_diff, std::abs(bon2[i2] - boff2[i2]) * 1000.0);
                                    }
                                }
                                const auto* gw = [&]() -> const RoadGraphWay* {
                                    const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), entry.way_id,
                                        [](const auto& w, std::int64_t id) { return w.osm_id < id; });
                                    return it != merged->ways.end() && it->osm_id == entry.way_id ? &*it : nullptr; }();
                                const std::string hw = gw ? tag_of(*gw, "highway") : "?";
                                ++free_class[hw][cls];
                                if (owned_here) { auto& oc = owned_class[hw]; oc.first += owned_here; oc.second = std::max(oc.second, owned_shift); }
                                char buf[256];
                                std::snprintf(buf, sizeof buf, "FE %lld %u-%u %s %s %s open %lld/%lld mm offset %d..%d mm solver_offset_max %.1f mm solver_owned %zu shift_gap %.1f mm %s",
                                              static_cast<long long>(entry.way_id), entry.stretch.start_ref, entry.stretch.end_ref, hw.c_str(),
                                              oxs.offset.mode == OffsetMode::Hold ? "hold" : "transition", cls == 0 ? "dropped" : cls == 1 ? "kept" : "clipped",
                                              static_cast<long long>(covered), static_cast<long long>(len_mm), oxs.offset.start_mm, oxs.offset.end_mm,
                                              solver_off, owned_here, owned_shift, in ? "inner" : "edge");
                                free_lines.push_back(buf);
                            }
                        }
                    }
                    if (!(*rebuilt == *rec))
                        what = rebuilt->offset != rec->offset ? "offset" : rebuilt->width != rec->width ? "width"
                             : rebuilt->open != rec->open ? "open" : rebuilt->boundaries != rec->boundaries ? "boundaries" : "other";
                }
                if (!what.empty()) {
                    ++rebuild_mismatch;
                    if (in) ++inner_rebuild_mismatch;
                    if (rebuild_lines.size() < 20) rebuild_lines.push_back("GR " + std::to_string(entry.way_id) + " " + what + (in ? " inner" : " edge"));
                }
                // served boundaries (the free ends' kept ramps stripped) vs the solver, every metre
                auto bare = *rec;
                const auto strip = [&](std::vector<LanePartRecord>& parts) {
                    parts.erase(std::remove_if(parts.begin(), parts.end(), [&](const LanePartRecord& part) {
                        return (at_start && part.node_id == sw->start_node) || (at_end && part.node_id == sw->end_node); }), parts.end());
                };
                strip(bare.offset);
                for (auto& band : bare.width) strip(band);
                const auto& xs = *entry.cross_section;
                std::vector<double> got(xs.bands.size() + 1), want(xs.bands.size() + 1);
                std::vector<double> nk(xs.bands.size() + 1, 0.0);   // the gate (2) part count of each boundary
                {
                    const auto parts = [](const std::vector<LanePartRecord>& ps) {
                        double c = 0; for (const auto& q : ps) if (!q.knots.empty()) c += 1; return c; };
                    const std::size_t a = xs.anchor.band, nb = xs.bands.size();
                    const double ca = xs.anchor.edge == AnchorEdge::Centre ? 0.5 : xs.anchor.edge == AnchorEdge::Right ? 1.0 : 0.0;
                    const double po = parts(bare.offset), pa = parts(bare.width[a]);
                    nk[a] = po + ca * pa;
                    nk[a + 1] = po + (1.0 - ca) * pa;
                    for (std::size_t i2 = a; i2-- > 0;) nk[i2] = nk[i2 + 1] + parts(bare.width[i2]);
                    for (std::size_t i2 = a + 1; i2 < nb; ++i2) nk[i2 + 1] = nk[i2] + parts(bare.width[i2]);
                    for (const auto v : nk) max_n = std::max(max_n, v);
                }
                double emax = 0, eratio = 0;
                std::size_t eover = 0, en_over = 0;
                for (double s = 0; s <= len + 1e-9; s += 1.0) {
                    if (!lane_surface_boundaries(xs, bare, s, got)) continue;
                    // the station term: half a station step times the involved parts' segment slopes, weighted as nk
                    std::vector<double> sk(xs.bands.size() + 1, 0.0);
                    {
                        const double smm = s * 1000.0;
                        const auto slope = [&](const std::vector<LanePartRecord>& ps) { double c = 0; for (const auto& q : ps) c += segment_max_slope(q, smm); return c; };
                        const std::size_t a = xs.anchor.band, nb = xs.bands.size();
                        const double ca = xs.anchor.edge == AnchorEdge::Centre ? 0.5 : xs.anchor.edge == AnchorEdge::Right ? 1.0 : 0.0;
                        const double so = slope(bare.offset), sa = slope(bare.width[a]);
                        sk[a] = so + ca * sa;
                        sk[a + 1] = so + (1.0 - ca) * sa;
                        for (std::size_t i2 = a; i2-- > 0;) sk[i2] = sk[i2 + 1] + slope(bare.width[i2]);
                        for (std::size_t i2 = a + 1; i2 < nb; ++i2) sk[i2 + 1] = sk[i2] + slope(bare.width[i2]);
                    }
                    if (!solver.served_boundaries(entry.way_id, &sw->profile, sw->closed, std::min(s + cut, sw->profile.length_m), want, cut, L.station_step_mm)) continue;
                    ++samples;
                    double d = 0;
                    bool n_bad = false;
                    for (std::size_t k = 0; k < got.size(); ++k) {
                        const double dk = std::abs(got[k] - want[k]) * 1000.0;
                        d = std::max(d, dk);
                        const double bound = std::max(1.0, nk[k]) * 0.5 * static_cast<double>(L.value_step_mm) +
                                             0.5 * static_cast<double>(L.station_step_mm) * sk[k];
                        eratio = std::max(eratio, dk / bound);
                        if (dk > bound + 1e-9) n_bad = true;
                    }
                    if (n_bad) ++en_over;
                    emax = std::max(emax, d);
                    if (d > 0.5) ++eover;
                }
                ++entries_compared;
                samples_over += eover;
                max_mm = std::max(max_mm, emax);
                if (in) { ++inner_compared; inner_over += eover; inner_max_mm = std::max(inner_max_mm, emax); }
                n_over += en_over; max_n_ratio = std::max(max_n_ratio, eratio);
                if (in) { inner_n_over += en_over; inner_max_n_ratio = std::max(inner_max_n_ratio, eratio); }
                if (in && en_over) {
                    char buf[192];
                    std::snprintf(buf, sizeof buf, "G2I %lld %u-%u tile %d/%d samples_over %zu ratio %.4f max_mm %.4f", static_cast<long long>(entry.way_id),
                                  entry.stretch.start_ref, entry.stretch.end_ref, tx, ty, en_over, eratio, emax);
                    gate_lines.push_back(buf);
                }
                worst.push_back({emax, entry.way_id, entry.stretch.start_ref, entry.stretch.end_ref, eover});
                std::sort(worst.begin(), worst.end(), [](const Worst& a, const Worst& b) { return a.mm > b.mm || (a.mm == b.mm && a.way < b.way); });
                if (worst.size() > 20) worst.pop_back();
            }
            const auto add = [&](Col& c) {
                c.tiles += tc.tiles; c.kind1 += tc.kind1; c.kind0 += tc.kind0; c.bytes_off += tc.bytes_off; c.bytes_on += tc.bytes_on;
                c.jbuilt_off += tc.jbuilt_off; c.jbuilt_on += tc.jbuilt_on; c.jdecl_off += tc.jdecl_off; c.jdecl_on += tc.jdecl_on;
            };
            add(all);
            if (in) add(inner);
            if (g_gate_tiles)
                std::printf("GT %d/%d %zu %zu %llu %llu %zu %zu\n", tx, ty, tc.kind1, tc.kind0, static_cast<unsigned long long>(tc.bytes_off),
                            static_cast<unsigned long long>(tc.bytes_on), tc.jdecl_off, tc.jdecl_on);
        }
        std::fprintf(stderr, "row %d/%d: %zu tiles, %.0f s\n", ty - k0.y + 1, k1.y - k0.y + 1, all.tiles,
                     std::chrono::duration<double>(Clock::now() - t_start).count());
    }
    for (const auto& w : worst) std::printf("GW %lld %u %u %.4f %zu\n", static_cast<long long>(w.way), w.a, w.b, w.mm, w.over);
    for (const auto& l : rebuild_lines) std::printf("%s\n", l.c_str());
    const auto cols = [](const char* name, const Col& c) {
        std::printf("GSUM %s.tiles %zu\nGSUM %s.kind1_entries %zu\nGSUM %s.kind0_entries %zu\n", name, c.tiles, name, c.kind1, name, c.kind0);
        std::printf("GSUM %s.bytes_off %llu\nGSUM %s.bytes_on %llu\nGSUM %s.size_ratio %.4f\n", name, static_cast<unsigned long long>(c.bytes_off),
                    name, static_cast<unsigned long long>(c.bytes_on), name,
                    c.bytes_off ? static_cast<double>(c.bytes_on) / static_cast<double>(c.bytes_off) : 0.0);
        std::printf("GSUM %s.junctions_off %zu\nGSUM %s.junctions_on %zu\nGSUM %s.junction_declines_off %zu\nGSUM %s.junction_declines_on %zu\n",
                    name, c.jbuilt_off, name, c.jbuilt_on, name, c.jdecl_off, name, c.jdecl_on);
    };
    cols("all", all);
    cols("inner", inner);
    std::printf("GSUM tiles_missing_one_side %zu\nGSUM encode_failures %zu\nGSUM roundtrip_mismatch_tiles %zu\n", tiles_missing, encode_fail, roundtrip_bad);
    std::printf("GSUM tiles_failed off %zu on %zu\n", off_failed, on_failed);
    std::printf("GSUM record_cross_tile_checks %zu\nGSUM record_cross_tile_mismatch %zu\n", record_checks, record_mismatch);
    std::printf("GSUM region_solved_components %zu\nGSUM region_fallback_components %zu\nGSUM tile_fallback_components_seen %zu\n",
                solved_components, fallback_components, tile_fallback_components.size());
    for (const auto& [why, n] : fallback_by_reason) std::printf("GSUM region_fallback.%s %zu\n", why.c_str(), n);
    bool fallback_gate_ok = true;
    // ROADS 2026-11-25 fallback gate. (a) two counts per reason must agree: the region's lane-surface pass (solve_lane_surfaces) against
    // the deriver's per-tile pass (every component a tile recorded, by id), and against the census's own solve_components run.
    // (b) every inner (not coverage-edge) fallback has a named reason. (c) the inner ones by reason and class, the 3 largest by extent.
    {
        std::size_t tile_vs_region = 0, tile_missing = 0, census_vs_region = 0;
        std::map<std::string, std::pair<std::size_t, std::size_t>> by_reason;   // reason -> (tile count, region count over the same ids)
        for (const auto& [id, fb] : tile_reason) {
            const auto* rc = served->component(id);
            if (!rc) { ++tile_missing; continue; }
            if (rc->fallback != fb) ++tile_vs_region;
            if (fb != ProfileFallback::None) ++by_reason[profile_fallback_name(fb)].first;
            if (rc->fallback != ProfileFallback::None) ++by_reason[profile_fallback_name(rc->fallback)].second;
        }
        for (std::size_t i = 0; i < mp.components.size(); ++i) {
            const auto* rc = served->component(mp.components[i].id);
            if (!rc || rc->fallback != mp.profiles[i].fallback) ++census_vs_region;
        }
        std::printf("GSUM fallback_gate_a tile_records %zu tile_components %zu tile_conflicts %zu tile_vs_region_diff %zu tile_not_in_region %zu "
                    "census_vs_region_diff %zu (gate: all 0)\n", tile_comp_records, tile_reason.size(), tile_reason_conflict, tile_vs_region, tile_missing,
                    census_vs_region);
        for (const auto& [why, n] : by_reason) std::printf("GSUM fallback_gate_a.%s tile %zu region %zu\n", why.c_str(), n.first, n.second);
        struct Inner { std::size_t n = 0; std::map<std::string, std::size_t> cls; std::vector<std::pair<double, std::int64_t>> big; };
        std::map<std::string, Inner> inner_by;
        std::size_t unnamed = 0;
        for (std::size_t i = 0; i < mp.components.size(); ++i) {
            const auto& c = mp.components[i];
            const auto fb = mp.profiles[i].fallback;
            if (fb == ProfileFallback::None || c.outside_coverage) continue;
            const char* pn = profile_fallback_name(fb);
            std::string key = pn ? pn : "";
            if (key.empty() || key == "?" || key == "other") { ++unnamed; key = "UNNAMED"; }
            if (fb == ProfileFallback::Plan) {
                // three causes share the enum value Plan: the plan's own fallback (its SurfaceFallback), an ordering cycle in the
                // interval order without a sweep (order_cycle), and the merge cap (still conflicting after max_merge_rounds)
                if (c.fallback != SurfaceFallback::None) {
                    const char* sn = surface_fallback_name(c.fallback);
                    key += std::string(".") + (sn ? sn : "UNNAMED");
                } else if (mp.profiles[i].order_cycle) key += ".order_cycle";
                else if (mp.unresolved > 0) key += ".merge_cap";
                else { key += ".UNNAMED"; ++unnamed; }
            }
            auto& e = inner_by[key];
            ++e.n;
            for (const auto id : c.ways) {
                const auto it = std::lower_bound(merged->ways.begin(), merged->ways.end(), id, [](const auto& w, std::int64_t v) { return w.osm_id < v; });
                ++e.cls[it != merged->ways.end() && it->osm_id == id ? tag_of(*it, "highway") : std::string("?")];
            }
            e.big.push_back({c.extent_m, c.id});
        }
        fallback_gate_ok = tile_reason_conflict == 0 && tile_vs_region == 0 && tile_missing == 0 && census_vs_region == 0 && unnamed == 0;
        std::printf("GSUM fallback_gate_b inner_unnamed %zu (gate 0) merge_unresolved %zu merge_rounds %d\n", unnamed, mp.unresolved, mp.rounds);
        for (auto& [why, e] : inner_by) {
            std::sort(e.big.begin(), e.big.end(), [](const auto& a, const auto& b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
            std::string cls, top;
            for (const auto& [k, n] : e.cls) cls += (cls.empty() ? "" : ",") + k + ":" + std::to_string(n);
            for (std::size_t i = 0; i < e.big.size() && i < 3; ++i) {
                char b[64];
                std::snprintf(b, sizeof b, "%s%lld(%.0fm)", i ? "," : "", static_cast<long long>(e.big[i].second), e.big[i].first);
                top += b;
            }
            std::printf("GSUM fallback_inner.%s components %zu ways_by_class %s largest %s\n", why.c_str(), e.n, cls.c_str(), top.c_str());
        }
    }
    {
        struct Agg { std::size_t n = 0, over = 0, over2 = 0, clamped = 0, fits = 0; };
        std::map<std::string, Agg> agg;
        for (const auto& r : landing_rows) {
            auto& a = agg[std::string(r.fork ? "fork." : "merge.") + r.cls];
            ++a.n;
            if (r.class_rate > 0 && r.rate > r.class_rate) ++a.over;
            if (r.class_rate > 0 && r.rate > 2.0 * r.class_rate) ++a.over2;
            if (r.clamped) ++a.clamped;
            if (r.way_len >= 0 && r.need_len <= r.way_len) ++a.fits;   // a class-rate return fits on the secondary way itself
        }
        for (const auto& [k, a] : agg)
            std::printf("GSUM landing.%s count %zu over_class_rate %zu over_2x %zu clamped %zu class_return_fits_way %zu\n", k.c_str(), a.n, a.over,
                        a.over2, a.clamped, a.fits);
        std::vector<const LandingRow*> worst_fork;
        for (const auto& r : landing_rows) if (r.fork && r.class_rate > 0) worst_fork.push_back(&r);
        std::sort(worst_fork.begin(), worst_fork.end(), [](const LandingRow* a, const LandingRow* b) {
            const double x = a->rate / a->class_rate, y = b->rate / b->class_rate;
            return x != y ? x > y : a->way < b->way;
        });
        for (std::size_t i = 0; i < worst_fork.size() && i < 5; ++i)
            std::printf("GSUM landing_worst_fork %lld %s node %lld shift %.3f return %.2f rate %.4f x_class %.2f need_rate %.4f clamped %d class_return %.1f way_length %.1f\n",
                        static_cast<long long>(worst_fork[i]->way), worst_fork[i]->cls.c_str(), static_cast<long long>(worst_fork[i]->node), worst_fork[i]->shift, worst_fork[i]->ret,
                        worst_fork[i]->rate, worst_fork[i]->rate / worst_fork[i]->class_rate, worst_fork[i]->need, worst_fork[i]->clamped ? 1 : 0, worst_fork[i]->need_len, worst_fork[i]->way_len);
        for (const auto& r : landing_rows)
            if (r.way == 105260802)
                std::printf("GSUM landing_case %lld node %lld shift %.3f class_return %.1f way_length %.1f\n", static_cast<long long>(r.way),
                            static_cast<long long>(r.node), r.shift, r.need_len, r.way_len);
        {   // ROADS landing-shape ruling 2026-11-25: g1 (|built centre - lane-linked target| <= landing_target_tol_mm over [0, d_last'])
            // and g2 (no facing part served in (0, d_last']) are hard gates; g3 lists the landings still landing_residual_list_mm or more
            // off the way's own reference at d_last'. Thresholds from the lane-graph limits data
            const double tol1 = static_cast<double>(lane_rules.profile_rules().landing_target_tol_mm) / 1000.0;
            const double lim3 = static_cast<double>(lane_rules.profile_rules().landing_residual_list_mm) / 1000.0;
            std::size_t n = 0, g1_fail = 0, g2_fail = 0, g3_n = 0, clip_n = 0;
            double g1_max = 0, g2_max = 0;
            std::vector<const LandingRow*> g3_list;
            // ROADS rule c: the served surfaces extend the primary's open length (served->open_extensions); g2's primary side is
            // judged against that length, its secondary side as solved. The extensions are listed (old, need, new, clipped)
            const auto find_ext = [&](std::int64_t node, std::int64_t way) -> const ServedLaneSurfaces::OpenExtension* {
                for (const auto& e : served->open_extensions) if (e.node_id == node && e.secondary_way == way) return &e;
                return nullptr;
            };
            const auto primary_open = [&](std::int64_t node, std::int64_t way) {
                double v = -1;
                for (const auto& si : plan.intervals) if (si.node_id == node && si.secondary.way_id == way) v = std::max(v, si.primary_open_m);
                return v;
            };
            {
                std::size_t grown = 0, clipped = 0;
                double grow_max = 0;
                for (const auto& e : served->open_extensions) {
                    if (e.new_m > e.old_m) ++grown;
                    if (e.clipped) ++clipped;
                    grow_max = std::max(grow_max, e.new_m - e.old_m);
                    std::printf("OPENEXT node %lld secondary %lld old %.3f need %.3f new %.3f grow %.3f%s\n", static_cast<long long>(e.node_id),
                                static_cast<long long>(e.secondary_way), e.old_m, e.need_m, e.new_m, e.new_m - e.old_m, e.clipped ? " clipped" : "");
                }
                std::printf("GSUM open_extensions listed %zu grown %zu grow_max_m %.3f clipped %zu\n", served->open_extensions.size(), grown,
                            grow_max, clipped);
            }
            for (auto& r : landing_rows) {
                if (r.g1 < 0) continue;
                const auto* e = find_ext(r.node, r.way);
                const double open = e ? e->new_m : primary_open(r.node, r.way);
                const double pri = r.fa_max >= 0 && open >= 0 ? std::max(0.0, r.fa_max - open) : 0.0;
                // the extension clipped at the primary chain's end: the primary-side remainder is listed, not a failure (ROADS rule c)
                if (e && e->clipped) { r.clip_rem = pri; r.g2 = std::max(r.g2_sec, 0.0); }
                else r.g2 = std::max({r.g2_sec, pri, 0.0});
            }
            for (const auto& r : landing_rows) {
                if (r.g1 < 0) continue;   // no overlap stretch
                ++n;
                g1_max = std::max(g1_max, r.g1); g2_max = std::max(g2_max, r.g2);
                // ROADS ruling B: inside the d_last' arc the bound is the target tolerance plus the arc's deviation tolerance
                if (r.arc == 2 && r.g1_arc > tol1 + r.arc_tol + 1e-9) {
                    ++g1_fail;
                    std::printf("GATE landing_g1_arc %lld node %lld %s dev %.4f at %.2f bound %.4f d_last %.2f" "\n", static_cast<long long>(r.way),
                                static_cast<long long>(r.node), r.cls.c_str(), r.g1_arc, r.g1_arc_at, tol1 + r.arc_tol, r.dlast);
                }
                if (r.g1 > tol1) {
                    ++g1_fail;
                    std::printf("GATE landing_g1 %lld node %lld %s dev %.4f at %.2f d_last %.2f\n", static_cast<long long>(r.way),
                                static_cast<long long>(r.node), r.cls.c_str(), r.g1, r.g1_at, r.dlast);
                }
                if (r.g2 > 0.0) {
                    ++g2_fail;
                    std::printf("GATE landing_g2 %lld node %lld %s short %.3f at %.2f d_last %.2f\n", static_cast<long long>(r.way),
                                static_cast<long long>(r.node), r.cls.c_str(), r.g2, r.g2_at, r.dlast);
                }
                if (r.g3 > lim3) { ++g3_n; g3_list.push_back(&r); }
                if (r.clip_rem > 0.0) {
                    ++clip_n;
                    std::printf("GSUM landing_g2_clipped %lld node %lld %s remainder %.3f d_last %.2f\n", static_cast<long long>(r.way),
                                static_cast<long long>(r.node), r.cls.c_str(), r.clip_rem, r.dlast);
                }
            }
            std::sort(g3_list.begin(), g3_list.end(), [](const LandingRow* a, const LandingRow* b) { return a->g3 != b->g3 ? a->g3 > b->g3 : a->way < b->way; });
            for (const auto* r : g3_list)
                std::printf("GSUM landing_g3 %lld node %lld %s %s residual %.3f d_last %.2f\n", static_cast<long long>(r->way),
                            static_cast<long long>(r->node), r->cls.c_str(), r->fork ? "fork" : "merge", r->g3, r->dlast);
            std::printf("GSUM landing_gates landings %zu g1_fail %zu (gate 0, tol %.3f m) g1_max %.4f g2_fail %zu (gate 0) g2_max %.3f "
                        "g3_listed %zu (residual > %.3f m) g2_clipped_listed %zu\n", n, g1_fail, tol1, g1_max, g2_fail, g2_max, g3_n, lim3, clip_n);
            landing_gates_ok = g1_fail == 0 && g2_fail == 0;
        }
        {   // ROADS landing design note: fork angle and the resulting centre's largest 2 m heading change, by class (bins in degrees)
            const auto bin = [](double v) { return v < 0 ? 4 : v <= 3 ? 0 : v <= 10 ? 1 : v <= 20 ? 2 : 3; };
            std::map<std::string, std::array<std::array<std::size_t, 5>, 4>> h;
            for (const auto& r : landing_rows) {
                auto& e = h[(r.fork ? "fork." : "merge.") + r.cls];
                ++e[0][bin(r.fork_deg)];
                ++e[1][bin(r.brk_deg)];
                ++e[2][bin(r.brk_node)];
                ++e[3][bin(r.brk_far)];
            }
            for (const auto& [k, e] : h)
                std::printf("GSUM landing_angle.%s fork_deg le3 %zu 3-10 %zu 10-20 %zu gt20 %zu invalid %zu | brk2m_deg le3 %zu 3-10 %zu 10-20 %zu gt20 %zu\n",
                            k.c_str(), e[0][0], e[0][1], e[0][2], e[0][3], e[0][4], e[1][0], e[1][1], e[1][2], e[1][3]);
            // ROADS ruling B: the same split by side (node half of d_last' / the rest), summed per fork/merge
            std::array<std::array<std::array<std::size_t, 5>, 4>, 2> tot{};
            for (const auto& [k, e] : h)
                for (int a = 0; a < 4; ++a) for (int b = 0; b < 5; ++b) tot[k.rfind("fork.", 0) == 0 ? 0 : 1][a][b] += e[a][b];
            for (int f = 0; f < 2; ++f)
                std::printf("GSUM landing_brk.%s all le3 %zu 3-10 %zu 10-20 %zu gt20 %zu | node le3 %zu 3-10 %zu 10-20 %zu gt20 %zu | far le3 %zu 3-10 %zu "
                            "10-20 %zu gt20 %zu\n", f == 0 ? "fork" : "merge", tot[f][1][0], tot[f][1][1], tot[f][1][2], tot[f][1][3], tot[f][2][0],
                            tot[f][2][1], tot[f][2][2], tot[f][2][3], tot[f][3][0], tot[f][3][1], tot[f][3][2], tot[f][3][3]);
            // gate h0 (ROADS ruling B): lane-linked landing node ends, |centre heading - linked lane heading| <= the limits data's tolerance
            const double tol = lane_rules.profile_rules().landing_node_heading_tol_deg;
            std::size_t linked = 0, over = 0;
            double hmax = 0;
            std::int64_t hway = 0;
            for (const auto& r : landing_rows) {
                if (r.h0 < 0) continue;
                ++linked;
                if (r.h0 > hmax) { hmax = r.h0; hway = r.way; }
                if (r.h0 > tol) {
                    ++over;
                    std::printf("GATE landing_h0 %lld node %lld %s %s h0 %.3f brk_node %.2f\n", static_cast<long long>(r.way), static_cast<long long>(r.node),
                                r.cls.c_str(), r.fork ? "fork" : "merge", r.h0, r.brk_node);
                }
            }
            std::printf("GSUM landing_h0 measured %zu of %zu over %zu (tol %.2f deg) max %.3f (way %lld)%s\n", linked, landing_rows.size(), over, tol,
                        hmax, static_cast<long long>(hway), g_landing_old_node ? " [old node slope]" : "");
        }
        {
            // ROADS ruling B: the d_last' arc per fork/merge - status counts, radii of the built arcs, arcs left after rule 4
            std::size_t live = 0;
            for (std::size_t i = 0; i < mp.components.size(); ++i)
                for (const auto& w : mp.profiles[i].ways)
                    for (const auto& q : w.offset) if (!q.arc_plain.empty()) ++live;
            for (const bool fk : {true, false}) {
                std::size_t st[6] = {0, 0, 0, 0, 0, 0};
                std::vector<double> radii;
                for (const auto& r : landing_rows) {
                    if (r.fork != fk) continue;
                    ++st[r.arc >= 0 && r.arc <= 5 ? r.arc : 0];
                    if (r.arc == 2) radii.push_back(r.arc_r);
                }
                std::sort(radii.begin(), radii.end());
                std::printf("GSUM landing_arc.%s none %zu small_kept %zu arcs %zu room_too_short %zu no_fit %zu cap_plain %zu r_min %.2f r_median %.2f\n",
                            fk ? "fork" : "merge", st[0], st[1], st[2], st[3], st[4], st[5], radii.empty() ? 0.0 : radii.front(), radii.empty() ? 0.0 : radii[radii.size() / 2]);
            }
            std::printf("GSUM landing_arc_parts_after_rule4 %zu\n", live);
        }
    }
    std::printf("GSUM served_entries_compared %zu\nGSUM served_inner_entries_compared %zu\nGSUM served_samples %zu\n", entries_compared, inner_compared, samples);
    std::printf("GSUM served_max_mm %.4f\nGSUM served_samples_over_0.5mm %zu\nGSUM served_inner_max_mm %.4f\nGSUM served_inner_samples_over_0.5mm %zu\n",
                max_mm, samples_over, inner_max_mm, inner_over);
    std::printf("GSUM gate2_max_parts %.1f\nGSUM gate2_samples_over %zu\nGSUM gate2_max_ratio %.4f\nGSUM gate2_inner_samples_over %zu\nGSUM gate2_inner_max_ratio %.4f\n",
                max_n, n_over, max_n_ratio, inner_n_over, inner_max_n_ratio);
    std::printf("GSUM gate2_edge_samples_over_not_gated %zu\n", n_over - inner_n_over);
    std::printf("GSUM served_no_region_reference %zu\nGSUM served_declined_earlier_stretch %zu\n", no_reference, declined_before);
    for (const auto& l : ref_lines) std::printf("%s\n", l.c_str());
    for (const auto& l : gate_lines) std::printf("%s\n", l.c_str());
    std::printf("GSUM reference_checks %zu\nGSUM reference_diff %zu\nGSUM reference_diff_ways %zu\nGSUM reference_inner_checks %zu\n"
                "GSUM reference_inner_diff %zu\nGSUM reference_inner_diff_ways %zu\nGSUM reference_region_fail %zu\n", ref_checks, ref_diff,
                ref_diff_ways.size(), ref_inner_checks, ref_inner_diff, ref_inner_diff_ways.size(), ref_region_fail);
    for (const auto& [f, n] : ref_diff_field) std::printf("GSUM reference_diff_field.%s %zu\n", f.c_str(), n);
    for (const auto& l : free_lines) std::printf("%s\n", l.c_str());
    std::printf("GSUM free_hold_class_disagree %zu\nGSUM free_dropped_centre_max_diff_mm %.6f\nGSUM free_kept_surface_max_diff_mm %.6f\n",
                free_class_disagree, dropped_centre_diff, kept_surface_diff);
    for (const auto& l : clip_lines) std::printf("%s\n", l.c_str());
    std::printf("GSUM free_kept_piece_max_diff_mm %.6f (gate <= value step)\nGSUM free_clipped_solved_max_diff_mm %.6f (gate 0)\n"
                "GSUM free_owned_piece_max_diff_mm %.6f (gate 0)\nGSUM free_piece_disagree %zu (gate 0)\n"
                "GSUM free_clip_points %zu step_max_mm %.1f over_gate %zu (gate 0: step <= value step + 1 mm)\n",
                clipped_open_diff, clipped_solved_diff, owned_piece_diff, piece_disagree, clip_points, clip_step_max, clip_step_over);
    std::printf("GSUM free_blend pieces %zu refused %zu max_slope %.4f max_diff_mm %.6f (gate <= value step)\n", blend_n, blend_refused_n, blend_slope_max, blend_diff_max);
    for (const auto& [hw, n] : owned_class) std::printf("GSUM free_solver_owned.%s pieces %zu max_shift_minus_solver_mm %.1f\n", hw.c_str(), n.first, n.second);
    for (const auto& [hw, n] : free_class) std::printf("GSUM free_hold.%s dropped %zu kept %zu clipped %zu\n", hw.c_str(), n[0], n[1], n[2]);
    std::printf("GSUM cross_tile_checks %zu\nGSUM cross_tile_multi_ways %zu\nGSUM cross_tile_diff %zu\nGSUM cross_tile_diff_ways %zu\nGSUM record_without_region_solve %zu\n",
                cross_checks, cross_multi_ways.size(), cross_diff, cross_diff_ways.size(), solved_mismatch);
    std::printf("GSUM rebuild_checks %zu\nGSUM rebuild_mismatch %zu\nGSUM rebuild_inner_mismatch %zu\nGSUM rebuild_no_encoding10_entry %zu\n",
                rebuild_checks, rebuild_mismatch, inner_rebuild_mismatch, rebuild_no_off);
    std::printf("GSUM free_end_entries %zu\nGSUM kept_offset_ramps %zu\nGSUM kept_width_ramps %zu\nGSUM kept_untranslated_offsets %zu\nGSUM kept_band_mismatches %zu\nGSUM kept_aux_ramps %zu capped %zu\n",
                free_ends, kept_total.offset_ramps, kept_total.width_ramps, kept_total.untranslated_offsets, kept_total.band_mismatches,
                kept_total.aux_ramps, kept_total.aux_capped);
    std::printf("GSUM seconds %.1f\n", std::chrono::duration<double>(Clock::now() - t_start).count());
    // hard gates (ROADS 2026-11-25): tile independence of the reference line, the free ends' dropped / kept / clipped rule
    const bool gates_ok = cross_diff == 0 && ref_inner_diff == 0 && inner_n_over == 0 && free_class_disagree == 0 && dropped_centre_diff == 0 && kept_surface_diff <= static_cast<double>(L.value_step_mm) &&
                          clipped_open_diff <= static_cast<double>(L.value_step_mm) && clipped_solved_diff == 0 && owned_piece_diff == 0 &&
                          piece_disagree == 0 && clip_step_over == 0 && fallback_gate_ok && landing_gates_ok && on_failed == 0;
    std::printf("GSUM hard_gates %s\n", gates_ok ? "pass" : "FAIL");
    return gates_ok ? 0 : 2;
}

// ROADS ruling 2026-11-25 (closure cap, item 2): how far the home data is from the caps of a served roads.geom tile with lane
// surfaces. Each tile replays the server's discovery loop (server.cpp: additional_inputs_for until a stage adds nothing, at most
// IDeriver::kMaxDiscoveryStages calls) against the production RoadGeomDeriver, with roads.graph inputs derived from the source store
// and elev.base inputs read from it. Reported per box: the adding passes (a closure round that names a new graph tile costs one pass,
// so every closure's rounds are at most the passes), the input count (kMaxInputHashes), the input bytes (kMaxBodyRawSize, the
// deriver's budget), the roads.graph tiles pulled, and the largest OverExtent component of the region plan (the ring stops there).
// ROADS R6 bake ruling (2026-11-27): after the discovery loop each tile is derived from exactly those inputs (elev.base with its
// body), so a derive failure the replay cannot see (the dependency count check, a section-9 encode limit) is counted: one HFAIL line
// per failing tile and GSUM headroom_derive_errors. A roads.graph or elev.base tile outside the release's coverage (the manifest
// of a terrain service opened on the store, as the server decides it) is an absent input with outside_coverage, as served.
// elev.base is a derived layer: a tile the source store does not hold comes from that service (raw_tile), as the bake derives it.
std::string g_work_dir;   // --tmp: the headroom run's work dir parent; default = ./g2m_lane_census_headroom in the working directory (never %TEMP%)
constexpr int kClosureRounds = 256;   // = kRoadClosureMaxRounds (src/layer/derive_road_geom.cpp); de.json at R6
int run_headroom(TileStore& store, const std::string& store_dir, const char* scope, const TileKey& k0, const TileKey& k1) {
    using Clock = std::chrono::steady_clock;
    const auto t0 = Clock::now();
    g2m::world::TerrainServiceConfig svc_cfg;   // the release manifest (coverage) and the elev.base tiles the source store does not hold (derived, as served)
    svc_cfg.stores.source_dir = store_dir;
    svc_cfg.stores.source_scope = scope;
    svc_cfg.stores.source_read_only = true;
    svc_cfg.stores.derived_dir = (g_work_dir.empty() ? std::filesystem::path("g2m_lane_census_headroom") : std::filesystem::path(g_work_dir) / "g2m_lane_census_headroom").string();
    svc_cfg.layers.lane_surfaces = true;
    svc_cfg.zone = k0.zone;
    auto svc = g2m::world::TerrainService::open(svc_cfg);
    if (!svc) { std::cerr << "open: " << svc.error().message << '\n'; return 1; }
    const ReleaseLayer* graph_cov = (*svc)->manifest().find_layer(std::string(kRoadGraphLayer));
    const ReleaseLayer* elev_cov = (*svc)->manifest().find_layer(std::string(kElevBaseLayer));
    const auto outside = [&](const InputTileRef& ref) {   // = server.cpp outside_coverage
        const ReleaseLayer* l = ref.layer == kRoadGraphLayer ? graph_cov : ref.layer == kElevBaseLayer ? elev_cov : nullptr;
        return l && l->availability != Availability::Unavailable && !l->coverage.covers(ref.key);
    };
    {   // the largest over-extent component the ring walk follows to its extent bound
        std::vector<RoadGraph> graphs;
        for (std::int32_t ty = k0.y; ty <= k1.y; ++ty)
            for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) {
                TileKey key = k0; key.x = tx; key.y = ty;
                auto g = derive_graph(store, scope, key);
                if (g) graphs.push_back(std::move(*g));
            }
        std::vector<const RoadGraph*> ptrs;
        for (const auto& g : graphs) ptrs.push_back(&g);
        const auto merged = merge_road_graphs(ptrs);
        if (!merged) { std::cerr << "merge: " << merged.error().message << "\n"; return 1; }
        graphs.clear();
        const auto builder = RoadReferenceBuilder::make(*merged);
        if (!builder) { std::cerr << "builder: " << builder.error().message << "\n"; return 1; }
        const auto plan = plan_road_surfaces(*builder, builtin_road_rules_de(), builtin_lane_graph_rules_de(), builtin_surface_plan_rules_de());
        const SurfaceComponent* big = nullptr;
        std::size_t over = 0;
        for (const auto& c : plan.components)
            if (c.fallback == SurfaceFallback::OverExtent) { ++over; if (!big || c.extent_m > big->extent_m) big = &c; }
        std::printf("GSUM headroom_over_extent_components %zu largest_extent_m %.1f ways %zu (component_max_extent_m %d)\n", over,
                    big ? big->extent_m : 0.0, big ? big->ways.size() : std::size_t{0}, builtin_surface_plan_rules_de().component_max_extent_m);
        std::fflush(stdout);
    }
    RoadGeomDeriverOptions opts; opts.lane_surfaces = true;
    const RoadGeomDeriver deriver(opts);
    const std::size_t max_stages = std::clamp<std::size_t>(deriver.discovery_stages(), 1, IDeriver::kMaxDiscoveryStages);
    std::mutex mu;
    std::map<InputTileRef, std::shared_ptr<const InputTile>> cache;   // graph and elev.base tiles with body
    const auto fetch = [&](const InputTileRef& ref) -> Result<std::shared_ptr<const InputTile>> {
        { std::lock_guard lock(mu); const auto it = cache.find(ref); if (it != cache.end()) return it->second; }
        auto in = std::make_shared<InputTile>();
        in->ref = ref;
        if (outside(ref)) in->outside_coverage = true;   // absent: no header
        else if (ref.layer == kRoadGraphLayer) {
            RoadGraphDeriver gd;
            std::vector<InputTile> gin;
            for (const auto& r : gd.inputs_for(ref.key)) {
                auto tile = store.get({scope, r.layer, r.key});
                if (!tile) return tile.error();
                InputTile x; x.ref = r;
                if (*tile) { x.header = std::move((*tile)->header); x.body = std::move((*tile)->body); }
                gin.push_back(std::move(x));
            }
            const auto derived = gd.derive({ref.key, 0, gin});
            if (!derived) return derived.error();
            TileHeader h; h.layer = std::string(kRoadGraphLayer); h.layer_version = 1; h.key = ref.key;
            h.body_hash = content_hash(derived->body); h.body_size = derived->body.size();
            in->header = std::move(h); in->body = derived->body;
        } else {
            auto tile = store.get({scope, ref.layer, ref.key});
            if (!tile) return tile.error();
            if (*tile) { in->header = std::move((*tile)->header); in->body = std::move((*tile)->body); in->header->body_size = in->body.size(); }
            else if (ref.layer == kElevBaseLayer) {   // a derived layer the source store may not hold: the service derives it, as served
                auto t = (*svc)->raw_tile(ref.layer, ref.key, g2m::world::Priority::Gate);
                t.wait_for(std::chrono::minutes(60));
                const auto raw = t.value();
                if (!raw) return Error{ErrorCode::NotFound, "elev.base " + std::to_string(ref.key.x) + "/" + std::to_string(ref.key.y) + ": " + t.message()};
                in->header = raw->header;
                in->body.assign(raw->container.end() - static_cast<std::ptrdiff_t>(raw->header.body_size), raw->container.end());
            }
        }
        std::shared_ptr<const InputTile> c = in;
        std::lock_guard lock(mu);
        return cache.emplace(ref, c).first->second;
    };
    struct Row { std::size_t passes = 0, inputs = 0, graph = 0; std::uint64_t bytes = 0; bool stage_cap = false; std::string error, derive_error; };
    std::vector<TileKey> keys;
    for (std::int32_t ty = k0.y; ty <= k1.y; ++ty)
        for (std::int32_t tx = k0.x; tx <= k1.x; ++tx) { TileKey key = k0; key.x = tx; key.y = ty; keys.push_back(key); }
    std::vector<Row> rows(keys.size());
    std::atomic<std::size_t> next{0};
    const auto work = [&]() {
        for (std::size_t i = next++; i < keys.size(); i = next++) {
            Row& row = rows[i];
            std::vector<std::shared_ptr<const InputTile>> held;
            std::set<InputTileRef> have;
            for (const auto& r : deriver.inputs_for(keys[i])) {
                auto f = fetch(r); if (!f) { row.error = f.error().message; break; }
                held.push_back(*f); have.insert(r);
            }
            if (!row.error.empty()) continue;
            if (!held.front()->header) { row.error = "no graph tile"; continue; }
            bool added = true;
            for (std::size_t stage = 0; stage < max_stages && added && row.error.empty(); ++stage) {
                std::vector<InputTile> inputs;
                for (const auto& h : held) inputs.push_back(*h);
                std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; });
                const auto extra = deriver.additional_inputs_for({keys[i], 0, inputs});
                if (!extra) { row.error = extra.error().message; break; }
                added = false;
                for (const auto& r : *extra) {
                    if (have.count(r)) continue;
                    auto f = fetch(r); if (!f) { row.error = f.error().message; break; }
                    held.push_back(*f); have.insert(r); added = true;
                }
                if (added) ++row.passes;
            }
            row.stage_cap = added;   // the last allowed stage still named new tiles: the served derive would fail
            if (row.error.empty() && !row.stage_cap) {
                std::vector<InputTile> inputs;
                for (const auto& h : held) {
                    inputs.push_back(*h);
                }
                if (row.derive_error.empty()) {
                    std::sort(inputs.begin(), inputs.end(), [](const auto& a, const auto& b) { return a.ref < b.ref; });
                    const auto derived = deriver.derive({keys[i], 0, inputs});
                    if (!derived) {
                        row.derive_error = derived.error().message;
                        for (const auto& x : inputs)   // name the first input the deriver may call absent
                            if (!x.header && !x.outside_coverage) {
                                row.derive_error += " (first header-less input " + x.ref.layer + " " + std::to_string(x.ref.key.x) + "/" + std::to_string(x.ref.key.y) + ")";
                                break;
                            }
                    }
                }
            }
            row.inputs = held.size();
            for (const auto& h : held) {
                if (h->header) row.bytes += h->header->body_size;
                if (h->ref.layer == kRoadGraphLayer) ++row.graph;
            }
        }
    };
    std::vector<std::thread> pool;
    const unsigned n = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
    for (unsigned k = 0; k < n; ++k) pool.emplace_back(work);
    for (auto& th : pool) th.join();
    Row mx; std::size_t errors = 0, capped = 0, half = 0, considered = 0, derive_errors = 0;
    std::size_t at_passes = 0, at_inputs = 0, at_bytes = 0, at_graph = 0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        if (!r.error.empty()) { if (r.error != "no graph tile") { ++errors; if (errors <= 5) std::fprintf(stderr, "tile %d/%d: %s\n", keys[i].x, keys[i].y, r.error.c_str()); } continue; }
        ++considered;
        if (r.stage_cap) ++capped;
        if (!r.derive_error.empty()) {
            ++derive_errors;
            std::printf("HFAIL %d/%d \"%s\"\n", keys[i].x, keys[i].y, r.derive_error.c_str());
        }
        if (r.passes > mx.passes) { mx.passes = r.passes; at_passes = i; }
        if (r.inputs > mx.inputs) { mx.inputs = r.inputs; at_inputs = i; }
        if (r.bytes > mx.bytes) { mx.bytes = r.bytes; at_bytes = i; }
        if (r.graph > mx.graph) { mx.graph = r.graph; at_graph = i; }
        if (2 * r.passes > max_stages || 2 * r.inputs > kMaxInputHashes || 2 * r.bytes > kMaxBodyRawSize ||
            2 * static_cast<std::int64_t>(r.passes) > kClosureRounds) ++half;
    }
    const auto at = [&](std::size_t i) { return std::to_string(keys[i].x) + "/" + std::to_string(keys[i].y); };
    std::printf("GSUM headroom_tiles %zu errors %zu stage_cap_hits %zu over_half_a_cap %zu\n", considered, errors, capped, half);
    std::printf("GSUM headroom_derive_errors %zu\n", derive_errors);
    std::printf("GSUM headroom_adding_passes_max %zu (tile %s; cap %zu discovery stages; every closure's rounds <= passes, cap %d rounds)\n",
                mx.passes, at(at_passes).c_str(), max_stages, kClosureRounds);
    std::printf("GSUM headroom_inputs_max %zu (tile %s; cap %zu)\n", mx.inputs, at(at_inputs).c_str(), kMaxInputHashes);
    std::printf("GSUM headroom_input_bytes_max %llu (tile %s; cap %llu)\n", static_cast<unsigned long long>(mx.bytes), at(at_bytes).c_str(),
                static_cast<unsigned long long>(kMaxBodyRawSize));
    std::printf("GSUM headroom_graph_tiles_max %zu (tile %s)\n", mx.graph, at(at_graph).c_str());
    std::map<std::size_t, std::size_t> hist;
    for (const auto& r : rows) if (r.error.empty()) ++hist[r.passes];
    std::printf("GSUM headroom_passes_hist");
    for (const auto& [p, c] : hist) std::printf(" %zu:%zu", p, c);
    std::printf("\nGSUM headroom_seconds %.1f\n", std::chrono::duration<double>(Clock::now() - t0).count());
    return 0;
}
int main(int argc, char** argv) {
    std::string store_dir, scope, gates_dir;
    bool headroom = false;
    double e0 = 0, n0 = 0, e1 = 0, n1 = 0;
    bool box = false, quiet = false, wide = false, surfaces = false, geom = false, profiles = false;
    double gbox[4] = {0, 0, 0, 0};
    std::set<std::int64_t> only;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--store" && i + 1 < argc) store_dir = argv[++i];
        else if (a == "--scope" && i + 1 < argc) scope = argv[++i];
        else if (a == "--box" && i + 4 < argc) { e0 = std::atof(argv[i + 1]); n0 = std::atof(argv[i + 2]); e1 = std::atof(argv[i + 3]); n1 = std::atof(argv[i + 4]); i += 4; box = true; }
        else if (a == "--node" && i + 1 < argc) only.insert(std::atoll(argv[++i]));
        else if (a == "--quiet") quiet = true;
        else if (a == "--find-way" && i + 1 < argc) g_find_way = std::atoll(argv[++i]);
        else if (a == "--wide-lanes") wide = true;
        else if (a == "--gates" && i + 1 < argc) gates_dir = argv[++i];
        else if (a == "--gate-margin" && i + 1 < argc) g_gate_margin = std::atoi(argv[++i]);
        else if (a == "--gate-tiles") g_gate_tiles = true;
        else if (a == "--tmp" && i + 1 < argc) g_work_dir = argv[++i];
        else if (a == "--headroom") headroom = true;
        else if (a == "--surfaces") surfaces = true;
        else if (a == "--profiles") profiles = true;
        else if (a == "--markings") g_markings = true;
        else if (a == "--landing-old-node") g_landing_old_node = true;
        else if (a == "--landing-free-node-zero") g_landing_free_node_zero = true;
        else if (a == "--landings-only") g_landings_only = true;
        else if (a == "--landing-no-arc") g_landing_no_arc = true;
        else if (a == "--fallback-report") g_fallback_report = true;
        else if (a == "--frame") g_frame = true;
        else if (a == "--frame-dump" && i + 1 < argc) g_frame_dump.insert(std::atoll(argv[++i]));
        else if (a == "--dump-component" && i + 1 < argc) g_dump_components.insert(std::atoll(argv[++i]));
        else if (a == "--geom-out" && i + 1 < argc) g_geom_out = argv[++i];
        else if (a == "--geom-comp" && i + 1 < argc) g_geom_comps.insert(std::atoll(argv[++i]));
        else if (a == "--s16" && i + 1 < argc) g_s16_in = argv[++i];
        else if (a == "--join-trace" && i + 2 < argc) { g_join_traces.push_back({std::atoll(argv[i + 1]), std::atoll(argv[i + 2])}); i += 2; }
        else if (a == "--profile-rules" && i + 1 < argc) {
            std::ifstream in(argv[++i], std::ios::binary);
            const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            if (text.empty()) { std::cerr << "cannot read " << argv[i] << "\n"; return 1; }
            const auto loaded = load_lane_profile_rules(std::as_bytes(std::span(text.data(), text.size())));
            if (!loaded) { std::cerr << "profile rules: " << loaded.error().message << "\n"; return 1; }
            g_profile_rules = *loaded; g_profile_rules_set = true;
        }
        else if (a == "--geom-box" && i + 4 < argc) { for (int k = 0; k < 4; ++k) gbox[k] = std::atof(argv[i + 1 + k]); i += 4; geom = true; }
        else { std::cerr << "usage: g2m_lane_census --store DIR --scope SCOPE [--box E0 N0 E1 N1] [--node ID]... [--tmp DIR] [--quiet]\n"; return 1; }
    }
    if (store_dir.empty() || scope.empty() || !box) { std::cerr << "--store, --scope and --box are required\n"; return 1; }
    TileStoreConfig config; config.dir = store_dir; config.read_only = true;
    auto store = TileStore::open(config);
    if (!store) { std::cerr << store.error().message << '\n'; return 1; }
    const auto zone = parse_tile_path("utm32n/2/0/0");
    if (!zone) { std::cerr << "zone\n"; return 1; }
    const auto k0 = tile_key_at(zone->zone, 2, e0, n0), k1 = tile_key_at(zone->zone, 2, e1, n1);
    if (!k0 || !k1) { std::cerr << "box outside the zone\n"; return 1; }
    const RoadRules& road_rules = builtin_road_rules_de();
    const LaneGraphRules& rules = builtin_lane_graph_rules_de();

    std::map<std::pair<std::int32_t, std::int32_t>, std::shared_ptr<RoadGraph>> cache;   // (y, x)
    const auto graph_at = [&](const TileKey& k) -> std::shared_ptr<RoadGraph> {
        const auto it = cache.find({k.y, k.x});
        if (it != cache.end()) return it->second;
        auto g = derive_graph(**store, scope.c_str(), k);
        auto ptr = g ? std::make_shared<RoadGraph>(std::move(*g)) : std::shared_ptr<RoadGraph>{};
        cache.emplace(std::make_pair(k.y, k.x), ptr);
        return ptr;
    };
    if (headroom) return run_headroom(**store, store_dir, scope.c_str(), *k0, *k1);
    if (!gates_dir.empty()) return run_gates(**store, store_dir, scope.c_str(), *k0, *k1, gates_dir);
    if (profiles) return run_profiles(**store, scope.c_str(), *k0, *k1, geom ? gbox : nullptr);
    if (surfaces) return run_surfaces(**store, scope.c_str(), *k0, *k1, geom ? gbox : nullptr);
    std::map<std::string, std::size_t> by_class, hist;
    std::map<std::string, std::map<std::string, std::size_t>> e10_by_reason;   // reason -> matcher class -> count
    std::map<std::string, std::size_t> verdicts;
    std::size_t nodes = 0, near = 0, max_lanes = 0;
    std::int64_t max_lanes_node = 0;
    for (std::int32_t ty = k0->y; ty <= k1->y; ++ty) {
        for (auto it = cache.begin(); it != cache.end();) it = it->first.first < ty - 1 ? cache.erase(it) : std::next(it);
        for (std::int32_t tx = k0->x; tx <= k1->x; ++tx) {
            TileKey key = *k0; key.x = tx; key.y = ty;
            std::vector<std::shared_ptr<RoadGraph>> keep;
            std::vector<const RoadGraph*> ptrs;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    TileKey k = key; k.x += dx; k.y += dy;
                    if (auto g = graph_at(k)) { keep.push_back(g); ptrs.push_back(g.get()); }
                }
            const auto merged = merge_road_graphs(ptrs);
            if (!merged) continue;
            if (g_find_way != 0) {
                for (const auto& w : merged->ways) {
                    if (w.osm_id != g_find_way || w.node_ids.empty()) continue;
                    const auto it = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), w.node_ids.front(), [](const RoadGraphNode& x, std::int64_t v) { return x.osm_id < v; });
                    if (it != merged->nodes.end() && it->osm_id == w.node_ids.front())
                        std::printf("WAYAT %lld %.3f %.3f\n", static_cast<long long>(w.osm_id), static_cast<double>(it->position.x) / 1000.0, static_cast<double>(it->position.y) / 1000.0);
                }
                continue;
            }
            const auto builder = RoadReferenceBuilder::make(*merged);
            if (!builder) continue;
            const double lo_e = static_cast<double>(key.min_easting()), lo_n = static_cast<double>(key.min_northing()), size = static_cast<double>(key.size_m());
            if (wide) {
                const auto find_node = [&](std::int64_t id) -> const RoadGraphNode* {
                    const auto it = std::lower_bound(merged->nodes.begin(), merged->nodes.end(), id, [](const RoadGraphNode& a, std::int64_t v) { return a.osm_id < v; });
                    return it != merged->nodes.end() && it->osm_id == id ? &*it : nullptr;
                };
                for (const auto& w : merged->ways) {
                    if (w.node_ids.empty()) continue;
                    const auto* first = find_node(w.node_ids.front());
                    if (!first) continue;
                    const double fe = static_cast<double>(first->position.x) / 1000.0, fn = static_cast<double>(first->position.y) / 1000.0;
                    if (fe < lo_e || fe >= lo_e + size || fn < lo_n || fn >= lo_n + size) continue;
                    if (fe < e0 || fe >= e1 || fn < n0 || fn >= n1) continue;
                    const auto b = resolve_cross_section_base(w, road_rules);
                    if (!b || !b->xs) continue;
                    std::int32_t maxw = 0; Provenance prov = Provenance::Inferred; int counted = 0;
                    for (const auto& band : b->xs->bands) {
                        if (!band.counted) continue;
                        ++counted;
                        if (band.width_mm > maxw) { maxw = band.width_mm; prov = band.provenance.width; }
                    }
                    if (maxw <= 5000) continue;
                    double len = 0;
                    for (std::size_t i = 1; i < w.node_ids.size(); ++i) {
                        const auto* a = find_node(w.node_ids[i - 1]); const auto* c = find_node(w.node_ids[i]);
                        if (!a || !c) continue;
                        const double dx = static_cast<double>(c->position.x - a->position.x) / 1000.0, dy = static_cast<double>(c->position.y - a->position.y) / 1000.0;
                        len += std::sqrt(dx * dx + dy * dy);
                    }
                    const auto q = [](std::string v) { return v.empty() ? std::string("-") : v; };
                    const bool oneway = (b->xs->flags & (kXsOneway | kXsReversedOneway)) != 0;
                    std::printf("WL %lld %s %s %d %s %d lanes=%s width=%s width:lanes=%s parking=%d shoulder=%d cycleway=%d %.1f\n", static_cast<long long>(w.osm_id),
                                q(tag_of(w, "highway")).c_str(), oneway ? "yes" : "no", maxw, prov_name(prov), counted, q(tag_of(w, "lanes")).c_str(),
                                q(tag_of(w, "width")).c_str(), q(tag_of(w, "width:lanes")).c_str(), any_prefix(w, {"parking:"}), any_prefix(w, {"shoulder"}),
                                any_prefix(w, {"cycleway"}), len);
                }
                continue;
            }
            for (const auto& node : merged->nodes) {
                const double e = static_cast<double>(node.position.x) / 1000.0, n = static_cast<double>(node.position.y) / 1000.0;
                if (e < lo_e || e >= lo_e + size || n < lo_n || n >= lo_n + size) continue;
                if (e < e0 || e >= e1 || n < n0 || n >= n1) continue;
                if (!only.empty() && !only.count(node.osm_id)) continue;
                const auto deg = builder->degree(node.osm_id);
                if (deg < 2) continue;
                const auto g = match_node_lanes(*builder, node.osm_id, road_rules, rules);
                if (g.flags & kLgNotShared) continue;
                ++nodes;
                const auto cls = lane_graph_class_name(g);
                ++by_class[cls];
                std::size_t lanes_here = 0;
                for (const auto& l : g.links) (void)l, ++lanes_here;
                if (lanes_here > max_lanes) { max_lanes = lanes_here; max_lanes_node = node.osm_id; }
                const std::int64_t margin = g.runner_up_cost < 0 ? -1 : g.runner_up_cost - g.cost;
                if (!(g.flags & (kLgAtGrade | kLgArmNoSection | kLgArmNoDirection | kLgTooManyLanes))) {
                    const char* b = margin < 0 ? "none" : margin == 0 ? "0" : margin < 500 ? "<500" : margin < 1000 ? "<1000" : margin < 2000 ? "<2000"
                                  : margin < 5000 ? "<5000" : margin < 10000 ? "<10000" : ">=10000";
                    ++hist[b];
                    if (margin >= 0 && margin * 100 <= static_cast<std::int64_t>(rules.margin_near_percent) * g.cost) ++near;
                }
                if (!quiet || !only.empty())
                    std::printf("LG %lld %.2f %.2f %s %s %s %s %lld %lld %lld %s\n", static_cast<long long>(node.osm_id), e, n, cls.c_str(),
                                arms_text(g).c_str(), links_text(g).c_str(), roles_text(g).c_str(), static_cast<long long>(g.cost),
                                static_cast<long long>(g.runner_up_cost), static_cast<long long>(margin), flags_text(g.flags).c_str());
                if (deg != 3) continue;
                const auto d = diagnose_merge_node(*builder, node.osm_id, road_rules);
                const std::string reason = merge_node_reason_name(d.reason);
                ++e10_by_reason[reason][cls];
                std::int64_t pri, sec, single;
                lg_pair(g, pri, sec, single);
                std::string verdict = "-", kind = "-";
                char es = '-', ls = '-';
                if (d.reason == MergeNodeReason::Ok) {
                    kind = d.taper ? "taper" : "lane_add";
                    es = e10_side(g, d.through_id, d.ramp_id);
                    ls = lg_side(g, single, pri, sec);
                    const bool lg_taper = cls == "merge.taper" || cls == "fork.taper";
                    const bool lg_add = cls == "merge.add" || cls == "fork.drop";
                    if (pri != d.through_id || sec != d.ramp_id || single != d.single_id) verdict = "roles";
                    else if (d.taper ? !lg_taper : !lg_add) verdict = "kind";
                    else if (!d.taper && es != ls) verdict = "side";
                    else verdict = "same";
                    ++verdicts[verdict];
                }
                std::printf("E10 %lld %s %s %lld %lld %lld %s | %lld %lld %s %c %c %s\n", static_cast<long long>(node.osm_id), reason.c_str(),
                            d.merge ? "merge" : "diverge", static_cast<long long>(d.through_id), static_cast<long long>(d.single_id),
                            static_cast<long long>(d.ramp_id), kind.c_str(), static_cast<long long>(pri), static_cast<long long>(sec), cls.c_str(), es, ls,
                            verdict.c_str());
            }
        }
    }
    for (const auto& [c, k] : by_class) std::printf("SUM %s %zu\n", c.c_str(), k);
    for (const auto& [b, k] : hist) std::printf("HIST %s %zu\n", b.c_str(), k);
    std::printf("NEAR %zu\n", near);
    for (const auto& [r, m] : e10_by_reason) for (const auto& [c, k] : m) std::printf("E10SUM %s %s %zu\n", r.c_str(), c.c_str(), k);
    for (const auto& [v, k] : verdicts) std::printf("VERDICT %s %zu\n", v.c_str(), k);
    std::printf("NODES %zu max_links %zu at %lld\n", nodes, max_lanes, static_cast<long long>(max_lanes_node));
    return 0;
}
