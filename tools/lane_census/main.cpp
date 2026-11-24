// tools/lane_census/main.cpp - g2m_lane_census: read-only census of the street fidelity P3 lane graph (road_lane_graph.h, design
// docs/street_fidelity/p3_lane_surface_design.md, vault G2M-037). Diagnostics only; nothing served reads it.
//
//   g2m_lane_census --store DIR --scope SCOPE [--box E0 N0 E1 N1] [--node ID]... [--quiet]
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
#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_rules.h"
#include "g2m/layer/road_surface_plan.h"
#include "g2m/server/tile_store.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <string_view>
#include <vector>

using namespace g2m;

namespace {
// census only: --profile-rules FILE replaces the builtin lane profile rules (a sensitivity run reads its own copy of the rules file)
LaneProfileRules g_profile_rules;
bool g_profile_rules_set = false;
std::set<std::int64_t> g_dump_components;   // --dump-component: PK knot lines for these components
std::vector<std::pair<std::int64_t, std::int64_t>> g_join_traces;
// census (ROADS R3 evidence): --geom-out FILE writes the new (solved profile) and old (encoding-10 resolve) lane boundaries of every
// component whose bbox meets --geom-box, 1 m samples in world E N; --s16 FILE reads the stage-16 RF lines and prints one SX line
// per landed node, old gore nose vs the new path's note
std::string g_geom_out;
bool g_markings = false;   // --markings: PM / PG lines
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
    const LaneProfileRules& pr = g_profile_rules_set ? g_profile_rules : builtin_lane_profile_rules_de();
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
    if (!g_geom_out.empty()) fopen_s(&gf, g_geom_out.c_str(), "w");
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
            char reason[128]; long long nd = 0, S = 0, T = 0, R = 0; int landed = 0; double e = 0, n = 0;
            if (sscanf_s(line.c_str(), "RF %lld %lf %lf %d %127s %lld %lld %lld", &nd, &e, &n, &landed, reason, static_cast<unsigned>(sizeof reason), &S, &T, &R) == 8 && landed == 1)
                s16[nd] = S16{S, T, R};
        }
        std::fprintf(stderr, "s16: %zu landed nodes\n", s16.size());
    }
    struct S16New { std::int64_t comp = 0; ProfileFallback fb = ProfileFallback::None; bool fm = false; bool note = false; std::int64_t sec = 0; bool junction = false; double open_m = -1, overlap_m = 0, full_m = -1; };
    std::map<std::int64_t, S16New> s16_new;
    LaneProfileSolver solver(*builder, rr, lg, sr, pr, plan);
    if (!g_dump_components.empty()) solver.set_trace(true);
    // ROADS V1: a way in two or more components - its solved boundaries every 5 m per component, compared after the loop
    struct DupEntry { std::int64_t comp; ProfileFallback fb; double len; std::size_t nbd; std::vector<double> b; std::string parts; };
    std::map<std::int64_t, std::vector<DupEntry>> dup;
    // ROADS ruling Q2 (census, report only): every constructed way's served boundaries at 1 m stations, summed over its components as
    // the views draw them (F of the first component + sum_c (N_c - F_c)); BO / BOSUM lines after the loop
    struct BoWay { std::size_t nb = 0; double len = 0; std::size_t fc = 0, lc = 0; std::vector<float> b; std::vector<char> ok; };
    std::map<std::int64_t, BoWay> bo_ways;
    std::set<std::pair<std::int64_t, std::int64_t>> bo_landed;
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
    for (std::size_t i = 0; i < mp.components.size(); ++i) {
        const auto& c = mp.components[i];
        const ComponentProfile& cp = mp.profiles[i];
        const auto& r = cp.report;
        const ComponentMarkings cmk = solver.markings(c, cp, mtab);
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
                for (std::size_t i = 0; i < n; ++i) {
                    const double st = i + 1 < n ? std::min(static_cast<double>(i), p.length_m) : p.length_m;
                    if (!solver.served_boundaries(p.way_id, &p, closed_bo, st, std::span<double>(tn)) ||
                        !solver.served_boundaries(p.way_id, nullptr, closed_bo, st, std::span<double>(tf))) { bw.ok[i] = 0; continue; }
                    for (std::size_t k = 0; k < nb; ++k) bw.b[i * nb + k] += static_cast<float>((first ? tf[k] : 0.0) + tn[k] - tf[k]);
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
    std::printf("MKBULGE pre_nose_bulges %zu max_gap_m %.3f\n", mk.bulges, mk.bulge_max);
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

int main(int argc, char** argv) {
    std::string store_dir, scope;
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
        else if (a == "--wide-lanes") wide = true;
        else if (a == "--surfaces") surfaces = true;
        else if (a == "--profiles") profiles = true;
        else if (a == "--markings") g_markings = true;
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
        else { std::cerr << "usage: g2m_lane_census --store DIR --scope SCOPE [--box E0 N0 E1 N1] [--node ID]... [--quiet]\n"; return 1; }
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
