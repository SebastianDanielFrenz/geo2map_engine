#include "g2m/layer/road_lane_serving.h"
#include "g2m/core/cancel.h"
#include "g2m/layer/stage_timer.h"
#include <optional>
#include "g2m/layer/road_graph_tile.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>

namespace g2m {
namespace {
Error bad(const std::string& what) { return Error{ErrorCode::InvalidArgument, "lane serving: " + what}; }

// The part restricted to [0, len] after shifting its stations by -cut (metres); nullopt when it is zero there.
std::optional<ProfilePart> cut_part(const ProfilePart& part, double cut, double len) {
    const auto& k = part.f.knots;
    if (k.empty()) return std::nullopt;
    std::size_t i0 = 0, i1 = k.size() - 1;
    for (std::size_t i = 0; i < k.size(); ++i) if (k[i].s_m - cut <= 0.0) i0 = i;
    for (std::size_t i = k.size(); i-- > 0;) if (k[i].s_m - cut >= len) i1 = i;
    ProfilePart out = part;
    out.f.knots.clear();
    if (i0 >= i1) {
        // constant on the entry: before the first knot the first value, after the last the last
        const double v = k[i0].s_m - cut <= 0.0 ? k[i0].v_m : k[i1].v_m;
        out.f.knots.push_back({0.0, v, 0.0});
    } else {
        for (std::size_t i = i0; i <= i1; ++i) out.f.knots.push_back({k[i].s_m - cut, k[i].v_m, k[i].d_m});
    }
    bool zero = true;
    for (const auto& q : out.f.knots) if (q.v_m != 0.0 || (out.f.kind == KnotKind::Hermite && q.d_m != 0.0)) zero = false;
    if (zero) return std::nullopt;
    return out;
}
std::vector<LanePartRecord> cut_parts(const std::vector<ProfilePart>& parts, double cut, double len, const LaneSurfaceLimits& L) {
    std::vector<LanePartRecord> out;
    for (const auto& p : parts) if (auto c = cut_part(p, cut, len)) out.push_back(lane_part_record(*c, L));
    return out;
}
} // namespace

const ServedLaneWay* ServedLaneSurfaces::find(std::int64_t way_id) const noexcept {
    const auto it = std::lower_bound(ways.begin(), ways.end(), way_id, [](const ServedLaneWay& w, std::int64_t id) { return w.way_id < id; });
    return it != ways.end() && it->way_id == way_id ? &*it : nullptr;
}
std::vector<std::int64_t> ServedLaneSurfaces::components_of(std::int64_t way_id) const {
    std::vector<std::int64_t> out;
    auto it = std::lower_bound(way_component.begin(), way_component.end(), way_id, [](const auto& p, std::int64_t id) { return p.first < id; });
    for (; it != way_component.end() && it->first == way_id; ++it) out.push_back(it->second);
    return out;
}
const LaneComponentRecord* ServedLaneSurfaces::component(std::int64_t id) const noexcept {
    const auto it = std::lower_bound(components.begin(), components.end(), id, [](const LaneComponentRecord& c, std::int64_t x) { return c.id < x; });
    return it != components.end() && it->id == id ? &*it : nullptr;
}

void apply_open_extensions(SurfacePlan& plan, std::span<const ServedLaneSurfaces::OpenExtension> extensions) {
    bool changed = false;
    for (const auto& e : extensions)
        for (auto& si : plan.intervals)
            if (si.node_id == e.node_id && si.secondary.way_id == e.secondary_way && e.new_m > si.primary_open_m) {
                si.primary_open_m = e.new_m;
                changed = true;
            }
    if (changed) rebuild_open_intervals(plan);
}

WayEdgeStretches way_edge_stretches(const LaneProfileSolver& solver, const MergedProfiles& mp, const MarkingTable& table,
                                    std::span<const char> skip) {
    WayEdgeStretches out;
    for (std::size_t i = 0; i < mp.components.size(); ++i) {
        if (mp.profiles[i].fallback != ProfileFallback::None || (i < skip.size() && skip[i])) continue;
        const ComponentMarkings mk = solver.markings(mp.components[i], mp.profiles[i], table);
        out.gore.insert(out.gore.end(), mk.gore_stretches.begin(), mk.gore_stretches.end());
        out.open.insert(out.open.end(), mk.open_stretches.begin(), mk.open_stretches.end());
        out.solved_nodes.insert(out.solved_nodes.end(), mp.components[i].nodes.begin(), mp.components[i].nodes.end());
    }
    std::sort(out.solved_nodes.begin(), out.solved_nodes.end());
    out.solved_nodes.erase(std::unique(out.solved_nodes.begin(), out.solved_nodes.end()), out.solved_nodes.end());
    for (auto* v : {&out.gore, &out.open}) {
        std::sort(v->begin(), v->end());
        v->erase(std::unique(v->begin(), v->end()), v->end());
    }
    return out;
}

std::string lane_surface_over_limit(const LaneProfileSolver& solver, const ComponentProfile& cp, const ComponentMarkings& mk,
                                    const std::vector<std::int64_t>& closed, const LaneSurfaceLimits& L) {
    const auto size_over = [](std::size_t n, std::int64_t limit) { return n > static_cast<std::size_t>(std::max<std::int64_t>(limit, 0)); };
    const auto parts_over = [&](const std::vector<ProfilePart>& parts, std::size_t extra) -> const char* {
        if (size_over(parts.size() + extra, L.max_parts)) return "part count";
        for (const auto& p : parts) {
            if (size_over(p.f.knots.size(), L.max_knots)) return "knot count";
            for (const auto& k : p.f.knots) if (std::llround(std::abs(k.v_m) * 1000.0) > L.max_value_mm) return "knot value";
        }
        return nullptr;
    };
    if (size_over(1, L.max_record_components)) return "record component count";
    for (const auto& p : cp.ways) {
        const auto open = solver.served_open(p.way_id, closed);
        if (size_over(open.size(), L.max_open)) return "open count";
        std::size_t nodes[2] = {0, 0};   // an entry may merge the intervals of one side: their nodes together bound any merged interval
        for (const auto& o : open) nodes[o.left ? 1 : 0] += o.nodes.size();
        if (size_over(nodes[0], L.max_open_nodes) || size_over(nodes[1], L.max_open_nodes)) return "open nodes";
        if (const char* e = parts_over(p.offset, 2 + open.size())) return e;
        for (const auto& band : p.width) if (const char* e = parts_over(band, 2)) return e;
        std::size_t boundaries = 0;
        for (const auto& b : mk.boundaries) {
            if (b.way_id != p.way_id) continue;
            ++boundaries;
            if (size_over(b.runs.size(), L.max_runs)) return "run count";
        }
        if (size_over(boundaries, L.max_boundaries)) return "boundary count";
    }
    for (const auto& g : mk.gores) {
        if (size_over(g.polygon.size(), L.max_gore_points)) return "gore polygon";
        if (std::llround(g.widest_m * 1000.0) > L.max_length_mm) return "gore width";
    }
    return {};
}

Result<ServedLaneSurfaces> solve_lane_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneSurfaceRules& rules,
                                               std::span<const TileKey> absent_graph_tiles) {
    const auto& lg = rules.lane_graph_rules();
    const auto& sr = rules.surface_rules();
    const auto& pr = rules.profile_rules();
    std::optional<StageTimer> st;   // stage timers (stage_timer.h): off unless a sink is installed
    st.emplace("derive.build_tile.lane_solve.plan");
    auto plan = plan_road_surfaces(builder, road_rules, lg, sr, absent_graph_tiles);
    if (cancel_requested()) return cancelled_error();   // item K: a cancelled plan/solve is partial; nothing below reads it
    LaneProfileSolver solver(builder, road_rules, lg, sr, pr, plan);
    st.emplace("derive.build_tile.lane_solve.components");
    const MergedProfiles mp = solve_components(solver, plan, sr, pr);
    if (cancel_requested()) return cancelled_error();
    st.emplace("derive.build_tile.lane_solve.serve");
    ServedLaneSurfaces out;
    // ROADS rule c (2026-11-25): the solved landing's secondary point at d_last' projects onto the primary chain at primary_need_m; the
    // primary's facing side must be open up to there (g2 on both sides). The secondary side, d_last', the shape and c(0) stay as solved:
    // only the primary's open length grows, rounded up to the station step and clipped at the primary chain's end. The solver reads the
    // plan by reference, so the markings and the serving below see the rebuilt open intervals; the placement above never read them.
    {
        const std::int64_t step = rules.surface_limits().station_step_mm;
        std::map<std::pair<std::int64_t, std::int64_t>, double> need;   // (node, secondary way) -> primary station
        for (std::size_t i = 0; i < mp.components.size(); ++i) {
            if (mp.profiles[i].fallback != ProfileFallback::None) continue;
            for (const auto& nt : mp.profiles[i].notes) {
                if (nt.primary_need_m < 0) continue;
                auto& v = need[{nt.node_id, nt.secondary_way}];
                v = std::max(v, nt.primary_need_m);
            }
        }
        for (const auto& si : plan.intervals) {
            const auto it = need.find({si.node_id, si.secondary.way_id});
            if (it == need.end()) continue;
            std::int64_t r = lane_station_round_mm(it->second, step);
            if (static_cast<double>(r) / 1000.0 < it->second) r += step;   // rounded up
            const double want = static_cast<double>(r) / 1000.0;
            if (!(want > si.primary_open_m)) continue;
            ServedLaneSurfaces::OpenExtension e;
            e.node_id = si.node_id; e.secondary_way = si.secondary.way_id;
            e.old_m = si.primary_open_m; e.need_m = it->second;
            // ROADS R6 item 8 (2026-11-27): at an at-grade chain stop with a carry leg (SharedInterval::primary_carry) the open
            // length may run past the chain's end onto the continuation, up to the carry leg's end; elsewhere the chain's end clips it
            const double limit = si.primary_carry.empty() ? si.primary_chain_m : si.primary_carry.back().to_m;
            e.clipped = want > limit;
            e.new_m = std::max(si.primary_open_m, std::min(want, limit));
            out.open_extensions.push_back(e);
        }
        apply_open_extensions(plan, out.open_extensions);
    }
    // one piece per (solved component, way): merged per way below
    struct Piece {
        std::int64_t way_id = 0, component = 0;
        std::size_t index = 0;                       // into mp.components
        const WayProfile* profile = nullptr;
        std::vector<std::int64_t> closed;            // the component's junction nodes
        std::vector<BoundaryMarkings> boundaries;
    };
    std::vector<Piece> pieces;
    // ROADS C2 ruling (2026-11-26): the gore stretch list is a property of the way - built once from each landing's owning
    // component, read by every component that contains the way
    // ROADS R6 bake ruling (2026-11-27): a solved component whose section-9 data exceeds a format limit (lane_surface_over_limit) is
    // served as a fallback (OverLimit), never a tile error. The check reads the component's own whole-way data, so every tile that
    // serves the component decides alike. A way in two solved components sums both components' parts and runs per function. The
    // shared gore / open lists leave such components out (as any fallback), which can change other components' markings, so the
    // check repeats until no further component is added (the set only grows: at most one pass per component).
    const auto& L = rules.surface_limits();
    const std::size_t nc = mp.components.size();
    std::vector<char> over(nc, 0);
    std::vector<std::vector<std::int64_t>> closed_of(nc);
    std::vector<ComponentMarkings> marks(nc);
    for (std::size_t i = 0; i < nc; ++i) if (mp.profiles[i].fallback == ProfileFallback::None) closed_of[i] = solver.junction_nodes(mp.profiles[i]);
    for (std::size_t pass = 0; pass <= nc; ++pass) {
        const WayEdgeStretches shared_edges = rules.share_way_edges ? way_edge_stretches(solver, mp, rules.marking_table(), over) : WayEdgeStretches{};
        bool added = false;
        for (std::size_t i = 0; i < nc; ++i) {
            if (mp.profiles[i].fallback != ProfileFallback::None || over[i]) continue;
            if (cancel_requested()) return cancelled_error();
            marks[i] = solver.markings(mp.components[i], mp.profiles[i], rules.marking_table(), rules.share_way_edges ? &shared_edges : nullptr);
            if (!lane_surface_over_limit(solver, mp.profiles[i], marks[i], closed_of[i], L).empty()) { over[i] = 1; added = true; }
        }
        // a way in two solved components: both components' parts per function and runs per boundary together
        std::map<std::int64_t, std::vector<std::size_t>> owners;
        for (std::size_t i = 0; i < nc; ++i)
            if (mp.profiles[i].fallback == ProfileFallback::None && !over[i])
                for (const auto& p : mp.profiles[i].ways) owners[p.way_id].push_back(i);
        for (const auto& [way_id, idx] : owners) {
            if (idx.size() != 2) continue;
            const auto profile_of = [&](std::size_t i) -> const WayProfile* {
                for (const auto& p : mp.profiles[i].ways) if (p.way_id == way_id) return &p;
                return nullptr;
            };
            const WayProfile* a = profile_of(idx[0]); const WayProfile* b = profile_of(idx[1]);
            if (!a || !b || a->width.size() != b->width.size()) continue;   // the frame check below reports it
            std::vector<std::int64_t> closed = closed_of[idx[0]];
            closed.insert(closed.end(), closed_of[idx[1]].begin(), closed_of[idx[1]].end());
            std::sort(closed.begin(), closed.end()); closed.erase(std::unique(closed.begin(), closed.end()), closed.end());
            const std::size_t open = solver.served_open(way_id, closed).size();
            bool o = a->offset.size() + b->offset.size() + 2 + open > static_cast<std::size_t>(std::max<std::int64_t>(L.max_parts, 0));
            for (std::size_t band = 0; band < a->width.size() && !o; ++band)
                o = a->width[band].size() + b->width[band].size() + 2 > static_cast<std::size_t>(std::max<std::int64_t>(L.max_parts, 0));
            std::map<std::uint16_t, std::size_t> runs;
            for (const std::size_t i : idx) for (const auto& bm : marks[i].boundaries) if (bm.way_id == way_id) runs[bm.boundary] += bm.runs.size();
            for (const auto& [bd, n] : runs) o = o || n > static_cast<std::size_t>(std::max<std::int64_t>(L.max_runs, 0));
            o = o || 2 > L.max_record_components;
            if (o) { over[idx[0]] = over[idx[1]] = 1; added = true; }
        }
        if (!added) break;
    }
    for (std::size_t i = 0; i < mp.components.size(); ++i) {
        const auto& c = mp.components[i];
        const auto& cp = mp.profiles[i];
        out.components.push_back({c.id, over[i] ? ProfileFallback::OverLimit : cp.fallback});
        for (const auto w : c.ways) out.way_component.push_back({w, c.id});
        if (cp.fallback != ProfileFallback::None || over[i]) continue;
        const std::vector<std::int64_t>& closed = closed_of[i];
        ComponentMarkings& mk = marks[i];
        for (const auto& p : cp.ways) {
            Piece piece; piece.way_id = p.way_id; piece.component = c.id; piece.index = i; piece.profile = &p; piece.closed = closed;
            for (auto& b : mk.boundaries) if (b.way_id == p.way_id) piece.boundaries.push_back(std::move(b));
            pieces.push_back(std::move(piece));
        }
        for (auto& g : mk.gores) out.gores.push_back(std::move(g));
    }
    std::sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) { return a.way_id != b.way_id ? a.way_id < b.way_id : a.component < b.component; });
    const auto& graph = builder.graph();
    // the way's end nodes and whether each is a linked node of one of its solved components
    const auto mark_free_ends = [&](ServedLaneWay& sw, std::initializer_list<const std::vector<std::int64_t>*> node_sets) {
        const auto gw = std::lower_bound(graph.ways.begin(), graph.ways.end(), sw.way_id, [](const RoadGraphWay& w, std::int64_t id) { return w.osm_id < id; });
        if (gw == graph.ways.end() || gw->osm_id != sw.way_id || gw->node_ids.empty()) return false;
        const auto linked = [&](std::int64_t node) {
            for (const auto* ns : node_sets) if (std::binary_search(ns->begin(), ns->end(), node)) return true;
            return false;
        };
        sw.start_node = gw->node_ids.front(); sw.end_node = gw->node_ids.back();
        // coverage edge: an end at a node outside coverage keeps no join ramp either (encoding 10's ramp there reads whatever a
        // covered neighbour's copy shows at the node, so it is not the same from every tile)
        const auto outside = [&](std::int64_t node) {
            return std::binary_search(plan.outside_coverage_nodes.begin(), plan.outside_coverage_nodes.end(), node);
        };
        sw.start_free = !linked(sw.start_node) && !outside(sw.start_node); sw.end_free = !linked(sw.end_node) && !outside(sw.end_node);
        return true;
    };
    for (std::size_t lo = 0; lo < pieces.size();) {
        std::size_t hi = lo + 1;
        while (hi < pieces.size() && pieces[hi].way_id == pieces[lo].way_id) ++hi;
        const std::int64_t way_id = pieces[lo].way_id;
        if (hi - lo > 2) return bad("way " + std::to_string(way_id) + " in more than two solved components");
        ServedLaneWay sw; sw.way_id = way_id;
        if (hi - lo == 1) {
            auto& p = pieces[lo];
            sw.components = {p.component}; sw.profile = *p.profile;
            sw.open = solver.served_open(way_id, p.closed);
            sw.closed = p.closed; sw.edge_band_m = solver.edge_band_m(way_id);
            sw.boundaries = std::move(p.boundaries);
            if (!mark_free_ends(sw, {&mp.components[p.index].nodes})) return bad("way " + std::to_string(way_id) + " not in the graph");
            out.ways.push_back(std::move(sw)); lo = hi; continue;
        }
        // two components: order them in way direction by the first node of the way that lies in each (a node lies in exactly one)
        const auto gwi = std::lower_bound(graph.ways.begin(), graph.ways.end(), way_id, [](const RoadGraphWay& w, std::int64_t id) { return w.osm_id < id; });
        if (gwi == graph.ways.end() || gwi->osm_id != way_id) return bad("way " + std::to_string(way_id) + " not in the graph");
        const RoadGraphWay* gw = &*gwi;
        const auto first_at = [&](const Piece& p) {
            const auto& nodes = mp.components[p.index].nodes;
            for (std::size_t k = 0; k < gw->node_ids.size(); ++k)
                if (std::binary_search(nodes.begin(), nodes.end(), gw->node_ids[k])) return k;
            return gw->node_ids.size();
        };
        Piece* a = &pieces[lo]; Piece* b = &pieces[lo + 1];
        if (first_at(*b) < first_at(*a)) std::swap(a, b);
        if (a->profile->width.size() != b->profile->width.size() || !(a->profile->free == b->profile->free) ||
            a->profile->length_m != b->profile->length_m) return bad("way " + std::to_string(way_id) + ": two components disagree on its frame");
        sw.components = {a->component, b->component};
        sw.profile = *a->profile;
        for (const auto& part : b->profile->offset) sw.profile.offset.push_back(part);
        for (std::size_t band = 0; band < sw.profile.width.size(); ++band)
            for (const auto& part : b->profile->width[band]) sw.profile.width[band].push_back(part);
        sw.profile.scale_end = b->profile->scale_end;   // rule 4 scales each end's own parts: the start's from a, the end's from b
        // open intervals: the way's served intervals with either component's junction nodes closed
        std::vector<std::int64_t> closed = a->closed;
        closed.insert(closed.end(), b->closed.begin(), b->closed.end());
        std::sort(closed.begin(), closed.end()); closed.erase(std::unique(closed.begin(), closed.end()), closed.end());
        sw.open = solver.served_open(way_id, closed);
        sw.closed = closed; sw.edge_band_m = solver.edge_band_m(way_id);
        // the marking split: the middle of the anchor gap
        const auto sp = std::lower_bound(plan.ways.begin(), plan.ways.end(), way_id, [](const SurfaceWay& w, std::int64_t id) { return w.way_id < id; });
        if (sp == plan.ways.end() || sp->way_id != way_id || !(sp->length_m > 0.0)) return bad("way " + std::to_string(way_id) + " not planned");
        const double scale = sw.profile.length_m / sp->length_m;
        const double gap0 = sp->start.claim_m, gap1 = sp->length_m - sp->end.claim_m;
        const std::int64_t len_mm = std::llround(sw.profile.length_m * 1000.0);
        const auto mm = [&](double poly_m) { return std::clamp<std::int64_t>(std::llround(poly_m * scale * 1000.0), 0, len_mm); };
        sw.split_mm = mm(gap0 + 0.5 * (gap1 - gap0));
        const std::int64_t g0 = mm(std::min(gap0, gap1)), g1 = mm(std::max(gap0, gap1));
        SplitDisagreement dis; dis.way_id = way_id; dis.gap_from_mm = g0; dis.gap_to_mm = g1;
        std::size_t ia = 0, ib = 0;
        while (ia < a->boundaries.size() || ib < b->boundaries.size()) {
            if (ia == a->boundaries.size() || ib == b->boundaries.size() || a->boundaries[ia].boundary != b->boundaries[ib].boundary)
                return bad("way " + std::to_string(way_id) + ": its two components mark different boundaries");
            const auto& ra = a->boundaries[ia].runs; const auto& rb = b->boundaries[ib].runs;
            BoundaryMarkings bm; bm.way_id = way_id; bm.boundary = a->boundaries[ia].boundary;
            ++ia; ++ib;
            const auto add = [&](const MarkingRun& run, std::int64_t from, std::int64_t to) {
                if (to <= from) return;
                // one run across the split where both sides agree: no restart
                if (!bm.runs.empty() && bm.runs.back().kind == run.kind && bm.runs.back().to_mm == from) { bm.runs.back().to_mm = to; return; }
                MarkingRun r = run; r.from_mm = from; r.to_mm = to; bm.runs.push_back(r);
            };
            for (const auto& r : ra) add(r, std::max<std::int64_t>(r.from_mm, 0), std::min(r.to_mm, sw.split_mm));
            for (const auto& r : rb) add(r, std::max(r.from_mm, sw.split_mm), r.to_mm);
            // disagreement inside the anchor gap
            std::int64_t differ = 0;
            for (const auto& x : ra) for (const auto& y : rb) {
                if (x.kind == y.kind) continue;
                const std::int64_t f = std::max({x.from_mm, y.from_mm, g0}), t = std::min({x.to_mm, y.to_mm, g1});
                if (t > f) differ += t - f;
            }
            if (differ > 0) {
                ++dis.boundaries; dis.length_mm += differ;
                SplitBoundaryDetail d; d.boundary = bm.boundary; d.length_mm = differ;
                const auto kinds_in_gap = [&](const std::vector<MarkingRun>& runs, std::vector<MarkingKind>& out_kinds) {
                    for (const auto& r : runs)
                        if (std::min(r.to_mm, g1) > std::max(r.from_mm, g0) && (out_kinds.empty() || out_kinds.back() != r.kind))
                            out_kinds.push_back(r.kind);
                };
                kinds_in_gap(ra, d.start_kinds); kinds_in_gap(rb, d.end_kinds);
                const auto way_kinds = [](const std::vector<MarkingRun>& runs) {
                    std::vector<MarkingKind> k;
                    for (const auto& r : runs) if (r.to_mm > r.from_mm && (k.empty() || k.back() != r.kind)) k.push_back(r.kind);
                    return k;
                };
                const auto ka = way_kinds(ra), kb = way_kinds(rb);
                const auto drop_end_none = [](const std::vector<MarkingKind>& longer, const std::vector<MarkingKind>& shorter) {
                    if (longer.size() != shorter.size() + 1) return false;
                    if (longer.front() == MarkingKind::None && std::equal(longer.begin() + 1, longer.end(), shorter.begin())) return true;
                    return longer.back() == MarkingKind::None && std::equal(longer.begin(), longer.end() - 1, shorter.begin());
                };
                d.whole_way_shifted = ka == kb || (!ka.empty() && drop_end_none(ka, kb)) || (!kb.empty() && drop_end_none(kb, ka));
                dis.detail.push_back(std::move(d));
            }
            sw.boundaries.push_back(std::move(bm));
        }
        if (dis.length_mm > 0) out.split_disagreements.push_back(dis);
        if (!mark_free_ends(sw, {&mp.components[a->index].nodes, &mp.components[b->index].nodes}))
            return bad("way " + std::to_string(way_id) + " not in the graph");
        ++out.two_component_ways;
        out.ways.push_back(std::move(sw));
        lo = hi;
    }
    std::sort(out.way_component.begin(), out.way_component.end());
    std::sort(out.ways.begin(), out.ways.end(), [](const ServedLaneWay& a, const ServedLaneWay& b) { return a.way_id < b.way_id; });
    std::sort(out.gores.begin(), out.gores.end(), [](const GoreArea& a, const GoreArea& b) {
        return a.node_id != b.node_id ? a.node_id < b.node_id : a.secondary_way < b.secondary_way; });
    for (auto& w : out.ways)
        std::sort(w.boundaries.begin(), w.boundaries.end(), [](const BoundaryMarkings& a, const BoundaryMarkings& b) { return a.boundary < b.boundary; });
    return out;
}

KeptJoinRamps keep_join_ramps(LaneSurfaceRecord& record, const RoadCrossSection& ramped, bool at_start, bool at_end, std::int64_t start_node,
                              std::int64_t end_node, double length_m, const LaneSurfaceLimits& L, const RoadCrossSection* served,
                              const SurfacePlanRules* surface, double max_shift_per_m) {
    KeptJoinRamps k;
    if (!at_start && !at_end) return k;
    const std::int64_t len_mm = std::llround(length_m * 1000.0 / static_cast<double>(L.station_step_mm)) * L.station_step_mm;
    const auto part = [](std::int64_t node, std::int64_t s0, std::int64_t v0, std::int64_t s1, std::int64_t v1) {
        LanePartRecord p; p.kind = KnotKind::Step; p.rule = ProfileRule::Relax; p.node_id = node;
        p.knots = {{s0, v0, 0}, {s1, v1, 0}};
        return p;
    };
    // start: d (1 - S(s / a)) = the step from (0, d) to (a, 0); end: d (1 - S((L - s) / a)) = the step from (L - a, 0) to (L, d)
    const auto add = [&](std::vector<LanePartRecord>& parts, bool start, std::int64_t d, std::int64_t a) {
        if (d == 0 || a <= 0) return false;
        parts.push_back(start ? part(start_node, 0, d, a, 0) : part(end_node, len_mm - a, 0, len_mm, d));
        return true;
    };
    const auto& off = ramped.offset;
    if (off.mode == OffsetMode::Ramps) {
        if (at_start && add(record.offset, true, off.start_mm, off.start_length_mm)) ++k.offset_ramps;
        if (at_end && add(record.offset, false, off.end_mm, off.end_length_mm)) ++k.offset_ramps;
    } else if (off.mode == OffsetMode::Hold || off.mode == OffsetMode::Transition) {
        ++k.untranslated_offsets;
        std::vector<std::pair<std::int64_t, std::int64_t>> cover;
        for (const auto& o : record.open) {
            const std::int64_t f = std::max<std::int64_t>(o.from_mm, 0), t = std::min(o.to_mm, len_mm);
            if (t > f) cover.push_back({f, t});
        }
        std::sort(cover.begin(), cover.end());
        std::vector<std::pair<std::int64_t, std::int64_t>> pieces;   // the open intervals inside the entry, merged and disjoint
        for (const auto& [f, t] : cover) {
            if (!pieces.empty() && f <= pieces.back().second) pieces.back().second = std::max(pieces.back().second, t);
            else pieces.push_back({f, t});
        }
        std::int64_t covered = 0;
        for (const auto& [f, t] : pieces) covered += t - f;
        const std::int64_t node = at_start ? start_node : end_node;
        // ROADS ruling 2026-11-25 (1, C): a piece keeps the shift only where the solver's offset is identically zero there, read from
        // the record's own integers: every part whose knots reach into [f, t] - or whose held end value does (a part holds its first /
        // last value beyond its knots) - must have every knot value and slope 0. The record's offset holds only the solver's parts here.
        const std::vector<LanePartRecord> solver_offset = record.offset;
        const auto solver_zero = [&](std::int64_t f, std::int64_t t) {
            for (const auto& q : solver_offset) {
                if (q.knots.empty()) continue;
                const auto& a = q.knots.front(); const auto& b = q.knots.back();
                const bool reaches = (a.s_mm <= t && b.s_mm >= f) || (a.s_mm > f && a.v_mm != 0) || (b.s_mm < t && b.v_mm != 0);
                if (!reaches) continue;
                for (const auto& kn : q.knots) if (kn.v_mm != 0 || kn.d_nm_per_m != 0) return false;
            }
            return true;
        };
        const auto decide = [&](std::int64_t f, std::int64_t t) {
            const bool keep = solver_zero(f, t);
            k.pieces.push_back({f, t, keep});
            if (!keep) ++k.solver_owned_pieces;
            return keep;
        };
        if (covered == 0 || len_mm <= 0) ++k.dropped_offsets;
        else if (covered >= len_mm) {
            ++k.kept_offsets;
            if (decide(0, len_mm)) {
                // Hold: start_mm over the whole entry; Transition: start_mm + (end_mm - start_mm) S(s / L) - one step part over the entry
                const std::int64_t v1 = off.mode == OffsetMode::Hold ? off.start_mm : off.end_mm;
                record.offset.push_back(part(node, 0, off.start_mm, len_mm, v1));
            }
        } else {
            // ROADS ruling 2026-11-25 (B1): the kept part is clipped to the open intervals - the solver governs where solved, encoding
            // 10's shift where open, no re-fit. One part per open piece [f, t], its value at every point the encoding-10 shift. A part
            // holds its end values beyond its knots, so a piece ending inside the entry returns to 0 over one station step beyond the
            // clip point, on the solved side (the step in served centre the census reports); the solver's parts are not touched.
            const std::int64_t st = L.station_step_mm;
            const double dv = static_cast<double>(off.end_mm - off.start_mm), lm = static_cast<double>(len_mm);
            const auto qv = [&](double mm) { return std::llround(mm / static_cast<double>(L.value_step_mm)) * L.value_step_mm; };
            // ROADS ruling 2026-11-29 (CLIP, option A): the encoding-10 shift at station s of a piece, and the solver's offset there
            const auto piece_at = [&](std::int64_t s) {
                return off.mode == OffsetMode::Hold ? off.start_mm : qv(static_cast<double>(off.start_mm) + dv * road_smooth_step(static_cast<double>(s) / lm));
            };
            const auto solved_at = [&](std::int64_t s) {
                double v = 0;
                for (const auto& q : solver_offset) v += lane_part_value(q, static_cast<double>(s) / 1000.0) * 1000.0;
                return v;
            };
            for (std::size_t pi = 0; pi < pieces.size(); ++pi) {
                const auto [f, t] = pieces[pi];
                if (!decide(f, t)) continue;
                // a kept piece touching the free end's node whose step to the solved side at its clip point passes the gate keeps the
                // shift at the node and blends it to the solver value over the relax length, from the node; no piece part, no clip step
                if (max_shift_per_m > 0.0 && surface && (at_start ? f == 0 && t < len_mm : t == len_mm && f > 0)) {
                    const std::int64_t c = at_start ? t : f, out = at_start ? t + st : f - st, at_node = at_start ? 0 : len_mm;
                    const double step = std::abs(static_cast<double>(piece_at(c)) - solved_at(out));
                    if (step > static_cast<double>(L.value_step_mm + kClipStepSlackMm)) {
                        const std::int64_t d = piece_at(at_node) - static_cast<std::int64_t>(std::llround(solved_at(at_node)));
                        const std::int64_t room = at_start ? (pi + 1 < pieces.size() ? pieces[pi + 1].first : len_mm)
                                                           : len_mm - (pi > 0 ? pieces[pi - 1].second : 0);
                        std::int64_t a = std::clamp<std::int64_t>(static_cast<std::int64_t>(surface->relax_m_per_m) * std::abs(d),
                                                                  static_cast<std::int64_t>(surface->relax_min_m) * 1000,
                                                                  static_cast<std::int64_t>(surface->relax_max_m) * 1000);
                        a = std::min((a + st - 1) / st * st, room / st * st);
                        const double slope = a > 0 ? 2.0 * static_cast<double>(std::abs(d)) / static_cast<double>(a) : 0.0;
                        auto& hp = k.pieces.back();
                        if (d != 0 && a > 0 && slope <= max_shift_per_m) {
                            add(record.offset, at_start, d, a);
                            hp.blend_mm = a; hp.blend_d_mm = d; hp.blend_slope = slope;
                            continue;
                        }
                        hp.blend_refused = true;
                    }
                }
                LanePartRecord p; p.rule = ProfileRule::Relax; p.node_id = node;
                if (off.mode == OffsetMode::Hold) {
                    p.kind = KnotKind::Step;
                    if (f > 0) p.knots.push_back({f - st, 0, 0});
                    p.knots.push_back({f, off.start_mm, 0});
                    p.knots.push_back({t, off.start_mm, 0});
                    if (t < len_mm) p.knots.push_back({t + st, 0, 0});
                } else {
                    // the transition start + dv S(s / L) is quadratic on [0, L/2] and [L/2, L]: Hermite knots at the clip points and
                    // at L/2 reproduce it (value and slope of the transition at each knot)
                    p.kind = KnotKind::Hermite;
                    const auto knot = [&](std::int64_t s) {
                        const double u = static_cast<double>(s) / lm;
                        const double slope = dv * (u <= 0.5 ? 4.0 * u : 4.0 * (1.0 - u)) / lm;   // mm per mm
                        const std::int64_t d = std::llround(slope * 1e9 / static_cast<double>(L.slope_step_nm_per_m)) * L.slope_step_nm_per_m;
                        return LaneKnotMm{s, qv(static_cast<double>(off.start_mm) + dv * road_smooth_step(u)), d};
                    };
                    if (f > 0) p.knots.push_back({f - st, 0, 0});
                    p.knots.push_back(knot(f));
                    const std::int64_t mid = (len_mm / 2 / st) * st;
                    if (mid > f && mid < t) p.knots.push_back(knot(mid));
                    p.knots.push_back(knot(t));
                    if (t < len_mm) p.knots.push_back({t + st, 0, 0});
                }
                record.offset.push_back(std::move(p));
            }
            ++k.clipped_offsets;
        }
    }
    if (ramped.bands.size() != record.width.size()) { ++k.band_mismatches; return k; }
    const bool same_bands = served && served->bands.size() == ramped.bands.size();
    for (std::size_t i = 0; i < ramped.bands.size(); ++i) {
        const auto& b = ramped.bands[i];
        const std::int64_t base = same_bands ? served->bands[i].width_mm : b.width_mm;
        for (const bool start : {true, false}) {
            if (!(start ? at_start : at_end)) continue;
            const auto& r = start ? b.start : b.end;
            const std::int64_t e = r.length_mm > 0 ? r.from_width_mm : b.width_mm;   // encoding 10's width at this end
            const std::int64_t d = e - base;
            std::int64_t a = r.length_mm;
            const bool aux = base != b.width_mm;   // no aux lane: d and a are encoding 10's own ramp, bit for bit
            if (aux && d != 0) {
                if (a <= 0 && surface) {
                    const std::int64_t st = L.station_step_mm;
                    a = std::clamp<std::int64_t>(static_cast<std::int64_t>(surface->relax_m_per_m) * std::abs(d),
                                                 static_cast<std::int64_t>(surface->relax_min_m) * 1000,
                                                 static_cast<std::int64_t>(surface->relax_max_m) * 1000);
                    a = (a + st - 1) / st * st;
                }
                if (a > len_mm) { a = len_mm; ++k.aux_capped; }
            }
            if (add(record.width[i], start, d, a)) { ++k.width_ramps; if (aux) ++k.aux_ramps; }
        }
    }
    return k;
}

Result<LaneSurfaceRecord> lane_surface_record(const ServedLaneWay& way, double cut_m, double length_m, const LaneSurfaceLimits& L) {
    LaneSurfaceRecord r;
    r.components = way.components;
    r.offset = cut_parts(way.profile.offset, cut_m, length_m, L);
    for (const auto& band : way.profile.width) r.width.push_back(cut_parts(band, cut_m, length_m, L));
    const auto q = lane_station_round_mm;   // shared with served_boundaries (ROADS ruling 3)
    const std::int64_t len_mm = q(length_m, L.station_step_mm);
    // the facing bands ramp in over the edge band outside an open interval, so an interval up to one edge band beyond the entry
    // still shapes it: the window is [-edge, length + edge] (design 2.7, R5 D3)
    const std::int64_t edge_mm = q(way.edge_band_m, L.station_step_mm);
    r.edge_band_mm = way.open.empty() ? 0 : edge_mm;
    for (const auto& o : way.open) {
        const double a = std::max(o.from_m - cut_m, -way.edge_band_m), b = std::min(o.to_m - cut_m, length_m + way.edge_band_m);
        if (!(b > a)) continue;
        LaneOpenRecord rec; rec.left = o.left;
        rec.from_mm = std::clamp<std::int64_t>(q(a, L.station_step_mm), -r.edge_band_mm, len_mm + r.edge_band_mm);
        rec.to_mm = std::clamp<std::int64_t>(q(b, L.station_step_mm), -r.edge_band_mm, len_mm + r.edge_band_mm);
        if (rec.to_mm <= rec.from_mm) continue;
        rec.nodes = o.nodes;
        // merge with the previous interval of the same side when the mm rounding makes them touch or overlap
        if (!r.open.empty() && r.open.back().left == rec.left && r.open.back().to_mm >= rec.from_mm) {
            auto& prev = r.open.back();
            prev.to_mm = std::max(prev.to_mm, rec.to_mm);
            for (const auto n : rec.nodes) prev.nodes.push_back(n);
            std::sort(prev.nodes.begin(), prev.nodes.end());
            prev.nodes.erase(std::unique(prev.nodes.begin(), prev.nodes.end()), prev.nodes.end());
            continue;
        }
        r.open.push_back(std::move(rec));
    }
    std::sort(r.open.begin(), r.open.end(), [](const LaneOpenRecord& a, const LaneOpenRecord& b) {
        return a.left != b.left ? !a.left : a.from_mm < b.from_mm; });
    if (r.open.empty()) r.edge_band_mm = 0;   // no open interval reaches this entry's window: the facing bands stand throughout
    const std::int64_t c0 = q(cut_m, L.station_step_mm);
    for (const auto& bm : way.boundaries) {
        LaneBoundaryRecord rec; rec.boundary = bm.boundary;
        for (const auto& run : bm.runs) {
            const std::int64_t a = std::max<std::int64_t>(run.from_mm - c0, 0), b = std::min<std::int64_t>(run.to_mm - c0, len_mm);
            if (b <= a) continue;
            if (!rec.runs.empty() && rec.runs.back().kind == run.kind) { rec.runs.back().length_mm += b - a; continue; }
            rec.runs.push_back({b - a, run.kind});
        }
        if (rec.runs.empty()) continue;
        // re-tile: the whole-way runs end at round(way length), the entry at round(cut) + round(length); the gap or excess is at most
        // the rounding of the cut and the length, and lands on the last run
        std::int64_t sum = 0;
        for (const auto& x : rec.runs) sum += x.length_mm;
        rec.runs.back().length_mm += len_mm - sum;
        if (rec.runs.back().length_mm <= 0) return bad("runs of way " + std::to_string(way.way_id) + " do not reach its entry end");
        r.boundaries.push_back(std::move(rec));
    }
    return r;
}

Result<std::vector<InputTileRef>> lane_surface_dependencies(const RoadGraph& tile_graph, const RoadGraph& context, geo::UtmZone zone,
    const RoadRules& road_rules, const LaneSurfaceRules& rules, const TileKey* exclude) {
    const auto builder = RoadReferenceBuilder::make(context); if (!builder) return builder.error();
    const auto& sr = rules.surface_rules();
    const SurfacePlan plan = plan_road_surfaces(*builder, road_rules, rules.lane_graph_rules(), sr);
    const auto& g = builder->graph();
    const auto node_at = [&](std::int64_t id) -> const RoadGraphNode* {
        const auto it = std::lower_bound(g.nodes.begin(), g.nodes.end(), id, [](const RoadGraphNode& n, std::int64_t x) { return n.osm_id < x; });
        return it != g.nodes.end() && it->osm_id == id ? &*it : nullptr;
    };
    // the bounding box of every node of the tile's ways (whole ways: a long way's component sits at its far end)
    std::set<std::int64_t> tile_ways;
    bool any = false;
    std::int64_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    for (const auto& way : tile_graph.ways) {
        tile_ways.insert(way.osm_id);
        for (const auto id : way.node_ids) {
            const auto* n = node_at(id); if (!n) continue;
            if (!any) { x0 = x1 = n->position.x; y0 = y1 = n->position.y; any = true; continue; }
            x0 = std::min(x0, n->position.x); x1 = std::max(x1, n->position.x);
            y0 = std::min(y0, n->position.y); y1 = std::max(y1, n->position.y);
        }
    }
    if (!any) return std::vector<InputTileRef>{};
    const std::int64_t reach_mm = (2 * static_cast<std::int64_t>(sr.component_max_extent_m) + sr.shared_max_m) * 1000;
    const auto within = [&](std::int64_t id) {
        const auto* n = node_at(id); if (!n) return false;
        const std::int64_t dx = std::max<std::int64_t>({x0 - n->position.x, n->position.x - x1, 0});
        const std::int64_t dy = std::max<std::int64_t>({y0 - n->position.y, n->position.y - y1, 0});
        return dx <= reach_mm && dy <= reach_mm && static_cast<double>(dx) * dx + static_cast<double>(dy) * dy <= static_cast<double>(reach_mm) * reach_mm;
    };
    // the components of every way (an anchored way's two ends may lie in two components), by index into plan.components
    std::map<std::int64_t, std::vector<std::size_t>> of_way;
    for (std::size_t i = 0; i < plan.components.size(); ++i) for (const auto w : plan.components[i].ways) of_way[w].push_back(i);
    std::vector<char> taken(plan.components.size(), 0);
    std::vector<std::size_t> stack;
    for (const auto w : tile_ways) if (const auto it = of_way.find(w); it != of_way.end())
        for (const auto i : it->second) if (!taken[i]) { taken[i] = 1; stack.push_back(i); }
    while (!stack.empty()) {
        const auto i = stack.back(); stack.pop_back();
        for (const auto w : plan.components[i].ways) for (const auto j : of_way[w]) {
            if (taken[j]) continue;
            const auto& nodes = plan.components[j].nodes;
            if (!std::any_of(nodes.begin(), nodes.end(), within)) continue;
            taken[j] = 1; stack.push_back(j);
        }
    }
    // the ways to complete: those of the taken components and those their shared intervals walked
    std::set<std::int64_t> ways, linked;
    for (std::size_t i = 0; i < plan.components.size(); ++i) if (taken[i]) {
        ways.insert(plan.components[i].ways.begin(), plan.components[i].ways.end());
        linked.insert(plan.components[i].nodes.begin(), plan.components[i].nodes.end());
    }
    for (const auto& si : plan.intervals) if (linked.count(si.node_id)) {
        ways.insert(si.secondary_ways.begin(), si.secondary_ways.end());
        ways.insert(si.primary_ways.begin(), si.primary_ways.end());
    }
    if (ways.empty()) return std::vector<InputTileRef>{};
    RoadGraph sub;
    std::set<std::int64_t> nodes;
    for (const auto& way : g.ways) if (ways.count(way.osm_id)) nodes.insert(way.node_ids.begin(), way.node_ids.end());
    for (const auto id : nodes) if (const auto* n = node_at(id)) sub.nodes.push_back(*n);
    return road_context_dependencies(sub, zone, exclude);
}

} // namespace g2m
