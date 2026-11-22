// Street fidelity P3, layer 2 planning, phase R2 (road_surface_plan.h; design docs/street_fidelity/p3_lane_surface_design.md 2.3/2.5).
#include "g2m/layer/road_surface_plan.h"
#include "g2m/core/det_math.h"
#include "strict_json.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>

namespace g2m {
namespace {
using json = nlohmann::json;
using strict::Reader;

bool source_ok(Reader& rd, const json& e, const std::string& path) {
    std::string src;
    if (!rd.text(e, path, "source", src)) return false;
    if (src.rfind("[assumed]", 0) != 0 && src.rfind("[measured]", 0) != 0) return rd.fail(path + ".source must begin with [assumed] or [measured]");
    if (src.size() < 12) return rd.fail(path + ".source must give a reason");
    return true;
}
bool int_entry(Reader& rd, const json& block, const char* key, std::int64_t lo, std::int64_t hi, std::int32_t& out) {
    const std::string path = "surface." + std::string(key);
    const auto* e = rd.field(block, "surface", key); if (!e) return false;
    return rd.keys(*e, path, {"value", "source"}) && rd.integer(*e, path, "value", lo, hi, out) && source_ok(rd, *e, path);
}
bool real_entry(Reader& rd, const json& block, const char* key, double lo, double hi, double& out) {
    const std::string path = "surface." + std::string(key);
    const auto* e = rd.field(block, "surface", key); if (!e) return false;
    if (!rd.keys(*e, path, {"value", "source"})) return false;
    const auto* v = rd.field(*e, path, "value"); if (!v) return false;
    if (!v->is_number()) return rd.fail(path + ".value must be a number");
    out = v->get<double>();
    if (!(out >= lo && out <= hi)) return rd.fail(path + ".value out of range");
    return source_ok(rd, *e, path);
}
} // namespace

Result<SurfacePlanRules> load_surface_plan_rules(std::span<const std::byte> bytes) {
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "surface plan rules: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "surface plan rules: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "country", "note", "lane_graph", "surface"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.lane_graph_rules/1") return make_error(ErrorCode::Unsupported, "surface plan rules: format '" + format + "'");
    const auto* s = rd.field(j, "root", "surface"); if (!s) return fail();
    if (!rd.keys(*s, "surface", {"nose_gap_m", "nose_step_m", "shared_max_m", "relax_m_per_m", "relax_min_m", "relax_max_m",
            "component_max_ways", "component_max_extent_m"})) return fail();
    SurfacePlanRules r;
    if (!real_entry(rd, *s, "nose_gap_m", 0.1, 50.0, r.nose_gap_m) || !int_entry(rd, *s, "nose_step_m", 1, 100, r.nose_step_m) ||
        !int_entry(rd, *s, "shared_max_m", 1, 5000, r.shared_max_m) || !int_entry(rd, *s, "relax_m_per_m", 0, 1000, r.relax_m_per_m) ||
        !int_entry(rd, *s, "relax_min_m", 0, 5000, r.relax_min_m) || !int_entry(rd, *s, "relax_max_m", 0, 5000, r.relax_max_m) ||
        !int_entry(rd, *s, "component_max_ways", 1, 100000, r.component_max_ways) ||
        !int_entry(rd, *s, "component_max_extent_m", 1, 1000000, r.component_max_extent_m))
        return fail();
    if (r.relax_min_m > r.relax_max_m) { rd.fail("surface: relax_min_m <= relax_max_m required"); return fail(); }
    r.content_sha256 = Sha256::of(bytes);
    return r;
}
const SurfacePlanRules& builtin_surface_plan_rules_de() {
    static const SurfacePlanRules rules = [] {
        auto loaded = load_surface_plan_rules(builtin_lane_graph_rules_de_bytes());
        if (!loaded) {
            std::fprintf(stderr, "g2m: embedded data/road_rules/de_lane_graph.json surface block is invalid: %s\n", loaded.error().message.c_str());
            std::abort();
        }
        return std::move(*loaded);
    }();
    return rules;
}

namespace {
const RoadGraphWay* find_way(const RoadGraph& g, std::int64_t id) {
    const auto it = std::lower_bound(g.ways.begin(), g.ways.end(), id, [](const RoadGraphWay& w, std::int64_t v) { return w.osm_id < v; });
    return it != g.ways.end() && it->osm_id == id ? &*it : nullptr;
}
const RoadGraphNode* find_node(const RoadGraph& g, std::int64_t id) {
    const auto it = std::lower_bound(g.nodes.begin(), g.nodes.end(), id, [](const RoadGraphNode& n, std::int64_t v) { return n.osm_id < v; });
    return it != g.nodes.end() && it->osm_id == id ? &*it : nullptr;
}
std::string_view way_tag(const RoadGraphWay& w, std::string_view key) {
    for (const auto& [k, v] : w.tags) if (k == key) return v;
    return {};
}
ReferenceFitLimits served_fit_limits(const RoadRules& rules) {
    ReferenceFitLimits served;
    served.allow_curvature_exceptions = true;
    served.chord_half_width_factor = static_cast<double>(rules.reference.chord_half_width_percent) / 100.0;
    served.chord_margin_m = static_cast<double>(rules.reference.chord_margin_mm) / 1000.0;
    return served;
}
double mm(std::int64_t v) { return static_cast<double>(v) / 1000.0; }

// One 1 m sample of a chain walked away from a node: position, unit walk direction, the carriageway edges in the walk frame (t positive
// left of the walk direction), and the way it lies on.
struct Sample { double x = 0, y = 0, dx = 1, dy = 0, left = 0, right = 0; std::int64_t way = 0; };
struct Chain { std::vector<Sample> s; bool fit_failed = false; };

// The stretch of `way` that ends at `ref` on the node side.
std::optional<RoadStretch> stretch_at(const RoadReferenceBuilder& b, std::int64_t way, std::uint32_t ref, bool leaves) {
    const auto st = b.stretches(way);
    if (!st) return std::nullopt;
    for (const auto& x : *st) if (leaves ? x.start_ref == ref : x.end_ref == ref) return x;
    return std::nullopt;
}

// Appends the samples of one stretch, walked from its node end (leaves: along the refs). Returns false when nothing could be sampled.
bool sample_stretch(const RoadReferenceBuilder& b, const RoadRules& rr, std::int64_t way_id, RoadStretch st, bool leaves, double limit,
                    Chain& c) {
    const RoadGraph& g = b.graph();
    const auto* way = find_way(g, way_id);
    if (!way) return false;
    const auto base = resolve_cross_section_base(*way, rr);
    if (!base || !base->xs) return false;
    const CarriagewayEdges e = carriageway_edges(*base->xs, 0.0);
    const double wl = leaves ? e.left : -e.right, wr = leaves ? e.right : -e.left;
    // One sample per metre; a continuing stretch skips its first point (the previous stretch's last).
    if (const auto fit = b.fit_stretch(way_id, st, served_fit_limits(rr))) {
        const double L = fit->length_m;
        for (double d = c.s.empty() ? 0.0 : 1.0; d <= L && static_cast<double>(c.s.size()) <= limit; d += 1.0) {
            const auto p = fit->at(leaves ? d : L - d);
            if (!p) break;
            double sn, cs; det::sincos(p->heading, sn, cs);
            c.s.push_back({p->x, p->y, leaves ? cs : -cs, leaves ? sn : -sn, wl, wr, way_id});
        }
        return true;
    }
    // No served fit: the stretch's polyline.
    c.fit_failed = true;
    std::vector<std::pair<double, double>> pts;
    for (std::uint32_t k = st.start_ref; k <= st.end_ref && k < way->node_ids.size(); ++k) {
        const auto* n = find_node(g, way->node_ids[k]);
        if (!n) return !pts.empty();
        pts.push_back({mm(n->position.x), mm(n->position.y)});
    }
    if (!leaves) std::reverse(pts.begin(), pts.end());
    double carry = c.s.empty() ? 0.0 : 1.0;   // distance into the next segment of the next sample
    for (std::size_t i = 1; i < pts.size(); ++i) {
        const double sx = pts[i].first - pts[i - 1].first, sy = pts[i].second - pts[i - 1].second;
        const double len = std::sqrt(sx * sx + sy * sy);
        if (!(len > 0)) continue;
        double d = carry;
        for (; d <= len; d += 1.0) {
            if (static_cast<double>(c.s.size()) > limit) return true;
            c.s.push_back({pts[i - 1].first + sx * d / len, pts[i - 1].second + sy * d / len, sx / len, sy / len, wl, wr, way_id});
        }
        carry = d - len;
    }
    return true;
}

using GraphCache = std::map<std::int64_t, NodeLaneGraph>;
const NodeLaneGraph& graph_at(GraphCache& cache, const RoadReferenceBuilder& b, std::int64_t node, const RoadRules& rr,
                              const LaneGraphRules& lg) {
    auto it = cache.find(node);
    if (it == cache.end()) it = cache.emplace(node, match_node_lanes(b, node, rr, lg)).first;
    return it->second;
}
// A plain join: a degree-two node whose links are all Continue.
bool plain_join(const NodeLaneGraph& g) {
    if (g.ends.size() != 2 || g.links.empty()) return false;
    for (const auto& l : g.links) if (l.kind != LaneLinkKind::Continue) return false;
    return true;
}

// The chain from an arm, across plain joins, up to `limit` metres.
Chain walk_chain(const RoadReferenceBuilder& b, const RoadRules& rr, const LaneGraphRules& lg, GraphCache& cache, std::int64_t way,
                 std::uint32_t ref, bool leaves, double limit) {
    Chain c;
    for (int guard = 0; guard < 64; ++guard) {
        const auto st = stretch_at(b, way, ref, leaves);
        if (!st || !sample_stretch(b, rr, way, *st, leaves, limit, c)) break;
        if (static_cast<double>(c.s.size()) > limit) break;
        const auto j = b.join(way, *st, /*end=*/leaves);
        if (!j || !*j) break;
        const auto* w = find_way(b.graph(), way);
        const std::int64_t node = w->node_ids[leaves ? st->end_ref : st->start_ref];
        if (!plain_join(graph_at(cache, b, node, rr, lg))) break;
        way = (*j)->way_id; ref = (*j)->ref; leaves = (*j)->leaves_node;
    }
    return c;
}

void push_unique(std::vector<std::int64_t>& v, std::int64_t w) { if (v.empty() || v.back() != w) v.push_back(w); }

SharedInterval measure(const RoadReferenceBuilder& b, const NodeLaneGraph& g, const LaneGraphEnd& sec, const RoadRules& rr,
                       const LaneGraphRules& lg, const SurfacePlanRules& rules, GraphCache& cache) {
    SharedInterval r;
    r.node_id = g.node_id;
    r.secondary = sec;
    r.nose_m = rules.shared_max_m;
    const bool fork = g.in_arms.size() == 1;
    r.fork = fork;
    const auto& side = fork ? g.out_arms : g.in_arms;
    std::ptrdiff_t si = -1, pi = -1;
    for (std::size_t k = 0; k < side.size(); ++k) if (side[k].way_id == sec.way_id && side[k].ref == sec.ref) si = static_cast<std::ptrdiff_t>(k);
    // The partner: the nearest primary end on the secondary's side (ties: the left one).
    for (std::size_t k = 0; k < side.size(); ++k) {
        if (side[k].role != CarriagewayRole::Primary) continue;
        const auto d = std::abs(static_cast<std::ptrdiff_t>(k) - si);
        if (pi < 0 || d < std::abs(pi - si)) pi = static_cast<std::ptrdiff_t>(k);
    }
    if (si < 0 || pi < 0) { r.no_partner = true; return r; }
    r.primary = side[static_cast<std::size_t>(pi)];
    // Side order is left to right in travel; a fork walks with travel, a merge against it.
    r.secondary_left = fork ? si < pi : si > pi;
    const double max = static_cast<double>(rules.shared_max_m);
    const Chain cs = walk_chain(b, rr, lg, cache, sec.way_id, sec.ref, sec.leaves_node, max);
    const Chain cp = walk_chain(b, rr, lg, cache, r.primary.way_id, r.primary.ref, r.primary.leaves_node, max + 100.0);
    r.fit_failed = cs.fit_failed || cp.fit_failed;
    if (cs.s.empty() || cp.s.empty()) { r.no_partner = cs.s.empty() || cp.s.empty(); return r; }
    std::size_t at_p = 0;
    bool first = true;
    for (std::int32_t d = 0; d <= rules.shared_max_m; d += rules.nose_step_m) {
        if (static_cast<std::size_t>(d) >= cs.s.size()) break;
        const Sample& a = cs.s[static_cast<std::size_t>(d)];
        const double nx = -a.dy, ny = a.dx;
        const double et = r.secondary_left ? a.right : a.left;
        const double ex = a.x + nx * et, ey = a.y + ny * et;
        const std::size_t lim = std::min(cp.s.size(), static_cast<std::size_t>(d) + 101);
        std::size_t best = 0; double bd = -1;
        for (std::size_t k = 0; k < lim; ++k) {
            const double qx = ex - cp.s[k].x, qy = ey - cp.s[k].y, dd = qx * qx + qy * qy;
            if (bd < 0 || dd < bd) { bd = dd; best = k; }
        }
        const Sample& p = cp.s[best];
        const double t = (ex - p.x) * -p.dy + (ey - p.y) * p.dx;
        const double gap = r.secondary_left ? t - p.left : p.right - t;
        if (first || gap < r.min_gap_m) r.min_gap_m = gap;
        first = false;
        at_p = best;
        if (gap >= rules.nose_gap_m) { r.reached = true; r.nose_m = d; break; }
    }
    const std::size_t ns = std::min(cs.s.size() - 1, static_cast<std::size_t>(r.nose_m));
    for (std::size_t k = 0; k <= ns; ++k) push_unique(r.secondary_ways, cs.s[k].way);
    for (std::size_t k = 0; k <= at_p; ++k) push_unique(r.primary_ways, cp.s[k].way);
    return r;
}

// Lane geometry at a node for the relax offset: per (way, band, travel) the lane's left and right boundary in its travel frame (t
// positive left of the travel direction), relative to the node.
struct LaneEdge { std::int64_t way = 0; std::uint8_t band = 0; LaneDirection dir = LaneDirection::Forward; double left = 0, right = 0; };
std::vector<LaneEdge> lane_edges(const RoadReferenceBuilder& b, const RoadRules& rr, const NodeLaneGraph& g) {
    std::vector<LaneEdge> out;
    for (const auto& e : g.ends) {
        const auto* way = find_way(b.graph(), e.way_id);
        if (!way) continue;
        const auto base = resolve_cross_section_base(*way, rr);
        if (!base || !base->xs) continue;
        std::array<LaneQuery, 32> q{};
        for (const auto travel : {LaneDirection::Forward, LaneDirection::Backward}) {
            const std::size_t n = driving_lanes_at(*base->xs, 0.0, travel, q);
            for (std::size_t i = 0; i < n; ++i) {
                const double c = travel == LaneDirection::Forward ? q[i].centre_t : -q[i].centre_t;
                out.push_back({e.way_id, static_cast<std::uint8_t>(q[i].band), travel, c + q[i].width_m / 2, c - q[i].width_m / 2});
            }
        }
    }
    return out;
}
const LaneEdge* find_edge(const std::vector<LaneEdge>& v, const Lane& l) {
    for (const auto& e : v) if (e.way == l.way_id && e.band == l.band && e.dir == l.direction) return &e;
    return nullptr;
}

// Union-find over way ends (2 per way).
struct Dsu {
    std::vector<std::size_t> p;
    explicit Dsu(std::size_t n) : p(n) { for (std::size_t i = 0; i < n; ++i) p[i] = i; }
    std::size_t find(std::size_t x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }
    void unite(std::size_t a, std::size_t b) { a = find(a); b = find(b); if (a != b) p[std::max(a, b)] = std::min(a, b); }
};

struct WayGeom { std::vector<std::pair<double, double>> pts; double length = 0; bool truncated = false; };
WayGeom way_geom(const RoadGraph& g, const RoadGraphWay& w) {
    WayGeom r;
    for (const auto id : w.node_ids) {
        const auto* n = find_node(g, id);
        if (!n) { r.truncated = true; continue; }
        const std::pair<double, double> p{mm(n->position.x), mm(n->position.y)};
        if (!r.pts.empty()) {
            const double dx = p.first - r.pts.back().first, dy = p.second - r.pts.back().second;
            r.length += std::sqrt(dx * dx + dy * dy);
        }
        r.pts.push_back(p);
    }
    return r;
}
// Extends a bbox by the way's points from one end up to `claim` metres (the whole way when claim < 0).
void add_claimed(const WayGeom& w, bool from_start, double claim, SurfaceComponent& c, bool& any) {
    const auto add = [&](double x, double y) {
        if (!any) { c.min_x = c.max_x = x; c.min_y = c.max_y = y; any = true; return; }
        c.min_x = std::min(c.min_x, x); c.max_x = std::max(c.max_x, x); c.min_y = std::min(c.min_y, y); c.max_y = std::max(c.max_y, y);
    };
    const std::size_t n = w.pts.size();
    if (n == 0) return;
    double run = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const auto& p = w.pts[from_start ? k : n - 1 - k];
        if (k > 0) {
            const auto& q = w.pts[from_start ? k - 1 : n - k];
            const double dx = p.first - q.first, dy = p.second - q.second, len = std::sqrt(dx * dx + dy * dy);
            if (claim >= 0 && run + len > claim) {
                const double f = len > 0 ? (claim - run) / len : 0;
                add(q.first + dx * f, q.second + dy * f);
                return;
            }
            run += len;
        }
        add(p.first, p.second);
    }
}
} // namespace

SharedInterval measure_shared_interval(const RoadReferenceBuilder& builder, const NodeLaneGraph& graph, const LaneGraphEnd& secondary,
                                       const RoadRules& road_rules, const LaneGraphRules& lg_rules, const SurfacePlanRules& rules) {
    GraphCache cache;
    return measure(builder, graph, secondary, road_rules, lg_rules, rules, cache);
}

SurfacePlan plan_road_surfaces(const RoadReferenceBuilder& builder, const RoadRules& rr, const LaneGraphRules& lg,
                               const SurfacePlanRules& rules) {
    SurfacePlan plan;
    const RoadGraph& g = builder.graph();
    // Nodes shared by two or more ways.
    std::vector<std::pair<std::int64_t, std::int64_t>> nw;
    for (const auto& w : g.ways) for (const auto id : w.node_ids) nw.push_back({id, w.osm_id});
    std::sort(nw.begin(), nw.end());
    nw.erase(std::unique(nw.begin(), nw.end()), nw.end());
    std::vector<std::int64_t> shared;
    for (std::size_t i = 1; i < nw.size(); ++i)
        if (nw[i].first == nw[i - 1].first && (shared.empty() || shared.back() != nw[i].first)) shared.push_back(nw[i].first);
    GraphCache cache;
    for (const auto id : shared) graph_at(cache, builder, id, rr, lg);
    plan.nodes_matched = shared.size();

    // Way index: every way of the graph; claims per end.
    const std::size_t nways = g.ways.size();
    const auto way_index = [&](std::int64_t id) -> std::size_t {
        const auto it = std::lower_bound(g.ways.begin(), g.ways.end(), id, [](const RoadGraphWay& w, std::int64_t v) { return w.osm_id < v; });
        return static_cast<std::size_t>(it - g.ways.begin());
    };
    std::vector<SurfaceWay> sw(nways);
    std::vector<WayGeom> geom(nways);
    for (std::size_t i = 0; i < nways; ++i) {
        sw[i].way_id = g.ways[i].osm_id;
        geom[i] = way_geom(g, g.ways[i]);
        sw[i].length_m = geom[i].length;
        sw[i].truncated = geom[i].truncated;
    }
    const auto end_claim = [&](const LaneGraphEnd& e) -> SurfaceEndClaim* {
        const std::size_t wi = way_index(e.way_id);
        if (wi >= nways) return nullptr;
        if (e.ref == 0) return &sw[wi].start;
        if (e.ref + 1 == g.ways[wi].node_ids.size()) return &sw[wi].end;
        return nullptr;   // a way passing through the node: no end here
    };

    // Shared intervals and claims.
    std::vector<std::pair<std::int64_t, std::int64_t>> depends;   // secondary way -> primary way
    for (auto& [id, ng] : cache) {
        if (!std::binary_search(shared.begin(), shared.end(), id)) continue;
        if (ng.flags & kLgAtGrade) continue;
        // taper: a lane of the arm begins or ends at the node
        for (const auto& l : ng.links) {
            const Lane& lane = l.kind == LaneLinkKind::Begin ? l.to : l.kind == LaneLinkKind::End ? l.from : Lane{};
            if (lane.way_id == 0) continue;
            for (const auto& e : ng.ends) {
                if (e.way_id != lane.way_id) continue;
                SurfaceEndClaim* c = end_claim(e);
                const auto* w = find_way(g, e.way_id);
                const auto* cls = w ? rr.find_class(way_tag(*w, "highway")) : nullptr;
                if (c && cls) c->taper_m = std::max(c->taper_m, static_cast<double>(cls->taper.lane_add_m));
            }
        }
        for (const auto& l : ng.links) {
            if (l.kind == LaneLinkKind::Turn) continue;
            for (const auto& e : ng.ends)
                if (e.way_id == l.from.way_id || e.way_id == l.to.way_id) if (auto* c = end_claim(e)) c->linked = true;
        }
        // relax: Continue / Split / Join links between two non-secondary ends
        const auto edges = lane_edges(builder, rr, ng);
        const auto role_of = [&](std::int64_t way) {
            for (const auto& e : ng.ends) if (e.way_id == way) return e.role;
            return CarriagewayRole::None;
        };
        std::map<std::int64_t, double> offset;   // way -> largest boundary offset over its links here
        for (const auto& l : ng.links) {
            if (l.kind != LaneLinkKind::Continue && l.kind != LaneLinkKind::Split && l.kind != LaneLinkKind::Join) continue;
            if (role_of(l.from.way_id) == CarriagewayRole::Secondary || role_of(l.to.way_id) == CarriagewayRole::Secondary) continue;
            const auto* a = find_edge(edges, l.from);
            const auto* bb = find_edge(edges, l.to);
            if (!a || !bb) continue;
            const double o = std::max(std::abs(a->left - bb->left), std::abs(a->right - bb->right)) / 2.0;
            for (const auto w : {l.from.way_id, l.to.way_id}) offset[w] = std::max(offset[w], o);
        }
        for (const auto& [w, o] : offset)
            for (const auto& e : ng.ends) {
                if (e.way_id != w) continue;
                if (auto* c = end_claim(e)) {
                    c->relax_offset_m = std::max(c->relax_offset_m, o);
                    const double rl = std::clamp(o * rules.relax_m_per_m, static_cast<double>(rules.relax_min_m), static_cast<double>(rules.relax_max_m));
                    c->relax_m = std::max(c->relax_m, rl);
                }
            }
        // shared intervals
        for (const auto& e : ng.ends) {
            if (e.role != CarriagewayRole::Secondary) continue;
            SharedInterval si = measure(builder, ng, e, rr, lg, rules, cache);
            if (!si.no_partner) {
                depends.push_back({si.secondary.way_id, si.primary.way_id});
                // Claim the nose along each chain: the end's way first, the rest on the next ways' entering ends.
                for (const auto* chain : {&si.secondary_ways, &si.primary_ways}) {
                    double left = si.nose_m;
                    const LaneGraphEnd& first_end = chain == &si.secondary_ways ? si.secondary : si.primary;
                    for (std::size_t k = 0; k < chain->size() && left > 0; ++k) {
                        const std::size_t wi = way_index((*chain)[k]);
                        if (wi >= nways) break;
                        SurfaceEndClaim* c = nullptr;
                        if (k == 0) c = end_claim(first_end);
                        else {
                            // the entering end: the one at the previous way's far node
                            const std::size_t pw = way_index((*chain)[k - 1]);
                            const auto& prev = g.ways[pw].node_ids;
                            const auto& cur = g.ways[wi].node_ids;
                            c = (cur.front() == prev.front() || cur.front() == prev.back()) ? &sw[wi].start : &sw[wi].end;
                        }
                        if (c) c->nose_m = std::max(c->nose_m, left);
                        left -= sw[wi].length_m;
                    }
                }
            }
            plan.intervals.push_back(std::move(si));
        }
    }
    std::sort(plan.intervals.begin(), plan.intervals.end(), [](const SharedInterval& a, const SharedInterval& b) {
        if (a.node_id != b.node_id) return a.node_id < b.node_id;
        if (a.secondary.way_id != b.secondary.way_id) return a.secondary.way_id < b.secondary.way_id;
        return a.secondary.ref < b.secondary.ref;
    });
    for (auto& w : sw) {
        for (auto* c : {&w.start, &w.end}) c->claim_m = std::max(c->relax_m, c->nose_m) + c->taper_m;
        w.anchored = w.length_m > w.start.claim_m + w.end.claim_m;
        const auto zero = [](const SurfaceEndClaim& c) {
            const double relax = c.relax_offset_m < 0.0005 ? 0.0 : c.relax_m;
            return std::max(relax, c.nose_m) + c.taper_m;
        };
        w.anchored_zero_relax = w.length_m > zero(w.start) + zero(w.end);
    }

    // Components (design 2.4): every end at a node with a non-Turn link, plus both ends of every unanchored way.
    const auto build = [&](bool variant, std::vector<SurfaceComponent>& out, bool assign) {
        Dsu d(2 * nways);
        std::vector<char> in_comp(2 * nways, 0);
        std::map<std::size_t, std::vector<std::int64_t>> root_nodes;
        std::vector<std::pair<std::size_t, std::int64_t>> end_node;   // (end index, node)
        for (const auto& [id, ng] : cache) {
            if (ng.flags & kLgAtGrade) continue;
            std::vector<std::size_t> ends;
            for (const auto& l : ng.links) {
                if (l.kind == LaneLinkKind::Turn) continue;
                for (const auto& e : ng.ends) {
                    if (e.way_id != l.from.way_id && e.way_id != l.to.way_id) continue;
                    const std::size_t wi = way_index(e.way_id);
                    if (wi >= nways) continue;
                    if (e.ref == 0) ends.push_back(2 * wi);
                    else if (e.ref + 1 == g.ways[wi].node_ids.size()) ends.push_back(2 * wi + 1);
                    else { ends.push_back(2 * wi); ends.push_back(2 * wi + 1); d.unite(2 * wi, 2 * wi + 1); }   // passes through
                }
            }
            for (const auto x : ends) { d.unite(ends.front(), x); in_comp[x] = 1; end_node.push_back({x, id}); }
        }
        for (std::size_t i = 0; i < nways; ++i) {
            if (!in_comp[2 * i] && !in_comp[2 * i + 1]) continue;
            const bool anch = variant ? sw[i].anchored_zero_relax : sw[i].anchored;
            if (!anch) { d.unite(2 * i, 2 * i + 1); in_comp[2 * i] = in_comp[2 * i + 1] = 1; }
        }
        std::map<std::size_t, SurfaceComponent> comps;
        std::map<std::size_t, bool> any;
        for (std::size_t x = 0; x < 2 * nways; ++x) {
            if (!in_comp[x]) continue;
            const std::size_t r = d.find(x), wi = x / 2;
            auto& c = comps[r];
            const std::int64_t id = g.ways[wi].osm_id;
            if (c.ways.empty() || c.id > id) c.id = id;
            c.ways.push_back(id);
            c.truncated = c.truncated || sw[wi].truncated;
            const bool anch = variant ? sw[wi].anchored_zero_relax : sw[wi].anchored;
            const auto& cl = x % 2 == 0 ? sw[wi].start : sw[wi].end;
            add_claimed(geom[wi], x % 2 == 0, anch ? cl.claim_m : -1.0, c, any[r]);
        }
        for (const auto& [x, node] : end_node) comps[d.find(x)].nodes.push_back(node);
        for (auto& [r, c] : comps) {
            std::sort(c.ways.begin(), c.ways.end()); c.ways.erase(std::unique(c.ways.begin(), c.ways.end()), c.ways.end());
            std::sort(c.nodes.begin(), c.nodes.end()); c.nodes.erase(std::unique(c.nodes.begin(), c.nodes.end()), c.nodes.end());
            const double dx = c.max_x - c.min_x, dy = c.max_y - c.min_y;
            c.extent_m = std::sqrt(dx * dx + dy * dy);
            out.push_back(c);
        }
        std::sort(out.begin(), out.end(), [](const SurfaceComponent& a, const SurfaceComponent& b) { return a.id < b.id; });
        if (assign)
            for (const auto& c : out) for (const auto w : c.ways) sw[way_index(w)].component = c.id;
    };
    build(false, plan.components, true);
    build(true, plan.components_zero_relax, false);
    for (const auto& w : sw) if (w.component != 0) plan.ways.push_back(w);

    // Cycles: strongly connected sets of the secondary -> primary dependency (Tarjan, iterative, ascending ids).
    std::sort(depends.begin(), depends.end());
    depends.erase(std::unique(depends.begin(), depends.end()), depends.end());
    std::vector<std::int64_t> vs;
    for (const auto& [a, b] : depends) { vs.push_back(a); vs.push_back(b); }
    std::sort(vs.begin(), vs.end()); vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    const auto vi = [&](std::int64_t id) { return static_cast<std::size_t>(std::lower_bound(vs.begin(), vs.end(), id) - vs.begin()); };
    std::vector<std::vector<std::size_t>> adj(vs.size());
    bool self = false;
    std::vector<std::size_t> self_loops;
    for (const auto& [a, b] : depends) { adj[vi(a)].push_back(vi(b)); if (a == b) { self = true; self_loops.push_back(vi(a)); } }
    std::vector<std::ptrdiff_t> idx(vs.size(), -1), low(vs.size(), 0);
    std::vector<char> on(vs.size(), 0);
    std::vector<std::size_t> stack;
    std::ptrdiff_t counter = 0;
    for (std::size_t s = 0; s < vs.size(); ++s) {
        if (idx[s] >= 0) continue;
        std::vector<std::pair<std::size_t, std::size_t>> call{{s, 0}};
        idx[s] = low[s] = counter++; stack.push_back(s); on[s] = 1;
        while (!call.empty()) {
            auto& [v, k] = call.back();
            if (k < adj[v].size()) {
                const std::size_t w = adj[v][k++];
                if (idx[w] < 0) { idx[w] = low[w] = counter++; stack.push_back(w); on[w] = 1; call.push_back({w, 0}); }
                else if (on[w]) low[v] = std::min(low[v], idx[w]);
                continue;
            }
            if (low[v] == idx[v]) {
                std::vector<std::int64_t> scc;
                for (;;) { const std::size_t w = stack.back(); stack.pop_back(); on[w] = 0; scc.push_back(vs[w]); if (w == v) break; }
                const bool loop = std::find(self_loops.begin(), self_loops.end(), v) != self_loops.end();
                if (scc.size() > 1 || loop) { std::sort(scc.begin(), scc.end()); plan.cycles.push_back(std::move(scc)); }
            }
            const std::size_t done = v;
            call.pop_back();
            if (!call.empty()) low[call.back().first] = std::min(low[call.back().first], low[done]);
        }
    }
    (void)self;
    std::sort(plan.cycles.begin(), plan.cycles.end());
    return plan;
}
} // namespace g2m
