// Street fidelity P3, layer 2 planning, phase R2 (road_surface_plan.h; design docs/street_fidelity/p3_lane_surface_design.md 2.3/2.5).
#include "g2m/layer/road_surface_plan.h"
#include "g2m/core/cancel.h"
#include "g2m/core/det_math.h"
#include "strict_json.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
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
// ROADS R6 item 9: "aux_lane": {"groups": [{"highway": [...], "lane_mm": w, "shoulder_mm": s, "source": ...}, ...],
// "walk_max_m": {"value": d, "source": ...}, "source": ...}; a highway in at most one group.
bool aux_lane_entry(Reader& rd, const json& block, SurfacePlanRules& r) {
    const std::string path = "surface.aux_lane";
    const auto* e = rd.field(block, "surface", "aux_lane"); if (!e) return false;
    if (!rd.keys(*e, path, {"groups", "walk_max_m", "source"}) || !source_ok(rd, *e, path)) return false;
    if (!int_entry(rd, *e, "walk_max_m", 0, 5000, r.aux_lane_walk_max_m)) return false;
    const auto* gs = rd.field(*e, path, "groups"); if (!gs) return false;
    if (!gs->is_array()) return rd.fail(path + ".groups must be an array");
    std::vector<std::string> seen;
    for (std::size_t i = 0; i < gs->size(); ++i) {
        const std::string at = path + ".groups[" + std::to_string(i) + "]";
        const json& g = (*gs)[i];
        if (!g.is_object()) return rd.fail(at + " must be an object");
        if (!rd.keys(g, at, {"highway", "lane_mm", "shoulder_mm", "source"}) || !source_ok(rd, g, at)) return false;
        SurfacePlanRules::AuxLaneGroup out;
        if (!rd.integer(g, at, "lane_mm", 2000, 6000, out.lane_mm) || !rd.integer(g, at, "shoulder_mm", 0, 5000, out.shoulder_mm)) return false;
        const auto* hw = rd.field(g, at, "highway"); if (!hw) return false;
        if (!hw->is_array() || hw->empty()) return rd.fail(at + ".highway must be a non-empty array");
        for (const auto& x : *hw) {
            if (!x.is_string() || x.get<std::string>().empty()) return rd.fail(at + ".highway entries must be non-empty strings");
            out.highways.push_back(x.get<std::string>());
        }
        std::sort(out.highways.begin(), out.highways.end());
        for (const auto& x : out.highways) {
            if (std::find(seen.begin(), seen.end(), x) != seen.end()) return rd.fail(path + ": highway " + x + " in two groups");
            seen.push_back(x);
        }
        r.aux_lane_groups.push_back(std::move(out));
    }
    return true;
}
} // namespace

const SurfacePlanRules::AuxLaneGroup* SurfacePlanRules::aux_lane_group(std::string_view highway) const noexcept {
    for (const auto& g : aux_lane_groups)
        if (std::binary_search(g.highways.begin(), g.highways.end(), highway, std::less<>())) return &g;
    return nullptr;
}

Result<SurfacePlanRules> load_surface_plan_rules(std::span<const std::byte> bytes) {
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "surface plan rules: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "surface plan rules: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "country", "note", "lane_graph", "surface", "profile", "lane_surface"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.lane_graph_rules/1") return make_error(ErrorCode::Unsupported, "surface plan rules: format '" + format + "'");
    const auto* s = rd.field(j, "root", "surface"); if (!s) return fail();
    if (!rd.keys(*s, "surface", {"nose_gap_m", "nose_step_m", "nose_gap_excess_max_m", "shared_max_m", "relax_m_per_m", "relax_min_m", "relax_max_m",
            "relax_zero_offset_mm", "component_max_ways", "component_max_extent_m", "projection_invalid_max_fraction",
            "shared_min_cos", "at_grade_carry_max_m", "aux_lane"})) return fail();
    SurfacePlanRules r;
    if (!real_entry(rd, *s, "nose_gap_m", 0.1, 50.0, r.nose_gap_m) || !int_entry(rd, *s, "nose_step_m", 1, 100, r.nose_step_m) ||
        !real_entry(rd, *s, "nose_gap_excess_max_m", 0.0, 50.0, r.nose_gap_excess_max_m) ||
        !int_entry(rd, *s, "shared_max_m", 1, 5000, r.shared_max_m) || !int_entry(rd, *s, "relax_m_per_m", 0, 1000, r.relax_m_per_m) ||
        !int_entry(rd, *s, "relax_min_m", 0, 5000, r.relax_min_m) || !int_entry(rd, *s, "relax_max_m", 0, 5000, r.relax_max_m) ||
        !real_entry(rd, *s, "relax_zero_offset_mm", 0.0, 100.0, r.relax_zero_offset_mm) ||
        !int_entry(rd, *s, "component_max_ways", 1, 100000, r.component_max_ways) ||
        !int_entry(rd, *s, "component_max_extent_m", 1, 1000000, r.component_max_extent_m) ||
        !real_entry(rd, *s, "projection_invalid_max_fraction", 0.0, 1.0, r.projection_invalid_max_fraction) ||
        !real_entry(rd, *s, "shared_min_cos", 0.0, 1.0, r.shared_min_cos) ||
        !real_entry(rd, *s, "at_grade_carry_max_m", 0.0, 50.0, r.at_grade_carry_max_m) || !aux_lane_entry(rd, *s, r))
        return fail();
    if (r.relax_min_m > r.relax_max_m) { rd.fail("surface: relax_min_m <= relax_max_m required"); return fail(); }
    r.content_sha256 = Sha256::of(bytes);
    return r;
}
const char* surface_fallback_name(SurfaceFallback f) {
    switch (f) {
    case SurfaceFallback::None: return "none";
    case SurfaceFallback::NoRejoin: return "no_rejoin";
    case SurfaceFallback::Cycle: return "cycle";
    case SurfaceFallback::OverWays: return "over_ways";
    case SurfaceFallback::OverExtent: return "over_extent";
    case SurfaceFallback::Truncated: return "truncated";
    case SurfaceFallback::BadProjection: return "bad_projection";
    }
    return "?";
}
const char* chain_stop_name(ChainStop s) {
    switch (s) {
    case ChainStop::Limit: return "limit";
    case ChainStop::DeadEnd: return "dead_end";
    case ChainStop::AtGrade: return "at_grade";
    case ChainStop::Partner: return "partner";
    case ChainStop::Missing: return "missing";
    }
    return "?";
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
double node_tangent_cos(double s_dx, double s_dy, double p_dx, double p_dy) noexcept { return s_dx * p_dx + s_dy * p_dy; }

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
struct Sample { double x = 0, y = 0, dx = 1, dy = 0, left = 0, right = 0; std::int64_t way = 0; double paved = 0; };   // paved: carriageway width (rule 4)
// stop_node: the node where the walk stopped (0: stopped by the length limit). legs: one per way entered, from_m its entry chain
// distance, to_m filled when the walk ends.
struct Chain {
    std::vector<Sample> s;
    std::vector<ChainLeg> legs;
    bool fit_failed = false;
    std::int64_t stop_node = 0;
    ChainStop stop = ChainStop::Limit;
};

// The stretch of `way` that ends at `ref` on the node side.
std::optional<RoadStretch> stretch_at(const RoadReferenceBuilder& b, std::int64_t way, std::uint32_t ref, bool leaves) {
    const auto st = b.stretches(way);
    if (!st) return std::nullopt;
    for (const auto& x : *st) if (leaves ? x.start_ref == ref : x.end_ref == ref) return x;
    return std::nullopt;
}

// The cross-section the plan reads for a way: resolve_lane_cross_section_base (ROADS R6 item 9), so nose and relax see the same
// widths as the solver's free profile.
using XsOf = std::function<Result<CrossSectionBase>(const RoadGraphWay&)>;
// Appends the samples of one stretch, walked from its node end (leaves: along the refs). Returns false when nothing could be sampled.
bool sample_stretch(const RoadReferenceBuilder& b, const RoadRules& rr, const XsOf& xs_of, std::int64_t way_id, RoadStretch st, bool leaves, double limit,
                    Chain& c) {
    const RoadGraph& g = b.graph();
    const auto* way = find_way(g, way_id);
    if (!way) return false;
    const auto base = xs_of(*way);
    if (!base || !base->xs) return false;
    // ROADS ruling M1 (2026-11-23): the facing edge is the driving-lane edge (design 2.3 / rule 3), as in placement and I5; a cycle
    // or parking band is dropped on an open side (2.7), so it cannot define the nose
    const CarriagewayEdges e = driving_lane_edges(*base->xs, 0.0);
    const double wl = leaves ? e.left : -e.right, wr = leaves ? e.right : -e.left;
    const CarriagewayEdges ce = carriageway_edges(*base->xs, 0.0);
    const double pw = ce.left - ce.right;
    // One sample per metre; a continuing stretch skips its first point (the previous stretch's last).
    if (const auto fit = b.fit_stretch(way_id, st, served_fit_limits(rr))) {
        const double L = fit->length_m;
        for (double d = c.s.empty() ? 0.0 : 1.0; d <= L && static_cast<double>(c.s.size()) <= limit; d += 1.0) {
            const auto p = fit->at(leaves ? d : L - d);
            if (!p) break;
            double sn, cs; det::sincos(p->heading, sn, cs);
            c.s.push_back({p->x, p->y, leaves ? cs : -cs, leaves ? sn : -sn, wl, wr, way_id, pw});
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
            c.s.push_back({pts[i - 1].first + sx * d / len, pts[i - 1].second + sy * d / len, sx / len, sy / len, wl, wr, way_id, pw});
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
// The number of driving lanes of `way` in one travel direction (driving_lanes_at at the way's start; 0 without a cross-section).
std::size_t lane_count(const RoadReferenceBuilder& b, const RoadRules& rr, std::int64_t way_id, LaneDirection travel) {
    const auto* way = find_way(b.graph(), way_id);
    if (!way) return 0;
    const auto base = resolve_cross_section_base(*way, rr);
    if (!base || !base->xs) return 0;
    std::array<LaneQuery, 32> q{};
    return driving_lanes_at(*base->xs, 0.0, travel, q);
}

// How a chain walks (N1, design 2.3). with_travel: the chain walks in its lanes' travel direction (a fork's chains; a merge's walk
// against it). facing_right: the facing lane (the lane on the side toward the partner chain) is the chain's rightmost lane in the
// travel direction (counted grows to the right), else its leftmost.
struct WalkFrame { bool with_travel = true; bool facing_right = false; };
LaneDirection travel_of(const WalkFrame& f, bool leaves) { return leaves == f.with_travel ? LaneDirection::Forward : LaneDirection::Backward; }
// Lateral key of a lane at a node, left to right in travel: (arm position on the far side of the node, counted). A degree-two node
// lists no arms: position 0.
std::int64_t lateral_key(const std::vector<LaneGraphEnd>& arms, const Lane& l) {
    std::int64_t pos = 0;
    for (std::size_t k = 0; k < arms.size(); ++k) if (arms[k].way_id == l.way_id) { pos = static_cast<std::int64_t>(k); break; }
    return pos * 256 + l.counted;
}
bool same_lane(const Lane& a, std::int64_t way, int counted, LaneDirection dir) {
    return a.way_id == way && a.counted == counted && a.direction == dir;
}

// The chain from an arm up to `limit` metres. At every node it arrives at it follows the lane links of its facing lane (N1 rule 1):
// Continue / Join -> that lane; Split -> the target on the facing side; End (no target) -> the next lane inward that continues
// becomes the facing lane; then a lane that Begins on the facing side of the target becomes the facing lane. A walk against travel
// reads every link reversed (a Join is a split, an End a begin). It stops (rule 2) at a dead end, an at-grade node, a node on one
// of `partner` (the partner chain's ways), or the length limit.
Chain walk_chain(const RoadReferenceBuilder& b, const RoadRules& rr, const LaneGraphRules& lg, GraphCache& cache, const XsOf& xs_of,
                 std::int64_t way, std::uint32_t ref, bool leaves, const WalkFrame& f, double limit, const std::vector<std::int64_t>& partner) {
    Chain c;
    const RoadGraph& gr = b.graph();
    LaneDirection dir = travel_of(f, leaves);
    const std::size_t n0 = lane_count(b, rr, way, dir);
    int facing = f.facing_right && n0 > 0 ? static_cast<int>(n0) - 1 : 0;
    const auto on_partner = [&](std::int64_t node) {
        for (const auto pw : partner) {
            const auto* w = find_way(gr, pw);
            if (w && std::find(w->node_ids.begin(), w->node_ids.end(), node) != w->node_ids.end()) return true;
        }
        return false;
    };
    for (int guard = 0; guard < 256; ++guard) {
        const auto st = stretch_at(b, way, ref, leaves);
        const std::size_t before = c.s.size();
        if (!st || !sample_stretch(b, rr, xs_of, way, *st, leaves, limit, c)) { c.stop = ChainStop::Missing; break; }
        c.legs.push_back({way, ref, leaves, before == 0 ? 0.0 : static_cast<double>(before - 1), 0.0});
        if (static_cast<double>(c.s.size()) > limit) { c.stop = ChainStop::Limit; break; }
        const auto* w = find_way(gr, way);
        const std::int64_t node = w->node_ids[leaves ? st->end_ref : st->start_ref];
        c.stop_node = node;
        if (on_partner(node)) { c.stop = ChainStop::Partner; break; }
        const NodeLaneGraph& g = graph_at(cache, b, node, rr, lg);
        if (g.flags & kLgAtGrade) { c.stop = ChainStop::AtGrade; break; }
        // Links in walk order: src the lane on the arriving way, dst the lane it leads to.
        const auto src = [&](const LaneLink& l) -> const Lane& { return f.with_travel ? l.from : l.to; };
        const auto dst = [&](const LaneLink& l) -> const Lane& { return f.with_travel ? l.to : l.from; };
        const auto& far = f.with_travel ? g.out_arms : g.in_arms;
        // The arriving way's first lane, from the facing lane inward, that leads on; its target on the facing side.
        const Lane* pick = nullptr;
        std::int64_t pick_key = 0;
        const int step = f.facing_right ? -1 : 1;
        for (int k = facing; k >= 0 && k < 256 && !pick; k += step)
            for (const auto& l : g.links) {
                if (l.kind == LaneLinkKind::Turn || dst(l).way_id == 0 || !same_lane(src(l), way, k, dir)) continue;
                const std::int64_t key = lateral_key(far, dst(l));
                if (!pick || (f.facing_right ? key > pick_key : key < pick_key)) { pick = &dst(l); pick_key = key; }
            }
        if (!pick) { c.stop = ChainStop::DeadEnd; break; }
        Lane next = *pick;
        // A lane beginning (in walk order) on the target's way on its facing side becomes the facing lane.
        for (const auto& l : g.links) {
            if (l.kind == LaneLinkKind::Turn || src(l).way_id != 0) continue;
            const Lane& d = dst(l);
            if (d.way_id != next.way_id || d.direction != next.direction) continue;
            if (f.facing_right ? d.counted > next.counted : d.counted < next.counted) next = d;
        }
        // The target lane's way end at this node the walk continues on.
        const bool want_leaves = (next.direction == LaneDirection::Forward) == f.with_travel;
        const LaneGraphEnd* e = nullptr;
        for (const auto& x : g.ends) if (x.way_id == next.way_id && x.leaves_node == want_leaves) { e = &x; break; }
        if (!e) { c.stop = ChainStop::DeadEnd; break; }
        way = e->way_id; ref = e->ref; leaves = e->leaves_node; dir = next.direction; facing = next.counted;
        c.stop_node = 0;
    }
    if (c.stop == ChainStop::Limit) c.stop_node = 0;
    for (std::size_t k = 0; k < c.legs.size(); ++k)
        c.legs[k].to_m = k + 1 < c.legs.size() ? c.legs[k + 1].from_m : (c.s.empty() ? 0.0 : static_cast<double>(c.s.size() - 1));
    return c;
}
std::vector<std::int64_t> chain_ways(const Chain& c) {
    std::vector<std::int64_t> v;
    for (const auto& l : c.legs) v.push_back(l.way_id);
    std::sort(v.begin(), v.end()); v.erase(std::unique(v.begin(), v.end()), v.end());
    return v;
}

void push_unique(std::vector<std::int64_t>& v, std::int64_t w) { if (v.empty() || v.back() != w) v.push_back(w); }

// The unit direction of a way end leaving `node`, read as the lane graph reads an arm (read_arm): the chord to the first node at least
// direction_probe_m away along the way (its last node if it ends sooner). nullopt: no node or no distinct position.
std::optional<std::pair<double, double>> end_direction(const RoadGraph& g, const RoadGraphNode& node, const LaneGraphEnd& e, double probe) {
    const auto* w = find_way(g, e.way_id);
    if (!w) return std::nullopt;
    const std::ptrdiff_t step = e.leaves_node ? 1 : -1;
    std::optional<geom::PointMm> far;
    for (auto k = static_cast<std::ptrdiff_t>(e.ref) + step; k >= 0 && k < static_cast<std::ptrdiff_t>(w->node_ids.size()); k += step) {
        const auto* n = find_node(g, w->node_ids[static_cast<std::size_t>(k)]);
        if (!n) return std::nullopt;
        if (n->position == node.position) continue;
        far = n->position;
        const double fx = mm(far->x - node.position.x), fy = mm(far->y - node.position.y);
        if (std::sqrt(fx * fx + fy * fy) >= probe) break;
    }
    if (!far) return std::nullopt;
    const double fx = mm(far->x - node.position.x), fy = mm(far->y - node.position.y), fl = std::sqrt(fx * fx + fy * fy);
    if (!(fl > 0)) return std::nullopt;
    return std::make_pair(fx / fl, fy / fl);
}

// ROADS R6 item 8 (2026-11-27): the leg a primary chain stopped at an at-grade node may carry its open interval onto (see
// SharedInterval::primary_carry). The walk arrived on the chain's last leg; the continuation is that way's end leaving the node in the
// walk direction, else the single other arm meeting the walk direction at or above shared_min_cos (two or more such arms: none).
// Every remaining arm must leave on the far side (cross product sign in the walk frame); facing_left: the primary's facing side is
// left of the walk. Reads only the node's own arms and their probe geometry, as the lane graph that flagged the node at-grade did.
std::optional<ChainLeg> at_grade_carry(const RoadReferenceBuilder& b, const NodeLaneGraph& g, const ChainLeg& last, double chain_m,
                                       bool facing_left, const LaneGraphRules& lg, const SurfacePlanRules& rules) {
    if (!(rules.at_grade_carry_max_m > 0)) return std::nullopt;
    const RoadGraph& gr = b.graph();
    const auto* node = find_node(gr, g.node_id);
    if (!node) return std::nullopt;
    // the arriving end: the last leg's way, arriving at the node, the nearest ref past the leg's entry ref in the walk direction
    const LaneGraphEnd* in = nullptr;
    for (const auto& e : g.ends) {
        if (e.way_id != last.way_id || e.leaves_node == last.leaves) continue;
        if (last.leaves ? e.ref <= last.ref : e.ref >= last.ref) continue;
        if (!in || (last.leaves ? e.ref < in->ref : e.ref > in->ref)) in = &e;
    }
    if (!in) return std::nullopt;
    const double probe = static_cast<double>(lg.direction_probe_m);
    const auto din = end_direction(gr, *node, *in, probe);
    if (!din) return std::nullopt;
    const double wx = -din->first, wy = -din->second;   // walk direction at the node
    const LaneGraphEnd* cont = nullptr;
    for (const auto& e : g.ends)
        if (e.way_id == in->way_id && e.ref == in->ref && e.leaves_node != in->leaves_node) { cont = &e; break; }
    struct Other { const LaneGraphEnd* e; double cos, cross; };
    std::vector<Other> others;
    for (const auto& e : g.ends) {
        if (&e == in || &e == cont) continue;
        const auto d = end_direction(gr, *node, e, probe);
        if (!d) return std::nullopt;   // an arm whose side cannot be read: no carry
        others.push_back({&e, wx * d->first + wy * d->second, wx * d->second - wy * d->first});
    }
    if (!cont) {
        std::size_t hits = 0;
        for (const auto& o : others) if (o.cos >= rules.shared_min_cos) { ++hits; cont = o.e; }
        if (hits != 1) return std::nullopt;
    }
    for (const auto& o : others) {
        if (o.e == cont) continue;
        if (facing_left ? o.cross > 0 : o.cross < 0) return std::nullopt;   // an arm leaves on the facing side: the junction owns it
    }
    // the continuation's length to its next node (the stretch it starts at the node)
    const auto st = stretch_at(b, cont->way_id, cont->ref, cont->leaves_node);
    const auto* cw = find_way(gr, cont->way_id);
    if (!st || !cw) return std::nullopt;
    double len = 0;
    for (std::uint32_t k = st->start_ref + 1; k <= st->end_ref && k < cw->node_ids.size(); ++k) {
        const auto* p = find_node(gr, cw->node_ids[k - 1]);
        const auto* q = find_node(gr, cw->node_ids[k]);
        if (!p || !q) return std::nullopt;
        const double dx = mm(q->position.x - p->position.x), dy = mm(q->position.y - p->position.y);
        len += std::sqrt(dx * dx + dy * dy);
    }
    if (!(len > 0)) return std::nullopt;
    ChainLeg leg;
    leg.way_id = cont->way_id; leg.ref = cont->ref; leg.leaves = cont->leaves_node;
    leg.from_m = chain_m;
    leg.to_m = chain_m + std::min(rules.at_grade_carry_max_m, len);
    return leg;
}

SharedInterval measure(const RoadReferenceBuilder& b, const NodeLaneGraph& g, const LaneGraphEnd& sec, const RoadRules& rr,
                       const LaneGraphRules& lg, const SurfacePlanRules& rules, GraphCache& cache, const XsOf& xs_of) {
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
    // Q2: the partner is another end of the secondary's own way (a closed way): no partner.
    if (r.primary.way_id == sec.way_id) { r.same_way = true; r.no_partner = true; return r; }
    // Side order is left to right in travel; a fork walks with travel, a merge against it.
    r.secondary_left = fork ? si < pi : si > pi;
    const double max = static_cast<double>(rules.shared_max_m);
    // N1: both chains follow their facing lane. The primary is walked once without a partner, the secondary stops on that chain,
    // and the primary is walked again stopping on the secondary chain (a fixed order, no iteration).
    const WalkFrame fs{fork, r.secondary_left == fork};    // secondary faces walk-right when it lies left
    const WalkFrame fp{fork, r.secondary_left != fork};
    const Chain cp0 = walk_chain(b, rr, lg, cache, xs_of, r.primary.way_id, r.primary.ref, r.primary.leaves_node, fp, max + 100.0, {});
    const Chain cs = walk_chain(b, rr, lg, cache, xs_of, sec.way_id, sec.ref, sec.leaves_node, fs, max, chain_ways(cp0));
    const Chain cp = walk_chain(b, rr, lg, cache, xs_of, r.primary.way_id, r.primary.ref, r.primary.leaves_node, fp, max + 100.0, chain_ways(cs));
    r.fit_failed = cs.fit_failed || cp.fit_failed;
    r.secondary_chain_m = cs.s.empty() ? 0.0 : static_cast<double>(cs.s.size() - 1);
    r.primary_chain_m = cp.s.empty() ? 0.0 : static_cast<double>(cp.s.size() - 1);
    r.secondary_stop_node = cs.stop_node;
    r.primary_stop_node = cp.stop_node;
    r.secondary_stop = cs.stop;
    r.primary_stop = cp.stop;
    r.secondary_legs = cs.legs;
    r.primary_legs = cp.legs;
    if (cp.stop == ChainStop::AtGrade && !cp.legs.empty() && cp.stop_node != 0)
        if (const auto c = at_grade_carry(b, graph_at(cache, b, cp.stop_node, rr, lg), cp.legs.back(), r.primary_chain_m, r.secondary_left, lg, rules))
            r.primary_carry.push_back(*c);
    if (cs.s.empty() || cp.s.empty()) { r.no_partner = cs.s.empty() || cp.s.empty(); return r; }
    // The free facing gap at secondary chain station d (chain samples are 1 m apart): the secondary's facing edge projected onto the
    // nearest primary chain sample among the first d + 101
    struct FreeGap { double gap = 0, invalid_below = 0; std::size_t best = 0; };
    const auto free_gap = [&](std::size_t d) {
        FreeGap f;
        const Sample& a = cs.s[d];
        const double nx = -a.dy, ny = a.dx;
        const double et = r.secondary_left ? a.right : a.left;
        const double ex = a.x + nx * et, ey = a.y + ny * et;
        const std::size_t lim = std::min(cp.s.size(), d + 101);
        double bd = -1;
        for (std::size_t k = 0; k < lim; ++k) {
            const double qx = ex - cp.s[k].x, qy = ey - cp.s[k].y, dd = qx * qx + qy * qy;
            if (bd < 0 || dd < bd) { bd = dd; f.best = k; }
        }
        const Sample& p = cp.s[f.best];
        const double t = (ex - p.x) * -p.dy + (ey - p.y) * p.dx;
        f.gap = r.secondary_left ? t - p.left : p.right - t;
        f.invalid_below = -(p.paved + a.paved);
        return f;
    };
    // ROADS ruling P2' (2026-11-23): the node sample's free tangents. A pair meeting below shared_min_cos (collinear-opposite: a
    // continuation meeting a side arm; right-angle or obtuse) is only FLAGGED a junction (angle_junction): the end keeps its walk,
    // interval, nose, open side, claim and dependency, and rule 3 treats the flagged interval like an open-rate junction (nothing
    // placed, no angle fallback). Measured as the profile's rule 3 measures cos(theta) (node_tangent_cos on the secondary's walk
    // tangent and the primary sample its free facing edge projects onto); an invalid projection is not judged.
    {
        const FreeGap f0 = free_gap(0);
        if (f0.gap >= f0.invalid_below) {
            const Sample& a = cs.s[0];
            const Sample& p = cp.s[f0.best];
            r.cos_node = node_tangent_cos(a.dx, a.dy, p.dx, p.dy);
            r.cos_node_valid = true;
            r.angle_junction = r.cos_node < rules.shared_min_cos;
        }
    }
    double at_p = 0;
    bool first = true;
    std::int32_t prev_d = -1;
    for (std::int32_t d = 0; d <= rules.shared_max_m; d += rules.nose_step_m) {
        if (static_cast<std::size_t>(d) >= cs.s.size()) break;
        const FreeGap fg = free_gap(static_cast<std::size_t>(d));
        const double gap = fg.gap;
        if (first || gap < r.min_gap_m) r.min_gap_m = gap;
        first = false;
        at_p = static_cast<double>(fg.best);
        // N1 rule 4 / R2d P1: a gap below minus both paved widths projects onto the wrong part of the primary chain (at the node
        // itself the two ways overlap by (w_s + w_p) / 2, so the primary width alone is crossed by a secondary as wide as it).
        ++r.projection_samples;
        if (gap < fg.invalid_below) ++r.projection_invalid;
        if (gap >= rules.nose_gap_m) {
            r.reached = true;
            r.nose_m = static_cast<double>(d);
            // ROADS ruling I5 (ii), 2026-11-23: the nose station is located, not quantised (as L_ov in ruling c). Inside the bracketing
            // nose_step_m segment the free gap is evaluated at every chain sample (1 m = shared_knot_min_step_m) and the station where
            // it equals nose_gap_m is interpolated linearly in the bracketing 1 m pair; the primary station likewise between the two
            // samples' projections. Free geometry only: this is classification. The coarse samples stay the nose_step_m grid
            // (projection counts and min_gap unchanged)
            if (prev_d >= 0) {
                FreeGap lo = free_gap(static_cast<std::size_t>(prev_d));
                for (std::int32_t k = prev_d + 1; k <= d; ++k) {
                    const FreeGap hi = k == d ? fg : free_gap(static_cast<std::size_t>(k));
                    if (hi.gap >= rules.nose_gap_m) {
                        const double u = std::clamp((rules.nose_gap_m - lo.gap) / (hi.gap - lo.gap), 0.0, 1.0);
                        r.nose_m = static_cast<double>(k - 1) + u;
                        at_p = static_cast<double>(lo.best) + u * (static_cast<double>(hi.best) - static_cast<double>(lo.best));
                        break;
                    }
                    lo = hi;
                }
            }
            break;
        }
        prev_d = d;
    }
    r.bad_projection = static_cast<double>(r.projection_invalid) > rules.projection_invalid_max_fraction * static_cast<double>(r.projection_samples);
    if (!r.reached && cs.stop == ChainStop::Partner) {
        // Q3a / N1 rule 2: the secondary chain ends on the primary chain.
        r.rejoin = true;
        r.rejoin_node = cs.stop_node;
        r.rejoin_m = static_cast<double>(cs.s.size() - 1);
        // the whole secondary chain; the primary chain up to the same station
        for (const auto& q : cs.s) push_unique(r.secondary_ways, q.way);
        const std::size_t np = std::min(cp.s.size() - 1, cs.s.size() - 1);
        for (std::size_t k = 0; k <= np; ++k) push_unique(r.primary_ways, cp.s[k].way);
        r.secondary_open_m = r.rejoin_m;
        r.primary_open_m = static_cast<double>(np);
        return r;
    }
    // R2d P2: the secondary stops at an at-grade node before the nose, or the primary stops at one first (also before a nose found
    // beyond the primary chain's end): one surface up to that station on both chains.
    const double ls = static_cast<double>(cs.s.size() - 1), lp = static_cast<double>(cp.s.size() - 1);
    const bool sec_junction = !r.reached && cs.stop == ChainStop::AtGrade;
    const bool prim_junction = cp.stop == ChainStop::AtGrade && lp <= ls && (!r.reached || r.nose_m > lp);
    if (sec_junction || prim_junction) {
        const bool prim_first = prim_junction && (!sec_junction || lp < ls);
        r.reached = false;
        r.nose_m = rules.shared_max_m;
        r.to_junction = true;
        r.junction_node = prim_first ? cp.stop_node : cs.stop_node;
        r.junction_m = prim_first ? lp : ls;
        const std::size_t js = static_cast<std::size_t>(std::min(r.junction_m, ls));
        const std::size_t jp = static_cast<std::size_t>(std::min(r.junction_m, lp));
        for (std::size_t k = 0; k <= js; ++k) push_unique(r.secondary_ways, cs.s[k].way);
        for (std::size_t k = 0; k <= jp; ++k) push_unique(r.primary_ways, cp.s[k].way);
        r.secondary_open_m = static_cast<double>(js);
        r.primary_open_m = static_cast<double>(jp);
        return r;
    }
    // the ways up to the nose: every chain sample up to the (located) station's ceiling
    const std::size_t ns = std::min(cs.s.size() - 1, static_cast<std::size_t>(std::ceil(r.nose_m - 1e-9)));
    const std::size_t np = std::min(cp.s.size() - 1, static_cast<std::size_t>(std::ceil(at_p - 1e-9)));
    for (std::size_t k = 0; k <= ns; ++k) push_unique(r.secondary_ways, cs.s[k].way);
    for (std::size_t k = 0; k <= np; ++k) push_unique(r.primary_ways, cp.s[k].way);
    if (r.reached) { r.secondary_open_m = std::min(r.nose_m, static_cast<double>(cs.s.size() - 1)); r.primary_open_m = at_p; }
    return r;
}

// Lane geometry at a node for the relax offset: per (way, band, travel) the lane's left and right boundary in its travel frame (t
// positive left of the travel direction), relative to the node.
struct LaneEdge { std::int64_t way = 0; std::uint8_t band = 0; LaneDirection dir = LaneDirection::Forward; double left = 0, right = 0; };
std::vector<LaneEdge> lane_edges(const RoadReferenceBuilder& b, const XsOf& xs_of, const NodeLaneGraph& g) {
    std::vector<LaneEdge> out;
    for (const auto& e : g.ends) {
        const auto* way = find_way(b.graph(), e.way_id);
        if (!way) continue;
        const auto base = xs_of(*way);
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
    const auto graph_of = [&](std::int64_t n) -> const NodeLaneGraph& { return graph_at(cache, builder, n, road_rules, lg_rules); };
    const XsOf xs_of = [&](const RoadGraphWay& w) { return resolve_lane_cross_section_base(builder, w, road_rules, rules, graph_of); };
    return measure(builder, graph, secondary, road_rules, lg_rules, rules, cache, xs_of);
}


namespace {
// Strongly connected sets of the secondary -> primary dependency (Tarjan, iterative, ascending ids): every set of two or more ways
// and every self-loop.
std::vector<std::vector<std::int64_t>> dependency_cycles(std::vector<std::pair<std::int64_t, std::int64_t>> depends) {
    std::vector<std::vector<std::int64_t>> cycles;
    std::sort(depends.begin(), depends.end());
    depends.erase(std::unique(depends.begin(), depends.end()), depends.end());
    std::vector<std::int64_t> vs;
    for (const auto& [a, b] : depends) { vs.push_back(a); vs.push_back(b); }
    std::sort(vs.begin(), vs.end()); vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    const auto vi = [&](std::int64_t id) { return static_cast<std::size_t>(std::lower_bound(vs.begin(), vs.end(), id) - vs.begin()); };
    std::vector<std::vector<std::size_t>> adj(vs.size());
    std::vector<char> self_loop(vs.size(), 0);
    for (const auto& [a, b] : depends) { adj[vi(a)].push_back(vi(b)); if (a == b) self_loop[vi(a)] = 1; }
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
                if (scc.size() > 1 || self_loop[v]) { std::sort(scc.begin(), scc.end()); cycles.push_back(std::move(scc)); }
            }
            const std::size_t done = v;
            call.pop_back();
            if (!call.empty()) low[call.back().first] = std::min(low[call.back().first], low[done]);
        }
    }
    std::sort(cycles.begin(), cycles.end());
    return cycles;
}
} // namespace

namespace {
// N1 rule 3 over the ways `way_of` resolves (way id -> SurfaceWay, nullptr: not planned): the facing stretch of both chains of every
// live interval, from the node to its open length along the legs (ChainLeg::ref_m), sorted and merged per way side into its open list.
template <class Live, class WayOf>
void build_open(const std::vector<SharedInterval>& intervals, const Live& live, const WayOf& way_of) {
    std::map<std::int64_t, std::vector<OpenInterval>> raw;   // per way id; each way is merged on its own, so the order is immaterial
    for (const auto& si : intervals) {
        if (!live(si) || (si.secondary_open_m <= 0 && si.primary_open_m <= 0)) continue;
        for (int which = 0; which < 2; ++which) {
            const double open = which == 0 ? si.secondary_open_m : si.primary_open_m;
            // facing side in the walk frame: the secondary faces right when it lies left of the primary
            const bool facing_walk_left = which == 0 ? !si.secondary_left : si.secondary_left;
            // the primary's legs, then its at-grade carry leg (R6 item 8; reached only when rule c opened past the chain's end)
            std::vector<const ChainLeg*> legs;
            for (const auto& leg : which == 0 ? si.secondary_legs : si.primary_legs) legs.push_back(&leg);
            if (which == 1) for (const auto& leg : si.primary_carry) legs.push_back(&leg);
            for (const ChainLeg* lp : legs) {
                const ChainLeg& leg = *lp;
                if (leg.from_m >= open) break;
                const SurfaceWay* w = way_of(leg.way_id);
                if (!w) continue;
                const double s0 = leg.ref_m, run = std::min(leg.to_m, open) - leg.from_m;
                OpenInterval oi;
                oi.left = leg.leaves ? facing_walk_left : !facing_walk_left;
                oi.from_m = std::clamp(leg.leaves ? s0 : s0 - run, 0.0, w->length_m);
                oi.to_m = std::clamp(leg.leaves ? s0 + run : s0, 0.0, w->length_m);
                oi.nodes = {si.node_id};
                raw[leg.way_id].push_back(std::move(oi));
            }
        }
    }
    for (auto& [id, v] : raw) {
        SurfaceWay* w = way_of(id);
        std::sort(v.begin(), v.end(), [](const OpenInterval& a, const OpenInterval& b) {
            if (a.left != b.left) return !a.left;
            if (a.from_m != b.from_m) return a.from_m < b.from_m;
            if (a.to_m != b.to_m) return a.to_m < b.to_m;
            return a.nodes < b.nodes;
        });
        for (auto& x : v) {
            auto& out = w->open;
            if (!out.empty() && out.back().left == x.left && x.from_m <= out.back().to_m) {
                out.back().to_m = std::max(out.back().to_m, x.to_m);
                out.back().nodes.insert(out.back().nodes.end(), x.nodes.begin(), x.nodes.end());
                std::sort(out.back().nodes.begin(), out.back().nodes.end());
                out.back().nodes.erase(std::unique(out.back().nodes.begin(), out.back().nodes.end()), out.back().nodes.end());
            } else out.push_back(std::move(x));
        }
    }
}
} // namespace

void rebuild_open_intervals(SurfacePlan& plan) {
    std::vector<std::int64_t> fb;
    for (const auto& f : plan.fallback_nodes) fb.push_back(f.node_id);
    std::sort(fb.begin(), fb.end());
    const auto live = [&](const SharedInterval& si) { return !si.no_partner && !std::binary_search(fb.begin(), fb.end(), si.node_id); };
    for (auto& w : plan.ways) w.open.clear();
    build_open(plan.intervals, live, [&](std::int64_t id) -> SurfaceWay* {
        const auto it = std::lower_bound(plan.ways.begin(), plan.ways.end(), id, [](const SurfaceWay& w, std::int64_t v) { return w.way_id < v; });
        return it != plan.ways.end() && it->way_id == id ? &*it : nullptr;
    });
}

SurfacePlan plan_road_surfaces(const RoadReferenceBuilder& builder, const RoadRules& rr, const LaneGraphRules& lg,
                               const SurfacePlanRules& rules, std::span<const TileKey> absent_graph_tiles) {
    SurfacePlan plan;
    const RoadGraph& g = builder.graph();
    // Coverage edge: the nodes whose own roads.graph tile is absent (decided from the node position alone).
    std::vector<std::int64_t> outside;
    if (!absent_graph_tiles.empty()) {
        const std::int64_t size = absent_graph_tiles.front().size_m() * 1000;
        for (const auto& n : g.nodes) {
            TileKey k = absent_graph_tiles.front();
            k.x = static_cast<std::int32_t>(floor_div(n.position.x, size)); k.y = static_cast<std::int32_t>(floor_div(n.position.y, size));
            if (std::binary_search(absent_graph_tiles.begin(), absent_graph_tiles.end(), k)) outside.push_back(n.osm_id);
        }
        std::sort(outside.begin(), outside.end());
    }
    const auto is_outside = [&](std::int64_t id) { return std::binary_search(outside.begin(), outside.end(), id); };
    // Nodes shared by two or more ways.
    std::vector<std::pair<std::int64_t, std::int64_t>> nw;
    for (const auto& w : g.ways) for (const auto id : w.node_ids) nw.push_back({id, w.osm_id});
    std::sort(nw.begin(), nw.end());
    nw.erase(std::unique(nw.begin(), nw.end()), nw.end());
    std::vector<std::int64_t> shared;
    for (std::size_t i = 1; i < nw.size(); ++i)
        if (nw[i].first == nw[i - 1].first && !is_outside(nw[i].first) && (shared.empty() || shared.back() != nw[i].first)) shared.push_back(nw[i].first);
    GraphCache cache;
    for (const auto id : shared) { if (cancel_requested()) return plan; graph_at(cache, builder, id, rr, lg); }   // item K: partial plan, discarded by solve_lane_surfaces
    // R6 item 9: an aux-lane walk reads only covered nodes (an absent graph tile's node gives the empty graph, which stops it)
    static const NodeLaneGraph kNoGraph{};
    const auto graph_of = [&](std::int64_t n) -> const NodeLaneGraph& { return is_outside(n) ? kNoGraph : graph_at(cache, builder, n, rr, lg); };
    const XsOf xs_of = [&](const RoadGraphWay& w) { return resolve_lane_cross_section_base(builder, w, rr, rules, graph_of); };
    plan.nodes_matched = shared.size();

    const std::size_t nways = g.ways.size();
    const auto way_index = [&](std::int64_t id) -> std::size_t {
        const auto it = std::lower_bound(g.ways.begin(), g.ways.end(), id, [](const RoadGraphWay& w, std::int64_t v) { return w.osm_id < v; });
        return it != g.ways.end() && it->osm_id == id ? static_cast<std::size_t>(it - g.ways.begin()) : nways;
    };
    std::vector<SurfaceWay> sw(nways);
    std::vector<WayGeom> geom(nways);
    for (std::size_t i = 0; i < nways; ++i) {
        if (cancel_requested()) return plan;   // item K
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
    const auto planned = [&](std::int64_t id, const NodeLaneGraph& ng) {
        return std::binary_search(shared.begin(), shared.end(), id) && !(ng.flags & kLgAtGrade);
    };

    // Pass 1: the shared interval of every secondary end.
    for (auto& [id, ng] : cache) {
        if (!planned(id, ng)) continue;
        bool fm = false;
        for (const auto& e : ng.ends) {
            if (e.role != CarriagewayRole::Secondary) continue;
            fm = true;
            plan.intervals.push_back(measure(builder, ng, e, rr, lg, rules, cache, xs_of));
        }
        if (fm) ++plan.fork_merge_nodes;
    }
    std::sort(plan.intervals.begin(), plan.intervals.end(), [](const SharedInterval& a, const SharedInterval& b) {
        if (a.node_id != b.node_id) return a.node_id < b.node_id;
        if (a.secondary.way_id != b.secondary.way_id) return a.secondary.way_id < b.secondary.way_id;
        return a.secondary.ref < b.secondary.ref;
    });

    // Fallback nodes. Q3b: a not-reached interval that does not rejoin its primary.
    // N1 rule 4: too many invalid projections -> bad_projection (before the rejoin / nose outcome is read).
    for (const auto& si : plan.intervals) {
        if (si.no_partner) continue;
        if (si.bad_projection) plan.fallback_nodes.push_back({si.node_id, SurfaceFallback::BadProjection, si.secondary.way_id});
        else if (!si.reached && !si.rejoin && !si.to_junction) plan.fallback_nodes.push_back({si.node_id, SurfaceFallback::NoRejoin, si.secondary.way_id});
    }
    std::vector<std::int64_t> fb_nodes;
    const auto refresh_fb = [&]() {
        fb_nodes.clear();
        for (const auto& f : plan.fallback_nodes) fb_nodes.push_back(f.node_id);
        std::sort(fb_nodes.begin(), fb_nodes.end()); fb_nodes.erase(std::unique(fb_nodes.begin(), fb_nodes.end()), fb_nodes.end());
    };
    refresh_fb();
    const auto is_fb = [&](std::int64_t node) { return std::binary_search(fb_nodes.begin(), fb_nodes.end(), node); };
    const auto live = [&](const SharedInterval& si) { return !si.no_partner && !is_fb(si.node_id); };
    // Cycles of the dependency between the intervals that remain; each is broken at its highest way id: that way's secondary end
    // within the cycle falls back.
    {
        std::vector<std::pair<std::int64_t, std::int64_t>> depends;
        for (const auto& si : plan.intervals) if (live(si)) depends.push_back({si.secondary.way_id, si.primary.way_id});
        plan.cycles = dependency_cycles(std::move(depends));
        std::vector<SurfaceFallbackNode> add;
        for (const auto& c : plan.cycles) {
            const std::int64_t h = c.back();
            for (const auto& si : plan.intervals)
                if (live(si) && si.secondary.way_id == h && std::binary_search(c.begin(), c.end(), si.primary.way_id))
                    add.push_back({si.node_id, SurfaceFallback::Cycle, h});
        }
        plan.fallback_nodes.insert(plan.fallback_nodes.end(), add.begin(), add.end());
    }
    std::sort(plan.fallback_nodes.begin(), plan.fallback_nodes.end(), [](const SurfaceFallbackNode& a, const SurfaceFallbackNode& b) {
        if (a.node_id != b.node_id) return a.node_id < b.node_id;
        if (a.way_id != b.way_id) return a.way_id < b.way_id;
        return a.reason < b.reason;
    });
    plan.fallback_nodes.erase(std::unique(plan.fallback_nodes.begin(), plan.fallback_nodes.end(),
        [](const SurfaceFallbackNode& a, const SurfaceFallbackNode& b) { return a.node_id == b.node_id && a.way_id == b.way_id && a.reason == b.reason; }),
        plan.fallback_nodes.end());
    refresh_fb();

    // Pass 2: claims at the nodes that do not fall back.
    const double tol = rules.relax_zero_offset_mm / 1000.0;
    for (auto& [id, ng] : cache) {
        if (!planned(id, ng) || is_fb(id)) continue;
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
        // relax: Continue / Split / Join links between two non-secondary ends. Q1: no relax when every such boundary and lane width
        // matches within relax_zero_offset_mm.
        const auto edges = lane_edges(builder, xs_of, ng);
        const auto role_of = [&](std::int64_t way) {
            for (const auto& e : ng.ends) if (e.way_id == way) return e.role;
            return CarriagewayRole::None;
        };
        struct Diff { double offset = 0, boundary = 0, width = 0; };
        std::map<std::int64_t, Diff> diff;   // way -> the largest differences over its links here
        for (const auto& l : ng.links) {
            if (l.kind != LaneLinkKind::Continue && l.kind != LaneLinkKind::Split && l.kind != LaneLinkKind::Join) continue;
            if (role_of(l.from.way_id) == CarriagewayRole::Secondary || role_of(l.to.way_id) == CarriagewayRole::Secondary) continue;
            const auto* a = find_edge(edges, l.from);
            const auto* bb = find_edge(edges, l.to);
            if (!a || !bb) continue;
            const double bd = std::max(std::abs(a->left - bb->left), std::abs(a->right - bb->right));
            const double wd = std::abs((a->left - a->right) - (bb->left - bb->right));
            for (const auto w : {l.from.way_id, l.to.way_id}) {
                auto& df = diff[w];
                df.offset = std::max(df.offset, bd / 2.0); df.boundary = std::max(df.boundary, bd); df.width = std::max(df.width, wd);
            }
        }
        for (const auto& [w, df] : diff)
            for (const auto& e : ng.ends) {
                if (e.way_id != w) continue;
                if (auto* c = end_claim(e)) {
                    c->relax_offset_m = std::max(c->relax_offset_m, df.offset);
                    c->boundary_diff_m = std::max(c->boundary_diff_m, df.boundary);
                    c->width_diff_m = std::max(c->width_diff_m, df.width);
                    c->relax_zero = c->boundary_diff_m <= tol && c->width_diff_m <= tol;
                    c->relax_m = c->relax_zero ? 0.0
                        : std::clamp(c->relax_offset_m * rules.relax_m_per_m, static_cast<double>(rules.relax_min_m), static_cast<double>(rules.relax_max_m));
                }
            }
    }
    // Nose claims: a reached interval claims its nose along both chains; a rejoining one (Q3a) makes its secondary chain a lane group
    // and claims the primary chain up to the rejoin station. No other interval claims.
    for (const auto& si : plan.intervals) {
        if (!live(si) || (!si.reached && !si.rejoin && !si.to_junction)) continue;
        if (si.rejoin) for (const auto w : si.secondary_ways) if (const auto wi = way_index(w); wi < nways) sw[wi].lane_group = true;
        const double nose = si.rejoin ? si.rejoin_m : si.to_junction ? si.junction_m : si.nose_m;
        for (const auto* chain : {&si.secondary_ways, &si.primary_ways}) {
            if (si.rejoin && chain == &si.secondary_ways) continue;
            double left = nose;
            const LaneGraphEnd& first_end = chain == &si.secondary_ways ? si.secondary : si.primary;
            for (std::size_t k = 0; k < chain->size() && left > 0; ++k) {
                const std::size_t wi = way_index((*chain)[k]);
                if (wi >= nways) break;
                SurfaceEndClaim* c = nullptr;
                if (k == 0) c = end_claim(first_end);
                else {
                    // the entering end: the one at the previous way's far node
                    const std::size_t pw = way_index((*chain)[k - 1]);
                    if (pw >= nways) break;
                    const auto& prev = g.ways[pw].node_ids;
                    const auto& cur = g.ways[wi].node_ids;
                    c = (cur.front() == prev.front() || cur.front() == prev.back()) ? &sw[wi].start : &sw[wi].end;
                }
                if (c) c->nose_m = std::max(c->nose_m, left);
                left -= sw[wi].length_m;
            }
        }
    }
    // N1 rule 3: the open (facing) sides. Every live interval with a nose or a rejoin opens the facing side of each chain from the
    // node to its open length; intervals on one side of a way that overlap are merged, keeping every owning node (build_open).
    {
        const auto ref_station = [&](std::size_t wi, std::uint32_t ref) {
            double s = 0;
            const auto& ids = g.ways[wi].node_ids;
            for (std::uint32_t k = 1; k <= ref && k < ids.size(); ++k) {
                const auto* a = find_node(g, ids[k - 1]);
                const auto* bn = find_node(g, ids[k]);
                if (!a || !bn) continue;
                const double dx = mm(bn->position.x - a->position.x), dy = mm(bn->position.y - a->position.y);
                s += std::sqrt(dx * dx + dy * dy);
            }
            return s;
        };
        for (auto& si : plan.intervals)
            for (auto* legs : {&si.secondary_legs, &si.primary_legs, &si.primary_carry})
                for (auto& leg : *legs)
                    if (const std::size_t wi = way_index(leg.way_id); wi < nways) leg.ref_m = ref_station(wi, leg.ref);
        build_open(plan.intervals, live, [&](std::int64_t id) -> SurfaceWay* {
            const std::size_t wi = way_index(id);
            return wi < nways ? &sw[wi] : nullptr;
        });
    }
    for (auto& w : sw) {
        for (auto* c : {&w.start, &w.end}) c->claim_m = std::max(c->relax_m, c->nose_m) + c->taper_m;
        w.anchored = !w.lane_group && w.length_m > w.start.claim_m + w.end.claim_m;
    }

    // Components (design 2.4): every end at a planned, non-fallback node with a non-Turn link, both ends of every unanchored way, and
    // every rejoining secondary chain with its primary end.
    Dsu d(2 * nways);
    std::vector<char> in_comp(2 * nways, 0);
    std::vector<std::pair<std::size_t, std::int64_t>> end_node;   // (end index, node)
    const auto end_index = [&](const LaneGraphEnd& e, std::vector<std::size_t>& out) {
        const std::size_t wi = way_index(e.way_id);
        if (wi >= nways) return;
        if (e.ref == 0) out.push_back(2 * wi);
        else if (e.ref + 1 == g.ways[wi].node_ids.size()) out.push_back(2 * wi + 1);
        else { out.push_back(2 * wi); out.push_back(2 * wi + 1); d.unite(2 * wi, 2 * wi + 1); }   // passes through
    };
    for (const auto& [id, ng] : cache) {
        if (!planned(id, ng) || is_fb(id)) continue;
        std::vector<std::size_t> ends;
        for (const auto& l : ng.links) {
            if (l.kind == LaneLinkKind::Turn) continue;
            for (const auto& e : ng.ends) if (e.way_id == l.from.way_id || e.way_id == l.to.way_id) end_index(e, ends);
        }
        for (const auto x : ends) { d.unite(ends.front(), x); in_comp[x] = 1; end_node.push_back({x, id}); }
    }
    for (const auto& si : plan.intervals) {
        if (!live(si) || (!si.rejoin && !si.to_junction)) continue;
        std::vector<std::size_t> ends;
        end_index(si.primary, ends);
        for (const auto w : si.secondary_ways) if (const auto wi = way_index(w); wi < nways) { ends.push_back(2 * wi); ends.push_back(2 * wi + 1); }
        for (const auto x : ends) { d.unite(ends.front(), x); in_comp[x] = 1; }
    }
    // coverage edge: a way end at an outside node is a component seed of its own and is truncated (never united with the other
    // ways ending there: the node is no junction)
    std::vector<char> outside_end(2 * nways, 0);
    if (!outside.empty())
        for (std::size_t i = 0; i < nways; ++i) {
            const auto& ids = g.ways[i].node_ids;
            if (ids.empty()) continue;
            for (const std::size_t x : {2 * i, 2 * i + 1}) {
                const std::int64_t node = x % 2 == 0 ? ids.front() : ids.back();
                if (!is_outside(node)) continue;
                outside_end[x] = in_comp[x] = 1;
                plan.outside_coverage_nodes.push_back(node);
            }
        }
    std::sort(plan.outside_coverage_nodes.begin(), plan.outside_coverage_nodes.end());
    plan.outside_coverage_nodes.erase(std::unique(plan.outside_coverage_nodes.begin(), plan.outside_coverage_nodes.end()), plan.outside_coverage_nodes.end());
    for (std::size_t i = 0; i < nways; ++i) {
        if (!in_comp[2 * i] && !in_comp[2 * i + 1]) continue;
        if (!sw[i].anchored) { d.unite(2 * i, 2 * i + 1); in_comp[2 * i] = in_comp[2 * i + 1] = 1; }
    }
    std::map<std::size_t, SurfaceComponent> comps;
    std::map<std::size_t, bool> any;
    for (std::size_t x = 0; x < 2 * nways; ++x) {
        if (!in_comp[x]) continue;
        const std::size_t r = d.find(x), wi = x / 2;
        auto& c = comps[r];
        const std::int64_t id = g.ways[wi].osm_id;
        c.ways.push_back(id);
        c.truncated = c.truncated || sw[wi].truncated || outside_end[x];
        c.outside_coverage = c.outside_coverage || outside_end[x];
        const auto& cl = x % 2 == 0 ? sw[wi].start : sw[wi].end;
        add_claimed(geom[wi], x % 2 == 0, sw[wi].anchored ? cl.claim_m : -1.0, c, any[r]);
    }
    for (const auto& [x, node] : end_node) comps[d.find(x)].nodes.push_back(node);
    for (auto& [r, c] : comps) {
        std::sort(c.ways.begin(), c.ways.end()); c.ways.erase(std::unique(c.ways.begin(), c.ways.end()), c.ways.end());
        std::sort(c.nodes.begin(), c.nodes.end()); c.nodes.erase(std::unique(c.nodes.begin(), c.nodes.end()), c.nodes.end());
        // the id: the smallest node id (every node lies in exactly one component: all its non-Turn ends are united); a component
        // without a node (none is expected) keeps the negated smallest way id so it can never collide with a node id
        c.id = c.nodes.empty() ? -c.ways.front() : c.nodes.front();
        const double dx = c.max_x - c.min_x, dy = c.max_y - c.min_y;
        c.extent_m = std::sqrt(dx * dx + dy * dy);
        if (c.truncated) c.fallback = SurfaceFallback::Truncated;
        else if (static_cast<std::int64_t>(c.ways.size()) > rules.component_max_ways) c.fallback = SurfaceFallback::OverWays;
        else if (c.extent_m > static_cast<double>(rules.component_max_extent_m)) c.fallback = SurfaceFallback::OverExtent;
        plan.components.push_back(c);
    }
    std::sort(plan.components.begin(), plan.components.end(), [](const SurfaceComponent& a, const SurfaceComponent& b) { return a.id < b.id; });
    for (const auto& c : plan.components) for (const auto w : c.ways) sw[way_index(w)].component = c.id;
    for (const auto& w : sw) if (w.component != 0) plan.ways.push_back(w);
    return plan;
}
namespace {
double way_length_m(const RoadGraph& g, const RoadGraphWay& w) {
    double len = 0.0;
    const RoadGraphNode* prev = nullptr;
    for (const auto nid : w.node_ids) {
        const auto* n = find_node(g, nid);
        if (n && prev) {
            const double dx = mm(n->position.x - prev->position.x), dy = mm(n->position.y - prev->position.y);
            len += std::sqrt(dx * dx + dy * dy);
        }
        if (n) prev = n;
    }
    return len;
}
} // namespace

std::vector<std::uint8_t> aux_lane_bands(const RoadReferenceBuilder& b, std::int64_t way_id, const SurfacePlanRules& rules,
                                         const std::function<const NodeLaneGraph&(std::int64_t)>& graph_of) {
    std::vector<std::uint8_t> out;
    const RoadGraph& g = b.graph();
    const auto* way = find_way(g, way_id);
    if (!way || way->node_ids.size() < 2) return out;
    const std::string_view hw = way_tag(*way, "highway");
    if (!rules.aux_lane_group(hw)) return out;
    constexpr std::uint16_t kBad = kLgNotShared | kLgArmNoSection | kLgArmNoDirection | kLgTooManyLanes | kLgAtGrade;
    for (int side = 0; side < 2; ++side) {
        // (band on the way walked onto, band on `way`); on `way` itself every band maps to itself
        std::vector<std::pair<std::uint8_t, std::uint8_t>> track;
        bool identity = true;
        std::int64_t cur = way_id;
        std::uint32_t ref = side == 0 ? 0u : static_cast<std::uint32_t>(way->node_ids.size() - 1);
        double walked = 0.0;
        const auto mapped = [&](std::uint8_t band) -> int {
            if (identity) return band;
            for (const auto& [c, w] : track) if (c == band) return w;
            return -1;
        };
        for (int guard = 0; guard < 64; ++guard) {
            const auto* cw = find_way(g, cur);
            if (!cw || ref >= cw->node_ids.size()) break;
            const NodeLaneGraph& ng = graph_of(cw->node_ids[ref]);
            if (ng.flags & kBad) break;
            if (ng.ends.size() == 2) {
                // a plain degree-2 joint (census "join"): every link Continue, onto a way of the same highway value
                const LaneGraphEnd* other = nullptr;
                for (const auto& e : ng.ends) if (!(e.way_id == cur && e.ref == ref)) other = &e;
                if (!other || other->way_id == cur || ng.links.empty()) break;
                bool plain = true;
                std::vector<std::pair<std::uint8_t, std::uint8_t>> next;
                for (const auto& l : ng.links) {
                    const bool from_cur = l.from.way_id == cur;
                    const Lane& mine = from_cur ? l.from : l.to;
                    const Lane& theirs = from_cur ? l.to : l.from;
                    if (l.kind != LaneLinkKind::Continue || mine.way_id != cur || theirs.way_id != other->way_id) { plain = false; break; }
                    const int w = mapped(mine.band);
                    if (w >= 0) next.push_back({theirs.band, static_cast<std::uint8_t>(w)});
                }
                if (!plain || next.empty()) break;
                const auto* ow = find_way(g, other->way_id);
                if (!ow || ow->node_ids.size() < 2 || way_tag(*ow, "highway") != hw) break;
                if (other->ref != 0 && other->ref + 1 != ow->node_ids.size()) break;
                walked += way_length_m(g, *ow);
                if (walked > static_cast<double>(rules.aux_lane_walk_max_m)) break;
                track = std::move(next);
                identity = false;
                cur = other->way_id;
                ref = other->ref == 0 ? static_cast<std::uint32_t>(ow->node_ids.size() - 1) : 0u;
                continue;
            }
            // census merge.add / fork.drop with the way walked onto as the single arm: the lanes that continue into the
            // secondary arm are the added / dropped ones
            const bool fork = ng.in_arms.size() == 1 && ng.out_arms.size() == 2, merge = ng.out_arms.size() == 1 && ng.in_arms.size() == 2;
            if (!fork && !merge) break;
            const LaneGraphEnd& single = fork ? ng.in_arms.front() : ng.out_arms.front();
            if (single.way_id != cur || single.ref != ref) break;
            std::int64_t sec = 0;
            for (const auto& e : fork ? ng.out_arms : ng.in_arms) if (e.role == CarriagewayRole::Secondary) sec = e.way_id;
            if (sec == 0 || sec == cur) break;
            int cont = 0, taper = 0;
            std::vector<std::uint8_t> found;
            for (const auto& l : ng.links) {
                const Lane& s_lane = fork ? l.to : l.from;
                const Lane& p_lane = fork ? l.from : l.to;
                if (s_lane.way_id != sec) continue;
                if (l.kind != LaneLinkKind::Continue) { ++taper; continue; }
                ++cont;
                if (p_lane.way_id != cur) continue;
                const int w = mapped(p_lane.band);
                if (w >= 0) found.push_back(static_cast<std::uint8_t>(w));
            }
            if (cont > 0 && taper == 0) out.insert(out.end(), found.begin(), found.end());
            break;
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

Result<CrossSectionBase> resolve_lane_cross_section_base(const RoadReferenceBuilder& b, const RoadGraphWay& way, const RoadRules& rr,
                                                         const SurfacePlanRules& rules,
                                                         const std::function<const NodeLaneGraph&(std::int64_t)>& graph_of) {
    auto base = resolve_cross_section_base(way, rr);
    if (!base || !base->xs) return base;
    const auto* grp = rules.aux_lane_group(way_tag(way, "highway"));
    if (!grp) return base;
    const auto bands = aux_lane_bands(b, way.osm_id, rules, graph_of);
    if (bands.empty()) return base;
    auto& xs = *base->xs;
    std::size_t first = xs.bands.size(), last = 0;
    for (std::size_t i = 0; i < xs.bands.size(); ++i) if (xs.bands[i].counted) { first = std::min(first, i); last = i; }
    for (const auto band : bands) {
        // the anchor band is skipped: a width change there would move the boundary to the through lanes (ROADS 2026-11-26, 2)
        if (band >= xs.bands.size() || !xs.bands[band].counted || band == xs.anchor.band) continue;
        auto& lane = xs.bands[band];
        if (lane.provenance.width == Provenance::Inferred) lane.width_mm = grp->lane_mm;
        // the shoulder outward of an outermost counted lane, when it is a class default (no shoulder tag)
        if (first == last) continue;
        const std::size_t side = band == last ? band + 1 : (band == first && band > 0 ? band - 1 : xs.bands.size());
        if (side < xs.bands.size() && xs.bands[side].kind == LaneKind::Shoulder && xs.bands[side].provenance.kind == Provenance::Inferred)
            xs.bands[side].width_mm = grp->shoulder_mm;
    }
    return base;
}
} // namespace g2m
