#include "g2m/layer/road_lane_serving.h"
#include <algorithm>
#include <cmath>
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
std::int64_t ServedLaneSurfaces::component_of(std::int64_t way_id) const noexcept {
    const auto it = std::lower_bound(way_component.begin(), way_component.end(), way_id, [](const auto& p, std::int64_t id) { return p.first < id; });
    return it != way_component.end() && it->first == way_id ? it->second : 0;
}
const LaneComponentRecord* ServedLaneSurfaces::component(std::int64_t id) const noexcept {
    const auto it = std::lower_bound(components.begin(), components.end(), id, [](const LaneComponentRecord& c, std::int64_t x) { return c.id < x; });
    return it != components.end() && it->id == id ? &*it : nullptr;
}

Result<ServedLaneSurfaces> solve_lane_surfaces(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneSurfaceRules& rules) {
    const auto& lg = rules.lane_graph_rules();
    const auto& sr = rules.surface_rules();
    const auto& pr = rules.profile_rules();
    const auto plan = plan_road_surfaces(builder, road_rules, lg, sr);
    LaneProfileSolver solver(builder, road_rules, lg, sr, pr, plan);
    const MergedProfiles mp = solve_components(solver, plan, sr, pr);
    ServedLaneSurfaces out;
    for (std::size_t i = 0; i < mp.components.size(); ++i) {
        const auto& c = mp.components[i];
        const auto& cp = mp.profiles[i];
        out.components.push_back({c.id, cp.fallback});
        for (const auto w : c.ways) out.way_component.push_back({w, c.id});
        if (cp.fallback != ProfileFallback::None) continue;
        const std::vector<std::int64_t> closed = solver.junction_nodes(cp);
        ComponentMarkings mk = solver.markings(c, cp, rules.marking_table());
        for (const auto& p : cp.ways) {
            ServedLaneWay sw;
            sw.way_id = p.way_id; sw.component = c.id; sw.profile = p;
            sw.open = solver.served_open(p.way_id, closed);
            for (auto& b : mk.boundaries) if (b.way_id == p.way_id) sw.boundaries.push_back(std::move(b));
            out.ways.push_back(std::move(sw));
        }
        for (auto& g : mk.gores) out.gores.push_back(std::move(g));
    }
    std::sort(out.way_component.begin(), out.way_component.end());
    std::sort(out.ways.begin(), out.ways.end(), [](const ServedLaneWay& a, const ServedLaneWay& b) { return a.way_id < b.way_id; });
    std::sort(out.gores.begin(), out.gores.end(), [](const GoreArea& a, const GoreArea& b) {
        return a.node_id != b.node_id ? a.node_id < b.node_id : a.secondary_way < b.secondary_way; });
    for (std::size_t i = 1; i < out.way_component.size(); ++i)
        if (out.way_component[i].first == out.way_component[i - 1].first) return bad("a way in two components");
    for (auto& w : out.ways)
        std::sort(w.boundaries.begin(), w.boundaries.end(), [](const BoundaryMarkings& a, const BoundaryMarkings& b) { return a.boundary < b.boundary; });
    return out;
}

Result<LaneSurfaceRecord> lane_surface_record(const ServedLaneWay& way, double cut_m, double length_m, const LaneSurfaceLimits& L) {
    LaneSurfaceRecord r;
    r.component = way.component;
    r.offset = cut_parts(way.profile.offset, cut_m, length_m, L);
    for (const auto& band : way.profile.width) r.width.push_back(cut_parts(band, cut_m, length_m, L));
    const auto q = [](double metres, std::int64_t step) { return std::llround(metres * 1000.0 / static_cast<double>(step)) * step; };
    const std::int64_t len_mm = q(length_m, L.station_step_mm);
    for (const auto& o : way.open) {
        const double a = std::max(o.from_m - cut_m, 0.0), b = std::min(o.to_m - cut_m, length_m);
        if (!(b > a)) continue;
        LaneOpenRecord rec; rec.left = o.left;
        rec.from_mm = std::clamp<std::int64_t>(q(a, L.station_step_mm), 0, len_mm);
        rec.to_mm = std::clamp<std::int64_t>(q(b, L.station_step_mm), 0, len_mm);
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

} // namespace g2m
