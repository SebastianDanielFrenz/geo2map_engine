// ribbon_census: one arm's lateral layout at a merge node on S's normal (the E record, spots.cpp) and the landing lane gap
// measured on that cross line (ROADS stage 16: the LC record's at-node criterion, refusals.cpp). Census tool only.
#pragma once

#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_geom_tile.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace census {

using namespace g2m;

// One arm's lateral layout at the node, in the node frame (origin o, unit normal n pointing left of S).
struct ArmAtNode {
    bool ok = false;
    double lane_l = 0, lane_r = 0, bed_l = 0, bed_r = 0;   // counted-lane span and road bed (ribbon span_at), node frame
    std::vector<double> bounds;                            // every counted-lane boundary incl. the outer two, node frame
    std::vector<double> drawn;                             // the boundaries the shader draws: equal division of the span
    int lanes = 0;
    double nrx = 0, nry = 0;                               // the arm's own cross-line normal at the node
    double px = 0, py = 0;                                 // the arm's reference point at the node
    double half_l = 0, half_r = 0, bedd_l = 0, bedd_r = 0; // own frame: lane / bed edge distance from the counted-lane centre
    std::int32_t lane_ramp_mm = 0;                         // length of the first counted band's width ramp at this end
};
inline ArmAtNode arm_at_node(const RoadGeomEntry& en, bool at_end, double ox, double oy, double nx, double ny) {
    ArmAtNode a;
    if (!en.cross_section || !en.profile) return a;
    const auto& xs = *en.cross_section;
    const std::size_t nb = xs.bands.size();
    if (nb == 0 || nb > 32) return a;
    const double s = at_end ? en.profile->reference.length_m : 0.0;
    const auto p = en.profile->reference.at(s);
    if (!p) return a;
    std::array<double, 33> t{};
    if (!xs.boundaries_at(s, std::span<double>(t.data(), nb + 1))) return a;
    const double sh = std::sin(p->heading), ch = std::cos(p->heading);
    const auto proj = [&](double tt) { return (p->x - sh * tt - ox) * nx + (p->y + ch * tt - oy) * ny; };
    // counted lanes as the ribbon draws them (span_at): their extent, the bed around them
    double left = -1e9, right = 1e9;
    for (std::size_t i = 0; i < nb; ++i)
        if (xs.bands[i].counted) {
            left = std::max(left, t[i]); right = std::min(right, t[i + 1]);
            if (t[i] - t[i + 1] > 1e-6) { a.bounds.push_back(proj(t[i])); a.bounds.push_back(proj(t[i + 1])); ++a.lanes; }
        }
    const auto fp = carve_footprint(xs, s);
    // a taper lands R at counted width 0 (left == right, ROADS 6r): an exact point, not a missing arm
    if (left < right) { left = fp.carriageway_left; right = fp.carriageway_right; }
    if (!(left >= right)) return a;
    const double bl = std::max(fp.roadbed_left, left), br = std::min(fp.roadbed_right, right);
    const double pl = proj(left), pr = proj(right), qbl = proj(bl), qbr = proj(br);
    a.lane_l = std::max(pl, pr); a.lane_r = std::min(pl, pr);
    a.bed_l = std::max(qbl, qbr); a.bed_r = std::min(qbl, qbr);
    a.nrx = -sh; a.nry = ch; a.px = p->x; a.py = p->y;
    const double c = 0.5 * (left + right);
    a.half_l = left - c; a.half_r = c - right; a.bedd_l = bl - c; a.bedd_r = c - br;
    for (std::size_t i = 0; i < nb; ++i)
        if (xs.bands[i].counted) { a.lane_ramp_mm = (at_end ? xs.bands[i].end : xs.bands[i].start).length_mm; break; }
    std::sort(a.bounds.begin(), a.bounds.end());
    a.bounds.erase(std::unique(a.bounds.begin(), a.bounds.end(), [](double x, double y) { return std::abs(x - y) < 1e-6; }), a.bounds.end());
    if (a.lanes > 0)
        for (int k = 0; k <= a.lanes; ++k) a.drawn.push_back(a.lane_r + (a.lane_l - a.lane_r) * k / a.lanes);
    a.ok = true;
    return a;
}
// ROADS stage 16: R's facing lane-edge gap to T's counted lanes on S's normal at the node (positive: apart), as the E record
// computes it. `s_end` etc.: whether the node is that entry's end.
inline std::optional<double> node_lane_gap(const RoadGeomEntry& sn, bool s_end, const RoadGeomEntry& tn, bool t_end,
                                           const RoadGeomEntry& rn, bool r_end) {
    if (!sn.profile) return std::nullopt;
    const auto sp = sn.profile->reference.at(s_end ? sn.profile->reference.length_m : 0.0);
    if (!sp) return std::nullopt;
    const double nx = -std::sin(sp->heading), ny = std::cos(sp->heading);
    const auto at = arm_at_node(tn, t_end, sp->x, sp->y, nx, ny), ar = arm_at_node(rn, r_end, sp->x, sp->y, nx, ny);
    if (!at.ok || !ar.ok) return std::nullopt;
    const bool r_left = (ar.lane_l + ar.lane_r) > (at.lane_l + at.lane_r);
    return r_left ? ar.lane_r - at.lane_l : at.lane_r - ar.lane_l;
}

} // namespace census
