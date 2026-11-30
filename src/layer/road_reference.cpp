#include "g2m/layer/road_reference.h"
#include "g2m/layer/road_attributes.h"
#include "g2m/layer/road_graph_tile.h"
#include "g2m/core/det_math.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
namespace g2m {
namespace {
struct Knot { geom::PointMm p; std::uint32_t index; bool junction = false; };
// End headings fixed by a degree-two way join (shared bisector), nullopt = extrapolate.
// start_turn/end_turn: the join's total break, |angle| between the two raw end segments that meet there (both sides
// compute it from the same two directions, so they reach the same small/large decision).
struct JoinHeadings { std::optional<double> start, end; double start_turn = 0, end_turn = 0; };
struct Direction { double x = 0, y = 0, length = 0; };
Direction direction(geom::PointMm a, geom::PointMm b) {
    const auto dx = (b.x - a.x) / 1000.0, dy = (b.y - a.y) / 1000.0;
    const auto length = det::sqrt(dx * dx + dy * dy); return {dx / length, dy / length, length};
}
// The interior-knot rule: the incoming heading plus the turn angle weighted by
// l0 / (l0 + l1). Both stretches of a way join call this with the same operands
// in travel order, so a continuing neighbour gets a bit-identical heading.
std::optional<double> bisector_heading(const Direction& in, const Direction& out) {
    const auto x = in.x + out.x, y = in.y + out.y;
    if (x * x + y * y < 1e-12) return std::nullopt;
    const auto angle = det::atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y);
    return det::atan2(in.y, in.x) + angle * in.length / (in.length + out.length);
}
double turn_angle(const Direction& in, const Direction& out) {
    return std::fabs(det::atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y));
}
// How fit_geometry treats the chord bound. Default: the chord of each knot pair, a violation takes the rounded fallback.
struct CorridorCheck {
    // The hard corridor (ReferenceFitLimits::hard_corridor_m) with moved knots: the bound is checked against the OSM polyline
    // these knots came from (same indices), not against the moved knots' chords.
    const std::vector<Knot>* raw = nullptr;
    // An interior-junction attempt: a chord violation fails ("road reference: corridor") instead of rounding, so the
    // caller can drop the smoothed junction heading and refit.
    bool fail_on_violation = false;
    // The hard corridor (ROADS order and ruling 2026-11-25): the rounded fallback meets a join heading at a line end with one
    // clothoid transition onto the end segment, inside chord_bound of the raw OSM line, at the largest radius that fits. Below
    // the class radius a break of at most ReferenceFitLimits::join_floor_break_deg stays (join_small_breaks_kept); a larger one
    // takes the transition down to the 1 m floor; none fits -> the break is kept and counted (join_heading_breaks). Off for
    // the served fits (encoding 10 unchanged).
    bool honour_joins = false;
};
// Distance from (px, py) to the segment (ax, ay)-(bx, by), metres.
double point_segment_distance(double px, double py, double ax, double ay, double bx, double by) {
    const auto dx = bx - ax, dy = by - ay, norm = dx * dx + dy * dy;
    const auto t = norm > 0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / norm, 0.0, 1.0) : 0.0;
    const auto ex = px - (ax + t * dx), ey = py - (ay + t * dy);
    return det::sqrt(ex * ex + ey * ey);
}
Result<RoadReferenceLine> fit_geometry(const std::vector<Knot>& knots, bool closed, std::int64_t id,
    double radius, double deviation, const ReferenceFitLimits& limits, std::size_t coincident_pairs,
    const JoinHeadings& joins, double chord_bound, const CorridorCheck& check = {}) {
    RoadReferenceLine out; out.way_id = id; out.coincident_pairs = coincident_pairs;
    std::vector<double> headings(knots.size());
    const auto unit = [&](std::size_t a, std::size_t b) {
        const auto dx = (knots[b].p.x - knots[a].p.x) / 1000.0, dy = (knots[b].p.y - knots[a].p.y) / 1000.0;
        const auto length = det::sqrt(dx * dx + dy * dy); return std::pair{dx / length, dy / length};
    };

    for (std::size_t i = 0; i < knots.size(); ++i) {
        auto incoming = i ? unit(i - 1, i) : closed ? unit(knots.size() - 2, knots.size() - 1) : unit(0, 1);
        auto outgoing = i + 1 < knots.size() ? unit(i, i + 1) : closed ? unit(0, 1) : incoming;
        const auto x = incoming.first + outgoing.first, y = incoming.second + outgoing.second;
        if (x * x + y * y < 1e-12) return make_error(ErrorCode::Malformed, "road reference: reversing tangent");
        headings[i] = det::atan2(y, x);
        if (closed || (i && i + 1 < knots.size())) {
            const auto previous = i ? i - 1 : knots.size() - 2;
            const auto current = i + 1 == knots.size() ? std::size_t{0} : i;
            const auto length = [&](std::size_t a, std::size_t b) {
                const auto dx = (knots[b].p.x - knots[a].p.x) / 1000.0, dy = (knots[b].p.y - knots[a].p.y) / 1000.0;
                return det::sqrt(dx * dx + dy * dy);
            };
            const auto l0 = length(previous, previous + 1), l1 = length(current, current + 1);
            const auto angle = det::atan2(incoming.first * outgoing.second - incoming.second * outgoing.first,
                incoming.first * outgoing.first + incoming.second * outgoing.second);
            headings[i] = det::atan2(incoming.second, incoming.first) + angle * l0 / (l0 + l1);
        }
    }
    if (!closed && knots.size() >= 3) {
        const auto extrapolate = [&](std::size_t first, bool end) {
            const auto a = unit(first, first + 1), b = unit(first + 1, first + 2);
            const auto angle = det::atan2(a.first * b.second - a.second * b.first, a.first * b.first + a.second * b.second);
            const auto distance = [&](std::size_t i) {
                const auto dx = (knots[i + 1].p.x - knots[i].p.x) / 1000.0, dy = (knots[i + 1].p.y - knots[i].p.y) / 1000.0;
                return det::sqrt(dx * dx + dy * dy);
            };
            const auto l0 = distance(first), l1 = distance(first + 1);
            return end ? det::atan2(b.second, b.first) + angle * l1 / (l0 + l1)
                : det::atan2(a.second, a.first) - angle * l0 / (l0 + l1);
        };
        headings.front() = extrapolate(0, false); headings.back() = extrapolate(knots.size() - 3, true);
    }
    if (!closed) {
        if (joins.start) headings.front() = *joins.start;
        if (joins.end) headings.back() = *joins.end;
    }
    const auto rounded = [&]() -> Result<RoadReferenceLine> {
        struct Corner { double trim = 0, angle = 0, entry_x = 0, entry_y = 0, exit_x = 0, exit_y = 0, heading = 0; };
        std::vector<Corner> corners(knots.size());
        std::vector<RoadReferenceLine::RelaxedCorner> relaxed_corners;
        for (std::size_t i = 0; i < knots.size(); ++i) {
            auto& c = corners[i];
            c.entry_x = c.exit_x = knots[i].p.x / 1000.0; c.entry_y = c.exit_y = knots[i].p.y / 1000.0;
            // Stage 12-2: the end knots are never rounded, a closed loop's shared node included. Rounding it put the line's
            // start and end on that corner's arc exit, `trim` metres off the anchor node the tile keeps (0.7-1.4 m seen).
            if (!i || i + 1 == knots.size()) continue;
            const auto incoming = unit(i - 1, i);
            const auto outgoing = unit(i, i + 1);
            c.heading = det::atan2(incoming.second, incoming.first);
            c.angle = det::atan2(incoming.first * outgoing.second - incoming.second * outgoing.first,
                incoming.first * outgoing.first + incoming.second * outgoing.second);
            const auto angle = std::fabs(c.angle);
            if (angle < 1e-8) { c.angle = 0; continue; }
            const double fillet_deviation = angle >= det::kPi - 1e-6 ? 0.0 : radius * (1 / det::cos(angle / 2) - 1);
            if (angle >= det::kPi - 1e-6 || fillet_deviation > deviation + 1e-10) {
                // ROADS item 15: only the builder's last-resort pass takes a corner past the corridor, up to corner_last_resort_m
                if (angle >= det::kPi - 1e-6 || !limits.corner_last_resort_pass || fillet_deviation > limits.corner_last_resort_m + 1e-10)
                    return make_error(ErrorCode::LimitExceeded, "road reference: rounded corner corridor");
                relaxed_corners.push_back({knots[i].p.x / 1000.0, knots[i].p.y / 1000.0, angle * 180.0 / det::kPi, fillet_deviation});
            }
            c.trim = radius * det::tan(angle / 2);
            c.entry_x -= incoming.first * c.trim; c.entry_y -= incoming.second * c.trim;
            c.exit_x += outgoing.first * c.trim; c.exit_y += outgoing.second * c.trim;
        }
        RoadReferenceLine result; result.way_id = id; result.coincident_pairs = out.coincident_pairs;
        result.relaxed_corners = std::move(relaxed_corners);
        // End transitions onto the join headings (hard corridor only).
        struct Transition { double length = 0; std::optional<geom::Clothoid> curve; };
        Transition ends[2];
        const auto segment_length = [&](std::size_t i) {
            const auto dx = (knots[i + 1].p.x - knots[i].p.x) / 1000.0, dy = (knots[i + 1].p.y - knots[i].p.y) / 1000.0;
            return det::sqrt(dx * dx + dy * dy);
        };
        // ROADS ruling 2026-11-25: the largest radius that fits (every length up to `available`, the 1 m floor); taken when it
        // reaches the class radius, or when the break it removes is above join_floor_break_deg. Otherwise the small break stays.
        enum class JoinOutcome { Transition, SmallBreak, Break };
        const auto transition = [&](bool at_end, double join_heading, double join_turn, double available, RoadReferenceLine::JoinEnd& info,
                                    Transition& out_t) -> JoinOutcome {
            const std::size_t i0 = at_end ? knots.size() - 2 : 0;
            const auto seg = unit(i0, i0 + 1);
            const double seg_heading = det::atan2(seg.second, seg.first);
            info.join = true;
            info.join_break_rad = join_turn;
            info.break_rad = std::fabs(std::remainder(join_heading - seg_heading, 2 * det::kPi));
            if (info.break_rad < 1e-12) return JoinOutcome::Transition;
            const auto& node = knots[at_end ? knots.size() - 1 : 0].p;
            const double nx = node.x / 1000.0, ny = node.y / 1000.0;
            const auto& raw = check.raw ? *check.raw : knots;
            const std::size_t j0 = at_end ? (raw.size() >= 3 ? raw.size() - 3 : 0) : 0;
            const std::size_t j1 = at_end ? raw.size() - 2 : std::min<std::size_t>(1, raw.size() - 2);
            std::optional<Transition> best; double best_k = 0;
            for (double length = 0.05; length <= available + 1e-12; length *= 1.25) {
                const double px = at_end ? nx - seg.first * length : nx + seg.first * length;
                const double py = at_end ? ny - seg.second * length : ny + seg.second * length;
                const auto curve = at_end ? geom::fit_clothoid(px, py, seg_heading, nx, ny, join_heading)
                                          : geom::fit_clothoid(nx, ny, join_heading, px, py, seg_heading);
                if (!curve) continue;
                const auto curvature = std::max(std::fabs(curve->curvature0),
                    std::fabs(curve->curvature0 + curve->curvature_rate * curve->length));
                if (curvature > 1.0 + 1e-12 || curve->length > 4 * length) continue;   // the 1 m floor
                if (best && curvature >= best_k) continue;
                const auto step = std::min(0.5, curvature > 1e-14 ? det::sqrt(8 * 0.01 / curvature) : 0.5);
                const auto count = static_cast<std::size_t>(std::max(1.0, std::ceil(curve->length / step)));
                const auto interval = curve->length / static_cast<double>(count);
                const auto allowance = curvature * interval * interval / 8;
                bool inside = true;
                for (std::size_t sample = 0; sample <= count && inside; ++sample) {
                    const auto pose = curve->at(curve->length * static_cast<double>(sample) / static_cast<double>(count));
                    if (!pose) { inside = false; break; }
                    double d = std::numeric_limits<double>::infinity();
                    for (std::size_t j = j0; j <= j1 && j + 1 < raw.size(); ++j)
                        d = std::min(d, point_segment_distance(pose->x, pose->y, raw[j].p.x / 1000.0, raw[j].p.y / 1000.0,
                                                               raw[j + 1].p.x / 1000.0, raw[j + 1].p.y / 1000.0));
                    if (d + allowance > chord_bound) inside = false;
                }
                if (inside) { best = Transition{length, *curve}; best_k = curvature; }
            }
            const bool small = join_turn <= limits.join_floor_break_deg * det::kPi / 180.0;   // the join's total break
            if (best && (best_k <= 1 / radius + 1e-12 || !small)) {
                out_t = *best;
                info.transition_length_m = best->length;
                info.transition_radius_m = best_k > 1e-14 ? 1 / best_k : 0;
                return JoinOutcome::Transition;
            }
            return small ? JoinOutcome::SmallBreak : JoinOutcome::Break;
        };
        const auto count_join = [&](JoinOutcome o) {
            if (o == JoinOutcome::SmallBreak) ++result.join_small_breaks_kept;
            else if (o == JoinOutcome::Break) ++result.join_heading_breaks;
        };
        if (check.honour_joins && !closed) {
            const std::size_t last = knots.size() - 2;
            double available0 = segment_length(0) - (knots.size() > 2 ? corners[1].trim : 0.0);
            if (joins.start) count_join(transition(false, *joins.start, joins.start_turn, available0, result.join_end[0], ends[0]));
            double available1 = segment_length(last) - (knots.size() > 2 ? corners[last].trim : ends[0].length);
            if (joins.end) count_join(transition(true, *joins.end, joins.end_turn, available1, result.join_end[1], ends[1]));
        }
        const auto append = [&](std::uint32_t index, std::uint32_t piece, const geom::Clothoid& curve) -> Result<void> {
            if (curve.length < 1e-8) return {};
            const auto pose = curve.at(0); if (!pose) return pose.error();
            if (result.length_m + curve.length > limits.max_length_m || result.segments.size() >= limits.max_segments)
                return make_error(ErrorCode::LimitExceeded, "road reference: rounded length/segment budget");
            result.segments.push_back({index, result.length_m, curve, piece}); result.length_m += curve.length; return {};
        };
        for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
            const auto& a = corners[i]; const auto& b = corners[i + 1];
            const auto dx = (knots[i + 1].p.x - knots[i].p.x) / 1000.0;
            const auto dy = (knots[i + 1].p.y - knots[i].p.y) / 1000.0;
            const auto original_length = det::sqrt(dx * dx + dy * dy);
            if (a.trim + b.trim > original_length + 1e-10)
                return make_error(ErrorCode::LimitExceeded, "road reference: overlapping rounded corners");
            const auto heading = det::atan2(dy, dx);
            const double lead = i == 0 ? ends[0].length : 0.0, tail = i + 2 == knots.size() ? ends[1].length : 0.0;
            if (i == 0 && ends[0].curve) {
                const auto t = append(knots[i].index, 1, *ends[0].curve); if (!t) return t.error();
            }
            const auto straight = append(knots[i].index, 0,
                {a.exit_x + dx / original_length * lead, a.exit_y + dy / original_length * lead, heading,
                 std::max(0.0, original_length - a.trim - b.trim - lead - tail), 0, 0});
            if (!straight) return straight.error();
            if (i + 2 == knots.size() && ends[1].curve) {
                const auto t = append(knots[i].index, 1, *ends[1].curve); if (!t) return t.error();
            }
            if (b.angle != 0) {
                const auto arc = append(knots[i].index, 1,
                    {b.entry_x, b.entry_y, b.heading, radius * std::fabs(b.angle), b.angle > 0 ? 1 / radius : -1 / radius, 0});
                if (!arc) return arc.error();
            }
        }
        if (result.segments.empty()) return make_error(ErrorCode::Malformed, "road reference: empty rounded line");
        return result;
    };
    std::size_t corridor_work = 0;
    for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
        const auto& a = knots[i].p; const auto& b = knots[i + 1].p;
        const auto curve = geom::fit_clothoid(a.x / 1000.0, a.y / 1000.0, headings[i], b.x / 1000.0, b.y / 1000.0, headings[i + 1]);
        if (!curve) return rounded();
        if (out.length_m + curve->length > limits.max_length_m)
            return make_error(ErrorCode::LimitExceeded, "road reference: length budget");
        const auto curvature = std::max(std::fabs(curve->curvature0),
            std::fabs(curve->curvature0 + curve->curvature_rate * curve->length));
        if (curvature > 1 / radius + 1e-12)
            return rounded();
        if (curvature > 1e-14) {
            // The deviation between a twice-differentiable unit-speed curve
            // and endpoint linear interpolation is bounded between samples by
            // max_curvature * step^2 / 8. Certify the entire corridor.
            const auto step = std::min(2.0, det::sqrt(8 * limits.max_bow_m / (100 * curvature)));
            const auto count_d = std::ceil(curve->length / step);
            if (count_d > 1000000) return make_error(ErrorCode::LimitExceeded, "road reference: corridor work budget");
            const auto count = static_cast<std::size_t>(std::max(1.0, count_d));
            if (count + 1 > 100000 - corridor_work)
                return make_error(ErrorCode::LimitExceeded, "road reference: total corridor work budget");
            corridor_work += count + 1;
            const auto interval = curve->length / count;
            const auto allowance = curvature * interval * interval / 8;
            for (std::size_t sample = 0; sample <= count; ++sample) {
                const auto t = static_cast<double>(sample) / count;
                const auto pose = curve->at(t * curve->length); if (!pose) return pose.error();
                const auto dx = pose->x - (a.x / 1000.0 + (b.x - a.x) / 1000.0 * t);
                const auto dy = pose->y - (a.y / 1000.0 + (b.y - a.y) / 1000.0 * t);
                if (det::sqrt(dx * dx + dy * dy) + allowance > limits.max_bow_m)
                    return rounded();
                // The curve itself must stay near the chord the mapper drew (perpendicular, not at the same parameter).
                double chord_d = point_segment_distance(pose->x, pose->y, a.x / 1000.0, a.y / 1000.0, b.x / 1000.0, b.y / 1000.0);
                if (check.raw) {   // moved knots: distance to the OSM segments next to this pair (a knot moves within its two)
                    const auto& raw = *check.raw;
                    chord_d = std::numeric_limits<double>::infinity();
                    for (std::size_t j = i > 0 ? i - 1 : 0; j <= i + 1 && j + 1 < raw.size(); ++j)
                        chord_d = std::min(chord_d, point_segment_distance(pose->x, pose->y, raw[j].p.x / 1000.0, raw[j].p.y / 1000.0,
                                                                           raw[j + 1].p.x / 1000.0, raw[j + 1].p.y / 1000.0));
                }
                if (chord_bound > 0 && chord_d + allowance > chord_bound)
                    return check.fail_on_violation ? Result<RoadReferenceLine>(make_error(ErrorCode::LimitExceeded, "road reference: corridor")) : rounded();
            }
        }
        out.segments.push_back({knots[i].index, out.length_m, *curve}); out.length_m += curve->length;
        if (out.length_m > limits.max_length_m) return make_error(ErrorCode::LimitExceeded, "road reference: length budget");
    }
    return out;
}
}

namespace {
Result<RoadReferenceLine> fit_shape(const std::vector<Knot>& knots, bool closed, std::int64_t id,
    double radius, double deviation, const ReferenceFitLimits& limits, std::size_t coincident_pairs,
    const JoinHeadings& joins, double chord_bound, bool hard = false, bool fail_on_violation = false) {
    auto original = fit_geometry(knots, closed, id, radius, deviation, limits, coincident_pairs, joins, chord_bound, {nullptr, fail_on_violation, hard});
    if (original || original.error().code != ErrorCode::LimitExceeded) return original;
    // Smooth only shape vertices. Shared branch nodes and endpoints stay fixed.
    // Each moved vertex remains within half the original corridor; the fitted
    // curve uses the other half, so their Hausdorff bounds compose.

    auto smoothed = knots; bool changed = false;
    const auto budget_mm = deviation * 500;
    const auto distance = [](geom::PointMm a, geom::PointMm b) {
        const auto dx = static_cast<double>(a.x - b.x), dy = static_cast<double>(a.y - b.y);
        return det::sqrt(dx * dx + dy * dy);
    };
    for (int iteration = 0; iteration < 64; ++iteration) {
        auto next = smoothed; bool moved = false;
        for (std::size_t i = 1; i + 1 < smoothed.size(); ++i) {
            if (knots[i].junction) continue;
            const auto& a = smoothed[i - 1].p; const auto& p = smoothed[i].p; const auto& b = smoothed[i + 1].p;
            const auto gap = std::min(distance(a, p), distance(p, b)); if (gap < 4) continue;
            const auto dx = static_cast<double>(b.x - a.x), dy = static_cast<double>(b.y - a.y);
            const auto norm = dx * dx + dy * dy; if (norm == 0) continue;
            const auto t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / norm, 0.0, 1.0);
            double mx = 0.5 * (a.x + t * dx - p.x), my = 0.5 * (a.y + t * dy - p.y);
            const auto step = det::sqrt(mx * mx + my * my);
            if (step > gap * 0.25) { mx *= gap * 0.25 / step; my *= gap * 0.25 / step; }
            double cx = p.x + mx, cy = p.y + my;
            const auto ox = cx - knots[i].p.x, oy = cy - knots[i].p.y;
            const auto displacement = det::sqrt(ox * ox + oy * oy);
            if (displacement > budget_mm) {
                if (budget_mm <= 1) continue;
                cx = knots[i].p.x + ox * (budget_mm - 1) / displacement;
                cy = knots[i].p.y + oy * (budget_mm - 1) / displacement;
            }
            const geom::PointMm candidate{std::llround(cx), std::llround(cy)};
            if (candidate == p || candidate == a || candidate == b || distance(candidate, knots[i].p) > budget_mm) continue;
            next[i].p = candidate; moved = true;
        }
        if (!moved) break;
        // Quantisation must not create a zero-length segment.
        bool valid = true;
        for (std::size_t i = 1; i < next.size(); ++i) if (next[i].p == next[i - 1].p) valid = false;
        if (!valid) break;
        smoothed = std::move(next); changed = true;
    }
    if (!changed) return original;
    // The hard corridor (ROADS ruling X3ts): the full bound, checked against the OSM polyline the vertices came from.
    if (hard) return fit_geometry(smoothed, closed, id, radius, deviation * 0.5, limits, coincident_pairs, joins, chord_bound, {&knots, fail_on_violation, true});
    // The smoothed vertices moved at most half the corridor from the original ones: the chord bound loses that much.
    return fit_geometry(smoothed, closed, id, radius, deviation * 0.5, limits, coincident_pairs, joins,
        chord_bound > 0 ? std::max(chord_bound - deviation * 0.5, 0.05) : 0.0);
}
}
Result<geom::CurvePose> RoadReferenceLine::at(double station) const {
    if (!std::isfinite(station) || station < 0 || station > length_m || segments.empty())
        return make_error(ErrorCode::InvalidArgument, "road reference: station outside line");
    auto it = std::upper_bound(segments.begin(), segments.end(), station,
        [](auto value, const auto& segment) { return value < segment.station_m; });
    if (it == segments.begin()) return make_error(ErrorCode::Malformed, "road reference: invalid station ordering");
    --it; return it->curve.at(std::clamp(station - it->station_m, 0.0, it->curve.length));
}
Result<RoadReferenceBuilder> RoadReferenceBuilder::make(const RoadGraph& graph) {
    const auto valid = validate_road_graph(graph); if (!valid) return valid.error();
    RoadReferenceBuilder out; out.graph_ = &graph; out.incident_begin_.assign(graph.nodes.size() + 1, 0);
    const auto index = [&](auto id) { return out.node_index(id); };
    for (const auto& edge : graph.edges) { ++out.incident_begin_[index(edge.from_node) + 1]; ++out.incident_begin_[index(edge.to_node) + 1]; }
    for (std::size_t i = 0; i < graph.nodes.size(); ++i) out.incident_begin_[i + 1] += out.incident_begin_[i];
    out.incident_edges_.resize(out.incident_begin_.back());
    std::vector<std::uint32_t> fill(out.incident_begin_.begin(), out.incident_begin_.end() - 1);
    for (std::size_t e = 0; e < graph.edges.size(); ++e) {
        out.incident_edges_[fill[index(graph.edges[e].from_node)]++] = static_cast<std::uint32_t>(e);
        out.incident_edges_[fill[index(graph.edges[e].to_node)]++] = static_cast<std::uint32_t>(e);
    }
    return out;
}
std::size_t RoadReferenceBuilder::node_index(std::int64_t id) const {
    const auto& nodes = graph_->nodes;
    const auto it = std::lower_bound(nodes.begin(), nodes.end(), id, [](const auto& node, auto search) { return node.osm_id < search; });
    return it != nodes.end() && it->osm_id == id ? static_cast<std::size_t>(it - nodes.begin()) : nodes.size();
}
std::uint32_t RoadReferenceBuilder::degree(std::int64_t id) const {
    const auto i = node_index(id);
    return i == graph_->nodes.size() ? 0 : incident_begin_[i + 1] - incident_begin_[i];
}
std::vector<RoadNodeArm> RoadReferenceBuilder::arms(std::int64_t id) const {
    std::vector<RoadNodeArm> out;
    const auto ni = node_index(id);
    if (ni == graph_->nodes.size()) return out;
    for (auto k = incident_begin_[ni]; k < incident_begin_[ni + 1]; ++k) {
        const auto& edge = graph_->edges[incident_edges_[k]];
        const bool leaves = edge.from_node == id;
        out.push_back({edge.way_id, leaves ? edge.segment_index : edge.segment_index + 1, leaves});
    }
    return out;
}
Result<std::optional<RoadStretchJoin>> RoadReferenceBuilder::join(std::int64_t id, RoadStretch stretch, bool end) const {
    const auto& graph = *graph_;
    const auto wi = std::lower_bound(graph.ways.begin(), graph.ways.end(), id,
        [](const auto& way, auto search) { return way.osm_id < search; });
    if (wi == graph.ways.end() || wi->osm_id != id) return make_error(ErrorCode::NotFound, "road reference: way absent");
    if (stretch.start_ref >= stretch.end_ref || stretch.end_ref >= wi->node_ids.size())
        return make_error(ErrorCode::InvalidArgument, "road reference: invalid stretch range");
    const auto node = wi->node_ids[end ? stretch.end_ref : stretch.start_ref];
    const auto ni = node_index(node);
    if (ni == graph.nodes.size() || incident_begin_[ni + 1] - incident_begin_[ni] != 2) return std::optional<RoadStretchJoin>{};
    const RoadGraphEdge* other = nullptr; std::size_t own = 0;
    for (auto k = incident_begin_[ni]; k < incident_begin_[ni + 1]; ++k) {
        const auto& edge = graph.edges[incident_edges_[k]];
        if (edge.way_id == id && edge.segment_index >= stretch.start_ref && edge.segment_index < stretch.end_ref) ++own;
        else other = &edge;
    }
    // Two own edges: a closed ring. No own edge cannot happen for a valid stretch.
    if (own != 1 || !other) return std::optional<RoadStretchJoin>{};
    const bool leaves = other->from_node == node;
    return std::optional<RoadStretchJoin>{RoadStretchJoin{other->way_id,
        leaves ? other->segment_index : other->segment_index + 1, leaves}};
}
Result<RoadReferenceLine> fit_road_reference(const RoadGraph& graph, std::int64_t id, const ReferenceFitLimits& limits) {
    const auto builder = RoadReferenceBuilder::make(graph); if (!builder) return builder.error();
    return builder->fit(id, limits);
}
Result<std::vector<RoadStretch>> RoadReferenceBuilder::stretches(std::int64_t id) const {
    const auto& graph = *graph_;
    const auto wi = std::lower_bound(graph.ways.begin(), graph.ways.end(), id,
        [](const auto& way, auto search) { return way.osm_id < search; });
    if (wi == graph.ways.end() || wi->osm_id != id) return make_error(ErrorCode::NotFound, "road reference: way absent");
    std::vector<RoadStretch> out; std::size_t start = 0;
    for (std::size_t end = 1; end < wi->node_ids.size(); ++end) {
        if (end + 1 < wi->node_ids.size() && degree(wi->node_ids[end]) == 2) continue;
        if (out.size() == 100000) return make_error(ErrorCode::LimitExceeded, "road reference: stretch count budget");
        out.push_back({static_cast<std::uint32_t>(start), static_cast<std::uint32_t>(end)}); start = end;
    }
    return out;
}
Result<RoadReferenceLine> RoadReferenceBuilder::fit_stretch(std::int64_t id, RoadStretch stretch, const ReferenceFitLimits& limits) const {
    const auto& graph = *graph_;
    const auto wi = std::lower_bound(graph.ways.begin(), graph.ways.end(), id,
        [](const auto& way, auto search) { return way.osm_id < search; });
    if (wi == graph.ways.end() || wi->osm_id != id) return make_error(ErrorCode::NotFound, "road reference: way absent");
    if (stretch.start_ref >= stretch.end_ref || stretch.end_ref >= wi->node_ids.size())
        return make_error(ErrorCode::InvalidArgument, "road reference: invalid stretch range");
    const auto attrs = resolve_road_attributes(*wi); if (!attrs) return attrs.error();
    const auto radius = limits.min_radius_m == 0 ? attrs->min_horizontal_radius_m : limits.min_radius_m;
    const auto deviation = limits.max_deviation_m == 0 ? (wi->rank >= 5 ? 0.5 : 3.0) : limits.max_deviation_m;
    if (!std::isfinite(radius) || radius < 1 || radius > 100000 || !std::isfinite(deviation) || deviation <= 0 ||
        deviation > 100 || !limits.max_segments || limits.max_segments > 100000 ||
        !std::isfinite(limits.max_bow_m) || limits.max_bow_m <= 0 || limits.max_bow_m > 100 ||
        !std::isfinite(limits.max_length_m) || limits.max_length_m <= 0 || limits.max_length_m > 100000 ||
        !std::isfinite(limits.chord_half_width_factor) || limits.chord_half_width_factor < 0 || limits.chord_half_width_factor > 10 ||
        !std::isfinite(limits.chord_margin_m) || limits.chord_margin_m < 0 || limits.chord_margin_m > 100 ||
        !std::isfinite(limits.hard_corridor_m) || limits.hard_corridor_m < 0 || limits.hard_corridor_m > 100 ||
        !std::isfinite(limits.join_floor_break_deg) || limits.join_floor_break_deg < 0 || limits.join_floor_break_deg > 90 ||
        !std::isfinite(limits.corner_last_resort_m) || limits.corner_last_resort_m < 0 || limits.corner_last_resort_m > 10)
        return make_error(ErrorCode::InvalidArgument, "road reference: fitting limits");
    std::vector<Knot> knots; std::size_t coincident = 0;
    for (std::size_t i = stretch.start_ref; i <= stretch.end_ref; ++i) {
        const auto ni = std::lower_bound(graph.nodes.begin(), graph.nodes.end(), wi->node_ids[i],
            [](const auto& node, auto search) { return node.osm_id < search; });
        const bool junction = degree(wi->node_ids[i]) != 2;
        if ((i == stretch.start_ref && i != 0 && !junction) ||
            (i == stretch.end_ref && i + 1 != wi->node_ids.size() && !junction) ||
            (i != stretch.start_ref && i != stretch.end_ref && junction))
            return make_error(ErrorCode::InvalidArgument, "road reference: incomplete topological stretch");
        if (!knots.empty() && knots.back().p == ni->position) {
            ++coincident; knots.back().index = static_cast<std::uint32_t>(i);
            knots.back().junction = knots.back().junction || junction; continue;
        }
        knots.push_back({ni->position, static_cast<std::uint32_t>(i), junction});
        if (knots.size() > limits.max_segments + 1)
            return make_error(ErrorCode::LimitExceeded, "road reference: segment budget");
    }
    if (knots.size() < 2) return make_error(ErrorCode::Malformed, "road reference: all points coincide");
    const bool closed = wi->node_ids[stretch.start_ref] == wi->node_ids[stretch.end_ref] && knots.size() > 3 &&
        std::none_of(knots.begin(), knots.end(), [](const auto& knot) { return knot.junction; });
    // Degree-two way joins: both stretches take the shared-bisector heading, so
    // lateral offsets do not jump by t * delta-heading across the join.
    JoinHeadings joins;
    bool interior_join_start = false, interior_join_end = false;   // AA1 headings (the hard corridor may drop them)
    if (!closed) for (const bool at_end : {false, true}) {
        if ((at_end ? knots.back() : knots.front()).junction) {
            // ROADS ruling AA1: an interior junction of the way takes the way's own continuation as the far point.
            const bool interior = at_end ? stretch.end_ref + 1 < wi->node_ids.size() : stretch.start_ref > 0;
            if (!limits.smooth_interior_junctions || !interior || knots.size() < 2) continue;
            const auto here = at_end ? knots.back().p : knots.front().p;
            std::optional<geom::PointMm> far;
            const auto step = at_end ? std::ptrdiff_t{1} : std::ptrdiff_t{-1};
            for (auto k = static_cast<std::ptrdiff_t>(at_end ? stretch.end_ref : stretch.start_ref) + step;
                 k >= 0 && k < static_cast<std::ptrdiff_t>(wi->node_ids.size()); k += step) {
                const auto p = graph.nodes[node_index(wi->node_ids[static_cast<std::size_t>(k)])].position;
                if (!(p == here)) { far = p; break; }
            }
            if (!far) continue;
            (at_end ? joins.end : joins.start) = at_end ?
                bisector_heading(direction(knots[knots.size() - 2].p, here), direction(here, *far)) :
                bisector_heading(direction(*far, here), direction(here, knots[1].p));
            (at_end ? joins.end_turn : joins.start_turn) = at_end ?
                turn_angle(direction(knots[knots.size() - 2].p, here), direction(here, *far)) :
                turn_angle(direction(*far, here), direction(here, knots[1].p));
            (at_end ? interior_join_end : interior_join_start) = true;
            continue;
        }
        const auto neighbour = join(id, stretch, at_end); if (!neighbour) return neighbour.error();
        if (!*neighbour) continue;
        const auto bi = std::lower_bound(graph.ways.begin(), graph.ways.end(), (*neighbour)->way_id,
            [](const auto& way, auto search) { return way.osm_id < search; });
        if (bi == graph.ways.end() || bi->osm_id != (*neighbour)->way_id) return make_error(ErrorCode::NotFound, "road reference: join way absent");
        const auto here = at_end ? knots.back().p : knots.front().p;
        const auto position = [&](std::size_t ref) { return graph.nodes[node_index(bi->node_ids[ref])].position; };
        // First neighbour point at a different position, walking away from the node.
        std::optional<geom::PointMm> far;
        const auto step = (*neighbour)->leaves_node ? std::ptrdiff_t{1} : std::ptrdiff_t{-1};
        for (auto k = static_cast<std::ptrdiff_t>((*neighbour)->ref) + step;
             k >= 0 && k < static_cast<std::ptrdiff_t>(bi->node_ids.size()); k += step) {
            const auto p = position(static_cast<std::size_t>(k)); if (!(p == here)) { far = p; break; }
        }
        if (!far || knots.size() < 2) continue;
        const auto heading = at_end ?
            bisector_heading(direction(knots[knots.size() - 2].p, here), direction(here, *far)) :
            bisector_heading(direction(*far, here), direction(here, knots[1].p));
        (at_end ? joins.end : joins.start) = heading;
        (at_end ? joins.end_turn : joins.start_turn) = at_end ?
            turn_angle(direction(knots[knots.size() - 2].p, here), direction(here, *far)) :
            turn_angle(direction(*far, here), direction(here, knots[1].p));
    }
    const bool chord_limited = limits.chord_half_width_factor > 0 || limits.chord_margin_m > 0;
    const bool hard = limits.hard_corridor_m > 0;
    // The hard corridor replaces both the class deviation and the width-scaled chord bound: one distance to the OSM line.
    const double chord_bound = hard ? limits.hard_corridor_m :
        chord_limited ? limits.chord_half_width_factor * (attrs->width_mm / 2000.0) + limits.chord_margin_m : 0.0;
    const double tolerance = hard ? limits.hard_corridor_m : deviation;
    // Only geometric infeasibility permits a retry. Resource/invalid-data errors
    // must never be hidden by the exception policy. Each retry keeps the original
    // corridor, junctions, bow and construction budgets unchanged.
    const auto retryable = [](const Error& error) {
        return error.code == ErrorCode::LimitExceeded &&
            (error.message == "road reference: rounded corner corridor" ||
             error.message == "road reference: overlapping rounded corners");
    };
    double fitted_radius = radius;
    const auto fit_with = [&](double bound, bool fail_on_violation) {
        fitted_radius = radius;
        auto result = fit_shape(knots, closed, id, radius, tolerance, limits, coincident, joins, bound, hard, fail_on_violation);
        for (unsigned retry = 0; limits.allow_curvature_exceptions && !result &&
             retryable(result.error()) && fitted_radius > 1 && retry < 17; ++retry) {
            fitted_radius = std::max(1.0, fitted_radius * 0.5);
            result = fit_shape(knots, closed, id, fitted_radius, tolerance, limits, coincident, joins, bound, hard, fail_on_violation);
        }
        return result;
    };
    std::optional<Result<RoadReferenceLine>> smoothed_junctions;
    if (hard && (interior_join_start || interior_join_end)) {
        // ROADS ruling X3t node rule: the smoothed heading at an interior junction stays only when the stretch holds the
        // corridor with it; else the stretch breaks there (the served end heading) and takes the ordinary fit.
        auto attempt = fit_with(chord_bound, true);
        if (attempt) smoothed_junctions = std::move(attempt);
        else {
            if (interior_join_start) joins.start.reset();
            if (interior_join_end) joins.end.reset();
        }
    }
    auto out = smoothed_junctions ? std::move(*smoothed_junctions) : fit_with(chord_bound, false);
    bool relaxed = false;
    // A stretch the chord bound makes unfittable (the rounded fallback cannot place its corners) keeps the fit it had
    // before the bound: a bowed road is better than no road.
    // The hard corridor never relaxes: a stretch that cannot hold it fails.
    if (!hard && !out && chord_bound > 0 && out.error().code == ErrorCode::LimitExceeded) {
        auto unbounded = fit_with(0.0, false);
        if (unbounded) { out = std::move(unbounded); relaxed = true; }
    }
    // ROADS item 15: the last resort. Only when the whole of the above (smoothing, class-radius halving down to 1 m, chord-bound relaxation) failed on
    // "rounded corner corridor": one more fit at the 1 m floor radius that accepts a corner whose fillet deviation is at most corner_last_resort_m.
    // A fit that passes today never reaches it, so it stays bit-identical; "overlapping rounded corners" is not relaxed. Every consumer that fits
    // the way through this entry (the lane-profile solver and the tile deriver) gets the same answer from the same limits.
    if (!out && limits.corner_last_resort_m > 0 && out.error().code == ErrorCode::LimitExceeded &&
        out.error().message == "road reference: rounded corner corridor") {
        auto pass = limits; pass.corner_last_resort_pass = true;
        auto last = fit_shape(knots, closed, id, 1.0, tolerance, pass, coincident, joins, chord_bound, hard, false);
        if (!last && !hard && chord_bound > 0) {
            last = fit_shape(knots, closed, id, 1.0, tolerance, pass, coincident, joins, 0.0, hard, false);
            if (last) relaxed = true;
        }
        if (last) { fitted_radius = 1.0; out = std::move(last); }
    }
    if (!out) return out.error();
    out->chord_bound_relaxed = relaxed;
    out->requested_min_radius_m = radius;
    // A join transition (hard corridor only) may bend below the class radius down to the 1 m floor (ROADS ruling 2026-11-25): the
    // certified bound covers it, so every piece stays within 1 / fitted_min_radius_m (the roads.geom validator's invariant).
    double certified = fitted_radius;
    for (const auto& end : out->join_end)
        if (end.transition_radius_m > 0) certified = std::min(certified, std::max(1.0, end.transition_radius_m));
    out->fitted_min_radius_m = certified;
    out->curvature_exception = certified < radius;
    out->anchors = {{wi->node_ids[stretch.start_ref], 0}, {wi->node_ids[stretch.end_ref], out->length_m}};
    return out;
}
Result<std::vector<RoadStretchFit>> RoadReferenceBuilder::fit_stretches(std::int64_t id, const ReferenceFitLimits& limits) const {
    const auto ranges = stretches(id); if (!ranges) return ranges.error();
    if (ranges->size() > limits.max_segments) return make_error(ErrorCode::LimitExceeded, "road reference: complete-way budget");
    std::vector<RoadStretchFit> out; out.reserve(ranges->size());
    std::size_t segments = 0; double length = 0;
    for (const auto& range : *ranges) {
        auto reference = fit_stretch(id, range, limits);
        if (reference) {
            segments += reference->segments.size(); length += reference->length_m;
            if (segments > limits.max_segments || length > limits.max_length_m)
                return make_error(ErrorCode::LimitExceeded, "road reference: complete-way budget");
        }
        out.push_back({range, std::move(reference)});
    }
    return out;
}
Result<RoadReferenceLine> RoadReferenceBuilder::fit(std::int64_t id, const ReferenceFitLimits& limits) const {
    const auto ranges = stretches(id); if (!ranges) return ranges.error();
    RoadReferenceLine out; out.way_id = id;
    for (const auto& range : *ranges) {
        auto part = fit_stretch(id, range, limits); if (!part) return part.error();
        if (out.segments.size() + part->segments.size() > limits.max_segments || out.length_m + part->length_m > limits.max_length_m)
            return make_error(ErrorCode::LimitExceeded, "road reference: complete-way budget");
        if (out.anchors.empty()) { out.anchors.push_back(part->anchors.front()); out.join_end[0] = part->join_end[0]; }
        bool first = true;
        for (auto& segment : part->segments) {
            segment.station_m += out.length_m; segment.break_before = first && !out.segments.empty();
            out.segments.push_back(segment); first = false;
        }
        out.length_m += part->length_m; out.coincident_pairs += part->coincident_pairs;
        out.curvature_exception = out.curvature_exception || part->curvature_exception;
        out.chord_bound_relaxed = out.chord_bound_relaxed || part->chord_bound_relaxed;
        out.join_heading_breaks += part->join_heading_breaks;
        out.join_small_breaks_kept += part->join_small_breaks_kept;
        out.relaxed_corners.insert(out.relaxed_corners.end(), part->relaxed_corners.begin(), part->relaxed_corners.end());
        out.join_end[1] = part->join_end[1];
        out.requested_min_radius_m = part->requested_min_radius_m;
        out.fitted_min_radius_m = out.fitted_min_radius_m == 0 ? part->fitted_min_radius_m :
            std::min(out.fitted_min_radius_m, part->fitted_min_radius_m);
        out.anchors.push_back({part->anchors.back().node_id, out.length_m});
    }
    return out;
}
}
