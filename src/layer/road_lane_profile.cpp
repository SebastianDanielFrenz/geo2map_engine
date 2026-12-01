// Street fidelity P3, layer 3, phase R3 (road_lane_profile.h; design docs/street_fidelity/p3_lane_surface_design.md 2.4).
#include "g2m/layer/road_lane_profile.h"
#include "g2m/core/cancel.h"
#include "g2m/core/det_math.h"
#include "strict_json.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <set>
#include <tuple>
#include <utility>

namespace g2m {
namespace {
using json = nlohmann::json;
// R4: station step of a landing's gore samples (the gore polygon and the marking table's gore sides)
constexpr double kGoreSampleStepM = 1.0;
using strict::Reader;

bool source_ok(Reader& rd, const json& e, const std::string& path) {
    std::string src;
    if (!rd.text(e, path, "source", src)) return false;
    if (src.rfind("[assumed]", 0) != 0 && src.rfind("[measured]", 0) != 0) return rd.fail(path + ".source must begin with [assumed] or [measured]");
    if (src.size() < 12) return rd.fail(path + ".source must give a reason");
    return true;
}
bool int_entry(Reader& rd, const json& block, const char* key, std::int64_t lo, std::int64_t hi, std::int32_t& out) {
    const std::string path = "profile." + std::string(key);
    const auto* e = rd.field(block, "profile", key); if (!e) return false;
    return rd.keys(*e, path, {"value", "source"}) && rd.integer(*e, path, "value", lo, hi, out) && source_ok(rd, *e, path);
}
bool real_entry(Reader& rd, const json& block, const char* key, double lo, double hi, double& out) {
    const std::string path = "profile." + std::string(key);
    const auto* e = rd.field(block, "profile", key); if (!e) return false;
    if (!rd.keys(*e, path, {"value", "source"})) return false;
    const auto* v = rd.field(*e, path, "value"); if (!v) return false;
    if (!v->is_number()) return rd.fail(path + ".value must be a number");
    out = v->get<double>();
    if (!(out >= lo && out <= hi)) return rd.fail(path + ".value out of range");
    return source_ok(rd, *e, path);
}
// ROADS ruling K1: "shift_max_m_per_m": {"groups": [{"highway": [...], "value": x}, ...], "default": y, "source": ...}; every value
// at least max_shift_per_m (a hard limit below the design rate would fail every ramp as built), a highway in at most one group.
bool shift_max_entry(Reader& rd, const json& block, LaneProfileRules& r) {
    const std::string path = "profile.shift_max_m_per_m";
    const auto* e = rd.field(block, "profile", "shift_max_m_per_m"); if (!e) return false;
    if (!rd.keys(*e, path, {"groups", "default", "source"}) || !source_ok(rd, *e, path)) return false;
    const auto number = [&](const json& o, const std::string& at, const char* k, double& out) {
        const auto* v = rd.field(o, at, k); if (!v) return false;
        if (!v->is_number()) return rd.fail(at + "." + k + " must be a number");
        out = v->get<double>();
        if (!(out >= r.max_shift_per_m && out <= 10.0)) return rd.fail(at + "." + k + " must lie in [max_shift_per_m, 10]");
        return true;
    };
    if (!number(*e, path, "default", r.shift_max_default_m_per_m)) return false;
    const auto* gs = rd.field(*e, path, "groups"); if (!gs) return false;
    if (!gs->is_array()) return rd.fail(path + ".groups must be an array");
    std::vector<std::string> seen;
    for (std::size_t i = 0; i < gs->size(); ++i) {
        const std::string at = path + ".groups[" + std::to_string(i) + "]";
        const json& g = (*gs)[i];
        if (!g.is_object() || !rd.keys(g, at, {"highway", "value"})) return g.is_object() ? false : rd.fail(at + " must be an object");
        LaneProfileRules::ShiftLimitGroup out;
        if (!number(g, at, "value", out.value)) return false;
        const auto* hw = rd.field(g, at, "highway"); if (!hw) return false;
        if (!hw->is_array() || hw->empty()) return rd.fail(at + ".highway must be a non-empty array");
        for (const auto& x : *hw) {
            if (!x.is_string() || x.get<std::string>().empty()) return rd.fail(at + ".highway entries must be non-empty strings");
            out.highways.push_back(x.get<std::string>());
        }
        std::sort(out.highways.begin(), out.highways.end());
        for (const auto& x : out.highways) {
            if (std::find(seen.begin(), seen.end(), x) != seen.end()) return rd.fail(path + ": highway '" + x + "' in two groups");
            seen.push_back(x);
        }
        r.shift_max_groups.push_back(std::move(out));
    }
    return true;
}
} // namespace

Result<LaneProfileRules> load_lane_profile_rules(std::span<const std::byte> bytes) {
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "lane profile rules: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "lane profile rules: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "country", "note", "lane_graph", "surface", "profile", "lane_surface"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.lane_graph_rules/1") return make_error(ErrorCode::Unsupported, "lane profile rules: format '" + format + "'");
    const auto* p = rd.field(j, "root", "profile"); if (!p) return fail();
    if (!rd.keys(*p, "profile", {"max_shift_per_m", "min_lane_mm", "max_lane_mm", "overlap_tol_mm", "continuity_tol_mm", "max_knots",
                                    "max_shared_shift_per_m", "shared_knot_min_step_m", "shared_fit_tol_mm",
                                    "junction_open_rate", "max_merge_rounds", "order_converge_m", "order_max_sweeps",
                                    "shift_max_m_per_m", "frame_corridor_m", "join_floor_break_deg", "corner_corridor_last_resort_m",
                                    "landing_target_tol_mm", "landing_residual_list_mm", "split_shifted_edge_max_mm",
                                    "landing_node_heading_tol_deg", "landing_arc_floor_radius_m", "landing_arc_dev_mm_per_deg",
                                    "landing_arc_dev_max_mm", "landing_arc_lengthen_below_t_m",
                                    "landing_corridor_break_max_deg", "landing_defect_break_deg", "landing_corridor_excess_m",
                                    "landing_fine_data_end"})) return fail();
    LaneProfileRules r;
    if (!real_entry(rd, *p, "max_shift_per_m", 0.001, 10.0, r.max_shift_per_m) ||
        !int_entry(rd, *p, "min_lane_mm", 100, 20000, r.min_lane_mm) || !int_entry(rd, *p, "max_lane_mm", 100, 20000, r.max_lane_mm) ||
        !int_entry(rd, *p, "overlap_tol_mm", 0, 5000, r.overlap_tol_mm) ||
        !int_entry(rd, *p, "continuity_tol_mm", 0, 5000, r.continuity_tol_mm) || !int_entry(rd, *p, "max_knots", 2, 100000, r.max_knots) ||
        !real_entry(rd, *p, "max_shared_shift_per_m", 0.001, 100.0, r.max_shared_shift_per_m) ||
        !real_entry(rd, *p, "shared_knot_min_step_m", 0.05, 100.0, r.shared_knot_min_step_m) ||
        !int_entry(rd, *p, "shared_fit_tol_mm", 1, 5000, r.shared_fit_tol_mm) ||
        !real_entry(rd, *p, "junction_open_rate", 0.001, 100.0, r.junction_open_rate) ||
        !int_entry(rd, *p, "max_merge_rounds", 0, 100, r.max_merge_rounds) ||
        !real_entry(rd, *p, "order_converge_m", 0.0001, 10.0, r.order_converge_m) ||
        !int_entry(rd, *p, "order_max_sweeps", 1, 100, r.order_max_sweeps) ||
        !real_entry(rd, *p, "frame_corridor_m", 0.05, 3.0, r.frame_corridor_m) ||
        !real_entry(rd, *p, "join_floor_break_deg", 0.0, 90.0, r.join_floor_break_deg) ||
        !int_entry(rd, *p, "landing_target_tol_mm", 1, 5000, r.landing_target_tol_mm) ||
        !int_entry(rd, *p, "landing_residual_list_mm", 1, 50000, r.landing_residual_list_mm) ||
        !int_entry(rd, *p, "split_shifted_edge_max_mm", 1, 50000, r.split_shifted_edge_max_mm) ||
        !real_entry(rd, *p, "landing_node_heading_tol_deg", 0.0, 90.0, r.landing_node_heading_tol_deg) ||
        !real_entry(rd, *p, "landing_arc_floor_radius_m", 0.01, 1000.0, r.landing_arc_floor_radius_m) ||
        !real_entry(rd, *p, "landing_arc_dev_mm_per_deg", 0.0, 1000.0, r.landing_arc_dev_mm_per_deg) ||
        !int_entry(rd, *p, "landing_arc_dev_max_mm", 0, 10000, r.landing_arc_dev_max_mm) ||
        !real_entry(rd, *p, "landing_arc_lengthen_below_t_m", 0.0, 100.0, r.landing_arc_lengthen_below_t_m) ||
        !real_entry(rd, *p, "landing_corridor_break_max_deg", 0.0, 45.0, r.landing_corridor_break_max_deg) ||
        !real_entry(rd, *p, "landing_defect_break_deg", 0.0, 90.0, r.landing_defect_break_deg) ||
        !real_entry(rd, *p, "landing_corridor_excess_m", 0.0, 3.0, r.landing_corridor_excess_m))
        return fail();
    {
        const std::string path = "profile.landing_fine_data_end";
        const auto* e = rd.field(*p, "profile", "landing_fine_data_end");
        if (!e || !rd.keys(*e, path, {"value", "source"}) || !rd.boolean(*e, path, "value", r.landing_fine_data_end) ||
            !source_ok(rd, *e, path))
            return fail();
    }
    if (r.min_lane_mm > r.max_lane_mm) { rd.fail("profile: min_lane_mm <= max_lane_mm required"); return fail(); }
    if (p->contains("corner_corridor_last_resort_m") && !real_entry(rd, *p, "corner_corridor_last_resort_m", 0.0, 3.0, r.corner_corridor_last_resort_m)) return fail();   // ROADS item 15, optional: absent = 0 = off
    if (!shift_max_entry(rd, *p, r)) return fail();
    r.content_sha256 = Sha256::of(bytes);
    return r;
}
ReferenceFitLimits lane_profile_fit_limits(const RoadRules& rules, const LaneProfileRules& profile) {
    ReferenceFitLimits served;
    served.allow_curvature_exceptions = true;
    served.chord_half_width_factor = static_cast<double>(rules.reference.chord_half_width_percent) / 100.0;
    served.chord_margin_m = static_cast<double>(rules.reference.chord_margin_mm) / 1000.0;
    served.smooth_interior_junctions = true;   // ROADS ruling AA1: the lane-profile frame has no corner at a way's interior junctions
    served.hard_corridor_m = profile.frame_corridor_m;   // ROADS ruling X3t: the frame stays within this of the OSM line
    served.join_floor_break_deg = profile.join_floor_break_deg;   // ROADS ruling 2026-11-25: small join breaks stay, no floor arc
    served.corner_last_resort_m = profile.corner_corridor_last_resort_m;   // ROADS item 15: last-resort corner relaxation, 0 = off
    return served;
}
const LaneProfileRules& builtin_lane_profile_rules_de() {
    static const LaneProfileRules rules = [] {
        auto loaded = load_lane_profile_rules(builtin_lane_graph_rules_de_bytes());
        if (!loaded) {
            std::fprintf(stderr, "g2m: embedded data/road_rules/de_lane_graph.json profile block is invalid: %s\n", loaded.error().message.c_str());
            std::abort();
        }
        return std::move(*loaded);
    }();
    return rules;
}

const char* plan_fallback_source_name(PlanFallbackSource s) {
    switch (s) {
    case PlanFallbackSource::None: return "none";
    case PlanFallbackSource::SurfacePlan: return "surface_plan";
    case PlanFallbackSource::OrderCycle: return "order_cycle";
    case PlanFallbackSource::MergeCap: return "merge_cap";
    }
    return "?";
}

const char* profile_fallback_name(ProfileFallback f) {
    switch (f) {
    case ProfileFallback::None: return "none";
    case ProfileFallback::Plan: return "plan";
    case ProfileFallback::Geometry: return "geometry";
    case ProfileFallback::I1: return "I1";
    case ProfileFallback::I2: return "I2";
    case ProfileFallback::I3: return "I3";
    case ProfileFallback::I4: return "I4";
    case ProfileFallback::I5: return "I5";
    case ProfileFallback::Rate: return "rate";
    case ProfileFallback::Knots: return "knots";
    case ProfileFallback::Angle: return "angle";
    case ProfileFallback::Shear: return "shear";
    case ProfileFallback::Mesh: return "mesh";
    case ProfileFallback::NoseOutsideComponent: return "nose_outside_component";
    case ProfileFallback::OverLimit: return "over_limit";
    case ProfileFallback::Length: return "length";
    }
    return "?";
}

// ---- knot functions ----
namespace {
double smooth_slope(double u) noexcept {   // d road_smooth_step / du
    if (!(u > 0.0) || u >= 1.0) return 0.0;
    return u <= 0.5 ? 4.0 * u : 4.0 * (1.0 - u);
}
// cubic Hermite on one segment, t in [0, 1]
double hermite_value(const ProfileKnot& a, const ProfileKnot& b, double t) noexcept {
    const double h = b.s_m - a.s_m, t2 = t * t, t3 = t2 * t;
    return (2.0 * t3 - 3.0 * t2 + 1.0) * a.v_m + (t3 - 2.0 * t2 + t) * h * a.d_m + (3.0 * t2 - 2.0 * t3) * b.v_m + (t3 - t2) * h * b.d_m;
}
// the segment's slope dv/ds = A t^2 + B t + C
void hermite_slope_coeffs(const ProfileKnot& a, const ProfileKnot& b, double& A, double& B, double& C) noexcept {
    const double D = (a.v_m - b.v_m) / (b.s_m - a.s_m);
    A = 6.0 * D + 3.0 * a.d_m + 3.0 * b.d_m;
    B = -6.0 * D - 4.0 * a.d_m - 2.0 * b.d_m;
    C = a.d_m;
}
} // namespace
double KnotFunction::at(double s) const noexcept {
    if (knots.empty()) return 0.0;
    if (s <= knots.front().s_m) return knots.front().v_m;
    if (s >= knots.back().s_m) return knots.back().v_m;
    const auto it = std::upper_bound(knots.begin(), knots.end(), s, [](double v, const ProfileKnot& k) { return v < k.s_m; });
    return knot_segment_value(kind, *(it - 1), *it, s);
}
double knot_segment_value(KnotKind kind, const ProfileKnot& a, const ProfileKnot& b, double s) noexcept {
    const double ds = b.s_m - a.s_m;
    if (!(ds > 0.0)) return b.v_m;
    if (kind == KnotKind::Hermite) return hermite_value(a, b, (s - a.s_m) / ds);
    return a.v_m + (b.v_m - a.v_m) * road_smooth_step((s - a.s_m) / ds);
}
double KnotFunction::slope(double s) const noexcept {
    if (knots.size() < 2 || s <= knots.front().s_m || s >= knots.back().s_m) return 0.0;
    const auto it = std::upper_bound(knots.begin(), knots.end(), s, [](double v, const ProfileKnot& k) { return v < k.s_m; });
    const ProfileKnot& b = *it;
    const ProfileKnot& a = *(it - 1);
    const double ds = b.s_m - a.s_m;
    if (!(ds > 0.0)) return 0.0;
    const double t = (s - a.s_m) / ds;
    if (kind == KnotKind::Hermite) {
        double A, B, C;
        hermite_slope_coeffs(a, b, A, B, C);
        return (A * t + B) * t + C;
    }
    return (b.v_m - a.v_m) * smooth_slope(t) / ds;
}
double KnotFunction::slope_at_or_knot(double s) const noexcept {
    if (kind == KnotKind::Hermite)
        for (const auto& k : knots) if (k.s_m == s) return k.d_m;
    return slope(s);
}
double KnotFunction::max_slope() const noexcept {
    double m = 0.0;
    for (std::size_t k = 1; k < knots.size(); ++k) {
        const double ds = knots[k].s_m - knots[k - 1].s_m;
        if (!(ds > 0.0)) continue;
        if (kind == KnotKind::Hermite) {
            double A, B, C;
            hermite_slope_coeffs(knots[k - 1], knots[k], A, B, C);
            m = std::max({m, std::abs(C), std::abs(A + B + C)});
            if (A != 0.0) {
                const double t = -B / (2.0 * A);
                if (t > 0.0 && t < 1.0) m = std::max(m, std::abs((A * t + B) * t + C));
            }
        } else m = std::max(m, 2.0 * std::abs(knots[k].v_m - knots[k - 1].v_m) / ds);
    }
    return m;
}
KnotFunction monotone_hermite(const std::vector<ProfileKnot>& in, double d_first, double d_last) {
    KnotFunction f;
    f.kind = KnotKind::Hermite;
    f.knots = in;
    const std::size_t n = f.knots.size();
    if (n == 0) return f;
    for (auto& k : f.knots) k.d_m = 0.0;
    if (n == 1) return f;
    std::vector<double> sec(n - 1);
    for (std::size_t k = 0; k + 1 < n; ++k) sec[k] = (f.knots[k + 1].v_m - f.knots[k].v_m) / (f.knots[k + 1].s_m - f.knots[k].s_m);
    const auto same_sign = [](double a, double b) { return (a > 0.0 && b > 0.0) || (a < 0.0 && b < 0.0); };
    for (std::size_t k = 1; k + 1 < n; ++k) f.knots[k].d_m = same_sign(sec[k - 1], sec[k]) ? (sec[k - 1] + sec[k]) / 2.0 : 0.0;
    f.knots.front().d_m = same_sign(d_first, sec.front()) ? d_first : 0.0;
    f.knots.back().d_m = same_sign(d_last, sec.back()) ? d_last : 0.0;
    for (std::size_t k = 0; k + 1 < n; ++k) {
        auto& a = f.knots[k].d_m;
        auto& b = f.knots[k + 1].d_m;
        if (sec[k] == 0.0) { a = 0.0; b = 0.0; continue; }
        const double lim = 3.0 * std::abs(sec[k]);
        a = sec[k] > 0.0 ? std::min(a, lim) : std::max(a, -lim);
        b = sec[k] > 0.0 ? std::min(b, lim) : std::max(b, -lim);
    }
    for (auto& k : f.knots) k.d_m = std::trunc(k.d_m * 1e9) / 1e9;
    return f;
}

double i4_pair_margin(double max_shift_per_m, double g_free0, double g_solved0, double g_free1, double g_solved1, double da) noexcept {
    const double rate = std::abs(g_solved1 - g_solved0) / da;
    const double free_rate = std::abs(g_free1 - g_free0) / da;
    return std::max(max_shift_per_m, free_rate) - rate;
}
double i2_joint_margin(double ctol, double free_step, double solved_step) noexcept { return std::max(ctol, free_step) - solved_step; }
double i1_pair_margin(double overlap_tol, double free_overlap, double solved_overlap, bool shared_pair) noexcept {
    return (shared_pair ? overlap_tol : std::max(overlap_tol, free_overlap)) - solved_overlap;
}
bool i1_station_in_reach(double chain_distance_m, double reach_m) noexcept { return chain_distance_m <= reach_m + 1e-9; }
bool i2_split_sum_exact(std::int64_t single_mm, std::span<const double> pair_width_m, std::span<const double> pair_frame_k) noexcept {
    if (pair_width_m.size() != pair_frame_k.size()) return false;
    std::int64_t sum = 0;
    for (std::size_t i = 0; i < pair_width_m.size(); ++i) sum += std::llround(pair_width_m[i] * pair_frame_k[i] * 1000.0);
    return sum == single_mm;
}
double i5_station_margin(const SurfacePlanRules& rules, double tol, double g, double dd, double open, bool reached) noexcept {
    const bool near_nose = reached && dd >= open - static_cast<double>(rules.nose_step_m) - 1e-9;
    const double upper = rules.nose_gap_m + (near_nose ? rules.nose_gap_excess_max_m : tol);
    return std::min(g + tol, upper - g);
}

// ---- way profile ----
double WayProfile::offset_m(double s) const noexcept {
    double v = 0.0;
    for (const auto& p : offset) v += p.f.at(s);
    return v;
}
double WayProfile::offset_slope(double s) const noexcept {
    double v = 0.0;
    for (const auto& p : offset) v += p.f.slope(s);
    return v;
}
double WayProfile::band_width_m(std::size_t band, double s) const noexcept {
    if (band >= free.bands.size()) return 0.0;
    double w = static_cast<double>(free.bands[band].width_mm) / 1000.0;
    if (band < width.size()) for (const auto& p : width[band]) w += p.f.at(s);
    return w;
}
double WayProfile::band_width_slope(std::size_t band, double s) const noexcept {
    if (band >= free.bands.size() || band_width_m(band, s) <= 0.0) return 0.0;
    double v = 0.0;
    if (band < width.size()) for (const auto& p : width[band]) v += p.f.slope(s);
    return v;
}
bool WayProfile::boundary_slopes_at(double s, std::span<double> out) const noexcept {
    const std::size_t n = free.bands.size();
    if (out.size() != n + 1 || n == 0 || free.anchor.band >= n) return false;
    const std::size_t a = free.anchor.band;
    const double wa = band_width_slope(a, s);
    double left = offset_slope(s);
    if (free.anchor.edge == AnchorEdge::Centre) left += wa / 2.0;
    else if (free.anchor.edge == AnchorEdge::Right) left += wa;
    out[a] = left;
    out[a + 1] = left - wa;
    for (std::size_t i = a; i-- > 0;) out[i] = out[i + 1] + band_width_slope(i, s);
    for (std::size_t i = a + 1; i < n; ++i) out[i + 1] = out[i] - band_width_slope(i, s);
    return true;
}
bool WayProfile::in_taper(std::size_t band, double s) const noexcept {
    if (band >= width.size()) return false;
    for (const auto& p : width[band])
        if (p.taper && !p.f.knots.empty() && s >= p.f.knots.front().s_m && s <= p.f.knots.back().s_m) return true;
    return false;
}
bool WayProfile::boundaries_at(double s, std::span<double> out) const noexcept {
    const std::size_t n = free.bands.size();
    if (out.size() != n + 1 || n == 0 || free.anchor.band >= n) return false;
    const std::size_t a = free.anchor.band;
    const double wa = std::max(0.0, band_width_m(a, s));
    const double t = offset_m(s);
    double left = t;
    if (free.anchor.edge == AnchorEdge::Centre) left = t + wa / 2.0;
    else if (free.anchor.edge == AnchorEdge::Right) left = t + wa;
    out[a] = left;
    out[a + 1] = left - wa;
    for (std::size_t i = a; i-- > 0;) out[i] = out[i + 1] + std::max(0.0, band_width_m(i, s));
    for (std::size_t i = a + 1; i < n; ++i) out[i + 1] = out[i] - std::max(0.0, band_width_m(i, s));
    return true;
}
std::size_t WayProfile::offset_knots() const noexcept {
    std::size_t n = 0;
    for (const auto& p : offset) n += p.f.knots.size();
    return n;
}
double WayProfile::max_offset_slope() const noexcept {
    double m = 0.0;
    const auto probe = [&](double s) { m = std::max(m, std::abs(offset_slope(s))); };
    for (const auto& p : offset)
        for (std::size_t k = 1; k < p.f.knots.size(); ++k) probe((p.f.knots[k - 1].s_m + p.f.knots[k].s_m) / 2.0);
    for (double s = 0.0; s <= length_m; s += 1.0) probe(s);
    return m;
}

// ROADS item 16: the I4 (i) slope test, in one place. The check at the end of the solve and the relax-part repair in apply_length_budget
// both sample the same stations (the middle of every knot span, every whole metre) and judge them by the same margin, limit - slope.
template <class Fn> void i4_part_stations(const ProfilePart& part, Fn&& fn) {
    for (std::size_t k = 1; k < part.f.knots.size(); ++k) fn((part.f.knots[k - 1].s_m + part.f.knots[k].s_m) / 2.0);
}
template <class Fn> void i4_metre_stations(double length_m, Fn&& fn) {
    for (double st = 0.0; st <= length_m; st += 1.0) fn(st);
}
double i4_slope_margin(double limit, double slope) noexcept { return limit - slope; }
double relax_part_slope_max(const ProfilePart& part, double length_m) {
    double mx = 0;
    const auto at = [&](double st) { mx = std::max(mx, std::abs(part.f.slope(st))); };
    i4_part_stations(part, at);
    i4_metre_stations(length_m, at);
    return mx;
}

// Rule 4 (R3, ROADS rulings Q3 and Q3b): a way's length budget. The rule-3 data stretches (the knots that follow -g / cos + d_p)
// are geometry: placed first at their true stations, never scaled, never moved. The authored ramps - rule-2 width / offset parts,
// relax parts, the rule-3 ramp-out after the last data knot and the rule-3 width tapers - share what is left, one factor f per
// way: a knot at distance x from its end beyond that end's data stretch D moves to D + (x - D) f. Node values stay exact. Returns
// false (fallback `length`) when the two ends' data stretches overlap, or nothing is left for a ramp with a nonzero amount.
// ROADS ruling rule-2 I4 (2026-11-23, option a): a data stretch blocks only where it constrains the secondary (its block_m: the
// g_free < 0 stations, padded by one shared_knot_min_step_m); its free runs (zero knots between or beyond the overlap runs) are open
// to the other end's ramps, and a part's reach ends at the zero knot closing its last nonzero one. D is the blocking extent; a ramp
// never reaches into a blocking run, so the parts still add to the target there.
// Called once after rule 2 (no data stretch yet) and once after rule 3. Inner-station parts (end < 0) are never scaled.
// ROADS ruling item 3 (2026-11-23): a data stretch blocks only OFFSET parts. A width part rule 3 has read on a secondary leg
// (ProfilePart::read) keeps the length it had then (rule 2's, after the first, joint rule 4): it neither takes budget nor is scaled;
// rule 3's target absorbed the facing edge it gives, so its width change shows beyond the blocking run.
bool apply_length_budget(WayProfile& p) {
    const double L = p.length_m;
    if (!(L > 0.0)) return true;
    const auto anchored = [](const ProfilePart& q) { return q.end >= 0 && !q.f.knots.empty(); };
    const auto dist = [&](const ProfilePart& q, double s) { return q.end == 0 ? s : L - s; };
    double data[2] = {0, 0}, need[2] = {0, 0};
    const auto scan = [&](const ProfilePart& q) {
        if (!anchored(q)) return;
        // ROADS ruling rule-2 I4 (2026-11-23, option a): a data stretch blocks the other end's ramps only up to its blocking
        // stretch (the stations where the free geometry overlaps, padded by one shared_knot_min_step_m); its free runs are free
        if (q.block_m >= 0) data[q.end] = std::max(data[q.end], dist(q, q.block_m));
    };
    for (const auto& q : p.offset) scan(q);
    for (const auto& w : p.width) for (const auto& q : w) scan(q);
    bool ramp_amount = false;
    const auto scan_ramp = [&](const ProfilePart& q) {
        if (!anchored(q) || q.transition) return false;
        // the part's reach: up to the zero knot that closes its last nonzero one (a tail of zero knots takes nothing out;
        // Fritsch-Carlson gives it slope 0, so it stays exactly 0 wherever rule 4 moves it)
        double far = 0;
        const std::size_t nk = q.f.knots.size();
        for (std::size_t i = 0; i < nk; ++i) {
            const auto& k = q.f.knots[q.end == 0 ? i : nk - 1 - i];
            if (std::abs(k.v_m) > 1e-12) far = -1;
            else if (far < 0) far = dist(q, k.s_m);
        }
        if (far < 0) far = dist(q, q.end == 0 ? q.f.knots.back().s_m : q.f.knots.front().s_m);
        if (far <= data[q.end] + 1e-9) return false;
        if (q.read) return false;
        double lo = q.f.knots.front().v_m, hi = lo;
        for (const auto& k : q.f.knots) { lo = std::min(lo, k.v_m); hi = std::max(hi, k.v_m); }
        if (hi - lo <= 1e-9) return false;   // takes nothing out
        need[q.end] = std::max(need[q.end], far);
        ramp_amount = true;
        return true;
    };
    std::vector<std::size_t> facing[2];   // ROADS ruling U1: the rule-3 offset parts with a ramp beyond their end's D
    for (std::size_t i = 0; i < p.offset.size(); ++i)
        if (scan_ramp(p.offset[i]) && p.offset[i].rule == ProfileRule::Secondary) facing[p.offset[i].end].push_back(i);
    for (const auto& w : p.width) for (const auto& q : w) scan_ramp(q);
    const double avail = L - data[0] - data[1];
    if (avail < -1e-9) return false;
    const double r0 = std::max(0.0, need[0] - data[0]), r1 = std::max(0.0, need[1] - data[1]);
    if (r0 + r1 <= avail) return true;
    if (!ramp_amount) return true;
    // ROADS ruling B: the way is compressed - every d_last' arc on it gives way to its plain corner first (see ProfilePart::arc_plain)
    bool unarc = false;
    for (auto& q : p.offset)
        if (!q.arc_plain.empty()) { q.f.knots = std::move(q.arc_plain); q.arc_plain.clear(); unarc = true; }
    if (unarc) return apply_length_budget(p);
    if (!(avail > 1e-9)) return false;
    const double f = avail / (r0 + r1);
    // ROADS ruling T3 (2026-11-23): pointwise data is never compressed. A rule-3 offset part whose data tail reaches beyond D (its
    // last data knot farther from its end than D) has the knots beyond D replaced by its class ramp-out from v(D) - one Hermite
    // to 0 over max(2 |v| shift, step), its slope at D the part's own, bounded 0..3 x the ramp secant (0 on a sign mismatch) -
    // and the budget is taken again; that ramp-out is then scaled like every authored ramp.
    bool replaced = false;
    for (auto& q : p.offset) {
        if (!anchored(q) || q.read || !(q.ramp_shift > 0.0) || q.f.knots.size() < 2) continue;
        const double D = data[q.end];
        const std::size_t nk = q.f.knots.size();
        const auto& k2 = q.f.knots[q.end == 0 ? nk - 2 : 1];   // the last data knot (the farthest knot is the ramp-out end)
        if (!(dist(q, k2.s_m) > D + 1e-12)) continue;
        const double sD = q.end == 0 ? D : L - D;
        const double v = q.f.at(sD);
        const double sgn = q.end == 0 ? 1.0 : -1.0;
        double dsl = q.f.slope_at_or_knot(sD) * sgn;   // dv / d(distance from the end)
        const double R = std::max(2.0 * std::abs(v) * q.ramp_shift, q.ramp_step);
        const double rs = -v / R;
        if (!((dsl > 0.0 && rs > 0.0) || (dsl < 0.0 && rs < 0.0))) dsl = 0.0;
        else dsl = std::trunc((rs > 0.0 ? std::min(dsl, 3.0 * rs) : std::max(dsl, 3.0 * rs)) * 1e9) / 1e9;
        std::vector<ProfileKnot> kn;
        for (const auto& k : q.f.knots) if (dist(q, k.s_m) < D - 1e-12) kn.push_back(k);
        kn.push_back({sD, v, dsl * sgn});
        kn.push_back({q.end == 0 ? D + R : L - (D + R), 0.0, 0.0});
        std::sort(kn.begin(), kn.end(), [](const ProfileKnot& a, const ProfileKnot& b) { return a.s_m < b.s_m; });
        q.f.knots = std::move(kn);
        q.ramp_shift = 0;
        replaced = true;
    }
    if (replaced) return apply_length_budget(p);
    // ROADS ruling U1 (2026-11-23): facing ramps on one way join into one transition. When both ends carry a rule-3 offset ramp
    // beyond their data stretch, each end keeps its data up to its D and the two ramps (each to 0) become one Hermite from
    // (D0, v0, d0) to (L - D1, v1, d1) across the room between them: every facing part keeps its knots before its D, takes a knot
    // at D (its value there, its slope scaled so the summed end slope is the data stretch's, bounded 0..3 x the transition secant,
    // 0 on a sign mismatch) and a zero knot at the other D. The parts' Hermites over the same interval add to the one transition.
    // It is not compressed (I4 (i) against the K1 limit judges it); the remaining ramps take the budget again without it.
    if (!facing[0].empty() && !facing[1].empty()) {
        // a smooth-step part (a rule-3 end ramp without data) becomes the Hermite of the same curve first: road_smooth_step is
        // quadratic on each half of a segment, so knots at its ends (slope 0) and its midpoint (half the rise, slope 2 x the
        // secant) reproduce it exactly
        for (int e = 0; e < 2; ++e)
            for (const auto i : facing[e]) {
                auto& fq = p.offset[i].f;
                if (fq.kind == KnotKind::Hermite) continue;
                std::vector<ProfileKnot> kn;
                for (std::size_t k = 0; k < fq.knots.size(); ++k) {
                    kn.push_back({fq.knots[k].s_m, fq.knots[k].v_m, 0.0});
                    if (k + 1 < fq.knots.size() && fq.knots[k + 1].s_m > fq.knots[k].s_m) {
                        const auto& a = fq.knots[k]; const auto& b = fq.knots[k + 1];
                        kn.push_back({0.5 * (a.s_m + b.s_m), 0.5 * (a.v_m + b.v_m), 2.0 * (b.v_m - a.v_m) / (b.s_m - a.s_m)});
                    }
                }
                fq.knots = std::move(kn);
                fq.kind = KnotKind::Hermite;
            }
        const double s0 = data[0], s1 = L - data[1];   // avail > 0: the data stretches do not meet
        double v[2] = {0, 0}, dsum[2] = {0, 0};
        for (int e = 0; e < 2; ++e)
            for (const auto i : facing[e]) {
                const auto& q = p.offset[i];
                const double sD = e == 0 ? s0 : s1;
                v[e] += q.f.at(sD);
                dsum[e] += q.f.slope_at_or_knot(sD);
            }
        const double sec = (v[1] - v[0]) / (s1 - s0);
        double kf[2];
        for (int e = 0; e < 2; ++e) {
            double bnd = dsum[e];
            if (!((bnd > 0.0 && sec > 0.0) || (bnd < 0.0 && sec < 0.0))) bnd = 0.0;
            else bnd = sec > 0.0 ? std::min(bnd, 3.0 * sec) : std::max(bnd, 3.0 * sec);
            kf[e] = dsum[e] != 0.0 ? bnd / dsum[e] : 0.0;
        }
        for (int e = 0; e < 2; ++e)
            for (const auto i : facing[e]) {
                auto& q = p.offset[i];
                const double sD = e == 0 ? s0 : s1;
                const double vv = q.f.at(sD);
                const double dd = std::trunc(q.f.slope_at_or_knot(sD) * kf[e] * 1e9) / 1e9;
                std::vector<ProfileKnot> kn;
                for (const auto& k : q.f.knots) if (dist(q, k.s_m) < data[e] - 1e-12) kn.push_back(k);
                kn.push_back({sD, vv, dd});
                kn.push_back({e == 0 ? s1 : s0, 0.0, 0.0});
                std::sort(kn.begin(), kn.end(), [](const ProfileKnot& a, const ProfileKnot& b) { return a.s_m < b.s_m; });
                q.f.knots = std::move(kn);
                q.ramp_shift = 0;
                q.transition = true;
            }
        return apply_length_budget(p);
    }
    // ROADS item 16 (ruling 2026-11-30): a rule-2 relax part that rule 4 compressed past the way's I4 (i) limit. Judged by the check's own
    // expression (relax_part_slope_max = the stations and the margin of the I4 (i) check, below); a part within the limit is never touched.
    //   V-B: the part gets the length at which it sits at the limit, taken from the room the other end does not need (that end shrinks to
    //        its own need: offset at the limit, a width relax part at 2 d / limit, any other part keeps its length);
    //   V-C: where the room beyond the other end's data stretch is shorter than that length, the part is dropped and its end value is
    //        added to the nearest knot of the other end's rule-3 part with the largest blocking extent (the ramp absorbs it).
    double fe[2] = {f, f};
    const auto scale_by = [&](ProfilePart& q, const double fx[2]) {
        if (!anchored(q) || q.read || q.transition) return;
        const double D = data[q.end];
        for (auto& k : q.f.knots) {
            const double x = dist(q, k.s_m);
            if (x <= D + 1e-12) continue;
            const double xn = D + (x - D) * fx[q.end];
            k.s_m = q.end == 0 ? xn : L - xn;
            k.d_m /= fx[q.end];   // the same shape over the shorter span (a Hermite knot keeps its curve)
        }
    };
    if (p.relax_limit > 0.0) {
        const double lam = p.relax_limit;
        const double rr[2] = {r0, r1};
        const auto relax_ok = [&](const ProfilePart& q) {
            return q.rule == ProfileRule::Relax && anchored(q) && !q.transition && !q.read && q.f.knots.size() >= 2;
        };
        double dwid[2] = {0, 0};   // the largest rule-2 width relax change per end
        for (const auto& w : p.width)
            for (const auto& q : w) {
                if (!relax_ok(q)) continue;
                double lo = q.f.knots.front().v_m, hi = lo;
                for (const auto& k : q.f.knots) { lo = std::min(lo, k.v_m); hi = std::max(hi, k.v_m); }
                dwid[q.end] = std::max(dwid[q.end], hi - lo);
            }
        double sl[2] = {0, 0}, damp[2] = {0, 0};   // the largest served slope of a relax offset part after today's compression f; its amplitude
        for (const auto& q : p.offset) {
            if (!relax_ok(q) || rr[q.end] <= 1e-9) continue;
            const double D = data[q.end];
            ProfilePart c = q;
            for (auto& k : c.f.knots) {
                const double x = dist(c, k.s_m);
                if (x <= D + 1e-12) continue;
                const double xn = D + (x - D) * f;
                k.s_m = c.end == 0 ? xn : L - xn;
                k.d_m /= f;
            }
            sl[q.end] = std::max(sl[q.end], relax_part_slope_max(c, L));
            double lo = q.f.knots.front().v_m, hi = lo;
            for (const auto& k : q.f.knots) { lo = std::min(lo, k.v_m); hi = std::max(hi, k.v_m); }
            damp[q.end] = std::max(damp[q.end], hi - lo);
        }
        double n[2] = {0, 0}, needo[2] = {0, 0};   // the length at the limit; the end's own need (offset at the limit, width at 2 d / limit)
        bool viol[2] = {false, false};
        for (int e = 0; e < 2; ++e) {
            n[e] = rr[e] * f * sl[e] / lam * (1.0 + 1e-9);   // a hair over, so the exact-limit slope does not round above it
            needo[e] = std::max(rr[e] * f * sl[e] / lam, 2.0 * dwid[e] / lam);
            viol[e] = rr[e] > 1e-9 && i4_slope_margin(lam, sl[e]) < 0.0;
        }
        if (viol[0] || viol[1]) {
            // the check judges the SUM of the parts: a squeezed relax part that the other parts cancel (a far ramp rule 4 compresses
            // away under rule 3's data) does not fail it, so it is not repaired either. The way as today's factor f serves it:
            WayProfile t = p;
            const double ff[2] = {f, f};
            for (auto& q : t.offset) scale_by(q, ff);
            for (auto& w : t.width) for (auto& q : w) scale_by(q, ff);
            double tot[2] = {0, 0};
            for (const auto& q : t.offset) {
                if (!relax_ok(q) || !viol[q.end]) continue;
                const double s_lo = std::min(q.f.knots.front().s_m, q.f.knots.back().s_m), s_hi = std::max(q.f.knots.front().s_m, q.f.knots.back().s_m);
                const auto at = [&](double st) {
                    for (const auto& [lo, hi] : p.i4_exempt) if (st >= lo && st <= hi) return;   // the I4 (i) check does not look inside a shared stretch
                    if (st >= s_lo - 1e-9 && st <= s_hi + 1e-9) tot[q.end] = std::max(tot[q.end], std::abs(t.offset_slope(st)));
                };
                i4_part_stations(q, at);
                i4_metre_stations(L, at);
            }
            for (int e = 0; e < 2; ++e) viol[e] = viol[e] && i4_slope_margin(lam, tot[e]) < 0.0;
        }
        for (int e = 0; e < 2; ++e) {   // V-C
            const int o = 1 - e;
            if (!viol[e] || !(data[o] > 1e-9)) continue;
            const double room = L - data[o] - data[e];
            if (!(room < n[e] - 1e-9)) continue;
            const auto landing_of = [&]() {
                std::size_t b = p.offset.size();
                for (std::size_t i = 0; i < p.offset.size(); ++i) {
                    const auto& q = p.offset[i];
                    if (q.rule != ProfileRule::Secondary || !anchored(q) || q.end != o || q.transition || q.f.knots.empty()) continue;
                    if (b == p.offset.size() || q.block_m > p.offset[b].block_m) b = i;
                }
                return b;
            };
            if (landing_of() == p.offset.size()) continue;
            double add = 0;
            for (const auto& q : p.offset)
                if (relax_ok(q) && q.end == e) add += e == 0 ? q.f.knots.front().v_m : q.f.knots.back().v_m;
            p.offset.erase(std::remove_if(p.offset.begin(), p.offset.end(), [&](const ProfilePart& q) { return relax_ok(q) && q.end == e; }), p.offset.end());
            auto& kn = p.offset[landing_of()].f.knots;
            (e == 0 ? kn.front() : kn.back()).v_m += add;
            p.relax_fixes.push_back({p.way_id, 'C', static_cast<std::int8_t>(e), damp[e], rr[e] * f, 0.0, 0.0});
            return apply_length_budget(p);
        }
        double nl[2] = {rr[0] * f, rr[1] * f};   // V-B
        for (int e = 0; e < 2; ++e) {
            if (!viol[e]) continue;
            const int o = 1 - e;
            double want;
            if (viol[o]) want = avail * n[e] / std::max(1e-9, n[e] + n[o]);
            else want = std::min(n[e], avail - (needo[o] > 0.0 ? std::min(rr[o] * f, needo[o]) : rr[o] * f));
            nl[e] = std::max(nl[e], want);
        }
        for (int e = 0; e < 2; ++e)
            if (viol[e] && !viol[1 - e] && nl[e] > rr[e] * f && rr[1 - e] > 0.0) nl[1 - e] = std::min(nl[1 - e], std::max(0.0, avail - nl[e]));
        for (int e = 0; e < 2; ++e)
            if (rr[e] > 0.0 && nl[e] != rr[e] * f) {
                fe[e] = nl[e] / rr[e];
                if (viol[e]) p.relax_fixes.push_back({p.way_id, 'B', static_cast<std::int8_t>(e), damp[e], rr[e] * f, nl[e], sl[e] * rr[e] * f / nl[e]});
            }
    }
    const auto scale = [&](ProfilePart& q) { scale_by(q, fe); };
    for (auto& q : p.offset) scale(q);
    for (auto& w : p.width) for (auto& q : w) scale(q);
    p.scale_start *= fe[0]; p.scale_end *= fe[1];
    return true;
}

// ---- solver ----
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
ReferenceFitLimits served_fit_limits(const RoadRules& rules, const LaneProfileRules& profile) { return lane_profile_fit_limits(rules, profile); }
double mm(std::int64_t v) { return static_cast<double>(v) / 1000.0; }

// One 1 m sample of a fitted reference.
struct RefSample { double x = 0, y = 0, cs = 1, sn = 0, s = 0; };
struct WayData {
    const RoadGraphWay* way = nullptr;
    std::optional<RoadCrossSection> xs;
    std::optional<RoadReferenceLine> ref;
    const RoadClassRules* cls = nullptr;
    std::vector<RefSample> samples;
    double length = 0, poly_length = 0;
    double min_x = 0, min_y = 0, max_x = 0, max_y = 0;
    bool ok = false;
    std::size_t first_band = 0, last_band = 0;   // the outermost counted non-parking bands
    bool has_driving = false;
};

// Lane edges in its travel frame (t positive left of the travel direction).
struct Edges { double left = 0, right = 0; double centre() const { return (left + right) / 2.0; } double width() const { return left - right; } };

// One way end at a node as the profile sees it.
struct EndAt {
    const LaneGraphEnd* end = nullptr;
    int which = -1;       // 0: the way's start, 1: its end, -1: the way passes through the node
};
} // namespace

struct LaneProfileSolver::Impl {
    const RoadReferenceBuilder& b;
    const RoadRules& rr;
    const LaneGraphRules& lg;
    const SurfacePlanRules& sr;
    const LaneProfileRules& rules;
    const SurfacePlan& plan;
    ReferenceFitLimits limits;
    mutable std::map<std::int64_t, WayData> ways;
    mutable std::map<std::int64_t, NodeLaneGraph> graphs;
    std::vector<std::int64_t> fb_nodes;
    bool trace = false;   // census only

    using Profiles = std::map<std::int64_t, WayProfile>;

    Impl(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneGraphRules& lg_rules, const SurfacePlanRules& surface_rules,
         const LaneProfileRules& r, const SurfacePlan& p)
        : b(builder), rr(road_rules), lg(lg_rules), sr(surface_rules), rules(r), plan(p), limits(served_fit_limits(road_rules, r)) {
        for (const auto& f : plan.fallback_nodes) fb_nodes.push_back(f.node_id);
        std::sort(fb_nodes.begin(), fb_nodes.end());
        fb_nodes.erase(std::unique(fb_nodes.begin(), fb_nodes.end()), fb_nodes.end());
    }

    const WayData& way(std::int64_t id) const {
        auto it = ways.find(id);
        if (it != ways.end()) return it->second;
        WayData d;
        d.way = find_way(b.graph(), id);
        if (d.way) {
            // R6 item 9: the plan's cross-section (aux-lane widths), read through this solver's coverage-aware graph
            const auto base = resolve_lane_cross_section_base(b, *d.way, rr, sr,
                [this](std::int64_t n) -> const NodeLaneGraph& { return graph(n); });
            if (base && base->xs) d.xs = *base->xs;
            d.cls = rr.find_class(way_tag(*d.way, "highway"));
            const RoadGraphNode* prev = nullptr;
            for (const auto nid : d.way->node_ids) {
                const auto* n = find_node(b.graph(), nid);
                if (n && prev) {
                    const double dx = mm(n->position.x - prev->position.x), dy = mm(n->position.y - prev->position.y);
                    d.poly_length += std::sqrt(dx * dx + dy * dy);
                }
                if (n) prev = n;
            }
            if (auto fit = b.fit(id, limits)) {
                d.ref = std::move(*fit);
                d.length = d.ref->length_m;
                bool any = false;
                for (double s = 0.0;; s += 1.0) {
                    const double st = std::min(s, d.length);
                    const auto p = d.ref->at(st);
                    if (!p) { any = false; break; }
                    double sn, cs; det::sincos(p->heading, sn, cs);
                    d.samples.push_back({p->x, p->y, cs, sn, st});
                    if (!any) { d.min_x = d.max_x = p->x; d.min_y = d.max_y = p->y; any = true; }
                    d.min_x = std::min(d.min_x, p->x); d.max_x = std::max(d.max_x, p->x);
                    d.min_y = std::min(d.min_y, p->y); d.max_y = std::max(d.max_y, p->y);
                    if (st >= d.length) break;
                }
                d.ok = any && d.xs.has_value() && d.cls != nullptr;
            }
            if (d.xs) {
                d.xs->length_m = d.length;
                for (std::size_t i = 0; i < d.xs->bands.size(); ++i) {
                    const auto& bd = d.xs->bands[i];
                    if (!bd.counted || bd.kind == LaneKind::Parking) continue;
                    if (!d.has_driving) d.first_band = i;
                    d.last_band = i;
                    d.has_driving = true;
                }
                d.ok = d.ok && d.has_driving;
            }
        }
        return ways.emplace(id, std::move(d)).first->second;
    }
    const NodeLaneGraph& graph(std::int64_t node) const {
        auto it = graphs.find(node);
        // coverage edge (ROADS ruling 2026-11-25, 2b): a node outside coverage is outside the graph, so every reader (lane fates,
        // markings, offset reach) sees no end and no link there, whatever a covered neighbour's copy shows
        if (it == graphs.end() && std::binary_search(plan.outside_coverage_nodes.begin(), plan.outside_coverage_nodes.end(), node))
            { NodeLaneGraph empty; empty.node_id = node; it = graphs.emplace(node, std::move(empty)).first; }
        if (it == graphs.end()) it = graphs.emplace(node, match_node_lanes(b, node, rr, lg)).first;
        return it->second;
    }
    const SurfaceWay* surface_way(std::int64_t id) const {
        const auto it = std::lower_bound(plan.ways.begin(), plan.ways.end(), id, [](const SurfaceWay& w, std::int64_t v) { return w.way_id < v; });
        return it != plan.ways.end() && it->way_id == id ? &*it : nullptr;
    }
    bool is_fb(std::int64_t node) const { return std::binary_search(fb_nodes.begin(), fb_nodes.end(), node); }
    bool live(const SharedInterval& si) const { return !si.no_partner && !is_fb(si.node_id); }

    // Station of node_ids[ref] on the way's fitted reference.
    double node_station(const WayData& d, std::uint32_t ref) const {
        if (!d.way || !d.ref) return 0.0;
        if (ref == 0) return 0.0;
        if (ref + 1 >= d.way->node_ids.size()) return d.length;
        const std::int64_t nid = d.way->node_ids[ref];
        for (const auto& a : d.ref->anchors) if (a.node_id == nid) return a.station_m;
        const auto* n = find_node(b.graph(), nid);
        if (!n || d.samples.empty()) return 0.0;
        const double x = mm(n->position.x), y = mm(n->position.y);
        double best = -1, bs = 0;
        for (const auto& q : d.samples) {
            const double dd = (q.x - x) * (q.x - x) + (q.y - y) * (q.y - y);
            if (best < 0 || dd < best) { best = dd; bs = q.s; }
        }
        return bs;
    }
    double poly_to_ref(const WayData& d, double s) const { return d.poly_length > 0 ? s * d.length / d.poly_length : s; }
    const RefSample& sample_at(const WayData& d, double s) const {
        const double c = std::clamp(s, 0.0, d.length);
        const auto k = static_cast<std::size_t>(std::llround(c));
        return d.samples[std::min(k, d.samples.size() - 1)];
    }

    // The end of `lane`'s way at node g for a link side (from: the lane arrives in its travel direction).
    EndAt end_of(const NodeLaneGraph& g, const Lane& lane, bool from) const {
        EndAt r;
        const bool leaves = from ? lane.direction == LaneDirection::Backward : lane.direction == LaneDirection::Forward;
        for (const auto& e : g.ends) {
            if (e.way_id != lane.way_id || e.leaves_node != leaves) continue;
            r.end = &e;
            const auto& d = way(e.way_id);
            if (e.ref == 0) r.which = 0;
            else if (d.way && e.ref + 1 == d.way->node_ids.size()) r.which = 1;
            break;
        }
        return r;
    }

    // Free and solved ref-frame boundaries.
    std::vector<double> bounds(const WayData& d, const WayProfile* p, double s) const {
        std::vector<double> out(d.xs->bands.size() + 1);
        if (p) p->boundaries_at(s, out);
        else d.xs->boundaries_at(s, out);
        return out;
    }
    Edges lane_edges(const WayData& d, const WayProfile* p, std::size_t band, LaneDirection dir, double s) const {
        const auto bd = bounds(d, p, s);
        if (band + 1 >= bd.size()) return {};
        if (dir == LaneDirection::Backward) return {-bd[band + 1], -bd[band]};
        return {bd[band], bd[band + 1]};
    }
    // The outermost driving-lane edge on one side, ref frame.
    double driving_edge(const WayData& d, const WayProfile* p, double s, bool ref_left) const {
        const auto bd = bounds(d, p, s);
        return ref_left ? bd[d.first_band] : bd[d.last_band + 1];
    }
    const WayProfile* find_profile(const Profiles& pr, std::int64_t id) const {
        const auto it = pr.find(id);
        return it == pr.end() ? nullptr : &it->second;
    }

    // ---- rule 2 ----
    struct LaneAt { Lane lane; EndAt end; bool from = false; };
    struct Group {   // one single lane and the distinct lanes linked to it, all in the single lane's travel frame
        LaneAt single;
        std::vector<LaneAt> pair;
    };
    struct NodeLinks {
        std::vector<std::pair<LaneAt, LaneAt>> cont;
        std::vector<Group> groups;
        std::vector<LaneAt> begin_end;
        std::size_t tangled = 0;   // lanes linked to two or more lanes that are themselves such lanes (no group)
    };
    // ROADS ruling (stop 3, option a): every non-Turn link whose two lanes lie on different ways is an edge between two lanes; a
    // lane (way, band) linked to two or more distinct lanes forms ONE group with that lane as the single lane and the others as
    // the pair. A Split, a Join and two Continues of opposite travel directions onto one Both band all come out of this one
    // path. Pair lanes are put into the single lane's travel frame: a pair lane linked through the single lane in the other
    // travel direction is mirrored (its direction flipped). A pair lane that is itself the single lane of another group
    // (many-to-many) makes neither a group: their links stay continues and are counted (tangled).
    NodeLinks node_links(const NodeLaneGraph& g) const {
        NodeLinks nl;
        struct Ref { LaneAt self, other; std::size_t link = 0; };
        using Key = std::pair<std::int64_t, std::uint8_t>;
        std::map<Key, std::vector<Ref>> adj;
        std::vector<std::pair<LaneAt, LaneAt>> edge(g.links.size());
        std::vector<char> is_edge(g.links.size(), 0), covered(g.links.size(), 0);
        for (std::size_t i = 0; i < g.links.size(); ++i) {
            const auto& l = g.links[i];
            if (l.kind == LaneLinkKind::Turn) continue;
            const LaneAt f{l.from, l.from.way_id ? end_of(g, l.from, true) : EndAt{}, true};
            const LaneAt t{l.to, l.to.way_id ? end_of(g, l.to, false) : EndAt{}, false};
            if (l.kind == LaneLinkKind::Begin) { if (t.end.end) nl.begin_end.push_back(t); continue; }
            if (l.kind == LaneLinkKind::End) { if (f.end.end) nl.begin_end.push_back(f); continue; }
            if (!f.end.end || !t.end.end || l.from.way_id == l.to.way_id) continue;
            edge[i] = {f, t};
            is_edge[i] = 1;
            adj[{l.from.way_id, l.from.band}].push_back({f, t, i});
            adj[{l.to.way_id, l.to.band}].push_back({t, f, i});
        }
        const auto distinct = [](const std::vector<Ref>& v) {
            std::vector<Key> k;
            for (const auto& r : v) k.push_back({r.other.lane.way_id, r.other.lane.band});
            std::sort(k.begin(), k.end());
            k.erase(std::unique(k.begin(), k.end()), k.end());
            return k;
        };
        std::vector<Key> singles;
        for (const auto& [k, v] : adj) if (distinct(v).size() >= 2) singles.push_back(k);   // ascending (map order)
        const auto flip = [](LaneDirection d) {
            return d == LaneDirection::Forward ? LaneDirection::Backward : d == LaneDirection::Backward ? LaneDirection::Forward : d;
        };
        for (const auto& k : singles) {
            const auto& v = adj.at(k);
            const auto others = distinct(v);
            bool tangled = false;
            for (const auto& o : others) if (std::binary_search(singles.begin(), singles.end(), o)) tangled = true;
            if (tangled) { ++nl.tangled; continue; }
            Group gr;
            gr.single = v.front().self;
            std::vector<Key> seen;
            for (const auto& r : v) {
                covered[r.link] = 1;
                const Key ok{r.other.lane.way_id, r.other.lane.band};
                if (std::find(seen.begin(), seen.end(), ok) != seen.end()) continue;
                seen.push_back(ok);
                LaneAt p = r.other;
                if (r.self.lane.direction != gr.single.lane.direction) p.lane.direction = flip(p.lane.direction);
                gr.pair.push_back(p);
            }
            nl.groups.push_back(gr);
        }
        for (std::size_t i = 0; i < g.links.size(); ++i) if (is_edge[i] && !covered[i]) nl.cont.push_back(edge[i]);
        // A Begin / End on a band that the same end also continues (a Both band continued in one travel direction only) starts or
        // ends a travel direction, not the band: the band keeps its width (design 2.4 rule 2).
        nl.begin_end.erase(std::remove_if(nl.begin_end.begin(), nl.begin_end.end(), [&](const LaneAt& la) {
            const auto it = adj.find({la.lane.way_id, la.lane.band});
            if (it == adj.end()) return false;
            for (const auto& r : it->second) if (r.self.end.which == la.end.which) return true;
            return false;
        }), nl.begin_end.end());
        return nl;
    }
    // ROADS ruling Q1 (R-2): a Begin / End lane has a zero-width taper at a node only where the road continues through that node -
    // its way end has a lane linked to another way there (a continue or a rule-2 group: a lane-count change along a continuing road,
    // whatever the node degree), or the end lies in a live shared interval (ruling A2). Elsewhere the lane meets the node at full width
    // and gets no width part. The one predicate of placement (rules 2 and 3) and of the I2 tag-2 check.
    static int begin_end_continues(const NodeLinks& nl, const LaneAt& la) {   // 1 continue, 2 group, 0 neither
        const auto same = [&](const LaneAt& o) { return o.lane.way_id == la.lane.way_id && o.end.which == la.end.which; };
        for (const auto& gr : nl.groups) {
            if (same(gr.single)) return 2;
            for (const auto& p : gr.pair) if (same(p)) return 2;
        }
        for (const auto& [a, c] : nl.cont) if (same(a) || same(c)) return 1;
        return 0;
    }
    static bool begin_end_tapers(const NodeLinks& nl, const LaneAt& la, bool shared) { return shared || begin_end_continues(nl, la) != 0; }
    // census: one record per (way, end, band) per construct() call; the last placement wins (a junction's unscale redoes the
    // shared targets with shared = false)
    void note_begin_end(const NodeLinks& nl, const LaneAt& la, std::int64_t node, bool shared) const {
        auto& v = tl_begin_ends();
        ComponentProfile::BeginEndRecord* at = nullptr;
        for (auto& x : v)
            if (x.way_id == la.lane.way_id && x.end == la.end.which && x.band == la.lane.band) at = &x;
        if (!at) { v.emplace_back(); at = &v.back(); }
        auto& r = *at;
        r.way_id = la.lane.way_id; r.end = static_cast<std::int8_t>(la.end.which); r.band = la.lane.band; r.node_id = node;
        r.degree = b.degree(node);
        const int cont = begin_end_continues(nl, la);
        r.via = shared ? 0 : cont == 0 ? -1 : static_cast<std::int8_t>(cont);
    }
    static std::vector<ComponentProfile::BeginEndRecord>& tl_begin_ends() { thread_local std::vector<ComponentProfile::BeginEndRecord> v; return v; }
    double station_of(const LaneAt& la) const { return node_station(way(la.lane.way_id), la.end.end->ref); }
    Edges edges_of(const LaneAt& la, const Profiles* pr) const {
        const auto& d = way(la.lane.way_id);
        if (!d.xs) return {};
        return lane_edges(d, pr ? find_profile(*pr, la.lane.way_id) : nullptr, la.lane.band, la.lane.direction, station_of(la));
    }
    double free_width_mm(const LaneAt& la) const {
        const auto& d = way(la.lane.way_id);
        return d.xs && la.lane.band < d.xs->bands.size() ? static_cast<double>(d.xs->bands[la.lane.band].width_mm) : 0.0;
    }
    // Q1: the pair shares the single lane's edges in proportion to its own free widths (integer mm, the remainder to the leftmost
    // lane in travel, the facing side), left to right.
    std::vector<Edges> share(const Group& gr, const Edges& single) const {
        std::vector<std::size_t> order(gr.pair.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::vector<double> cen(gr.pair.size());
        for (std::size_t i = 0; i < gr.pair.size(); ++i) cen[i] = edges_of(gr.pair[i], nullptr).centre();
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t c) { return cen[a] != cen[c] ? cen[a] > cen[c] : a < c; });
        const std::int64_t W = std::llround(single.width() * 1000.0);
        double sum = 0;
        for (const auto& p : gr.pair) sum += free_width_mm(p);
        std::vector<std::int64_t> mmw(gr.pair.size(), 0);
        std::int64_t used = 0;
        for (std::size_t i = 0; i < gr.pair.size(); ++i) {
            mmw[i] = sum > 0 ? static_cast<std::int64_t>(std::floor(static_cast<double>(W) * free_width_mm(gr.pair[i]) / sum)) : 0;
            used += mmw[i];
        }
        mmw[order[0]] += W - used;
        std::vector<Edges> out(gr.pair.size());
        double left = single.left;
        for (const auto i : order) {
            out[i] = {left, left - static_cast<double>(mmw[i]) / 1000.0};
            left = out[i].right;
        }
        return out;
    }
    static Edges outer(const std::vector<Edges>& v) {
        Edges e{v.front().left, v.front().right};
        for (const auto& x : v) { e.left = std::max(e.left, x.left); e.right = std::min(e.right, x.right); }
        return e;
    }

    // Per way end: the targets rule 2 / rule 3 align at one node.
    struct EndTargets {
        std::map<std::size_t, std::pair<double, bool>> width;   // band -> (target width m, taper)
        std::map<std::size_t, double> taper_len;                // band -> taper length
        std::map<std::size_t, double> partner_width;            // band -> the partner's counted free width the target was built toward (rule 2, item 13a)
        std::vector<std::pair<std::size_t, double>> centre;     // (band, target centre in its travel frame)
        std::vector<LaneDirection> dir;
    };
    // ROADS ruling W1 (2026-11-23): a part anchored at the way's OTHER end (not `which`) that rule 4 compresses - a rule-2 ramp, a
    // rule-3 end ramp, a rule-3 part at a station beyond its data stretch (its class ramp-out). Pointwise data (T3), a U1
    // transition and a width part rule 3 has read are never compressed and stay.
    static bool far_compressible(const ProfilePart& q, int which, double L, double s) {
        if (q.end < 0 || q.end == which || q.f.knots.empty() || q.transition || q.read) return false;
        if (q.data_m < 0) return true;
        const auto dist = [&](double x) { return q.end == 0 ? x : L - x; };
        return dist(s) > dist(q.data_m) + 1e-9;
    }
    // c0 (ref frame) aligning the position-target lanes with the node widths applied, and the residual (max |target - centre|).
    // Rule 2 (which >= 0, ROADS ruling W1) measures without the other end's compressible parts: on a way shorter than such a ramp it
    // still carries a value at this end that rule 4 later compresses away, and c0 would compensate a shift that does not stay.
    std::pair<double, double> align_offset(const WayData& d, const WayProfile& p, const EndTargets& t, double s, int which = -1) const {
        if (t.centre.empty()) return {0.0, 0.0};
        WayProfile q = p;
        if (which >= 0) {
            const auto drop = [&](std::vector<ProfilePart>& v) {
                v.erase(std::remove_if(v.begin(), v.end(), [&](const ProfilePart& x) { return far_compressible(x, which, d.length, s); }),
                        v.end());
            };
            drop(q.offset);
            for (auto& w : q.width) drop(w);
        }
        // node widths: the targets exactly at the node
        if (q.width.size() < d.xs->bands.size()) q.width.resize(d.xs->bands.size());
        for (const auto& [band, wt] : t.width) {
            ProfilePart part;
            part.f.knots = {{s, wt.first - q.band_width_m(band, s)}};
            q.width[band].push_back(part);
        }
        double sum = 0;
        std::vector<double> diff;
        for (std::size_t k = 0; k < t.centre.size(); ++k) {
            const Edges e = lane_edges(d, &q, t.centre[k].first, t.dir[k], s);
            const double dt = t.centre[k].second - e.centre();
            diff.push_back(t.dir[k] == LaneDirection::Backward ? -dt : dt);
            sum += diff.back();
        }
        const double c0 = sum / static_cast<double>(diff.size());
        double res = 0;
        for (const auto x : diff) res = std::max(res, std::abs(x - c0));
        return {c0, res};
    }
    static ProfilePart end_part(double L, int which, double len, double v, ProfileRule rule, std::int64_t node, bool taper) {
        ProfilePart p;
        p.rule = rule; p.node_id = node; p.taper = taper; p.end = static_cast<std::int8_t>(which);
        if (which == 0) p.f.knots = {{0.0, v}, {len, 0.0}};
        else p.f.knots = {{L - len, 0.0}, {L, v}};
        return p;
    }
    // Applies an end's targets as parts: width parts (taper over their own length, else over `relax`), then the offset over `relax`.
    // Returns the residual of the alignment.
    double apply_targets(const WayData& d, WayProfile& p, const EndTargets& t, int which, double relax, bool skip_relax, ProfileRule rule,
                         std::int64_t node, double* c0_out) const {
        const double s = which == 0 ? 0.0 : d.length;
        if (p.width.size() < d.xs->bands.size()) p.width.resize(d.xs->bands.size());
        const auto [c0, res] = align_offset(d, p, t, s, rule == ProfileRule::Relax ? which : -1);
        WayProfile pf;
        const bool far_drop = rule == ProfileRule::Relax;
        if (far_drop) {
            pf = p;
            for (auto& w : pf.width)
                w.erase(std::remove_if(w.begin(), w.end(), [&](const ProfilePart& x) { return far_compressible(x, which, d.length, s); }), w.end());
        }
        for (const auto& [band, wt] : t.width) {
            const double delta = wt.first - (far_drop ? pf : p).band_width_m(band, s);
            if (std::abs(delta) < 1e-9) continue;
            const bool taper = wt.second;
            if (!taper && (skip_relax || !(relax > 0.0))) continue;
            const auto tl = t.taper_len.find(band);
            const double len = taper ? std::min(tl == t.taper_len.end() ? relax : tl->second, d.length) : relax;
            if (!(len > 0.0)) continue;
            auto part = end_part(d.length, which, len, delta, rule, node, taper);
            if (rule == ProfileRule::Relax && !taper)
                if (const auto pw = t.partner_width.find(band); pw != t.partner_width.end()) part.partner_m = pw->second;
            p.width[band].push_back(std::move(part));
        }
        if (c0_out) *c0_out = c0;
        if (std::abs(c0) >= 1e-9 && !skip_relax && relax > 0.0) p.offset.push_back(end_part(d.length, which, relax, c0, rule, node, false));
        return res;
    }

    // Rule 2 at one component node.
    void rule2(std::int64_t node, const std::vector<std::int64_t>& comp_ways, Profiles& pr) const {
        const NodeLaneGraph& g = graph(node);
        const NodeLinks nl = node_links(g);
        const auto receives = [&](const LaneAt& la) {
            return la.end.end && la.end.which >= 0 && la.end.end->role != CarriagewayRole::Secondary &&
                   std::binary_search(comp_ways.begin(), comp_ways.end(), la.lane.way_id) && way(la.lane.way_id).ok;
        };
        const auto secondary = [&](const LaneAt& la) { return la.end.end && la.end.end->role == CarriagewayRole::Secondary; };
        std::map<std::pair<std::int64_t, int>, EndTargets> tg;   // (way, which)
        const auto add_pos = [&](const LaneAt& la, const Edges& e, bool taper, double taper_len, double partner_w) {
            auto& t = tg[{la.lane.way_id, la.end.which}];
            t.partner_width[la.lane.band] = partner_w;
            t.centre.push_back({la.lane.band, e.centre()});
            t.dir.push_back(la.lane.direction);
            t.width[la.lane.band] = {e.width(), taper};
            if (taper) t.taper_len[la.lane.band] = taper_len;
        };
        // ROADS item 13b (ruling 2026-11-29): the relax target of a linked pair stays the midpoint unless, with it, a side's relax part
        // would pass the edge rate profile.shift_max_m_per_m of its class over the room it has; then the target moves toward the
        // squeezed side, just far enough that it sits at the limit, never further than the other side can take at the same limit; when
        // both together cannot absorb the difference the displacement is shared in proportion to room (equal rate). A side's edge
        // moves by |target - own edge|; its relax part (smooth step, peak slope 2 d / len) is min(relax_m, the way's share of its length
        // under rule 4: relax_m x min(1, L / (relax_m + the other end's claim))) long. Node-local inputs only (way lengths, counted
        // edges, the plan's end claims). Returns the share of the edge difference the first side (a) moves: 0.5 = the midpoint, bit-identical to before.
        const auto relax_room = [&](const LaneAt& la) {
            const SurfaceWay* sw = surface_way(la.lane.way_id);
            if (!sw) return 0.0;
            const SurfaceEndClaim& mine = la.end.which == 0 ? sw->start : sw->end;
            const SurfaceEndClaim& other = la.end.which == 0 ? sw->end : sw->start;
            const double L = way(la.lane.way_id).length;
            if (!(mine.relax_m > 0.0) || !(L > 0.0)) return 0.0;
            return mine.relax_m * std::min(1.0, L / (mine.relax_m + other.claim_m));
        };
        // one weight per linked pair of ways (all bands of the pair share it, or the way-level offset alignment would leave the bands
        // apart); an end that also sits in a group, a begin/end or a second pair keeps the midpoint
        std::map<std::tuple<std::int64_t, int, std::int64_t, int>, double> pair_m;
        std::map<std::pair<std::int64_t, int>, std::set<std::pair<std::int64_t, int>>> end_partners;
        for (const auto& [a, c] : nl.cont) {
            if (secondary(a) || secondary(c) || !receives(a) || !receives(c)) continue;
            const Edges ea = edges_of(a, nullptr), ec = edges_of(c, nullptr);
            auto& m = pair_m[{a.lane.way_id, a.end.which, c.lane.way_id, c.end.which}];
            m = std::max(m, std::max(std::abs(ec.left - ea.left), std::abs(ec.right - ea.right)));
            end_partners[{a.lane.way_id, a.end.which}].insert({c.lane.way_id, c.end.which});
            end_partners[{c.lane.way_id, c.end.which}].insert({a.lane.way_id, a.end.which});
        }
        std::set<std::pair<std::int64_t, int>> other_use;
        for (const auto& gr : nl.groups) {
            other_use.insert({gr.single.lane.way_id, gr.single.end.which});
            for (const auto& p : gr.pair) other_use.insert({p.lane.way_id, p.end.which});
        }
        for (const auto& la : nl.begin_end) other_use.insert({la.lane.way_id, la.end.which});
        // a way inside a shared interval (fork / merge) has its room taken by the rule-3 parts: its pair keeps the midpoint
        const auto in_interval = [&](std::int64_t way_id) {
            for (const auto& si : plan.intervals) {
                if (si.secondary.way_id == way_id) return true;
                for (const auto& l : si.secondary_legs) if (l.way_id == way_id) return true;
                for (const auto& l : si.primary_legs) if (l.way_id == way_id) return true;
            }
            return false;
        };
        const auto relax_weight = [&](const LaneAt& a, const LaneAt& c, const Edges&, const Edges&) {
            const std::pair<std::int64_t, int> ka{a.lane.way_id, a.end.which}, kc{c.lane.way_id, c.end.which};
            if (end_partners[ka].size() != 1 || end_partners[kc].size() != 1 || other_use.count(ka) || other_use.count(kc)) return 0.5;
            const double M = pair_m[{ka.first, ka.second, kc.first, kc.second}];
            const double ra_ = relax_room(a), rc_ = relax_room(c);
            if (!(M > 1e-9) || !(ra_ > 0.0) || !(rc_ > 0.0)) return 0.5;
            const auto* ca = way(a.lane.way_id).cls;
            const auto* cc = way(c.lane.way_id).cls;
            const double capA = rules.shift_max_m_per_m(ca ? ca->highway : std::string()) * ra_ / 2.0;
            const double capC = rules.shift_max_m_per_m(cc ? cc->highway : std::string()) * rc_ / 2.0;
            if (0.5 * M <= capA + 1e-12 && 0.5 * M <= capC + 1e-12) return 0.5;
            if (in_interval(ka.first) || in_interval(kc.first)) return 0.5;
            if (capA + capC < M) return ra_ / (ra_ + rc_);
            return 0.5 * M > capA ? capA / M : 1.0 - capC / M;
        };
        for (const auto& [a, c] : nl.cont) {
            if (secondary(a) || secondary(c)) continue;
            const bool ra = receives(a), rc = receives(c);
            if (!ra && !rc) continue;
            const Edges ea = edges_of(a, nullptr), ec = edges_of(c, nullptr);
            Edges target;
            if (ra && rc) { const double tw = relax_weight(a, c, ea, ec); target = {ea.left + tw * (ec.left - ea.left), ea.right + tw * (ec.right - ea.right)}; if (tw == 0.5) target = {(ea.left + ec.left) / 2.0, (ea.right + ec.right) / 2.0}; }
            else target = ra ? ec : ea;
            if (ra) add_pos(a, target, false, 0, ec.width());
            if (rc) add_pos(c, target, false, 0, ea.width());
        }
        for (const auto& gr : nl.groups) {
            if (secondary(gr.single)) continue;
            std::vector<Edges> pe;
            bool any_fixed_pair = false, any_recv = receives(gr.single);
            for (const auto& p : gr.pair) {
                pe.push_back(edges_of(p, nullptr));
                if (!secondary(p) && !receives(p)) any_fixed_pair = true;
                if (receives(p)) any_recv = true;
            }
            if (!any_recv) continue;
            const Edges es = edges_of(gr.single, nullptr), eo = outer(pe);
            Edges target;
            if (!receives(gr.single)) target = es;
            else if (any_fixed_pair) target = eo;
            else target = {(es.left + eo.left) / 2.0, (es.right + eo.right) / 2.0};
            target = {target.left, target.left - static_cast<double>(std::llround(target.width() * 1000.0)) / 1000.0};
            if (receives(gr.single)) add_pos(gr.single, target, false, 0, eo.width());
            const auto sh = share(gr, target);
            for (std::size_t i = 0; i < gr.pair.size(); ++i) {
                if (!receives(gr.pair[i])) continue;
                const auto* cls = way(gr.pair[i].lane.way_id).cls;
                add_pos(gr.pair[i], sh[i], true, static_cast<double>(cls->taper.width_change_m), es.width());
            }
        }
        for (const auto& la : nl.begin_end) {
            if (!receives(la)) continue;
            note_begin_end(nl, la, node, false);
            if (!begin_end_tapers(nl, la, false)) continue;   // ROADS ruling Q1: full width at the node, no width part
            auto& t = tg[{la.lane.way_id, la.end.which}];
            t.width[la.lane.band] = {0.0, true};
            t.taper_len[la.lane.band] = static_cast<double>(way(la.lane.way_id).cls->taper.lane_add_m);
        }
        for (const auto& [key, t] : tg) {
            const auto& d = way(key.first);
            auto& p = pr[key.first];
            const SurfaceWay* swy = surface_way(key.first);
            const SurfaceEndClaim* cl = swy ? (key.second == 0 ? &swy->start : &swy->end) : nullptr;
            const double relax = cl ? cl->relax_m : 0.0;
            const bool zero = cl && cl->relax_zero;
            apply_targets(d, p, t, key.second, relax, zero, ProfileRule::Relax, node, nullptr);
        }
    }

    static bool rule4(WayProfile& p) { return apply_length_budget(p); }   // rule 4, see apply_length_budget

    // ---- rule 3 ----
    // Node alignment targets of a secondary end's linked lanes: against the solved partner lanes.
    // partners: the lanes on the other side of each link (census gate h0 reads their heading at the node)
    struct SecAlign { EndTargets t; std::vector<Edges> want; std::vector<LaneAt> lanes; std::vector<std::size_t> be_bands; std::vector<LaneAt> partners; };
    // k scales the target edges (ROADS ruling Q-b: a secondary end with a shared interval gets its linked targets in the primary frame,
    // edge / cos(theta(0)); 1 everywhere else).
    SecAlign secondary_targets(const NodeLaneGraph& g, const LaneGraphEnd& sec, const Profiles& pr, double k = 1.0, bool shared = false) const {
        SecAlign sa;
        const NodeLinks nl = node_links(g);
        const auto mine = [&](const LaneAt& la) { return la.end.end && la.end.end->way_id == sec.way_id && la.end.end->ref == sec.ref; };
        const auto add = [&](const LaneAt& la, const Edges& e0, bool taper) {
            const Edges e{e0.left * k, e0.right * k};
            sa.t.centre.push_back({la.lane.band, e.centre()});
            sa.t.dir.push_back(la.lane.direction);
            sa.t.width[la.lane.band] = {e.width(), taper};
            sa.t.taper_len[la.lane.band] = static_cast<double>(way(la.lane.way_id).cls->taper.width_change_m);
            sa.want.push_back(e);
            sa.lanes.push_back(la);
        };
        for (const auto& [a, c] : nl.cont) {
            if (mine(a) && !mine(c)) { add(a, edges_of(c, &pr), true); sa.partners.push_back(c); }
            else if (mine(c) && !mine(a)) { add(c, edges_of(a, &pr), true); sa.partners.push_back(a); }
        }
        for (const auto& gr : nl.groups) {
            if (mine(gr.single)) {
                std::vector<Edges> pe;
                for (const auto& p : gr.pair) { pe.push_back(edges_of(p, &pr)); sa.partners.push_back(p); }
                add(gr.single, outer(pe), true);
                continue;
            }
            for (std::size_t i = 0; i < gr.pair.size(); ++i)
                if (mine(gr.pair[i])) { add(gr.pair[i], share(gr, edges_of(gr.single, &pr))[i], true); sa.partners.push_back(gr.single); }
        }
        // ROADS ruling A2: inside a shared interval a Begin / End lane of a secondary grows from 0 at the node over the class
        // width_change_m (rule 3 holds its facing edge, see hold_facing_edge); elsewhere over lane_add_m as before
        for (const auto& la : nl.begin_end)
            if (mine(la)) {
                note_begin_end(nl, la, g.node_id, shared);
                if (!begin_end_tapers(nl, la, shared)) continue;   // ROADS ruling Q1: full width at the node, no width part
                sa.t.width[la.lane.band] = {0.0, true};
                sa.t.taper_len[la.lane.band] = static_cast<double>(shared ? way(la.lane.way_id).cls->taper.width_change_m
                                                                          : way(la.lane.way_id).cls->taper.lane_add_m);
                sa.be_bands.push_back(la.lane.band);
            }
        return sa;
    }

    // A chain sampled every metre (walk frame).
    struct ChainPt { double x = 0, y = 0, dx = 1, dy = 0; std::int64_t way = 0; double s = 0; bool leaves = true; };
    std::vector<ChainPt> chain_samples(const std::vector<ChainLeg>& legs) const {
        std::vector<ChainPt> out;
        if (legs.empty()) return out;
        const double total = legs.back().to_m;
        for (double dd = 0.0; dd <= total; dd += 1.0) {
            const ChainLeg* leg = &legs.front();
            for (const auto& l : legs) if (l.from_m <= dd) leg = &l;
            const auto& d = way(leg->way_id);
            if (!d.ref || d.samples.empty()) continue;
            const double s0 = node_station(d, leg->ref);
            const double s = std::clamp(leg->leaves ? s0 + (dd - leg->from_m) : s0 - (dd - leg->from_m), 0.0, d.length);
            const auto pose = d.ref->at(s);
            if (!pose) continue;
            double sn, cs; det::sincos(pose->heading, sn, cs);
            out.push_back({pose->x, pose->y, leg->leaves ? cs : -cs, leg->leaves ? sn : -sn, leg->way_id, s, leg->leaves});
        }
        return out;
    }
    struct LegPos { const ChainLeg* leg = nullptr; double s = 0; };
    LegPos leg_at(const std::vector<ChainLeg>& legs, double dd) const {
        LegPos r;
        for (const auto& l : legs) if (l.from_m <= dd) r.leg = &l;
        if (!r.leg) return r;
        const auto& d = way(r.leg->way_id);
        const double s0 = node_station(d, r.leg->ref);
        r.s = std::clamp(r.leg->leaves ? s0 + (dd - r.leg->from_m) : s0 - (dd - r.leg->from_m), 0.0, d.length);
        return r;
    }
    struct Proj { bool found = false; std::size_t k = 0; double t = 0; };
    // The plan's projection (road_surface_plan.cpp measure): the nearest primary chain sample to (x, y) among the first d + 101
    // (d the secondary's chain distance); validity is judged by the caller from the gap, as the plan does.
    static Proj project(const std::vector<ChainPt>& c, double x, double y, double d) {
        Proj r;
        double best = -1;
        const std::size_t lim = std::min(c.size(), static_cast<std::size_t>(d) + 101);
        for (std::size_t k = 0; k < lim; ++k) {
            const double qx = x - c[k].x, qy = y - c[k].y, dd = qx * qx + qy * qy;
            if (best < 0 || dd < best) { best = dd; r.k = k; }
        }
        if (best < 0) return r;
        const ChainPt& p = c[r.k];
        r.t = (x - p.x) * -p.dy + (y - p.y) * p.dx;
        r.found = true;
        return r;
    }
    static double paved_width(const WayData& d, double s) {
        const CarriagewayEdges e = carriageway_edges(*d.xs, s);
        return e.left - e.right;
    }
    // The facing gap of one secondary chain station: secondary facing driving edge (free or solved) against the primary's.
    struct GapAt {
        bool valid = false;
        double g_free = 0, d_shift = 0, g_solved = 0, g_cur = 0;
        double d_shift_slope = 0;  // d(d_shift) / d(primary chain distance): the primary facing edge's own profile slope (0 if free)
        double cos_theta = 1;      // the two unit tangents (both walking away from the node), dot product
        double t_sol = 0, a_sol = 0;   // the solved facing edge in the primary's frame: lateral, and chain distance along it
        double sx = 0, sy = 0, px = 0, py = 0;   // census views: the two solved facing lane edge points (world)
        // with `closed` (ROADS items 2 / 3, report only): the served facing outer edges' gap and the free facing non-counted widths
        bool outer = false;
        double g_outer = 0, w_s = 0, w_p = 0;
    };
    // data_view (ROADS ruling Z2, 2026-11-23): g_cur as rule 3's pointwise data reads it - the secondary without the parts anchored
    // at the far end of the sample's way that rule 4 compresses (W1's far_compressible; read parts and transitions stay). After rule 4
    // those ramps are gone from the data stretch, so the data must not compensate them.
    // ROADS ruling Z4 (2026-11-24): "free" for rule 3 - and for every check that classifies a pair as overlapping or open on free
    // geometry (ruling Z4-verify, the same function) - is the secondary's raw edge against the primary as the interval finds it: the
    // primary's FROZEN edge (every part it carries when rule 3 reads it; frozen primaries take no later parts, so the verifier reads
    // the same edge). g_free, g_cur and d_shift read it; d_shift is then 0. raw_ref: the primary's raw edge instead (the surface
    // plan's reference, used only to measure the primary's shift at the plan's nose).
    GapAt gap_at(const SharedInterval& si, const std::vector<ChainPt>& pc, double dd, const Profiles& pr,
                 const std::vector<std::int64_t>* closed = nullptr, bool data_view = false, bool raw_ref = false) const {
        GapAt r;
        const LegPos lp = leg_at(si.secondary_legs, dd);
        if (!lp.leg || pc.empty()) return r;
        const auto& d = way(lp.leg->way_id);
        if (!d.ok) return r;
        const double sigma = si.secondary_left ? 1.0 : -1.0;
        // the secondary's facing side (toward the primary) is walk-right when it lies left
        const bool face_walk_left = !si.secondary_left;
        const bool face_ref_left = face_walk_left == lp.leg->leaves;
        const WayProfile* sp = find_profile(pr, lp.leg->way_id);
        const double te_free = driving_edge(d, nullptr, lp.s, face_ref_left);
        const double te_sol = driving_edge(d, sp, lp.s, face_ref_left);
        const auto pose = d.ref->at(lp.s);
        if (!pose) return r;
        double sn, cs; det::sincos(pose->heading, sn, cs);
        const double ex = pose->x - te_free * sn, ey = pose->y + te_free * cs;
        const Proj pj = project(pc, ex, ey, dd);
        if (!pj.found) return r;
        const ChainPt& p = pc[pj.k];
        const auto& pd = way(p.way);
        if (!pd.ok) return r;
        const bool pface_ref_left = si.secondary_left == p.leaves;   // the primary faces walk-left when the secondary lies left
        const WayProfile* pp = find_profile(pr, p.way);
        const double w = p.leaves ? 1.0 : -1.0;
        const double tpf = w * driving_edge(pd, nullptr, p.s, pface_ref_left);
        const double tps = w * driving_edge(pd, pp, p.s, pface_ref_left);
        const double tref = raw_ref ? tpf : tps;
        const double sx = pose->x - te_sol * sn, sy = pose->y + te_sol * cs;
        const double ts = (sx - p.x) * -p.dy + (sy - p.y) * p.dx;
        r.g_free = sigma * (pj.t - tref);
        // the plan's invalid projection (measure, R2d P1): a gap below minus both paved widths
        r.valid = r.g_free >= -(paved_width(pd, p.s) + paved_width(d, lp.s));
        r.d_shift = sigma * (tps - tref);
        if (pp) {
            std::vector<double> sl(pd.xs->bands.size() + 1);
            if (raw_ref && pp->boundary_slopes_at(p.s, sl)) r.d_shift_slope = sigma * (pface_ref_left ? sl[pd.first_band] : sl[pd.last_band + 1]);
        }
        r.g_solved = sigma * (ts - tps);
        r.g_cur = sigma * (ts - tref);   // the secondary edge with every part placed so far, against the reference
        if (data_view && sp) {
            const int near = lp.leg->leaves ? 0 : 1;   // the end the chain enters the way by
            const auto far = [&](const ProfilePart& x) { return far_compressible(x, near, d.length, lp.s); };
            bool any = std::any_of(sp->offset.begin(), sp->offset.end(), far);
            for (const auto& wb : sp->width) any = any || std::any_of(wb.begin(), wb.end(), far);
            if (any) {
                WayProfile q = *sp;
                q.offset.erase(std::remove_if(q.offset.begin(), q.offset.end(), far), q.offset.end());
                for (auto& wb : q.width) wb.erase(std::remove_if(wb.begin(), wb.end(), far), wb.end());
                const double te_cur = driving_edge(d, &q, lp.s, face_ref_left);
                const double cx = pose->x - te_cur * sn, cy = pose->y + te_cur * cs;
                r.g_cur = sigma * ((cx - p.x) * -p.dy + (cy - p.y) * p.dx - tref);
            }
        }
        const double wl = lp.leg->leaves ? 1.0 : -1.0;
        r.cos_theta = node_tangent_cos(wl * cs, wl * sn, p.dx, p.dy);   // ROADS ruling P2: the plan's function
        r.t_sol = ts;
        r.a_sol = static_cast<double>(pj.k) + (sx - p.x) * p.dx + (sy - p.y) * p.dy;
        r.sx = sx; r.sy = sy;
        // the primary point at the foot of the secondary point on the chain tangent (not at the chain vertex), so the two points
        // are exactly |g_solved| apart: at the vertex the gore polygon showed up to half a chain step of along-road offset as width
        const double along = (sx - p.x) * p.dx + (sy - p.y) * p.dy;
        r.px = p.x + along * p.dx - tps * p.dy; r.py = p.y + along * p.dy + tps * p.dx;
        if (closed) {
            std::vector<double> bs(d.xs->bands.size() + 1), bp(pd.xs->bands.size() + 1);
            if (served(lp.leg->way_id, sp, *closed, lp.s, bs) && served(p.way, pp, *closed, p.s, bp)) {
                const std::size_t so = face_ref_left ? 0 : bs.size() - 1, po = pface_ref_left ? 0 : bp.size() - 1;
                const double ox = pose->x - bs[so] * sn, oy = pose->y + bs[so] * cs;
                const double tso = (ox - p.x) * -p.dy + (oy - p.y) * p.dx;
                r.g_outer = sigma * (tso - w * bp[po]);
                const auto fs = bounds(d, nullptr, lp.s);
                const auto fp = bounds(pd, nullptr, p.s);
                r.w_s = std::abs(fs[so] - (face_ref_left ? fs[d.first_band] : fs[d.last_band + 1]));
                r.w_p = std::abs(fp[po] - (pface_ref_left ? fp[pd.first_band] : fp[pd.last_band + 1]));
                r.outer = true;
            }
        }
        return r;
    }

    struct Rule3Out {
        bool node_target = false;
        double c0 = 0, need_rate = 0;
        double d_lo = -1, d_hi = -1;       // the shared-overlap stretch along the secondary chain (d_lo < 0: none)
        bool cos_node_valid = false, cos_last_valid = false;
        double cos_node = 1, cos_last = 1, min_cos = 1;
        bool angle = false;
        bool junction = false;             // ROADS ruling 4b: nothing was placed
        bool open_junction = false;        // census (P2'): junction by the open rate (c)
        bool angle_junction = false;       // census (P2'): the plan's node-angle flag
        double g_free0 = 0, open_m = -1, open_rate = 0;   // ROADS ruling (c), see IntervalNote
        double nose_m = -1, nose_beyond_claim_m = 0;      // ROADS ruling Z4, see IntervalNote
        int nose_status = 0;
        bool nose_outside_component = false;              // ROADS ruling Z4-claim
        double g_free_mean = 0;            // census: the mean free gap over the valid samples up to the open end
        double d_last_coarse = -1, d_last_loc = -1;   // census: the last g_free < 0 nose_step_m sample and the located d_last'
        double push_coarse = 0, push_loc = 0;          // census: the overlap part at those two stations (the ramp-out start)
        double g_max = 0, fo_end = 0, fp_end = 0, fp_v = 0;   // census (ROADS J2), see IntervalNote
        double max_shift = 0;                                 // census (LANDING row), see IntervalNote
        double brk_deg = 0, brk_at_m = 0, head0_deg = 0;      // census (landing design note), see IntervalNote
        double brk_node_deg = 0, brk_far_deg = 0, h0_deg = -1, node_slope = 0;   // census (ROADS ruling B), see IntervalNote
        double node_slope_want = 0; int node_slope_source = 0;   // census (ROADS ruling B), see IntervalNote
        int arc_status = 0;   // census (ROADS ruling B, d_last' arc), see IntervalNote
        double arc_break_deg = 0, arc_t_m = 0, arc_r_m = 0, arc_turn_deg = 0, arc_dev_m = 0, arc_tol_m = 0, arc_lo_m = -1, arc_hi_m = -1;
        double g1_arc_m = 0, g1_arc_at_m = 0;
        double far_off_m = 0, excess_m = 0; int rule_a = 0;   // census (ROADS R6 item 11), see IntervalNote
        double g1_dev_m = -1, g1_at_m = 0, g2_short_m = 0, g2_at_m = 0, g3_resid_m = 0;   // census (landing gates), see IntervalNote
        double primary_need_m = -1, fa_max_m = -1, g2_sec_m = 0;   // rule c / census, see IntervalNote
        int ramp_o = -1, ramp_p = -1;                         // census (ROADS S2), see IntervalNote
        int cap_o = 0, cap_p = 0;                             // census (ROADS S3), see IntervalNote
        std::vector<ComponentProfile::SharedStretch> stretches;
    };
    // Rule 3 for one live interval (design 2.4, ruling A). At every sample d (nose_step_m apart, node to open end) with the free facing
    // gap g < 0 (the secondary edge with every part placed so far, against the free primary edge) the secondary shifts rigidly by
    // c_s = -g / cos(theta) + d_p (d_p: the primary's solved shift of its facing edge), no rate limit; with g >= 0, c_s = d_p. Two
    // terms: the overlap part (-g / cos) up to the last sample with g < 0, then ramped out at the class rate 1 / shift_m_per_m; the
    // d_p part up to the open end, then ramped out at the class rate. A sample with g < 0 and cos(theta) < shared_min_cos marks the
    // interval `angle` (no shared surface). An invalid projection holds the previous values. With linked lanes at the node c(0) is
    // their alignment (I2 exact there).
    // ROADS ruling Z4 (2026-11-24): a reached interval's nose for rule 3 and I5 lies where the gap on rule 3's reference is nose_gap_m.
    // The surface plan located it on raw geometry; the two differ by the primary's own shift there. Searched within +-(that shift,
    // rounded up to nose_step_m) of the plan's station, on the shared_knot_min_step_m grid, the first crossing linear between samples;
    // no crossing keeps the plan's station. The plan's station stays what it claimed with. Ruling Z4-claim: a nose located past the
    // plan's claim is only counted while every way between the two stations belongs to the component; otherwise it is a fallback.
    struct NoseFix { double m = -1, beyond_claim = 0; int status = 0; bool outside = false; };
    NoseFix locate_nose(const SharedInterval& si, const std::vector<std::int64_t>& comp_ways, const Profiles& pr) const {
        NoseFix nf;
        if (!si.reached || si.secondary_open_m <= 0.0) return nf;
        const auto pc = chain_samples(si.primary_legs);
        const double open = si.secondary_open_m;
        const GapAt graw = gap_at(si, pc, open, pr, nullptr, false, true);
        const GapAt gref = gap_at(si, pc, open, pr);
        if (!graw.valid || !gref.valid) return nf;
        const double step = static_cast<double>(sr.nose_step_m);
        const double shift = std::abs(gref.g_free - graw.g_free);
        if (shift <= 0.0) return nf;
        const double win = std::ceil(shift / step) * step;
        const double ng = static_cast<double>(sr.nose_gap_m), hf = rules.shared_knot_min_step_m;
        const double total = si.secondary_legs.empty() ? 0.0 : si.secondary_legs.back().to_m;
        const double a = std::max(0.0, open - win), bq = std::min(total, open + win);
        std::vector<double> xs{a};
        for (auto i = static_cast<std::int64_t>(std::floor(a / hf)) + 1;; ++i) {
            const double x = static_cast<double>(i) * hf;
            if (x >= bq - 1e-9) break;
            xs.push_back(x);
        }
        if (bq > a + 1e-9) xs.push_back(bq);
        nf.status = 2;
        bool have = false;
        double x0 = 0, g0 = 0;
        for (const double x : xs) {
            const GapAt g = gap_at(si, pc, x, pr);
            if (!g.valid) continue;
            if (have && g0 < ng && g.g_free >= ng) { nf.m = x0 + (x - x0) * (ng - g0) / (g.g_free - g0); nf.status = 1; break; }
            have = true; x0 = x; g0 = g.g_free;
        }
        if (nf.status != 1) return nf;
        // the plan's claim along the chain: each leg's claim at the end the chain enters it by, from the legs reached by the plan's station
        double reach = 0;
        for (const auto& L : si.secondary_legs) {
            if (L.from_m > open + 1e-9) break;
            if (const SurfaceWay* w = surface_way(L.way_id)) reach = std::max(reach, L.from_m + (L.leaves ? w->start.claim_m : w->end.claim_m));
        }
        if (nf.m > reach) nf.beyond_claim = nf.m - reach;
        // outside the component: the located station's way, and - moved forward - every way the nose now reaches past the plan's
        // station (a backward move places nothing new; the plan's own station is the plan's business)
        for (const auto& L : si.secondary_legs) {
            const bool at = L.from_m <= nf.m && nf.m <= L.to_m;
            const bool past = nf.m > open && L.to_m > open && L.from_m < nf.m;
            if ((at || past) && !std::binary_search(comp_ways.begin(), comp_ways.end(), L.way_id)) nf.outside = true;
        }
        return nf;
    }
    Rule3Out rule3(const SharedInterval& si, const std::vector<std::int64_t>& comp_ways, Profiles& pr) const {
        const NoseFix nf = locate_nose(si, comp_ways, pr);
        Rule3Out out;
        if (nf.status == 1 && !nf.outside) {
            SharedInterval sl = si;
            sl.secondary_open_m = nf.m;
            out = rule3_body(sl, comp_ways, pr);
        } else out = rule3_body(si, comp_ways, pr);
        out.nose_m = nf.m; out.nose_status = nf.status; out.nose_beyond_claim_m = nf.beyond_claim; out.nose_outside_component = nf.outside;
        return out;
    }
    Rule3Out rule3_body(const SharedInterval& si, const std::vector<std::int64_t>& comp_ways, Profiles& pr) const {
        Rule3Out out;
        const auto& sd = way(si.secondary.way_id);
        const NodeLaneGraph& g = graph(si.node_id);
        const int which = si.secondary.ref == 0 ? 0 : (sd.way && si.secondary.ref + 1 == sd.way->node_ids.size() ? 1 : -1);
        auto& sp = pr[si.secondary.way_id];
        double c0 = 0;
        const auto pc0 = chain_samples(si.primary_legs);
        const GapAt ga0 = gap_at(si, pc0, 0.0, pr);
        // ROADS ruling Q-b: the linked targets in the primary frame (edge / cos(theta(0))); undone below if the end is a junction
        const double k0 = ga0.valid ? 1.0 / std::max(ga0.cos_theta, sr.shared_min_cos) : 1.0;
        std::vector<std::size_t> wsize;
        std::vector<LaneAt> partners;   // census gate h0
        const std::size_t osize = sp.offset.size();
        // ROADS ruling A2: with no lane-linked c(0) the facing driving edge is held while the secondary's Begin / End lanes grow from
        // width 0: an offset part cancels the facing edge's movement from those width parts (on the far side the lane grows); rule 3
        // then sets that edge on the primary's outer driving-lane edge (g = 0). No zero-width lane on its own reference line.
        const auto hold_facing_edge = [&](const SecAlign& sa) {
            if (sa.be_bands.empty() || !sa.t.centre.empty()) return;
            const bool face_ref_left = (!si.secondary_left) == si.secondary.leaves_node;
            WayProfile without = sp;
            std::vector<double> st;
            for (const auto band : sa.be_bands) {
                if (band >= sp.width.size() || band >= wsize.size() || sp.width[band].size() <= wsize[band]) continue;
                without.width[band].resize(wsize[band]);
                for (std::size_t q = wsize[band]; q < sp.width[band].size(); ++q)
                    for (const auto& kk : sp.width[band][q].f.knots) st.push_back(kk.s_m);
            }
            if (st.empty()) return;
            std::sort(st.begin(), st.end());
            st.erase(std::unique(st.begin(), st.end()), st.end());
            ProfilePart part;
            part.rule = ProfileRule::Secondary; part.node_id = si.node_id; part.end = static_cast<std::int8_t>(which);
            bool any = false;
            for (const auto x : st) {
                const double dv = driving_edge(sd, &without, x, face_ref_left) - driving_edge(sd, &sp, x, face_ref_left);
                part.f.knots.push_back({x, dv, 0.0});
                any = any || std::abs(dv) > 1e-12;
            }
            if (any) sp.offset.push_back(std::move(part));
        };
        if (which >= 0) {
            const SecAlign sa = secondary_targets(g, si.secondary, pr, k0, true);
            if (sp.width.size() < sd.xs->bands.size()) sp.width.resize(sd.xs->bands.size());
            for (const auto& w : sp.width) wsize.push_back(w.size());
            // widths only (the offset is the chain function below)
            apply_targets(sd, sp, sa.t, which, 0.0, true, ProfileRule::Secondary, si.node_id, &c0);
            out.node_target = !sa.t.centre.empty();
            partners = sa.partners;
            hold_facing_edge(sa);
        }
        const auto unscale = [&]() {   // a junction keeps I2 in the secondary frame and no held edge: the targets again with k = 1
            if (which < 0) return;
            sp.offset.resize(osize);
            for (std::size_t b2 = 0; b2 < wsize.size(); ++b2) sp.width[b2].resize(wsize[b2]);
            const SecAlign sa = secondary_targets(g, si.secondary, pr, 1.0);
            apply_targets(sd, sp, sa.t, which, 0.0, true, ProfileRule::Secondary, si.node_id, &c0);
            out.c0 = c0;
        };
        out.c0 = c0;
        const double sigma = si.secondary_left ? 1.0 : -1.0;
        const double w0 = si.secondary.leaves_node ? 1.0 : -1.0;
        const double shift = static_cast<double>(sd.cls->taper.shift_m_per_m);
        const double step = static_cast<double>(sr.nose_step_m);
        const double min_cos = sr.shared_min_cos;
        const auto& pc = pc0;
        std::vector<double> ds, vo, vp;   // station, overlap part, d_p part
        double last_o = 0, last_p = 0, d_first = -1, d_last = -1, p_slope0 = 0;
        bool node_angle = false;   // the node sample (dd = 0) with a free c(0), g < 0 and theta(0) below shared_min_cos
        // ROADS ruling (c): the free opening. The first g_free >= 0 crossing after an overlapping node sample, linear between the valid
        // samples around it; free geometry only (no part of any rule), so the classification does not depend on placement
        out.g_free0 = ga0.valid ? ga0.g_free : 0.0;
        bool crossed = !(ga0.valid && ga0.g_free < 0);
        double prev_d = 0, prev_g = out.g_free0;
        int n_free = 0;
        const double hf = rules.shared_knot_min_step_m;
        // ROADS ruling I5 (ii): the open end is located, not quantised; when it lies between two nose_step_m samples it is a sample
        // (and a knot) of its own
        std::vector<double> stations;
        for (double dd = 0.0; dd <= si.secondary_open_m + 1e-9; dd += step) stations.push_back(dd);
        if (stations.empty() || si.secondary_open_m - stations.back() > 1e-9) stations.push_back(si.secondary_open_m);
        for (const double dd : stations) {
            const GapAt ga = gap_at(si, pc, dd, pr, nullptr, true);
            if (ga.valid) { out.g_free_mean += ga.g_free; ++n_free; }
            if (!crossed && ga.valid && dd > 0.0) {
                if (ga.g_free >= 0) {
                    crossed = true;
                    // ROADS ruling d_last' (2026-11-23): L_ov is located like the nose, on the shared_knot_min_step_m samples inside
                    // the bracketing segment and linear in the bracketing fine pair
                    double lo_d = prev_d, lo_g = prev_g;
                    out.open_m = -1;
                    for (auto i = static_cast<std::int64_t>(std::floor(prev_d / hf + 1e-9)) + 1;; ++i) {
                        const double x = static_cast<double>(i) * hf;
                        if (x >= dd - 1e-9) break;
                        const GapAt gf = gap_at(si, pc, x, pr);
                        if (!gf.valid) continue;
                        if (gf.g_free >= 0) { out.open_m = lo_d + (x - lo_d) * (-lo_g) / (gf.g_free - lo_g); break; }
                        lo_d = x; lo_g = gf.g_free;
                    }
                    if (out.open_m < 0) out.open_m = lo_d + (dd - lo_d) * (-lo_g) / (ga.g_free - lo_g);
                } else { prev_d = dd; prev_g = ga.g_free; }
            }
            double o = 0, p = last_p;
            if (ga.valid) {
                p = ga.d_shift / std::max(ga.cos_theta, min_cos);   // the primary-frame shift carried in the secondary frame (as -g / cos)
                if (dd == 0.0) { out.cos_node = ga.cos_theta; out.cos_node_valid = true; p_slope0 = ga.d_shift_slope / std::max(ga.cos_theta, min_cos); }
                // ROADS ruling 4a: with c(0) from linked lanes the node sample is out of -g / cos; ruling Q-b: not out of the angle test
                if (dd == 0.0 && out.node_target) {
                    node_angle = ga.cos_theta < min_cos;
                } else if (ga.g_free < 0) {   // classification: the free geometry only (design 2.4, "classify, then place")
                    if (dd == 0.0) node_angle = ga.cos_theta < min_cos;
                    if (d_first < 0) d_first = dd;
                    d_last = dd;
                    out.g_max = std::max(out.g_max, -ga.g_free);
                    out.cos_last = ga.cos_theta;
                    out.cos_last_valid = true;
                    out.min_cos = std::min(out.min_cos, ga.cos_theta);
                    if (ga.cos_theta >= min_cos) o = ga.g_cur < 0 ? -ga.g_cur / ga.cos_theta : 0.0;   // placement: the gap with every part so far
                    else if (dd > 0.0) out.angle = true;
                }
            } else o = last_o;
            if (dd == 0.0 && out.node_target) o = sigma * w0 * c0 - p;
            if (!ds.empty()) out.need_rate = std::max(out.need_rate, std::abs((o + p) - (last_o + last_p)) / (dd - ds.back()));
            ds.push_back(dd); vo.push_back(o); vp.push_back(p);
            out.max_shift = std::max(out.max_shift, std::abs(o + p));
            last_o = o; last_p = p;
        }
        if (n_free > 0) out.g_free_mean /= n_free;
        if (ds.empty()) return out;
        // ROADS ruling d_last' (2026-11-23): the data stretch of the overlap part ends at the last shared_knot_min_step_m sample with
        // g_free < 0 inside the nose_step_m segment after d_last (located, not quantised: on the 5 m sample the ramp-out started
        // from a push the free geometry no longer needs). d_last itself when no sample follows it
        double d_last_loc = d_last;
        if (d_last >= 0) {
            double next = -1;
            for (const double x : ds) if (x > d_last + 1e-9) { next = x; break; }
            if (next > 0)
                for (auto i = static_cast<std::int64_t>(std::floor(d_last / hf + 1e-9)) + 1;; ++i) {
                    const double x = static_cast<double>(i) * hf;
                    if (x >= next - 1e-9) break;
                    const GapAt gf = gap_at(si, pc, x, pr);
                    if (!gf.valid) continue;
                    if (gf.g_free >= 0) break;
                    d_last_loc = x;
                }
        }
        out.d_last_coarse = d_last; out.d_last_loc = d_last_loc;
        for (std::size_t i = 0; i < ds.size(); ++i) if (ds[i] == d_last) out.push_coarse = vo[i];
        // ROADS ruling Q1 (replaces 4b): no overlap beyond the node sample (g >= 0 at every sample after d = 0) - a junction whatever
        // theta(0) and whatever the source of c(0); nothing placed, the plain end keeps its lane-linked c(0) (rule3_decay). 4c: overlap
        // beyond the node with the node sample failing shared_min_cos - the angle fallback
        // ROADS ruling (c) replaces the Q1 sample criterion "no g < 0 sample after the node" (two straight ways leaving a node always
        // overlap for d < (hw_p + hw_s) / sin(theta); the 5 m sampling hid it): an end whose free overlap at the node closes faster than
        // junction_open_rate (|g_free(0)| / L_ov) is a junction - nothing placed, the plain end keeps its lane-linked c(0). An end with
        // g_free(0) >= 0 and no overlap after the node stays a junction (L_ov = 0), as under Q1
        if (ga0.valid && ga0.g_free < 0) {
            if (out.open_m > 0.0) out.open_rate = -ga0.g_free / out.open_m;
            else if (out.open_m < 0.0) out.open_rate = -1.0;
        }
        const bool open_fast = ga0.valid && ga0.g_free < 0 ? (out.open_m == 0.0 || out.open_rate > rules.junction_open_rate)
                                                           : d_last <= 0.0;
        // ROADS ruling P2' (2026-11-23): an interval the plan flagged a junction by its node angle is treated exactly like an
        // open-rate junction (design (b))
        out.open_junction = open_fast;
        out.angle_junction = si.angle_junction;
        // ROADS ruling P1 (2026-11-23, design (b): a junction is no fallback): a junction interval carries no angle flag, not even
        // one a steep sample after the node set above
        if (open_fast || si.angle_junction) { out.junction = true; out.angle = false; unscale(); return out; }
        if (node_angle) out.angle = true;
        // ROADS R6 item 6 (2026-11-27): a lane-linked end whose free overlap closes before the first nose_step_m sample has no coarse
        // data end (the node sample is no data sample there, ruling 4a). The d_last' search then runs from the node: d_last' is the
        // last shared_knot_min_step_m sample with g_free < 0 before the next nose_step_m sample, the node is the coarse anchor
        // (d_first = d_last = 0); undone below when every overlap-part target in [0, d_last'] is 0 (nothing to carry the turn)
        bool fine_end = false;
        if (rules.landing_fine_data_end && out.node_target && d_last < 0 && ga0.valid && ga0.g_free < 0 && ds.size() > 1) {
            double xl = -1;
            for (auto i = std::int64_t{1};; ++i) {
                const double x = static_cast<double>(i) * hf;
                if (x >= ds[1] - 1e-9) break;
                const GapAt gf = gap_at(si, pc, x, pr);
                if (!gf.valid) continue;
                if (gf.g_free >= 0) break;
                xl = x;
            }
            if (xl > 0.0) {
                fine_end = true;
                d_first = 0; d_last = 0; d_last_loc = xl;
                out.d_last_coarse = 0; out.d_last_loc = xl; out.push_coarse = vo[0];
            }
        }
        // ROADS ruling 3: monotone cubic Hermite (Fritsch-Carlson) through the samples. Node slope: the overlap part 0, the d_p part the
        // primary facing edge's own profile slope (so the total follows the linked lane; 0 when free). The last sample and the ramp-out
        // knot carry slope 0: the ramp-out is one cubic from the last sample to 0 over the class length (peak rate 0.75 / shift_m_per_m).
        double d1 = std::max(d_last_loc, 0.0);
        // ROADS ruling Q-a: the targets at shared_knot_min_step_m samples (same per-sample law as above, no test reads them); the knots
        // start at the nose_step_m samples and a segment whose Hermite misses a target sample by more than shared_fit_tol_mm is split at
        // its worst sample (tie: the smaller station), never closer than the min step, until every segment fits or the knot cap is hit
        const double h = rules.shared_knot_min_step_m;
        const double tol = static_cast<double>(rules.shared_fit_tol_mm) / 1000.0;
        std::vector<double> fx, fo, fp, fa;   // fa: census only, the sample's station on the primary chain (-1: invalid)
        std::vector<std::pair<double, double>> block;   // the blocking runs in chain distance: g_free < 0, padded by h on each side
        const auto note_block = [&](double dd, const GapAt& ga) {
            if (!ga.valid || !(ga.g_free < 0)) return;
            if (!block.empty() && dd - h <= block.back().second + 1e-9) block.back().second = dd + h;
            else block.push_back({dd - h, dd + h});
        };
        {
            double lo = 0, lp = 0;
            const auto nf = static_cast<std::int64_t>(std::floor(si.secondary_open_m / h + 1e-9));
            for (std::int64_t i = 0; i <= nf; ++i) {
                const double dd = static_cast<double>(i) * h;
                const GapAt ga = gap_at(si, pc, dd, pr, nullptr, true);
                note_block(dd, ga);
                double o = 0, p = lp;
                if (ga.valid) {
                    p = ga.d_shift / std::max(ga.cos_theta, min_cos);
                    if (!(dd == 0.0 && out.node_target) && ga.g_free < 0 && ga.g_cur < 0 && ga.cos_theta >= min_cos) o = -ga.g_cur / ga.cos_theta;
                } else o = lo;
                if (dd == 0.0 && out.node_target) o = sigma * w0 * c0 - p;
                fx.push_back(dd); fo.push_back(o); fp.push_back(p); fa.push_back(ga.valid ? ga.a_sol : -1.0);
                lo = o; lp = p;
            }
            // ruling I5 (ii): the located open end is a target sample too
            if (si.secondary_open_m - fx.back() > 1e-9) {
                const double dd = si.secondary_open_m;
                const GapAt ga = gap_at(si, pc, dd, pr, nullptr, true);
                note_block(dd, ga);
                double o = 0, p = lp;
                if (ga.valid) {
                    p = ga.d_shift / std::max(ga.cos_theta, min_cos);
                    if (ga.g_free < 0 && ga.g_cur < 0 && ga.cos_theta >= min_cos) o = -ga.g_cur / ga.cos_theta;
                } else o = lo;
                fx.push_back(dd); fo.push_back(o); fp.push_back(p); fa.push_back(ga.valid ? ga.a_sol : -1.0);
            }
        }
        if (fine_end) {   // R6 item 6 guard: an all-zero overlap target keeps the end without a data end (as before)
            bool any = false;
            for (std::size_t j = 0; j < fx.size() && fx[j] <= d1 + 1e-9; ++j) if (fo[j] != 0.0) { any = true; break; }
            if (!any) {
                d_first = -1; d_last = -1; d_last_loc = -1; d1 = 0.0;
                out.d_last_coarse = -1; out.d_last_loc = -1; out.push_coarse = 0;
            }
        }
        // located: the overlap part's data stretch ends at d_last' (a data knot from the fine targets when it is no nose_step_m
        // sample) with the Hermite's own data slope there; the ramp-out joins it by value and decays to 0 (the slope at d_last' bounded
        // so the ramp-out stays monotone - it never adds overlap)
        const auto build = [&](const std::vector<double>& v, const std::vector<double>& fv, double dmax, double node_slope, bool located) {
            std::vector<ProfileKnot> kn;
            for (std::size_t i = 0; i < ds.size() && ds[i] <= dmax + 1e-9; ++i) kn.push_back({ds[i], v[i], 0.0});
            if (located && dmax > 0.0 && (kn.empty() || dmax - kn.back().s_m > 1e-9))
                for (std::size_t j = 0; j < fx.size(); ++j) if (fx[j] == dmax) { kn.push_back({dmax, fv[j], 0.0}); break; }
            // ROADS ruling (end slope inside the fit, 2026-11-23): the refinement judges exactly the curve that is built, so the end
            // slope at d_last' is bounded (0..3 x the ramp-out secant, 0 on a sign mismatch) before every error measurement
            const auto end_slope = [&](const std::vector<ProfileKnot>& k) {
                if (!located || k.size() < 2) return 0.0;
                const double ds = (k.back().v_m - k[k.size() - 2].v_m) / (k.back().s_m - k[k.size() - 2].s_m);
                const double rs = -k.back().v_m / std::max(2.0 * std::abs(k.back().v_m) * shift, step);
                if (!((ds > 0.0 && rs > 0.0) || (ds < 0.0 && rs < 0.0))) return 0.0;
                return rs > 0.0 ? std::min(ds, 3.0 * rs) : std::max(ds, 3.0 * rs);
            };
            KnotFunction F = monotone_hermite(kn, node_slope, end_slope(kn));
            while (kn.size() <= static_cast<std::size_t>(rules.max_knots)) {
                std::vector<ProfileKnot> add;
                std::size_t j = 0;
                for (std::size_t k = 0; k + 1 < kn.size(); ++k) {
                    const double a = kn[k].s_m, b = kn[k + 1].s_m;
                    double worst = tol; std::size_t at = fx.size();
                    for (; j < fx.size() && fx[j] < b; ++j) {
                        if (fx[j] - a < h - 1e-9 || b - fx[j] < h - 1e-9) continue;
                        const double err = std::abs(F.at(fx[j]) - fv[j]);
                        if (err > worst) { worst = err; at = j; }
                    }
                    if (at < fx.size()) add.push_back({fx[at], fv[at], 0.0});
                }
                if (add.empty()) break;
                kn.insert(kn.end(), add.begin(), add.end());
                std::sort(kn.begin(), kn.end(), [](const ProfileKnot& p, const ProfileKnot& q) { return p.s_m < q.s_m; });
                F = monotone_hermite(kn, node_slope, end_slope(kn));
            }
            F.knots.push_back({F.knots.back().s_m + std::max(2.0 * std::abs(F.knots.back().v_m) * shift, step), 0.0, 0.0});
            if (located && F.knots.size() >= 2) {
                auto& a = F.knots[F.knots.size() - 2];
                const auto& b = F.knots.back();
                const double rs = (b.v_m - a.v_m) / (b.s_m - a.s_m);
                if (!((a.d_m > 0.0 && rs > 0.0) || (a.d_m < 0.0 && rs < 0.0))) a.d_m = 0.0;
                else a.d_m = std::trunc((rs > 0.0 ? std::min(a.d_m, 3.0 * rs) : std::max(a.d_m, 3.0 * rs)) * 1e9) / 1e9;
            }
            return F;
        };
        // the linked lanes' direction at the node (unit, walking away from the node) - the lane centre (its way's reference plus the
        // lane's centre offset) over one kLaneStep; false when the lane cannot be read
        constexpr double kLaneStep = 0.25;
        const auto lane_dir = [&](const LaneAt& la, double& wx, double& wy) -> bool {
            if (!la.end.end) return false;
            const auto& pd = way(la.lane.way_id);
            if (!pd.ok || !pd.ref) return false;
            const WayProfile* pp = find_profile(pr, la.lane.way_id);
            const double q0 = node_station(pd, la.end.end->ref), pw = la.end.end->leaves_node ? 1.0 : -1.0;
            const double q1 = std::clamp(q0 + pw * kLaneStep, 0.0, pd.length);
            const auto a0 = pd.ref->at(q0), a1 = pd.ref->at(q1);
            if (!a0 || !a1 || q1 == q0) return false;
            const auto pt = [&](const auto& pose, double q) {
                const double c = lane_edges(pd, pp, la.lane.band, LaneDirection::Forward, q).centre();
                double qs, qc; det::sincos(pose->heading, qs, qc);
                return std::pair<double, double>{pose->x - c * qs, pose->y + c * qc};
            };
            const auto [x0, y0] = pt(a0, q0);
            const auto [x1, y1] = pt(a1, q1);
            const double l = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            if (!(l > 0.0)) return false;
            wx = (x1 - x0) / l; wy = (y1 - y0) / l;
            return true;
        };
        // the secondary's walk frame at the node: tangent wl (cs, sn), walk-left normal wl (-sn, cs); the centre lies sigma * v to
        // the walk-left (v = o + p)
        double node_cs = 0, node_sn = 0;
        bool node_frame = false;
        const double wl = si.secondary.leaves_node ? 1.0 : -1.0;
        if (sd.ref)
            if (const auto ps = sd.ref->at(node_station(sd, si.secondary.ref))) { det::sincos(ps->heading, node_sn, node_cs); node_frame = true; }
        const KnotFunction Fp = build(vp, fp, ds.back(), p_slope0, false);
        // ROADS ruling B (2026-11-26): at a lane-linked node end the centre leaves the node parallel to the lane it links to - the
        // overlap part's node slope is the target's slope there: the linked lane's heading in the secondary's frame,
        // v' = sigma tan(angle from the secondary's walk tangent to the lane, positive to the walk-left), several linked lanes their
        // mean direction, less the d_p part's built node slope; c(0) unchanged. When a linked lane cannot be read, the target's data
        // slope on the first two fine samples after the node. ROADS ruling 3 as amended 2026-11-26 (item 4): at an end that is
        // not lane-linked the overlap part's node slope is that same target data slope (it was 0, so the centre left the node
        // parallel to the secondary's reference and the first data knot carried the whole heading difference)
        double o_slope0 = 0.0;
        const double p_node = Fp.knots.empty() ? 0.0 : Fp.knots.front().d_m;
        const auto target_data_slope = [&]() {
            std::size_t j1 = 0, j2 = 0;
            for (std::size_t j = 1; j < fx.size() && fx[j] <= d1 + 1e-9; ++j) {
                if (j1 == 0) j1 = j;
                else { j2 = j; break; }
            }
            if (j2 > 0) return (fo[j2] + fp[j2] - fo[j1] - fp[j1]) / (fx[j2] - fx[j1]) - p_node;
            if (j1 > 0) return (fo[j1] + fp[j1] - fo[0] - fp[0]) / fx[j1] - p_node;
            return 0.0;
        };
        if (!out.node_target && rules.landing_free_node_data_slope) {
            o_slope0 = target_data_slope();
            out.node_slope_source = 3;
        }
        if (out.node_target && rules.landing_node_data_slope) {
            double mx = 0, my = 0;
            bool ok = node_frame && !partners.empty();
            for (const auto& la : partners) {
                double wx = 0, wy = 0;
                if (!ok || !lane_dir(la, wx, wy)) { ok = false; break; }
                // as a line: a lane on the arriving side walks away from the node backwards
                const double sg = wl * node_cs * wx + wl * node_sn * wy < 0.0 ? -1.0 : 1.0;
                mx += sg * wx; my += sg * wy;
            }
            const double ux = wl * node_cs, uy = wl * node_sn;   // walk tangent
            const double along = ux * mx + uy * my, left = -uy * mx + ux * my;
            if (ok && along > 0.0) {
                o_slope0 = sigma * left / along - p_node;
                out.node_slope_source = 1;
            } else {
                o_slope0 = target_data_slope();
                out.node_slope_source = 2;
            }
        }
        KnotFunction Fo = build(vo, fo, d1, o_slope0, true);
        out.node_slope = Fo.knots.empty() ? 0.0 : Fo.knots.front().d_m;
        out.node_slope_want = o_slope0;
        if (Fo.knots.size() >= 2) out.push_loc = Fo.knots[Fo.knots.size() - 2].v_m;
        // ROADS ruling B (2026-11-26), the d_last' end: the corner between the overlap part's data stretch and its ramp-out becomes
        // an arc tangent to both legs, two-sided about d_last' - one Hermite segment from d_last' - T to d_last' + T carrying the
        // built curve's value and slope at both tangent points (outside them the curve is unchanged: a Hermite split at a point
        // with its own value and slope reproduces the cubic). The turn beta is the change of the centre's heading (overlap part +
        // d_p part) between the tangent points, the radius T / tan(beta / 2). Every T on a quarter-knot-step grid up to the room
        // (d_last' less one knot step on the node side, the ramp-out less one knot step) is tried; kept are those whose deviation
        // from the built curve is never toward the primary (the overlap part only grows: it pushes away from the primary) and at
        // most min(landing_arc_dev_mm_per_deg x beta, landing_arc_dev_max_mm), at a radius of at least the floor; the largest
        // radius wins (tie: the larger T). A corner whose 2 m break is at most join_floor_break_deg stays (7a470b0); so does one
        // no arc fits (counted: room too short for the floor radius, or no arc inside the tolerance)
        const KnotFunction Fo_plain = Fo;
        if (rules.landing_arc && d1 > 0.0 && Fo.knots.size() >= 3 && Fo.knots[Fo.knots.size() - 2].s_m == d1) {
            constexpr double kRad = 3.14159265358979323846 / 180.0;
            const double dend = Fo.knots.back().s_m;
            const auto total_slope = [&](double x) { return Fo.slope_at_or_knot(x) + (Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(x)); };
            out.arc_break_deg = std::abs(det::atan(total_slope(std::min(d1 + 1.0, dend))) - det::atan(total_slope(std::max(d1 - 1.0, 0.0)))) / kRad;
            if (out.arc_break_deg <= rules.join_floor_break_deg) out.arc_status = 1;
            else {
                const double gstep = h / 4.0;
                const double t_max = std::min(d1 - h, dend - d1 - h);
                const double dev_max = static_cast<double>(rules.landing_arc_dev_max_mm) / 1000.0;
                // beyond d_last' the arc leaves the shared-overlap stretch: I4 (i) (ROADS ruling K1) judges its slope there against the
                // class limit, so the arc may not be steeper there than that limit or the plain ramp-out already is
                const double k1 = rules.shift_max_m_per_m(sd.cls ? sd.cls->highway : std::string());
                bool floor_fits = false;
                double best_r = -1, best_t = 0, best_tb = 0, best_turn = 0, best_dev = 0, best_tol = 0;
                // one candidate arc from d_last' - Ta to d_last' + Tb (the symmetric search: Ta = Tb); false if any check fails
                const auto try_arc = [&](double Ta, double Tb, bool corridor, double& R, double& turn, double& dmax, double& tol_k,
                                         double corr_lim) {
                    const double a = d1 - Ta, arc_b = d1 + Tb, span = Ta + Tb;
                    const ProfileKnot ka{a, Fo.at(a), std::trunc(Fo.slope_at_or_knot(a) * 1e9) / 1e9};
                    const ProfileKnot kb{arc_b, Fo.at(arc_b), std::trunc(Fo.slope_at_or_knot(arc_b) * 1e9) / 1e9};
                    const double pa = Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(a), pb = Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(arc_b);
                    turn = std::abs(det::atan(kb.d_m + pb) - det::atan(ka.d_m + pa));
                    if (!(turn > 0.0)) return false;
                    R = 0.5 * span / det::tan(0.5 * turn);
                    if (R < rules.landing_arc_floor_radius_m) return false;
                    floor_fits = true;
                    tol_k = std::min(rules.landing_arc_dev_mm_per_deg * turn / kRad / 1000.0, dev_max);
                    // an arc's heading stays between its legs' headings: every secant of the segment between the two tangent slopes
                    // (it never steepens the profile, I4 (i))
                    const double slo = std::min(ka.d_m, kb.d_m) - 1e-9, shi = std::max(ka.d_m, kb.d_m) + 1e-9;
                    double dmin = 0, xp = a, v_prev = ka.v_m;
                    dmax = 0;
                    bool within = true;
                    const auto n = static_cast<std::int64_t>(std::ceil(span / gstep * 4.0));
                    for (std::int64_t i = 1; i <= n; ++i) {
                        const double x = i == n ? arc_b : a + span * static_cast<double>(i) / static_cast<double>(n);
                        const double vh = i == n ? kb.v_m : knot_segment_value(KnotKind::Hermite, ka, kb, x);
                        const double sec = (vh - v_prev) / (x - xp);
                        if (sec < slo || sec > shi) within = false;
                        xp = x; v_prev = vh;
                        if (i == n) break;
                        const double dv = vh - Fo.at(x);
                        // ROADS R6 item 7 ruling (i): a lengthened arc keeps the centre (overlap part + d_p part, the offset from the
                        // way's fitted reference) inside frame_corridor_m beyond d_last' wherever the plain corner is inside it
                        if (corridor && x >= d1) {
                            const double fpx = Fp.knots.empty() ? 0.0 : Fp.at(x);
                            if (std::abs(Fo.at(x) + fpx) <= rules.frame_corridor_m && std::abs(vh + fpx) > corr_lim + 1e-9) return false;
                        }
                        dmin = std::min(dmin, dv); dmax = std::max(dmax, dv);
                    }
                    if (!within || dmin < -1e-9 || dmax > tol_k) return false;
                    {
                        KnotFunction arc_hf;
                        arc_hf.kind = KnotKind::Hermite;
                        arc_hf.knots = {ka, kb};
                        double mh = 0, mp = 0;
                        for (std::int64_t i = 0; i <= n; ++i) {
                            const double x = d1 + (arc_b - d1) * static_cast<double>(i) / static_cast<double>(n);
                            const double fpx = Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(x);
                            mh = std::max(mh, std::abs(arc_hf.slope_at_or_knot(x) + fpx));
                            mp = std::max(mp, std::abs(Fo.slope_at_or_knot(x) + fpx));
                        }
                        if (mh > std::max(k1, mp) + 1e-9) return false;
                    }
                    return true;
                };
                for (auto k = static_cast<std::int64_t>(std::floor(std::max(t_max, 0.0) / gstep + 1e-9)); k >= 1; --k) {
                    const double T = static_cast<double>(k) * gstep;
                    double R = 0, turn = 0, dmax = 0, tol_k = 0;
                    if (!try_arc(T, T, false, R, turn, dmax, tol_k, rules.frame_corridor_m)) continue;
                    if (R > best_r) { best_r = R; best_t = T; best_tb = T; best_turn = turn; best_dev = dmax; best_tol = tol_k; }
                }
                // ROADS R6 item 7 ruling (b'): a tight symmetric arc may lengthen its ramp-out side. Ta up to the node-side room, Tb
                // from Ta up to the ramp-out room, the way's own free length and its next junction node (a node with three or more
                // ends), each less one knot step; the same checks (K1 strict) plus the frame corridor beyond d_last' (ruling (i):
                // the OSM line is the truth for position); the largest mean-tangent radius wins (tie: the earlier candidate, Ta then
                // Tb descending); with no admissible candidate the symmetric arc stays
                const double sym_r = best_r;
                if (best_r > 0.0 && rules.landing_arc_lengthen_below_t_m > 0.0 && best_t <= rules.landing_arc_lengthen_below_t_m + 1e-9) {
                    double free_m = sd.length;
                    if (sd.way) {
                        const double s_node = node_station(sd, si.secondary.ref);
                        const auto& ids = sd.way->node_ids;
                        for (std::size_t q = 0; q < ids.size(); ++q) {
                            const auto rq = static_cast<std::uint32_t>(which == 0 ? q : ids.size() - 1 - q);
                            if (rq == si.secondary.ref || ids[rq] == si.node_id || graph(ids[rq]).ends.size() < 3) continue;
                            free_m = std::min(free_m, std::abs(node_station(sd, rq) - s_node));
                            break;
                        }
                    }
                    const double tb_room = std::min(dend - d1, free_m - d1) - h;
                    const auto ka_hi = static_cast<std::int64_t>(std::floor(std::max(d1 - h, 0.0) / gstep + 1e-9));
                    const auto kb_hi = static_cast<std::int64_t>(std::floor(std::max(tb_room, 0.0) / gstep + 1e-9));
                    for (auto k = ka_hi; k >= 1; --k) {
                        for (auto j = kb_hi; j >= k; --j) {
                            const double Ta = static_cast<double>(k) * gstep, Tb = static_cast<double>(j) * gstep;
                            double R = 0, turn = 0, dmax = 0, tol_k = 0;
                            if (!try_arc(Ta, Tb, rules.landing_arc_lengthen_corridor, R, turn, dmax, tol_k, rules.frame_corridor_m)) continue;
                            if (R > best_r) { best_r = R; best_t = Ta; best_tb = Tb; best_turn = turn; best_dev = dmax; best_tol = tol_k; }
                        }
                    }
                }
                // the plain curve's knots with the arc from d_last' - Ta to d_last' + Tb in place of the corner
                const auto arc_knots = [&](double Ta, double Tb) {
                    const double a = d1 - Ta, arc_b = d1 + Tb;
                    std::vector<ProfileKnot> kn;
                    for (const auto& q : Fo_plain.knots) if (q.s_m < a - 1e-9) kn.push_back(q);
                    kn.push_back({a, Fo_plain.at(a), std::trunc(Fo_plain.slope_at_or_knot(a) * 1e9) / 1e9});
                    kn.push_back({arc_b, Fo_plain.at(arc_b), std::trunc(Fo_plain.slope_at_or_knot(arc_b) * 1e9) / 1e9});
                    for (const auto& q : Fo_plain.knots) if (q.s_m > arc_b + 1e-9) kn.push_back(q);
                    return kn;
                };
                // ROADS R6 item 10 (ruling B, 2026-11-27): a symmetric arc (not one lengthened above) is limited to the frame
                // corridor - item 7 (i)'s check: beyond d_last' the centre stays inside frame_corridor_m wherever the plain corner
                // is inside it - but only when the corridor-limited arc's largest 2 m heading break of the centre (overlap part +
                // d_p part) over every 2 m window touching today's arc or the new one is at most landing_corridor_break_max_deg. With no arc
                // inside the corridor, or a larger break, the arc stays. K1 is part of every candidate check
                if (best_r > 0.0 && best_r == sym_r && rules.landing_corridor_break_max_deg > 0.0) {
                    double cr = -1, ct = 0, cturn = 0, cdev = 0, ctol = 0;
                    for (auto k = static_cast<std::int64_t>(std::floor(std::max(t_max, 0.0) / gstep + 1e-9)); k >= 1; --k) {
                        const double T = static_cast<double>(k) * gstep;
                        double R = 0, turn = 0, dmax = 0, tol_k = 0;
                        if (!try_arc(T, T, true, R, turn, dmax, tol_k, rules.frame_corridor_m)) continue;
                        if (R > cr) { cr = R; ct = T; cturn = turn; cdev = dmax; ctol = tol_k; }
                    }
                    if (cr > 0.0 && cr != best_r) {
                        KnotFunction F = Fo_plain;
                        F.knots = arc_knots(ct, ct);
                        const auto heading = [&](double x) {
                            return det::atan(F.slope_at_or_knot(x) + (Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(x)));
                        };
                        // every 2 m window touching the stretch the replacement changes (today's arc and the new one), on a
                        // 0.25 m grid from station 0: a shorter arc can expose a plain corner near the node
                        const double lo = std::max(0.0, d1 - std::max(ct, best_t) - 2.0), hi = std::min(dend, d1 + std::max(ct, best_tb) + 2.0);
                        double brk = 0;
                        for (auto i = static_cast<std::int64_t>(std::floor(lo / 0.25 + 1e-9));; ++i) {
                            const double x = 0.25 * static_cast<double>(i);
                            if (x + 2.0 > hi + 1e-9) break;
                            brk = std::max(brk, std::abs(heading(x + 2.0) - heading(x)));
                        }
                        if (brk / kRad <= rules.landing_corridor_break_max_deg + 1e-9) {
                            best_r = cr; best_t = ct; best_tb = ct; best_turn = cturn; best_dev = cdev; best_tol = ctol;
                        }
                    }
                }
                // ROADS R6 item 11 (ruling 2026-11-28, R-A): where the result so far still has a 2 m heading break over
                // landing_defect_break_deg, position is given up, and only as much as needed: every (Ta, Tb) arc (the lengthened search,
                // no gate on T) whose centre stays within frame_corridor_m + landing_corridor_excess_m beyond d_last' wherever the plain
                // corner is inside the corridor, K1 strict and the other checks as ever, and whose largest 2 m break over every window
                // of the curve is at most the defect level, is a candidate; the one with the smallest excess past frame_corridor_m wins
                // (tie: the larger mean-tangent radius, then the earlier candidate). None: the landing stays as found
                const auto sample_off = [&](const KnotFunction& F, double x) {
                    return std::abs(F.at(x) + (Fp.knots.empty() ? 0.0 : Fp.at(x)));
                };
                const auto curve_break = [&](const KnotFunction& F) {
                    const double xend = std::max(dend, Fp.knots.empty() ? 0.0 : Fp.knots.back().s_m) + 2.0;
                    const auto heading = [&](double x) {
                        return det::atan(F.slope_at_or_knot(x) + (Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(x)));
                    };
                    double brk = 0;
                    for (std::int64_t i = 0;; ++i) {
                        const double x = 0.25 * static_cast<double>(i);
                        if (x + 2.0 > xend + 1e-9) break;
                        brk = std::max(brk, std::abs(heading(x + 2.0) - heading(x)));
                    }
                    return brk / kRad;
                };
                const auto excess_of = [&](const KnotFunction& F, double arc_end) {
                    double ex = 0;
                    for (std::int64_t i = 0;; ++i) {
                        const double x = d1 + 0.05 * static_cast<double>(i);
                        if (x > arc_end + 1e-9) break;
                        if (sample_off(Fo_plain, x) <= rules.frame_corridor_m) ex = std::max(ex, sample_off(F, x) - rules.frame_corridor_m);
                    }
                    return ex;
                };
                if (rules.landing_corridor_excess_m > 0.0 && rules.landing_defect_break_deg > 0.0) {
                    KnotFunction today = Fo_plain;
                    if (best_r > 0.0) today.knots = arc_knots(best_t, best_tb);
                    if (curve_break(today) > rules.landing_defect_break_deg + 1e-9) {
                        double free_m = sd.length;
                        if (sd.way) {
                            const double s_node = node_station(sd, si.secondary.ref);
                            const auto& ids = sd.way->node_ids;
                            for (std::size_t q = 0; q < ids.size(); ++q) {
                                const auto rq = static_cast<std::uint32_t>(which == 0 ? q : ids.size() - 1 - q);
                                if (rq == si.secondary.ref || ids[rq] == si.node_id || graph(ids[rq]).ends.size() < 3) continue;
                                free_m = std::min(free_m, std::abs(node_station(sd, rq) - s_node));
                                break;
                            }
                        }
                        const double tb_room = std::min(dend - d1, free_m - d1) - h;
                        const auto ka_hi = static_cast<std::int64_t>(std::floor(std::max(d1 - h, 0.0) / gstep + 1e-9));
                        const auto kb_hi = static_cast<std::int64_t>(std::floor(std::max(tb_room, 0.0) / gstep + 1e-9));
                        const double lim = rules.frame_corridor_m + rules.landing_corridor_excess_m;
                        double w_ex = -1, w_r = -1, w_ta = 0, w_tb = 0, w_turn = 0, w_dev = 0, w_tol = 0;
                        for (auto k = ka_hi; k >= 1; --k)
                            for (auto j = kb_hi; j >= k; --j) {
                                const double Ta = static_cast<double>(k) * gstep, Tb = static_cast<double>(j) * gstep;
                                double R = 0, turn = 0, dmax = 0, tol_k = 0;
                                if (!try_arc(Ta, Tb, true, R, turn, dmax, tol_k, lim)) continue;
                                KnotFunction F = Fo_plain;
                                F.knots = arc_knots(Ta, Tb);
                                if (curve_break(F) > rules.landing_defect_break_deg + 1e-9) continue;
                                const double ex = excess_of(F, d1 + Tb);
                                if (w_ex < 0.0 || ex < w_ex - 1e-9 || (ex <= w_ex + 1e-9 && R > w_r + 1e-12)) {
                                    w_ex = ex; w_r = R; w_ta = Ta; w_tb = Tb; w_turn = turn; w_dev = dmax; w_tol = tol_k;
                                }
                            }
                        if (w_ex >= 0.0) {
                            best_r = w_r; best_t = w_ta; best_tb = w_tb; best_turn = w_turn; best_dev = w_dev; best_tol = w_tol;
                            out.rule_a = 1;
                        }
                    }
                }
                if (best_r > 0.0) {
                    KnotFunction F = Fo_plain;
                    F.knots = arc_knots(best_t, best_tb);
                    out.far_off_m = 0;
                    for (std::int64_t i = 0;; ++i) {
                        const double x = d1 + 0.05 * static_cast<double>(i);
                        if (x > d1 + best_tb + 1e-9) break;
                        out.far_off_m = std::max(out.far_off_m, sample_off(F, x));
                    }
                    out.excess_m = excess_of(F, d1 + best_tb);
                }
                if (best_r > 0.0) {
                    const double a = d1 - best_t, arc_b = d1 + best_tb;
                    Fo.knots = arc_knots(best_t, best_tb);
                    out.arc_status = 2;
                    out.arc_t_m = best_t; out.arc_r_m = best_r; out.arc_turn_deg = best_turn / kRad; out.arc_dev_m = best_dev;
                    out.arc_tol_m = best_tol; out.arc_lo_m = a; out.arc_hi_m = arc_b;
                } else out.arc_status = floor_fits ? 4 : 3;
            }
        }
        if (!Fo.knots.empty()) out.fo_end = Fo.knots.back().s_m;
        if (!Fp.knots.empty()) out.fp_end = Fp.knots.back().s_m;
        if (Fp.knots.size() >= 2) out.fp_v = Fp.knots[Fp.knots.size() - 2].v_m;
        {   // census only (ROADS landing design note): heading of the resulting centre against the reference, largest 2 m change
            constexpr double kDeg = 180.0 / 3.14159265358979323846, kStep = 0.25;
            const auto n = static_cast<std::int64_t>(std::ceil((std::max(out.fo_end, out.fp_end) + 2.0) / kStep));
            // slope_at_or_knot: slope() is 0 at and before the first knot, the node's own slope lives on that knot
            const auto head = [&](double dd) { return det::atan((Fo.knots.empty() ? 0.0 : Fo.slope_at_or_knot(dd)) + (Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(dd))) * kDeg; };
            out.head0_deg = head(0.0);
            for (std::int64_t i = 0; i + 8 <= n; ++i) {
                const double a = static_cast<double>(i) * kStep;
                const double bq = std::abs(head(a + 2.0) - head(a));
                if (bq > out.brk_deg) { out.brk_deg = bq; out.brk_at_m = a; }
                double& side = a < 0.5 * d1 ? out.brk_node_deg : out.brk_far_deg;
                side = std::max(side, bq);
            }
            // gate h0 (ROADS ruling B): at a lane-linked end, the angle between the resulting centre (the secondary's reference plus
            // the built offset, walking away from the node) and the linked lane (its way's reference plus the lane's centre, walking
            // away from the node), both as lines at the node; several linked lanes: the largest angle
            if (out.node_target && !partners.empty() && node_frame) {
                const double vs = (Fo.knots.empty() ? 0.0 : Fo.slope_at_or_knot(0.0)) + (Fp.knots.empty() ? 0.0 : Fp.slope_at_or_knot(0.0));
                const double ux = wl * node_cs + sigma * vs * wl * -node_sn, uy = wl * node_sn + sigma * vs * wl * node_cs;
                double worst = -1;
                for (const auto& la : partners) {
                    double wx = 0, wy = 0;
                    if (!lane_dir(la, wx, wy)) { worst = -1; break; }
                    worst = std::max(worst, det::atan2(std::abs(ux * wy - uy * wx), std::abs(ux * wx + uy * wy)) * kDeg);
                }
                out.h0_deg = worst;
            }
        }
        {   // census only (ROADS landing-shape ruling 2026-11-25, gates g1-g3) over the landing [0, d_last']:
            // g1 the largest |built centre (Fo + Fp) - per-station target (overlap part + d_p part)| on the fine target samples;
            // g2 the largest stretch by which a sample lies past either facing side's open interval (secondary chain station
            // against secondary_open_m, its primary station against primary_open_m) - there a facing part would still be served;
            // g3 |Fo + Fp| at d_last', the residual to the way's own reference
            const auto at = [&](double dd) { return (Fo.knots.empty() ? 0.0 : Fo.at(dd)) + (Fp.knots.empty() ? 0.0 : Fp.at(dd)); };
            if (d_last >= 0) {
                out.g1_dev_m = 0;
                for (std::size_t j = 0; j < fx.size() && fx[j] <= d1 + 1e-9; ++j) {
                    const double e = std::abs(at(fx[j]) - (fo[j] + fp[j]));
                    // ROADS ruling B: inside the d_last' arc g1 is judged against its own bound (census, see IntervalNote)
                    if (out.arc_status == 2 && fx[j] > out.arc_lo_m + 1e-9) {
                        if (e > out.g1_arc_m) { out.g1_arc_m = e; out.g1_arc_at_m = fx[j]; }
                    } else if (e > out.g1_dev_m) { out.g1_dev_m = e; out.g1_at_m = fx[j]; }
                    if (fx[j] <= 0.0) continue;
                    const double s = std::max({fx[j] - si.secondary_open_m, fa[j] >= 0.0 ? fa[j] - si.primary_open_m : 0.0, 0.0});
                    if (s > out.g2_short_m) { out.g2_short_m = s; out.g2_at_m = fx[j]; }
                    out.g2_sec_m = std::max(out.g2_sec_m, fx[j] - si.secondary_open_m);
                    if (fa[j] >= 0.0) out.fa_max_m = std::max(out.fa_max_m, fa[j]);
                }
                // the data end's residual: the plain curve (the d_last' arc rounds the corner, it does not move the data end)
                out.g3_resid_m = std::abs((Fo_plain.knots.empty() ? 0.0 : Fo_plain.at(d1)) + (Fp.knots.empty() ? 0.0 : Fp.at(d1)));
                // ROADS rule c: the primary-chain station of the secondary's point at d_last' (fx ascending; the sample itself when
                // d_last' is one, else linear between the bracketing valid samples, else the last valid sample before it)
                std::size_t lo = fx.size(), hi = fx.size();
                for (std::size_t j = 0; j < fx.size(); ++j) {
                    if (fa[j] < 0.0) continue;
                    if (fx[j] <= d1 + 1e-9) lo = j;
                    else { hi = j; break; }
                }
                if (lo < fx.size() && (std::abs(fx[lo] - d1) <= 1e-9 || hi == fx.size())) out.primary_need_m = fa[lo];
                else if (lo < fx.size()) out.primary_need_m = fa[lo] + (fa[hi] - fa[lo]) * (d1 - fx[lo]) / (fx[hi] - fx[lo]);
            }
        }
        if (d_last >= 0) { out.d_lo = std::max(0.0, d_first - step); out.d_hi = d_last_loc; }
        // distribute onto the legs
        // ROADS ruling S3 (2026-11-23): a ramp-out never crosses a node of degree >= 3. It ends at the first such node inside it
        // (value 0 there): its end knot moves to the node, the data stretch keeps its knots (rule 4's arithmetic, D + (x - D) f with
        // f = room / ramp length: the ramp-out is one segment, so only its end moves) and I4 (i) against the K1 limit judges it.
        const auto junction_at = [&](std::int64_t node) { return node != 0 && graph(node).ends.size() >= 3; };
        // arc_hi >= 0 (ROADS ruling B): F_in carries the d_last' arc, whose right tangent point lies inside the ramp-out; the data
        // stretch still ends at the located d_last' (data_end), and a cap at or before the arc's end falls back to the plain curve
        const auto distribute = [&](const KnotFunction& F_in, int& outcome, int& capped, const KnotFunction* plain = nullptr,
                                    double arc_hi = -1.0, double data_end = -1.0) {
            KnotFunction F = F_in;
            KnotFunction P = plain ? *plain : KnotFunction{};   // the plain curve, capped like F
            double dend = F.knots.back().s_m;
            // the last data knot; the ramp-out follows
            const double ddata = arc_hi >= 0.0 ? data_end : F.knots.size() >= 2 ? F.knots[F.knots.size() - 2].s_m : 0.0;
            const auto cap_at = [&](double x, int kind) {
                if (F.knots.size() < 2 || !(x > ddata + 1e-9 && x < dend - 1e-9)) return;
                if (arc_hi >= 0.0 && plain && x <= arc_hi + 1e-9) { F = P; out.arc_status = 5; }
                F.knots.back().s_m = x;
                if (plain && !P.knots.empty()) P.knots.back().s_m = x;
                dend = x;
                capped = std::max(capped, kind);
            };
            // a chain leg starting inside the ramp-out at a node of degree >= 3 (stretches split at every such node)
            for (const auto& leg : si.secondary_legs) {
                if (leg.from_m >= dend) break;
                if (leg.from_m <= ddata + 1e-9) continue;
                const auto& dd = way(leg.way_id);
                if (dd.way && junction_at(dd.way->node_ids[leg.ref])) { cap_at(leg.from_m, 1); break; }
            }
            // ROADS ruling Q3b: the leg the chain ends on carries the whole ramp-out, its knots at their unclamped stations beyond the
            // way end; rule 4 then compresses it into what is left of the way (never cut off at the way end)
            const ChainLeg* last_leg = nullptr;
            for (const auto& leg : si.secondary_legs) {
                if (leg.from_m >= dend) break;
                if (!std::binary_search(comp_ways.begin(), comp_ways.end(), leg.way_id) || !way(leg.way_id).ok) continue;
                last_leg = &leg;
            }
            // ROADS ruling S2 (2026-11-23): a chain stop ends the DATA, not the part. When the data reaches the last leg's end and the
            // same way continues beyond that station, the ramp-out is placed on the way from there (its unclamped stations as in
            // Q3b, rule 4 compresses it into the room left, K1 decides). When the way itself ends at the stop the ramp-out is
            // dropped as before (I2 fallback): at a node of degree >= 3 by the ruling; at a plain two-way joint the chain walk never
            // stops unless its limit or the lane links end it, so that case is only reported. Way-continues tolerance: 1 m (the
            // chain samples are whole metres, a way length is not). S3: on the way beyond the stop the ramp-out ends at the first
            // node of degree >= 3 before the way end.
            bool s2_overrun = false;
            if (last_leg) {
                const ChainLeg& leg = *last_leg;
                const auto& d = way(leg.way_id);
                if (leg.to_m < dend && ddata >= leg.to_m - 1e-9) {
                    const double se = leg.leaves ? node_station(d, leg.ref) + (leg.to_m - leg.from_m) : node_station(d, leg.ref) - (leg.to_m - leg.from_m);
                    const double room = leg.leaves ? d.length - se : se;
                    if (room > 1.0) {
                        s2_overrun = true;
                        outcome = 1;
                        const auto st = b.stretches(leg.way_id);
                        if (st && d.way) {
                            const auto last_ref = static_cast<std::uint32_t>(d.way->node_ids.size() - 1);
                            double best = -1;
                            for (const auto& x : *st)
                                for (const std::uint32_t r : {x.start_ref, x.end_ref}) {
                                    if (r == 0 || r == last_ref || d.way->node_ids[r] == si.secondary_stop_node || !junction_at(d.way->node_ids[r])) continue;
                                    const double rs = node_station(d, r);
                                    const double ahead = leg.leaves ? rs - se : se - rs;
                                    if (ahead > 1e-9 && (best < 0 || ahead < best)) best = ahead;
                                }
                            if (best > 0) cap_at(leg.to_m + best, 2);
                        }
                    } else outcome = (si.secondary_stop_node != 0 && graph(si.secondary_stop_node).ends.size() == 2) ? 3 : 2;
                } else if (outcome < 0) outcome = ddata < leg.to_m ? 0 : -1;
            }
            // ROADS ruling B: the d_last' arc is still on F (a cap inside it fell back to the plain curve)
            const bool arc_live = arc_hi >= 0.0 && plain && out.arc_status == 2;
            // ROADS ruling T1 (2026-11-23): consecutive chain legs on the same way (the walk starts a new leg at every stretch
            // boundary) make ONE part with one knot list - each leg's knots at its own stations, the boundary knot taken once, at
            // the next leg's start (its node station; the whole-metre chain samples of the leg before end short of it). One part
            // per leg double-counted: KnotFunction::at holds a part's end values past its knots, over the other leg's stretch.
            const auto& L = si.secondary_legs;
            for (std::size_t i = 0; i < L.size();) {
                if (L[i].from_m >= dend) break;
                const std::size_t i0 = i;
                std::size_t j = i + 1;
                while (j < L.size() && L[j].from_m < dend && L[j].way_id == L[i0].way_id && L[j].leaves == L[i0].leaves) ++j;
                i = j;
                const ChainLeg& leg0 = L[i0];
                if (!std::binary_search(comp_ways.begin(), comp_ways.end(), leg0.way_id)) continue;
                const auto& d = way(leg0.way_id);
                if (!d.ok) continue;
                const double wl = leg0.leaves ? 1.0 : -1.0;
                ProfilePart part;
                part.rule = ProfileRule::Secondary;
                part.node_id = si.node_id;
                part.f.kind = F.kind;
                part.ramp_shift = shift; part.ramp_step = step;
                part.end = static_cast<std::int8_t>(leg0.ref == 0 ? 0 : (d.way && leg0.ref + 1 == d.way->node_ids.size() ? 1 : -1));
                for (std::size_t k = i0; k < j; ++k) {
                    const ChainLeg& leg = L[k];
                    const bool overrun = &leg == last_leg && leg.to_m < dend && (ddata < leg.to_m || s2_overrun);
                    const double a = leg.from_m, bb = overrun ? dend : std::min(leg.to_m, dend);
                    const bool joined = k + 1 < j;   // the next leg on this way starts at bb: its knot is the boundary knot
                    std::vector<double> xs{a};
                    for (const auto& kn : F.knots) if (kn.s_m > a && kn.s_m < bb) xs.push_back(kn.s_m);
                    if (!joined) xs.push_back(bb);
                    const double s0 = node_station(d, leg.ref);
                    if (part.end >= 0 && ddata > a) {
                        const double xe = std::min(ddata, bb);
                        part.data_m = std::clamp(leg.leaves ? s0 + (xe - a) : s0 - (xe - a), 0.0, d.length);
                        // ROADS ruling rule-2 I4 (option a): the data stretch blocks only over its g_free < 0 runs (never beyond data_m)
                        double bx = -1;
                        for (const auto& r : block) if (r.first <= xe && r.second >= a) bx = std::max(bx, std::min(r.second, xe));
                        if (bx >= a) part.block_m = std::clamp(leg.leaves ? s0 + (bx - a) : s0 - (bx - a), 0.0, d.length);
                    }
                    const bool unclamped = overrun && part.end >= 0;
                    const auto station = [&](double x) {
                        const double raw = leg.leaves ? s0 + (x - a) : s0 - (x - a);
                        return unclamped && x > leg.to_m ? raw : std::clamp(raw, 0.0, d.length);
                    };
                    for (const auto x : xs) {
                        // value sigma wl F(x) at station s0 + wl (x - a): d/ds = sigma F'(x), so the cubic is carried exactly onto the leg
                        part.f.knots.push_back({station(x), sigma * wl * F.at(x), sigma * F.slope_at_or_knot(x)});
                    }
                    // ROADS ruling B: the same leg without the d_last' arc (rule 4 restores it when it compresses the way)
                    if (arc_live) {
                        std::vector<double> xp{a};
                        for (const auto& kn : P.knots) if (kn.s_m > a && kn.s_m < bb) xp.push_back(kn.s_m);
                        if (!joined) xp.push_back(bb);
                        for (const auto x : xp) part.arc_plain.push_back({station(x), sigma * wl * P.at(x), sigma * P.slope_at_or_knot(x)});
                    }
                }
                const auto tidy = [](std::vector<ProfileKnot>& kv) {
                    std::sort(kv.begin(), kv.end(), [](const ProfileKnot& p, const ProfileKnot& q) { return p.s_m < q.s_m; });
                    kv.erase(std::unique(kv.begin(), kv.end(), [](const ProfileKnot& p, const ProfileKnot& q) { return p.s_m == q.s_m; }), kv.end());
                };
                tidy(part.f.knots);
                if (arc_live) {
                    tidy(part.arc_plain);
                    if (part.arc_plain == part.f.knots) part.arc_plain.clear();
                }
                pr[leg0.way_id].offset.push_back(std::move(part));
            }
        };
        distribute(Fo, out.ramp_o, out.cap_o, &Fo_plain, out.arc_status == 2 ? out.arc_hi_m : -1.0, d1);
        distribute(Fp, out.ramp_p, out.cap_p);
        // the stretch on each secondary way it covers
        if (out.d_lo >= 0)
            for (const auto& leg : si.secondary_legs) {
                if (leg.from_m > out.d_hi || leg.to_m < out.d_lo) continue;
                if (!std::binary_search(comp_ways.begin(), comp_ways.end(), leg.way_id)) continue;
                const auto& d = way(leg.way_id);
                if (!d.ok) continue;
                const double s0 = node_station(d, leg.ref);
                const auto st = [&](double x) { return std::clamp(leg.leaves ? s0 + (x - leg.from_m) : s0 - (x - leg.from_m), 0.0, d.length); };
                const double p1 = st(std::max(out.d_lo, leg.from_m)), p2 = st(std::min(out.d_hi, leg.to_m));
                ComponentProfile::SharedStretch ss;
                ss.node_id = si.node_id;
                ss.secondary_way = si.secondary.way_id;
                ss.way_id = leg.way_id;
                ss.s_lo = std::min(p1, p2);
                ss.s_hi = std::max(p1, p2);
                out.stretches.push_back(ss);
            }
        return out;
    }

    // A secondary end with no live interval: align, then decay.
    void rule3_decay(std::int64_t node, const LaneGraphEnd& sec, Profiles& pr) const {
        const auto& sd = way(sec.way_id);
        const int which = sec.ref == 0 ? 0 : (sd.way && sec.ref + 1 == sd.way->node_ids.size() ? 1 : -1);
        if (which < 0) return;
        const SecAlign sa = secondary_targets(graph(node), sec, pr);
        auto& sp = pr[sec.way_id];
        double c0 = 0;
        apply_targets(sd, sp, sa.t, which, 0.0, true, ProfileRule::Secondary, node, &c0);
        if (std::abs(c0) < 1e-9) return;
        const double len = std::clamp(std::abs(c0) * static_cast<double>(sr.relax_m_per_m), static_cast<double>(sr.relax_min_m),
                                      static_cast<double>(sr.relax_max_m));
        sp.offset.push_back(end_part(sd.length, which, len, c0, ProfileRule::Secondary, node, false));
    }

    // The live intervals of a component, in plan order.
    std::vector<const SharedInterval*> intervals_of(const SurfaceComponent& c) const {
        std::vector<const SharedInterval*> v;
        for (const auto& si : plan.intervals)
            if (live(si) && std::binary_search(c.ways.begin(), c.ways.end(), si.secondary.way_id) &&
                std::binary_search(c.nodes.begin(), c.nodes.end(), si.node_id) && si.secondary_open_m > 0)
                v.push_back(&si);
        return v;
    }
    // Kahn order: an interval whose primary chain uses a way of another interval's secondary chain comes after it; ties in plan
    // order. A cycle is reported (fallback plan); what it leaves is taken in plan order.
    std::vector<const SharedInterval*> order(const std::vector<const SharedInterval*>& v, bool* cycle = nullptr) const {
        const std::size_t n = v.size();
        std::vector<std::vector<std::int64_t>> sec(n), prim(n);
        for (std::size_t i = 0; i < n; ++i) {
            // every leg rule 3 may write: the data stretch and the ramp-out beyond the open end (ROADS ruling stale d_p)
            for (const auto& l : v[i]->secondary_legs) sec[i].push_back(l.way_id);
            for (const auto& l : v[i]->primary_legs) prim[i].push_back(l.way_id);
            std::sort(sec[i].begin(), sec[i].end());
            std::sort(prim[i].begin(), prim[i].end());
        }
        std::vector<std::vector<std::size_t>> dep(n);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) {
                if (i == j) continue;
                bool hit = false;
                for (const auto w : prim[i]) if (std::binary_search(sec[j].begin(), sec[j].end(), w)) { hit = true; break; }
                if (hit) dep[i].push_back(j);
            }
        std::vector<char> done(n, 0);
        std::vector<const SharedInterval*> out;
        for (std::size_t round = 0; round < n; ++round) {
            std::size_t pick = n;
            for (std::size_t i = 0; i < n && pick == n; ++i) {
                if (done[i]) continue;
                bool ready = true;
                for (const auto j : dep[i]) if (!done[j]) { ready = false; break; }
                if (ready) pick = i;
            }
            if (pick == n) {
                if (cycle) *cycle = true;
                for (std::size_t i = 0; i < n; ++i) if (!done[i]) { pick = i; break; }
            }
            done[pick] = 1;
            out.push_back(v[pick]);
        }
        return out;
    }

    // ROADS ruling V1: the order with cycles. The intervals that reach each other through the dependencies form one cycle set
    // (strongly connected); the sets are taken in dependency order, ties by their first member in plan order, and inside a set by
    // ascending node id (then secondary way id, then plan order). `member` marks the intervals of a set with two or more.
    std::vector<const SharedInterval*> cycle_order(const std::vector<const SharedInterval*>& v, std::vector<char>& member) const {
        const std::size_t n = v.size();
        std::vector<std::vector<std::int64_t>> sec(n), prim(n);
        for (std::size_t i = 0; i < n; ++i) {
            for (const auto& l : v[i]->secondary_legs) sec[i].push_back(l.way_id);
            for (const auto& l : v[i]->primary_legs) prim[i].push_back(l.way_id);
            std::sort(sec[i].begin(), sec[i].end());
            std::sort(prim[i].begin(), prim[i].end());
        }
        // reach[i][j]: i comes after j (directly or through others)
        std::vector<std::vector<char>> reach(n, std::vector<char>(n, 0));
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) {
                if (i == j) continue;
                for (const auto w : prim[i]) if (std::binary_search(sec[j].begin(), sec[j].end(), w)) { reach[i][j] = 1; break; }
            }
        for (std::size_t k = 0; k < n; ++k)
            for (std::size_t i = 0; i < n; ++i)
                if (reach[i][k]) for (std::size_t j = 0; j < n; ++j) if (reach[k][j]) reach[i][j] = 1;
        std::vector<std::size_t> set(n);
        for (std::size_t i = 0; i < n; ++i) {
            set[i] = i;
            for (std::size_t j = 0; j < i; ++j) if (reach[i][j] && reach[j][i]) { set[i] = set[j]; break; }
        }
        std::vector<char> is_member(n, 0);
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = 0; j < n; ++j) if (i != j && set[i] == set[j]) is_member[i] = 1;
        std::vector<char> done(n, 0);
        std::vector<const SharedInterval*> out;
        member.clear();
        while (out.size() < n) {
            std::size_t pick = n;
            for (std::size_t i = 0; i < n && pick == n; ++i) {
                if (done[i] || set[i] != i) continue;
                bool ready = true;
                for (std::size_t j = 0; j < n && ready; ++j)
                    if (set[j] == i)
                        for (std::size_t k = 0; k < n; ++k) if (reach[j][k] && set[k] != i && !done[k]) { ready = false; break; }
                if (ready) pick = i;
            }
            if (pick == n) break;   // cannot happen: the sets form an acyclic order
            std::vector<std::size_t> mem;
            for (std::size_t j = 0; j < n; ++j) if (set[j] == pick) mem.push_back(j);
            std::sort(mem.begin(), mem.end(), [&](std::size_t a, std::size_t b) {
                if (v[a]->node_id != v[b]->node_id) return v[a]->node_id < v[b]->node_id;
                if (v[a]->secondary.way_id != v[b]->secondary.way_id) return v[a]->secondary.way_id < v[b]->secondary.way_id;
                return a < b;
            });
            for (const auto j : mem) { done[j] = 1; out.push_back(v[j]); member.push_back(is_member[j]); }
        }
        return out;
    }
    // ROADS ruling V1: the parts each cycle member's rule 3 appended in the previous sweep. In the next sweep a member reads, before its
    // rule 3, the parts of the members after it from the previous sweep (the ones before it have written theirs already); they are
    // taken out again right after its rule 3.
    struct CarryPart { std::size_t pos = 0; std::int64_t way = 0; std::int64_t band = -1; ProfilePart part; };
    struct Sweep { const std::vector<CarryPart>* in = nullptr; std::vector<CarryPart> out; };

    ComponentProfile construct(const SurfaceComponent& c) const {
        ComponentProfile cp = construct_pass(c, nullptr);
        if (!cp.order_cycle || rules.order_max_sweeps < 1) return cp;
        // ROADS ruling V1: whole sweeps until no knot value moves by order_converge_m between two sweeps
        std::vector<CarryPart> carry;
        ComponentProfile prev;
        double change = std::numeric_limits<double>::infinity();
        for (std::int32_t k = 1; k <= rules.order_max_sweeps; ++k) {
            Sweep sw;
            sw.in = &carry;
            ComponentProfile now = construct_pass(c, &sw);
            if (k > 1) change = profile_change(prev, now);
            carry = std::move(sw.out);
            prev = std::move(now);
            prev.order_sweeps = static_cast<std::size_t>(k);
            prev.order_change_m = k > 1 ? change : -1.0;
            if (k > 1 && change < rules.order_converge_m) return prev;
        }
        cp.order_sweeps = prev.order_sweeps;
        cp.order_change_m = prev.order_change_m;
        return cp;   // not converged: fallback plan as before
    }
    // the largest change between two solves of one component: per part, |f_a - f_b| at every knot station of either (with equal knot
    // stations, the largest knot value change); inf when the fallback, the ways or the part counts differ
    static double profile_change(const ComponentProfile& a, const ComponentProfile& b) {
        constexpr double inf = std::numeric_limits<double>::infinity();
        if (a.fallback != b.fallback || a.ways.size() != b.ways.size()) return inf;
        double m = 0;
        const auto parts = [&](const std::vector<ProfilePart>& x, const std::vector<ProfilePart>& y) {
            if (x.size() != y.size()) return false;
            for (std::size_t i = 0; i < x.size(); ++i) {
                for (const auto& k : x[i].f.knots) m = std::max(m, std::abs(k.v_m - y[i].f.at(k.s_m)));
                for (const auto& k : y[i].f.knots) m = std::max(m, std::abs(x[i].f.at(k.s_m) - k.v_m));
            }
            return true;
        };
        for (std::size_t i = 0; i < a.ways.size(); ++i) {
            const auto& wa = a.ways[i];
            const auto& wb = b.ways[i];
            if (wa.way_id != wb.way_id || wa.width.size() != wb.width.size() || !parts(wa.offset, wb.offset)) return inf;
            for (std::size_t q = 0; q < wa.width.size(); ++q) if (!parts(wa.width[q], wb.width[q])) return inf;
        }
        return m;
    }

    ComponentProfile construct_pass(const SurfaceComponent& c, Sweep* sweep) const {
        ComponentProfile cp;
        cp.id = c.id;
        tl_begin_ends().clear();
        // fork_merge: any secondary end of the component; ends whose interval turns out a junction are taken out after rule 3
        const auto secondary_ends = [&](const auto& skip) {
            bool any = false;
            for (const auto& si : plan.intervals)
                if (!si.no_partner && std::binary_search(c.nodes.begin(), c.nodes.end(), si.node_id) &&
                    std::binary_search(c.ways.begin(), c.ways.end(), si.secondary.way_id) && !skip(si.node_id, si.secondary)) any = true;
            for (const auto n : c.nodes)
                for (const auto& e : graph(n).ends)
                    if (e.role == CarriagewayRole::Secondary && std::binary_search(c.ways.begin(), c.ways.end(), e.way_id) && !skip(n, e)) any = true;
            return any;
        };
        cp.fork_merge = secondary_ends([](std::int64_t, const LaneGraphEnd&) { return false; });
        if (c.fallback != SurfaceFallback::None) { cp.fallback = ProfileFallback::Plan; cp.plan_source = PlanFallbackSource::SurfacePlan; return cp; }
        Profiles pr;
        for (const auto w : c.ways) {
            const auto& d = way(w);
            if (!d.ok) { cp.fallback = ProfileFallback::Geometry; return cp; }
            WayProfile p;
            p.way_id = w;
            p.length_m = d.length;
            p.relax_limit = d.cls ? rules.shift_max_m_per_m(d.cls->highway) : 0.0;
            p.free = *d.xs;
            p.width.resize(d.xs->bands.size());
            pr.emplace(w, std::move(p));
        }
        // ROADS ruling Y2b (2026-11-23): before rule 4, an offset ramp that reaches beyond its way's far end is continued across a
        // plain degree-2 joint (both ways of the component, no group / Begin / End at the node) onto the next way, up to its design
        // length or the next node of degree >= 3 (S3); on the way it starts on it becomes a Hermite through its own knots ending at
        // the joint with its value and slope there, and rule 4 neither counts nor scales that piece (transition flag).
        const auto continue_ramps = [&](const auto& skip) {
            for (int pass = 0; pass < 8; ++pass) {
                bool any = false;
                for (auto& [w, p] : pr) {
                    if (skip(w)) continue;
                    const auto& d = way(w);
                    if (!d.way || d.way->node_ids.size() < 2) continue;
                    const double L = p.length_m;
                    for (std::size_t qi = 0; qi < p.offset.size(); ++qi) {
                        auto q = p.offset[qi];
                        if (q.end < 0 || q.f.knots.size() < 2 || q.read || q.transition) continue;
                        const auto dist = [&](double s) { return q.end == 0 ? s : L - s; };
                        double far = -1;
                        for (const auto& k : q.f.knots) far = std::max(far, dist(k.s_m));
                        if (!(far > L + 1e-6)) continue;
                        const std::int64_t node = q.end == 0 ? d.way->node_ids.back() : d.way->node_ids.front();
                        const auto& g = graph(node);
                        if (g.ends.size() != 2) continue;
                        const LaneGraphEnd* o = nullptr;
                        for (const auto& e : g.ends) if (e.way_id != w) o = &e;
                        if (!o) continue;
                        if (!pr.count(o->way_id) || skip(o->way_id)) continue;
                        const auto& d2 = way(o->way_id);
                        if (!d2.way || !d2.ok) continue;
                        const auto last2 = static_cast<std::uint32_t>(d2.way->node_ids.size() - 1);
                        if (o->ref != 0 && o->ref != last2) continue;
                        const NodeLinks nl = node_links(g);
                        if (!nl.groups.empty() || !nl.begin_end.empty()) continue;
                        const int e2 = o->ref == 0 ? 0 : 1;
                        auto& p2 = pr.at(o->way_id);
                        const double L2 = p2.length_m;
                        // the part as a Hermite (a Step part: knots at its segment ends, slope 0, and midpoints, half rise, 2 x secant)
                        KnotFunction F = q.f;
                        if (F.kind != KnotKind::Hermite) {
                            std::vector<ProfileKnot> kn;
                            for (std::size_t k = 0; k < F.knots.size(); ++k) {
                                kn.push_back({F.knots[k].s_m, F.knots[k].v_m, 0.0});
                                if (k + 1 < F.knots.size() && F.knots[k + 1].s_m > F.knots[k].s_m) {
                                    const auto& a = F.knots[k]; const auto& c2 = F.knots[k + 1];
                                    kn.push_back({0.5 * (a.s_m + c2.s_m), 0.5 * (a.v_m + c2.v_m), 2.0 * (c2.v_m - a.v_m) / (c2.s_m - a.s_m)});
                                }
                            }
                            F.knots = std::move(kn);
                            F.kind = KnotKind::Hermite;
                        }
                        const double sj = q.end == 0 ? L : 0.0;
                        const double vj = F.at(sj), dj = F.slope_at_or_knot(sj);
                        // the piece on this way
                        std::vector<ProfileKnot> k1;
                        for (const auto& k : F.knots) if (dist(k.s_m) < L - 1e-9) k1.push_back(k);
                        k1.push_back({sj, vj, dj});
                        std::sort(k1.begin(), k1.end(), [](const ProfileKnot& a, const ProfileKnot& b) { return a.s_m < b.s_m; });
                        // the rest on the next way: distance t = x - L from the joint, same travel sense when e == e2 (offset sign kept)
                        const double sg = q.end == e2 ? 1.0 : -1.0;
                        const double dxds1 = q.end == 0 ? 1.0 : -1.0, dtds2 = e2 == 0 ? 1.0 : -1.0;
                        std::vector<ProfileKnot> k2;
                        const auto put = [&](double t, double v, double dvdx) { k2.push_back({e2 == 0 ? t : L2 - t, sg * v, sg * dvdx * dtds2}); };
                        put(0.0, vj, dj * dxds1);
                        for (const auto& k : F.knots) {
                            const double x = dist(k.s_m);
                            if (x > L + 1e-9) put(x - L, k.v_m, k.d_m * dxds1);
                        }
                        std::sort(k2.begin(), k2.end(), [](const ProfileKnot& a, const ProfileKnot& b) { return a.s_m < b.s_m; });
                        ProfilePart n2;
                        n2.f.kind = KnotKind::Hermite;
                        n2.f.knots = std::move(k2);
                        n2.rule = q.rule; n2.node_id = q.node_id; n2.end = static_cast<std::int8_t>(e2);
                        auto& qq = p.offset[qi];
                        qq.f.kind = KnotKind::Hermite;
                        qq.f.knots = std::move(k1);
                        qq.transition = true;
                        qq.ramp_shift = 0;
                        p2.offset.push_back(std::move(n2));
                        any = true;
                    }
                }
                if (!any) break;
            }
        };
        // rule 2 at every component node, then rule 4
        for (const auto n : c.nodes) rule2(n, c.ways, pr);
        for (const auto n : c.nodes) cp.tangled += node_links(graph(n)).tangled;
        bool length_fail = false;
        continue_ramps([](std::int64_t) { return false; });
        for (auto& [w, p] : pr) length_fail = !rule4(p) || length_fail;
        // rule 3: live intervals in dependency order, then secondary ends without one
        // ROADS ruling stale d_p (2026-11-23): a secondary's rule 3 reads its primary's FINAL profile. Intervals run in dependency
        // order (a way's own secondary intervals before the intervals it is primary of); a primary way gets its final rule 4 right
        // before the first read and is frozen from then on: no later rule 4, no later rule-3 part. A cycle in the order is fallback
        // `plan`.
        bool cycle = false;
        std::vector<char> member;
        auto iv = order(intervals_of(c), &cycle);
        if (cycle) {
            cp.order_cycle = true;
            if (!sweep) { cp.fallback = ProfileFallback::Plan; cp.plan_source = PlanFallbackSource::OrderCycle; return cp; }
            iv = cycle_order(intervals_of(c), member);
        }
        std::vector<std::int64_t> frozen;
        const auto is_frozen = [&](std::int64_t w) { return std::binary_search(frozen.begin(), frozen.end(), w); };
        bool angle = false;
        bool nose_outside = false;   // ROADS ruling Z4-claim
        std::vector<const SharedInterval*> placed, junction;
        struct ReadSnap { std::int64_t way; std::int64_t band; std::size_t i; KnotFunction f; };   // band -1: offset part
        std::vector<ReadSnap> read_snap;
        // a secondary end of way w with no placed interval decays (rule3_decay: it reads node values only); run before w is frozen -
        // by the order every interval with secondary w is done then - or after rule 3 for a way never read
        std::vector<std::pair<std::int64_t, std::size_t>> decayed;   // (node, end index) done
        const auto decay_way = [&](std::int64_t w) {
            for (const auto n : c.nodes) {
                const auto& ends = graph(n).ends;
                for (std::size_t k = 0; k < ends.size(); ++k) {
                    const auto& e = ends[k];
                    if (e.way_id != w || e.role != CarriagewayRole::Secondary || !std::binary_search(c.ways.begin(), c.ways.end(), w)) continue;
                    if (std::find(decayed.begin(), decayed.end(), std::make_pair(n, k)) != decayed.end()) continue;
                    bool has = false;
                    for (const auto* si : placed) if (si->node_id == n && si->secondary.way_id == w && si->secondary.ref == e.ref) has = true;
                    decayed.emplace_back(n, k);
                    if (has) continue;
                    if (is_frozen(w)) ++cp.late_writes;
                    rule3_decay(n, e, pr);
                }
            }
        };
        for (const auto* const& si : iv) {
            for (const auto& leg : si->primary_legs) {
                if (is_frozen(leg.way_id)) continue;
                const auto it = pr.find(leg.way_id);
                if (it == pr.end()) continue;
                decay_way(leg.way_id);
                continue_ramps(is_frozen);
                length_fail = !rule4(it->second) || length_fail;
                frozen.insert(std::lower_bound(frozen.begin(), frozen.end(), leg.way_id), leg.way_id);
            }
            if (is_frozen(si->secondary.way_id)) ++cp.late_writes;
            else for (const auto& leg : si->secondary_legs) if (is_frozen(leg.way_id)) { ++cp.late_writes; break; }
            // ROADS ruling item 3: rule 3 reads the secondary legs' parts (g_cur); their width parts are fixed from here on
            for (const auto& leg : si->secondary_legs) {
                const auto it = pr.find(leg.way_id);
                if (it == pr.end()) continue;
                auto& wp = it->second;
                for (std::size_t bq = 0; bq < wp.width.size(); ++bq)
                    for (std::size_t i = 0; i < wp.width[bq].size(); ++i) {
                        wp.width[bq][i].read = true;
                        read_snap.push_back({leg.way_id, static_cast<std::int64_t>(bq), i, wp.width[bq][i].f});
                    }
                for (std::size_t i = 0; i < wp.offset.size(); ++i) read_snap.push_back({leg.way_id, -1, i, wp.offset[i].f});
            }
            // ROADS ruling V1: a cycle member reads the later members' parts of the previous sweep, and its own appended parts are kept
            // for the next sweep
            const std::size_t pos = static_cast<std::size_t>(&si - iv.data());
            const bool carried = sweep && pos < member.size() && member[pos];
            std::vector<std::tuple<std::int64_t, std::int64_t, std::size_t>> injected;
            std::map<std::int64_t, std::vector<std::size_t>> before;   // way -> part counts (offset, then each band)
            if (carried) {
                for (const auto& cpart : *sweep->in) {
                    if (cpart.pos <= pos) continue;
                    auto& wp = pr[cpart.way];
                    if (cpart.band >= 0 && wp.width.size() <= static_cast<std::size_t>(cpart.band)) wp.width.resize(static_cast<std::size_t>(cpart.band) + 1);
                    auto& vec = cpart.band < 0 ? wp.offset : wp.width[static_cast<std::size_t>(cpart.band)];
                    injected.emplace_back(cpart.way, cpart.band, vec.size());
                    vec.push_back(cpart.part);
                }
                for (const auto& [w, wp] : pr) {
                    auto& cnt = before[w];
                    cnt.push_back(wp.offset.size());
                    for (const auto& bq : wp.width) cnt.push_back(bq.size());
                }
            }
            Rule3Out o = rule3(*si, c.ways, pr);
            if (carried) {
                for (auto& [w, wp] : pr) {
                    const auto it = before.find(w);
                    const std::vector<std::size_t> none;
                    const auto& cnt = it == before.end() ? none : it->second;
                    for (std::size_t i = cnt.empty() ? 0 : cnt[0]; i < wp.offset.size(); ++i) sweep->out.push_back({pos, w, -1, wp.offset[i]});
                    for (std::size_t bq = 0; bq < wp.width.size(); ++bq)
                        for (std::size_t i = bq + 1 < cnt.size() ? cnt[bq + 1] : 0; i < wp.width[bq].size(); ++i)
                            sweep->out.push_back({pos, w, static_cast<std::int64_t>(bq), wp.width[bq][i]});
                }
                for (auto it = injected.rbegin(); it != injected.rend(); ++it) {
                    auto& wp = pr[std::get<0>(*it)];
                    auto& vec = std::get<1>(*it) < 0 ? wp.offset : wp.width[static_cast<std::size_t>(std::get<1>(*it))];
                    vec.erase(vec.begin() + static_cast<std::ptrdiff_t>(std::get<2>(*it)));
                }
            }
            (o.junction ? junction : placed).push_back(si);
            const double sh = static_cast<double>(way(si->secondary.way_id).cls->taper.shift_m_per_m);
            ComponentProfile::IntervalNote nt;
            nt.node_id = si->node_id;
            nt.secondary_way = si->secondary.way_id;
            nt.need_rate = o.need_rate;
            nt.class_rate = sh > 0 ? 1.0 / sh : 0.0;
            nt.node_target = o.node_target;
            nt.overlap_m = o.d_lo >= 0 ? o.d_hi - o.d_lo : 0.0;
            nt.d_lo = o.d_lo;
            nt.d_hi = o.d_hi;
            nt.cos_node_valid = o.cos_node_valid;
            nt.cos_node = o.cos_node;
            nt.cos_last_valid = o.cos_last_valid;
            nt.cos_last = o.cos_last;
            nt.min_cos = o.min_cos;
            nt.angle = o.angle;
            nt.junction = o.junction;
            nt.open_junction = o.open_junction;
            nt.angle_junction = o.angle_junction;
            nt.nose_m = o.nose_m; nt.nose_status = o.nose_status; nt.nose_beyond_claim_m = o.nose_beyond_claim_m;
            if (o.nose_outside_component) nose_outside = true;
            if (o.nose_status == 1) ++cp.nose_moved;
            if (o.nose_beyond_claim_m > 0.0) { ++cp.nose_beyond_claim; cp.nose_beyond_claim_max_m = std::max(cp.nose_beyond_claim_max_m, o.nose_beyond_claim_m); }
            nt.g_free0 = o.g_free0; nt.open_m = o.open_m; nt.open_rate = o.open_rate; nt.g_free_mean = o.g_free_mean;
            nt.d_last_coarse = o.d_last_coarse; nt.d_last_loc = o.d_last_loc; nt.push_coarse = o.push_coarse; nt.push_loc = o.push_loc;
            nt.g_max = o.g_max; nt.fo_end = o.fo_end; nt.fp_end = o.fp_end; nt.fp_v = o.fp_v;
            nt.max_shift = o.max_shift;
            nt.brk_deg = o.brk_deg; nt.brk_at_m = o.brk_at_m; nt.head0_deg = o.head0_deg;
            nt.brk_node_deg = o.brk_node_deg; nt.brk_far_deg = o.brk_far_deg; nt.h0_deg = o.h0_deg; nt.node_slope = o.node_slope;
            nt.node_slope_want = o.node_slope_want; nt.node_slope_source = o.node_slope_source;
            nt.arc_status = o.arc_status; nt.arc_break_deg = o.arc_break_deg; nt.arc_t_m = o.arc_t_m; nt.arc_r_m = o.arc_r_m;
            nt.arc_turn_deg = o.arc_turn_deg; nt.arc_dev_m = o.arc_dev_m; nt.arc_tol_m = o.arc_tol_m; nt.arc_lo_m = o.arc_lo_m;
            nt.arc_hi_m = o.arc_hi_m; nt.g1_arc_m = o.g1_arc_m; nt.g1_arc_at_m = o.g1_arc_at_m;
            nt.far_off_m = o.far_off_m; nt.excess_m = o.excess_m; nt.rule_a = o.rule_a;
            nt.g1_dev_m = o.g1_dev_m; nt.g1_at_m = o.g1_at_m; nt.g2_short_m = o.g2_short_m; nt.g2_at_m = o.g2_at_m; nt.g3_resid_m = o.g3_resid_m;
            nt.primary_need_m = o.primary_need_m; nt.fa_max_m = o.fa_max_m; nt.g2_sec_m = o.g2_sec_m;
            nt.ramp_o = o.ramp_o; nt.ramp_p = o.ramp_p;
            nt.cap_o = o.cap_o; nt.cap_p = o.cap_p;
            if (o.angle && !o.junction) angle = true;   // ROADS ruling P1: never for a junction interval
            cp.notes.push_back(nt);
            for (auto& x : o.stretches) cp.stretches.push_back(x);
        }
        std::sort(cp.stretches.begin(), cp.stretches.end(), [](const ComponentProfile::SharedStretch& a, const ComponentProfile::SharedStretch& b) {
            if (a.node_id != b.node_id) return a.node_id < b.node_id;
            if (a.secondary_way != b.secondary_way) return a.secondary_way < b.secondary_way;
            if (a.way_id != b.way_id) return a.way_id < b.way_id;
            return a.s_lo < b.s_lo;
        });
        std::sort(cp.notes.begin(), cp.notes.end(), [](const ComponentProfile::IntervalNote& a, const ComponentProfile::IntervalNote& b) {
            return a.node_id != b.node_id ? a.node_id < b.node_id : a.secondary_way < b.secondary_way;
        });
        for (const auto n : c.nodes)
            for (const auto& e : graph(n).ends) decay_way(e.way_id);
        // ROADS rulings Q3 / Q3b: the length budget again, now with the rule-3 data stretches placed (ways never read as a primary)
        continue_ramps(is_frozen);
        for (auto& [w, p] : pr)
            if (!is_frozen(w)) {
                for (const auto& ss : cp.stretches) if (ss.way_id == w) p.i4_exempt.emplace_back(ss.s_lo, ss.s_hi);   // ROADS item 16: the check's `inside`
                length_fail = !rule4(p) || length_fail;
            }
        // ROADS item 14: a rule-3 decay landing (ramp-out part, data_m < 0) that rule 4 squeezed so its peak slope 2 d / room passes the way's
        // class limit has its shift reduced to d_fit = shift_max_m_per_m x room / 2 (rate = the limit exactly). Parts that fit are untouched
        // (bit-identical); parts inside a shared-overlap stretch (a different I4 measure) and data-stretch landings are not capped.
        for (auto& [w, p] : pr) {
            if (is_frozen(w)) continue;
            const auto& wd = way(w);
            const double lim = rules.shift_max_m_per_m(wd.cls ? wd.cls->highway : std::string());
            for (auto& pt : p.offset) {
                if (pt.rule != ProfileRule::Secondary || pt.data_m >= 0 || pt.transition || (pt.end != 0 && pt.end != 1) || pt.f.knots.size() < 2) continue;
                double vmax = 0;
                for (const auto& kn : pt.f.knots) vmax = std::max(vmax, std::abs(kn.v_m));
                const double room = pt.f.knots.back().s_m - pt.f.knots.front().s_m;
                if (!(room > 1e-9) || !(2.0 * vmax / room > lim + 1e-9)) continue;
                bool covered = false;
                for (const auto& ss : cp.stretches)
                    if (ss.way_id == w && ss.s_hi >= pt.f.knots.front().s_m && ss.s_lo <= pt.f.knots.back().s_m) { covered = true; break; }
                if (covered) continue;
                const double k = lim * room / (2.0 * vmax);
                ComponentProfile::CappedLanding cl;
                cl.way_id = w; cl.node_id = pt.node_id; cl.end = static_cast<std::int8_t>(pt.end);
                cl.d_m = vmax; cl.d_fit_m = vmax * k; cl.gap_m = vmax * (1.0 - k); cl.room_m = room;
                cp.capped_landings.push_back(cl);
                for (auto& kn : pt.f.knots) { kn.v_m *= k; kn.d_m *= k; }
            }
        }
        for (const auto& [w, p] : pr) cp.relax_fixes.insert(cp.relax_fixes.end(), p.relax_fixes.begin(), p.relax_fixes.end());   // ROADS item 16
        for (const auto& [w, p] : pr)   // ROADS item 15: the corners the last-resort corner pass accepted (census only)
            if (const auto& wd = way(w); wd.ref)
                for (const auto& rc : wd.ref->relaxed_corners) cp.relaxed_corners.push_back({w, rc.x_m, rc.y_m, rc.turn_deg, rc.deviation_m});
        // census: parts changed after rule 3 read them (the last read of a part decides)
        {
            std::map<std::tuple<std::int64_t, std::int64_t, std::size_t>, const KnotFunction*> last;
            for (const auto& r : read_snap) last[{r.way, r.band, r.i}] = &r.f;
            for (const auto& [k, f] : last) {
                const auto& wp = pr.at(std::get<0>(k));
                const auto band = std::get<1>(k);
                const auto& now = band < 0 ? wp.offset[std::get<2>(k)].f : wp.width[static_cast<std::size_t>(band)][std::get<2>(k)].f;
                if (!(now == *f)) ++(band < 0 ? cp.late_offset_writes : cp.late_width_writes);
            }
        }
        cp.intervals = placed.size();
        cp.junctions = junction.size();
        if (!junction.empty()) {
            const auto is_junction = [&](std::int64_t n, const LaneGraphEnd& e) {
                for (const auto* si : junction) if (si->node_id == n && si->secondary.way_id == e.way_id && si->secondary.ref == e.ref) return true;
                return false;
            };
            cp.fork_merge = secondary_ends(is_junction);
        }
        for (auto& [w, p] : pr) {
            cp.max_offset_knots = std::max(cp.max_offset_knots, p.offset_knots());
            cp.ways.push_back(std::move(p));
        }
        if (angle) cp.fallback = ProfileFallback::Angle;
        else if (length_fail) cp.fallback = ProfileFallback::Length;
        else if (nose_outside) cp.fallback = ProfileFallback::NoseOutsideComponent;
        else if (cp.max_offset_knots > static_cast<std::size_t>(rules.max_knots)) cp.fallback = ProfileFallback::Knots;
        cp.begin_ends = tl_begin_ends();
        return cp;
    }

    // ---- the checker ----
    struct Worst {
        InvariantReport& r;
        void note(int k, double margin, std::int64_t w, double s, int tag = 0) {
            if (!r.measured[k] || margin < r.margin[k]) { r.margin[k] = margin; r.worst_way[k] = w; r.worst_s[k] = s; r.worst_tag[k] = tag; }
            r.measured[k] = true;
        }
    };
    // `closed`: junction nodes (ROADS ruling 4b) - an open interval whose nodes are all junction nodes is not open
    bool open_at(std::int64_t w, double s, double pad, const std::vector<std::int64_t>& closed) const {
        const SurfaceWay* swy = surface_way(w);
        if (!swy) return false;
        const auto& d = way(w);
        for (const auto& o : swy->open) {
            if (!closed.empty() && !o.nodes.empty() &&
                std::all_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) { return std::binary_search(closed.begin(), closed.end(), n); }))
                continue;
            if (s >= poly_to_ref(d, o.from_m) - pad && s <= poly_to_ref(d, o.to_m) + pad) return true;
        }
        return false;
    }
    std::vector<std::int64_t> junction_nodes(const ComponentProfile& cp) const {
        std::vector<std::int64_t> closed;
        for (const auto& nt : cp.notes) {
            if (!nt.junction) continue;
            bool other = false;
            for (const auto& x : cp.notes) if (x.node_id == nt.node_id && !x.junction) other = true;
            if (!other) closed.push_back(nt.node_id);
        }
        std::sort(closed.begin(), closed.end());
        closed.erase(std::unique(closed.begin(), closed.end()), closed.end());
        return closed;
    }
    // ---- R4: marking runs (design 2.6 / 2.7, road_marking_table.h)
    // One lane's fate at one end of its way: what its links at that node make of it.
    struct LaneFate {
        bool begin_end = false;     // Begin or End
        bool end_link = false;      // End (ROADS ruling 2 census)
        std::int64_t other_arm = 0; // Continue / Split / Join between a secondary end and a non-secondary one: the other way
    };
    LaneFate lane_fate(const WayData& d, std::size_t band, int which) const {
        LaneFate f;
        if (!d.way || d.way->node_ids.size() < 2) return f;
        if (d.way->node_ids.front() == d.way->node_ids.back()) return f;   // a closed way: its two ends meet, no fate
        const std::uint32_t ref = which == 0 ? 0u : static_cast<std::uint32_t>(d.way->node_ids.size() - 1);
        const NodeLaneGraph& g = graph(d.way->node_ids[ref]);
        const auto role_of = [&](std::int64_t w, const std::uint32_t* r) {
            for (const auto& e : g.ends) if (e.way_id == w && (!r || e.ref == *r)) return e.role;
            return CarriagewayRole::None;
        };
        const CarriagewayRole own = role_of(d.way->osm_id, &ref);
        for (const auto& l : g.links) {
            const bool from = l.from.way_id == d.way->osm_id && l.from.band == band;
            const bool to = l.to.way_id == d.way->osm_id && l.to.band == band;
            if (!from && !to) continue;
            if ((from && l.kind == LaneLinkKind::End) || (to && l.kind == LaneLinkKind::Begin)) {
                f.begin_end = true;
                if (l.kind == LaneLinkKind::End) f.end_link = true;
                continue;
            }
            if (l.kind != LaneLinkKind::Continue && l.kind != LaneLinkKind::Split && l.kind != LaneLinkKind::Join) continue;
            const Lane& other = from ? l.to : l.from;
            if (other.way_id == 0 || other.way_id == d.way->osm_id) continue;
            if (own != CarriagewayRole::Secondary && role_of(other.way_id, nullptr) == CarriagewayRole::Secondary && f.other_arm == 0)
                f.other_arm = other.way_id;
        }
        return f;
    }
    ComponentMarkings markings(const SurfaceComponent& c, const ComponentProfile& cp, const MarkingTable& t, const WayEdgeStretches* shared) const {
        ComponentMarkings out;
        const auto counted_boundary = [](const RoadCrossSection& xs, std::size_t k) {
            const std::size_t n = xs.bands.size();
            return (k > 0 && xs.bands[k - 1].counted) || (k < n && xs.bands[k].counted);
        };
        if (cp.fallback != ProfileFallback::None) {
            out.fallback = true;
            for (const std::int64_t w : c.ways) {
                const auto& d = way(w);
                if (!d.xs) continue;
                for (std::size_t k = 0; k <= d.xs->bands.size(); ++k) if (counted_boundary(*d.xs, k)) ++out.fallback_boundaries;
            }
            return out;
        }
        const double otol = static_cast<double>(rules.overlap_tol_mm) / 1000.0;
        const std::vector<std::int64_t> closed = junction_nodes(cp);
        // gore stretches per (way, side): the monotone opening of each landing (ROADS gore-start ruling): walking back from the
        // nose (the last sample) to the first sample at or below overlap_tol, the samples after it; each widened by half the
        // sample step (the divergence lies between two samples); two consecutive such samples of one landing on the same way
        // and side are joined over the stretch between them (on the primary the secondary samples land at uneven stations).
        // A sample above overlap_tol before the opening is a pre-nose bulge (counted, no gore side)
        std::map<std::pair<std::int64_t, bool>, std::vector<std::pair<double, double>>> gore;
        for (const auto& ld : cp.landings) {
            double widest = 0.0;
            std::vector<double> gaps(ld.gore_samples.size());
            for (std::size_t i = 0; i < gaps.size(); ++i) gaps[i] = ld.gore_samples[i].g_solved;
            const std::size_t open_from = gore_monotone_opening(gaps, otol);
            ComponentMarkings::PreNoseBulge bulge;
            for (std::size_t i = 0; i < open_from; ++i) {
                const auto& gs = ld.gore_samples[i];
                if (gs.g_solved > otol && gs.g_solved > bulge.gap_m) {
                    bulge.node_id = ld.node_id; bulge.secondary_way = gs.secondary_way; bulge.secondary_s = gs.secondary_s; bulge.gap_m = gs.g_solved;
                }
            }
            if (bulge.gap_m > 0.0) out.bulges.push_back(bulge);
            const ProfileLanding::GoreSample* prev = nullptr;
            for (std::size_t i = 0; i < ld.gore_samples.size(); ++i) {
                const auto& gs = ld.gore_samples[i];
                widest = std::max(widest, gs.g_solved);
                if (i < open_from) { prev = nullptr; continue; }
                const auto add = [&](std::int64_t w, bool left, double s, bool joined, double s_prev) {
                    const double len = way(w).length;
                    const double lo = joined ? std::min(s, s_prev) : s, hi = joined ? std::max(s, s_prev) : s;
                    const double h = 0.5 * kGoreSampleStepM;
                    gore[{w, left}].push_back({std::max(0.0, lo - h), std::min(len, hi + h)});
                };
                const bool sj = prev && prev->secondary_way == gs.secondary_way && prev->secondary_left == gs.secondary_left;
                add(gs.secondary_way, gs.secondary_left, gs.secondary_s, sj, sj ? prev->secondary_s : 0.0);
                if (gs.primary_valid) {
                    const bool pj = prev && prev->primary_valid && prev->primary_way == gs.primary_way && prev->primary_left == gs.primary_left;
                    add(gs.primary_way, gs.primary_left, gs.primary_s, pj, pj ? prev->primary_s : 0.0);
                }
                prev = &gs;
            }
            if (!ld.gore.empty() && widest > otol) {
                GoreArea ga;
                ga.node_id = ld.node_id; ga.secondary_way = ld.secondary_way; ga.polygon = ld.gore;
                ga.widest_m = widest; ga.hatched = widest >= t.gore_hatch_min_m;
                out.gores.push_back(std::move(ga));
            }
        }
        std::sort(out.gores.begin(), out.gores.end(), [](const GoreArea& a, const GoreArea& b) {
            return std::tie(a.node_id, a.secondary_way) < std::tie(b.node_id, b.secondary_way); });
        const auto in_gore = [&](std::int64_t w, bool left, double s) {
            const auto it = gore.find({w, left});
            if (it == gore.end()) return false;
            for (const auto& [lo, hi] : it->second) if (s >= lo && s <= hi) return true;
            return false;
        };
        // an open interval counts unless every node of it is a closed junction node (as in R5 serving)
        const auto open_counts = [&](const auto& o) {
            return closed.empty() || o.nodes.empty() ||
                   !std::all_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) { return std::binary_search(closed.begin(), closed.end(), n); });
        };
        // with `shared`: the way's listed open stretches (every component's counted ones), see below
        const auto in_shared_open = [&](std::int64_t w, bool left, double s) {
            for (auto it = std::lower_bound(shared->open.begin(), shared->open.end(), EdgeStretch{w, left, -1e300, -1e300});
                 it != shared->open.end() && it->way_id == w && it->left == left; ++it)
                if (s >= it->lo_m && s <= it->hi_m) return true;
            return false;
        };
        const auto decided_by_solved = [&](const auto& o) {
            return !o.nodes.empty() && std::any_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) {
                return std::binary_search(shared->solved_nodes.begin(), shared->solved_nodes.end(), n); });
        };
        const auto open_side = [&](std::int64_t w, const WayData& d, const SurfaceWay* swy, bool left, double s) {
            if (shared && in_shared_open(w, left, s)) return true;
            if (!swy) return false;
            for (const auto& o : swy->open) {
                if (o.left != left || !open_counts(o)) continue;
                if (shared && decided_by_solved(o)) continue;
                if (s >= poly_to_ref(d, o.from_m) && s <= poly_to_ref(d, o.to_m)) return true;
            }
            return false;
        };
        // a gore stretch end within one sample step of the end of an open interval it lies in reaches that end: the gore is
        // resolved to the sample step only, the open interval ends where the surfaces part (else a sub-step open piece between
        // the gore edge and the outer edge)
        for (auto& [key, st] : gore) {
            const auto& d = way(key.first);
            const SurfaceWay* swy = surface_way(key.first);
            if (!swy) continue;
            for (auto& [lo, hi] : st)
                for (const auto& o : swy->open) {
                    if (o.left != key.second || !open_counts(o)) continue;
                    const double a = poly_to_ref(d, o.from_m), bq = poly_to_ref(d, o.to_m);
                    if (a <= hi && hi < bq && bq - hi < kGoreSampleStepM) hi = bq;
                    if (a < lo && lo <= bq && lo - a < kGoreSampleStepM) lo = a;
                }
        }
        for (const auto& [key, st] : gore)
            for (const auto& [lo, hi] : st) out.gore_stretches.push_back({key.first, key.second, lo, hi});
        std::sort(out.gore_stretches.begin(), out.gore_stretches.end());
        for (const auto& p : cp.ways) {
            const SurfaceWay* swy = surface_way(p.way_id);
            if (!swy) continue;
            const auto& d = way(p.way_id);
            // only the intervals at a node the component holds (a node lies in exactly one component): the owner decides whether
            // it counts; a component that does not hold the node has no junction note for it and would count it regardless
            for (const auto& o : swy->open) {
                const bool held = o.nodes.empty() || std::any_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) {
                    return std::binary_search(c.nodes.begin(), c.nodes.end(), n); });
                if (held && open_counts(o)) out.open_stretches.push_back({p.way_id, o.left, poly_to_ref(d, o.from_m), poly_to_ref(d, o.to_m)});
            }
        }
        std::sort(out.open_stretches.begin(), out.open_stretches.end());
        // ROADS C2 ruling (2026-11-26): the gore stretches and the counted open intervals are a property of the way - every
        // component reads every owner's list for its ways (its own included), so a component that contains a way but not the
        // landing (or that sees the node as junction-only) marks the same gore edge and the same unmarked open stretch
        if (shared) {
            gore.clear();
            for (const auto& p : cp.ways)
                for (auto it = std::lower_bound(shared->gore.begin(), shared->gore.end(), EdgeStretch{p.way_id, false, -1e300, -1e300});
                     it != shared->gore.end() && it->way_id == p.way_id; ++it)
                    gore[{it->way_id, it->left}].push_back({it->lo_m, it->hi_m});
        }
        for (const auto& p : cp.ways) {
            const auto& d = way(p.way_id);
            if (!d.xs || !d.has_driving || !d.way) continue;
            const RoadCrossSection& xs = *d.xs;
            const std::size_t n = xs.bands.size();
            const double len = d.length;
            const MarkingClassGroup& grp = t.group(d.cls ? d.cls->highway : std::string());
            const double block = static_cast<double>(grp.block_marking_m);
            const SurfaceWay* swy = surface_way(p.way_id);
            // the way's lanes are marked: encoding 10's marked_right (lane_markings and markings_default); a way with one counted
            // lane has no marked_right, the class default stands for it
            bool marked = false;
            std::size_t n_counted = 0;
            for (const auto& bd : xs.bands) if (bd.counted) { ++n_counted; marked = marked || bd.marked_right; }
            if (n_counted < 2) marked = d.cls ? d.cls->markings_default : false;
            std::vector<std::array<LaneFate, 2>> fate(n);
            for (std::size_t k = 0; k < n; ++k)
                if (xs.bands[k].counted) { fate[k][0] = lane_fate(d, k, 0); fate[k][1] = lane_fate(d, k, 1); }
            // event stations: the ends, block_marking_m from each end, open interval ends, gore stretch ends
            std::vector<double> ev = {0.0, len};
            if (block > 0.0) { ev.push_back(block); ev.push_back(len - block); }
            if (swy)
                for (const auto& o : swy->open) { ev.push_back(poly_to_ref(d, o.from_m)); ev.push_back(poly_to_ref(d, o.to_m)); }
            if (shared)
                for (auto it = std::lower_bound(shared->open.begin(), shared->open.end(), EdgeStretch{p.way_id, false, -1e300, -1e300});
                     it != shared->open.end() && it->way_id == p.way_id; ++it) { ev.push_back(it->lo_m); ev.push_back(it->hi_m); }
            for (const bool left : {true, false}) {
                const auto it = gore.find({p.way_id, left});
                if (it != gore.end()) for (const auto& [lo, hi] : it->second) { ev.push_back(lo); ev.push_back(hi); }
            }
            for (auto& e : ev) e = std::clamp(e, 0.0, len);
            std::sort(ev.begin(), ev.end());
            ev.erase(std::unique(ev.begin(), ev.end()), ev.end());
            const auto is_lane = [&](std::ptrdiff_t k) { return k >= 0 && k < static_cast<std::ptrdiff_t>(n) && xs.bands[static_cast<std::size_t>(k)].counted; };
            const auto dir = [&](std::size_t k) { return xs.bands[k].direction == LaneDirection::Backward ? LaneDirection::Backward : LaneDirection::Forward; };
            // the lane's side kind at station s facing the lane nb (-1: no lane); by_end: decided by an End link
            const auto lane_kind = [&](std::size_t k, std::ptrdiff_t nb, double s, bool& by_end) {
                by_end = false;
                for (std::size_t e = 0; e < 2; ++e) {
                    const double dist = e == 0 ? s : len - s;
                    if (dist > block) continue;
                    const LaneFate& f = fate[k][e];
                    if (f.begin_end) { by_end = f.end_link; return MarkingSideKind::LaneChangeEnd; }
                    // a lane to the other arm, unless its neighbour goes to the same way (a two-lane exit keeps its lane line)
                    if (f.other_arm != 0 && !(nb >= 0 && fate[static_cast<std::size_t>(nb)][e].other_arm == f.other_arm))
                        return MarkingSideKind::LaneChangeEnd;
                }
                return MarkingSideKind::LaneThrough;
            };
            const auto forbids = [&](std::size_t k, bool toward_right) {
                const LaneChange ch = xs.bands[k].change;
                if (ch == LaneChange::No) return true;
                // toward the refs right is the travel right of a forward lane, the travel left of a backward one
                const bool travel_right = toward_right == (dir(k) == LaneDirection::Forward);
                return ch == (travel_right ? LaneChange::NotRight : LaneChange::NotLeft);
            };
            const auto edge_kind = [&](bool left, double s) {
                return in_gore(p.way_id, left, s) ? MarkingSideKind::Gore : open_side(p.way_id, d, swy, left, s) ? MarkingSideKind::Open : MarkingSideKind::Outer;
            };
            for (std::size_t k = 0; k <= n; ++k) {
                if (!counted_boundary(xs, k)) continue;
                BoundaryMarkings bm;
                bm.way_id = p.way_id; bm.boundary = static_cast<std::uint16_t>(k);
                const std::ptrdiff_t a = static_cast<std::ptrdiff_t>(k) - 1, bq = static_cast<std::ptrdiff_t>(k);
                const bool la = is_lane(a), lb = is_lane(bq);
                bool forbid_end = false;
                for (std::size_t i = 0; i + 1 < ev.size(); ++i) {
                    const double s0 = ev[i], s1 = ev[i + 1];
                    const std::int64_t f_mm = std::llround(s0 * 1000.0), t_mm = std::llround(s1 * 1000.0);
                    if (t_mm <= f_mm) continue;
                    const double s = 0.5 * (s0 + s1);
                    MarkingSide L, R;
                    bool end_a = false, end_b = false;
                    if (la && lb && dir(static_cast<std::size_t>(a)) != dir(static_cast<std::size_t>(bq))) {
                        L.kind = R.kind = MarkingSideKind::LaneOpposite;
                    } else {
                        // a non-lane side lies beyond the carriageway's outermost lane: left of it when the lane is right of the boundary
                        L.kind = la ? lane_kind(static_cast<std::size_t>(a), lb ? bq : -1, s, end_a) : edge_kind(true, s);
                        R.kind = lb ? lane_kind(static_cast<std::size_t>(bq), la ? a : -1, s, end_b) : edge_kind(false, s);
                    }
                    if (la && lb) {
                        L.forbid = forbids(static_cast<std::size_t>(a), true);
                        R.forbid = forbids(static_cast<std::size_t>(bq), false);
                        // ROADS ruling 2 (R4): an ending lane whose tag forbids its only lane change (this boundary)
                        if ((end_a && L.forbid && !is_lane(a - 1)) || (end_b && R.forbid && !is_lane(bq + 1))) forbid_end = true;
                    }
                    int row = -1;
                    const MarkingKind kind = t.classify(L, R, marked, &row);
                    if (!bm.runs.empty() && bm.runs.back().kind == kind && bm.runs.back().to_mm == f_mm) { bm.runs.back().to_mm = t_mm; continue; }
                    MarkingRun run;
                    run.from_mm = f_mm; run.to_mm = t_mm; run.kind = kind; run.row = static_cast<std::int8_t>(row); run.left = L; run.right = R;
                    bm.runs.push_back(run);
                }
                if (forbid_end) {
                    ++out.forbid_end;
                    if (out.forbid_end_examples.size() < 10) out.forbid_end_examples.push_back({bm.way_id, bm.boundary});
                }
                out.boundaries.push_back(std::move(bm));
            }
        }
        return out;
    }
    // R5 serving (design 2.3 / 2.7, ROADS V2 option b): facing non-counted bands absent on an open side, ramping in with the class
    // edge_band_m (smooth step 3x^2 - 2x^3) outside it. Left: new[k] = new[k+1] + m (b[k] - b[k+1]) for k < first_band; right
    // mirrored beyond last_band + 1. The counted bands keep their solved boundaries.
    std::vector<OpenInterval> served_open(std::int64_t w, const std::vector<std::int64_t>& closed) const {
        std::vector<OpenInterval> out;
        const auto& d = way(w);
        const SurfaceWay* swy = surface_way(w);
        if (!d.xs || !swy || !d.has_driving) return out;
        for (const auto& o : swy->open) {
            if (!closed.empty() && !o.nodes.empty() &&
                std::all_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) { return std::binary_search(closed.begin(), closed.end(), n); }))
                continue;
            out.push_back({o.left, poly_to_ref(d, o.from_m), poly_to_ref(d, o.to_m), o.nodes});
        }
        return out;
    }
    double edge_band(std::int64_t w) const { const auto& d = way(w); return d.cls ? static_cast<double>(d.cls->taper.edge_band_m) : 0.0; }
    bool served(std::int64_t w, const WayProfile* p, const std::vector<std::int64_t>& closed, double s, std::span<double> out,
                double cut = std::numeric_limits<double>::quiet_NaN(), std::int64_t step_mm = 1) const {
        const auto& d = way(w);
        if (!d.xs || out.size() != d.xs->bands.size() + 1) return false;
        if (p ? !p->boundaries_at(s, out) : !d.xs->boundaries_at(s, out)) return false;
        const SurfaceWay* swy = surface_way(w);
        if (!swy || swy->open.empty() || !d.has_driving) return true;
        const double edge = d.cls ? static_cast<double>(d.cls->taper.edge_band_m) : 0.0;
        double ml = 1.0, mr = 1.0;
        for (const auto& o : swy->open) {
            if (!closed.empty() && !o.nodes.empty() &&
                std::all_of(o.nodes.begin(), o.nodes.end(), [&](std::int64_t n) { return std::binary_search(closed.begin(), closed.end(), n); }))
                continue;
            double a = poly_to_ref(d, o.from_m), bq = poly_to_ref(d, o.to_m);
            if (std::isfinite(cut)) {   // the record's ends (ROADS ruling 3)
                a = cut + static_cast<double>(lane_station_round_mm(a - cut, step_mm)) / 1000.0;
                bq = cut + static_cast<double>(lane_station_round_mm(bq - cut, step_mm)) / 1000.0;
            }
            const double dist = s < a ? a - s : (s > bq ? s - bq : 0.0);
            double m = 1.0;
            if (dist <= 0.0) m = 0.0;
            else if (edge > 0.0 && dist < edge) { const double x = dist / edge; m = x * x * (3.0 - 2.0 * x); }
            double& side = o.left ? ml : mr;
            side = std::min(side, m);
        }
        if (ml < 1.0) {
            double po = out[d.first_band];
            for (std::size_t k = d.first_band; k-- > 0;) { const double o = out[k]; out[k] = out[k + 1] + ml * (o - po); po = o; }
        }
        if (mr < 1.0) {
            double po = out[d.last_band + 1];
            for (std::size_t k = d.last_band + 2; k < out.size(); ++k) { const double o = out[k]; out[k] = out[k - 1] + mr * (o - po); po = o; }
        }
        return true;
    }

    InvariantReport check(const SurfaceComponent& c, ComponentProfile& cp) const {
        InvariantReport r;
        cp.landings.clear();
        if (cp.fallback == ProfileFallback::Plan || cp.fallback == ProfileFallback::Geometry) { r.reason = cp.fallback; return r; }
        Profiles pr;
        for (const auto& p : cp.ways) pr.emplace(p.way_id, p);
        Worst wr{r};
        const double otol = static_cast<double>(rules.overlap_tol_mm) / 1000.0;
        const double ctol = static_cast<double>(rules.continuity_tol_mm) / 1000.0;
        const double step = static_cast<double>(sr.nose_step_m);
        // junction nodes: every interval rule 3 saw there is a junction
        const std::vector<std::int64_t> closed = junction_nodes(cp);
        bool i1_rate_worst = false;
        // ROADS ruling R-1: meshed per fit stretch (the stretches encoding 10 fits: b.fit concatenates fit_stretch with the same limits,
        // a stretch starts at a segment with break_before), the profile read at the way station; no quad spans a stretch boundary
        const auto stretch_meshes = [&](const WayData& d) {
            std::vector<std::vector<RefSample>> out;
            if (!d.ref || d.ref->segments.empty()) return out;
            const auto& sg = d.ref->segments;
            std::vector<std::size_t> starts;
            for (std::size_t i = 0; i < sg.size(); ++i) if (i == 0 || sg[i].break_before) starts.push_back(i);
            for (std::size_t k = 0; k < starts.size(); ++k) {
                const std::size_t i0 = starts[k], i1 = k + 1 < starts.size() ? starts[k + 1] : sg.size();
                const double s0 = sg[i0].station_m, s1 = i1 < sg.size() ? sg[i1].station_m : d.length;
                const auto pose = [&](double st) {
                    std::size_t i = i0;
                    while (i + 1 < i1 && sg[i + 1].station_m <= st) ++i;
                    return sg[i].curve.at(std::clamp(st - sg[i].station_m, 0.0, sg[i].curve.length));
                };
                std::vector<RefSample> v;
                const auto push = [&](double st) {
                    if (!v.empty() && st - v.back().s < 1e-6) return;
                    const auto q = pose(st);
                    if (!q) return;
                    double sn, cs; det::sincos(q->heading, sn, cs);
                    v.push_back({q->x, q->y, cs, sn, st});
                };
                push(s0);
                for (double st = std::floor(s0) + 1.0; st < s1 - 1e-6; st += 1.0) push(st);
                push(s1);
                if (v.size() >= 2) out.push_back(std::move(v));
            }
            return out;
        };
        // I1 (a) widths, I3 band, I4 slope
        for (const auto& p : cp.ways) {
            const auto& d = way(p.way_id);
            for (std::size_t band = 0; band < p.width.size(); ++band) {
                if (p.width[band].empty()) continue;
                const double fw = static_cast<double>(p.free.bands[band].width_mm) / 1000.0;
                const double lo = std::min(static_cast<double>(rules.min_lane_mm) / 1000.0, fw), hi = std::max(static_cast<double>(rules.max_lane_mm) / 1000.0, fw);
                for (double s = 0.0; s <= d.length; s += 1.0) {
                    const double w = p.band_width_m(band, s);
                    wr.note(0, otol + w, p.way_id, s, 1);
                    if (!p.in_taper(band, s)) {
                        // ROADS item 13a: inside a rule-2 Relax part the band also includes the width the part was built toward
                        double lo_s = lo, hi_s = hi;
                        for (const auto& part : p.width[band])
                            if (part.rule == ProfileRule::Relax && !part.taper && part.partner_m >= 0.0 && !part.f.knots.empty() &&
                                s >= part.f.knots.front().s_m && s <= part.f.knots.back().s_m) {
                                lo_s = std::min(lo_s, part.partner_m);
                                hi_s = std::max(hi_s, part.partner_m);
                            }
                        wr.note(2, std::min(w - lo_s, hi_s - w), p.way_id, s);
                    }
                }
            }
            // I4 (i) outside the way's shared-overlap stretches; the shear inside them
            const auto inside = [&](double st) {
                for (const auto& ss : cp.stretches) if (ss.way_id == p.way_id && st >= ss.s_lo && st <= ss.s_hi) return true;
                return false;
            };
            double m4 = 0.0, m4s = 0.0;
            const auto probe = [&](double st) {
                const double v = std::abs(p.offset_slope(st));
                if (!inside(st) && v > m4) { m4 = v; m4s = st; }
            };
            // ROADS ruling S1 (2026-11-23, the R-1 principle): the shear is measured on the served geometry - the secant |dc|/|ds|
            // between consecutive served stations of the fit stretch (stretch_meshes, the I6 sampling: stretch start, every whole
            // metre, stretch end; the mesh is linear between them), each station pair clipped to the shared-overlap stretch. What is
            // not meshed cannot shear the surface, so a Hermite peak between two stations does not count.
            {
                const auto meshes = stretch_meshes(d);
                for (auto& ss : cp.stretches) {
                    if (ss.way_id != p.way_id) continue;
                    for (const auto& ms : meshes)
                        for (std::size_t i = 0; i + 1 < ms.size(); ++i) {
                            const double xa = std::max(ms[i].s, ss.s_lo), xb = std::min(ms[i + 1].s, ss.s_hi);
                            if (xb - xa < 1e-9) continue;
                            ss.max_shear = std::max(ss.max_shear, std::abs(p.offset_m(xb) - p.offset_m(xa)) / (xb - xa));
                        }
                }
            }
            for (const auto& part : p.offset) i4_part_stations(part, probe);
            i4_metre_stations(p.length_m, probe);
            for (auto& ss : cp.stretches)
                if (ss.way_id == p.way_id)
                    for (double st = std::ceil(ss.s_lo); st <= ss.s_hi; st += 1.0)
                        if (std::abs(p.offset_slope(st)) > 0.5) { ss.over_half_m += 1.0; if (std::abs(p.offset_slope(st)) > 1.0) ss.over_one_m += 1.0; }
            int tag4 = 2;
            double big = -1;
            for (const auto& part : p.offset) {
                if (part.f.knots.empty()) continue;
                const double v = std::abs(part.f.slope(m4s));
                if (v <= big) continue;
                big = v;
                const auto& kn = part.f.knots;
                tag4 = part.rule == ProfileRule::Secondary ? (kn.size() >= 2 && m4s >= std::min(kn[kn.size() - 2].s_m, kn.back().s_m) && m4s <= std::max(kn[kn.size() - 2].s_m, kn.back().s_m) ? 4 : 3) : 2;
            }
            // ROADS ruling K1: I4 (i) against the hard limit of the way's class group, not the design rate
            wr.note(3, i4_slope_margin(rules.shift_max_m_per_m(d.cls ? d.cls->highway : std::string()), m4), p.way_id, m4s, tag4);
        }
        for (const auto& ss : cp.stretches) {
            const double m = rules.max_shared_shift_per_m - ss.max_shear;
            if (!r.shear_measured || m < r.shear_margin) r.shear_margin = m;
            r.shear_measured = true;
        }
        // I1 (b) closed-side abreast overlap. ROADS ruling abreast I1 (2026-11-23): for a pair sharing a node the check starts at the
        // pair's located L_ov from that node (free geometry, shared_knot_min_step_m samples, linear in the bracketing pair); a pair
        // with no crossing within the way is abreast all the way and is checked from the node on. Pairs sharing no node: unchanged.
        // The free overlap of way a at station s with way b (nearest sample, |along| <= 1 as below, no angle test: L_ov is the rule-3
        // routine, pure geometry, so a ref line that leaves the node steeper than 45 deg still counts from the node); nullopt: b ends
        // there (no sample of b within one metre along) - never a crossing. walk_lov (J1, single way pair) ends its walk there: the
        // partner way's end; chain_lov (J1b) reads the partner chain's other ways and ends only where a chain ends.
        const auto free_ov = [&](const WayData& da, double s, const WayData& db, double* dist = nullptr) -> std::optional<double> {
            if (!da.ok || !db.ok || da.samples.empty()) return std::nullopt;
            const RefSample& a = sample_at(da, s);
            const auto ba = bounds(da, nullptr, s);
            const double al = ba[da.first_band], ar = ba[da.last_band + 1];
            double best = -1; std::size_t bk = 0;
            for (std::size_t k = 0; k < db.samples.size(); ++k) {
                const double qx = a.x - db.samples[k].x, qy = a.y - db.samples[k].y, dd = qx * qx + qy * qy;
                if (best < 0 || dd < best) { best = dd; bk = k; }
            }
            if (best < 0) return std::nullopt;
            const RefSample& q = db.samples[bk];
            const double along = (a.x - q.x) * q.cs + (a.y - q.y) * q.sn;
            if (std::abs(along) > 1.0) return std::nullopt;
            if (dist) *dist = best;
            const auto bb = bounds(db, nullptr, q.s);
            const double bl = bb[db.first_band], br = bb[db.last_band + 1];
            const double t1 = (a.x - al * a.sn - q.x) * -q.sn + (a.y + al * a.cs - q.y) * q.cs;
            const double t2 = (a.x - ar * a.sn - q.x) * -q.sn + (a.y + ar * a.cs - q.y) * q.cs;
            return std::min(std::max(t1, t2), bl) - std::max(std::min(t1, t2), br);
        };
        // The located crossing of one walk of way x from station sn (direction dir) against way y; 0: the walk ends without crossing.
        // y ending under the walk (free_ov nullopt) is no crossing: the pair is abreast up to y's end, so the walk's L_ov is that
        // station (the single-way analogue of J1b's "abreast to the chain end").
        const auto walk_lov = [&](const WayData& dx, double sn, double dir, const WayData& dy) {
            const double hs = rules.shared_knot_min_step_m;
            const double room = dir > 0 ? dx.length - sn : sn;
            double prev_d = 0, prev_ov = 0;
            for (double d = 0.0; d <= room + 1e-9; d += hs) {
                const auto ov = free_ov(dx, sn + dir * d, dy);
                if (!ov || *ov <= 0.0) return d > 0.0 ? (ov ? prev_d + (d - prev_d) * prev_ov / (prev_ov - *ov) : prev_d) : 0.0;
                prev_d = d; prev_ov = *ov;
            }
            return 0.0;
        };
        // [lo, hi) stations of way a left out of the abreast check against way b. ROADS ruling J1 (2026-11-23): L_ov is a property of
        // the pair at the node, one number - the largest crossing located on either way's walk from that node (every ref of each way
        // at the node, both directions); each way skips [0, min(L_ov, its own room)] in every direction from the node. Only when no
        // walk crosses is the pair abreast all the way and checked from the node on. (Rejected: a per-way L_ov - a short stub never
        // crosses within its own length and then fails against its partner's junction area.)
        const auto shared_skip = [&](const WayData& da, const WayData& db, std::vector<std::pair<double, double>>& out) {
            out.clear();
            if (!da.way || !db.way) return;
            for (std::uint32_t ra = 0; ra < da.way->node_ids.size(); ++ra) {
                const auto nid = da.way->node_ids[ra];
                if (std::find(db.way->node_ids.begin(), db.way->node_ids.end(), nid) == db.way->node_ids.end()) continue;
                double lov = 0.0;
                for (const auto* w : {&da, &db}) {
                    const auto* o = w == &da ? &db : &da;
                    for (std::uint32_t r2 = 0; r2 < w->way->node_ids.size(); ++r2) {
                        if (w->way->node_ids[r2] != nid) continue;
                        const double s2 = node_station(*w, r2);
                        for (const double dir : {1.0, -1.0}) {
                            lov = std::max(lov, walk_lov(*w, s2, dir, *o));
                        }
                    }
                }
                if (!(lov > 0.0)) continue;   // no crossing on either way: abreast all the way, checked from the node on
                const double sn = node_station(da, ra);
                for (const double dir : {1.0, -1.0}) {
                    const double room = dir > 0 ? da.length - sn : sn;
                    if (room <= 0.0) continue;
                    const double l = std::min(lov, room);
                    out.push_back(dir > 0 ? std::make_pair(sn, sn + l) : std::make_pair(sn - l, sn));
                }
            }
        };
        // ROADS ruling J1b (2026-11-23): at a node with a rule-3 interval the skip is a property of the pair of CHAINS (the plan's
        // walk_chain legs, secondary and primary), not of the two ways. L_ov = the largest crossing located on the walks of either
        // chain from the node against the other chain; a partner WAY ending inside the walk is no crossing (the walk reads the partner
        // chain's next way), only a chain ending ends the walk ("abreast to the chain end": the skip reaches that station). Every way
        // on either chain skips its part of [0, L_ov] measured along its chain, against every way of the other chain. Pairs on no
        // such chain pair keep the J1 rule above. A pair at a chain node takes the union of both skips: the chain walk runs one way
        // (the plan's legs), the J1 walk both ways from the node; the chain skip alone newly failed 6 region components on the
        // junction side the chain does not walk. (Rejected: the J1 per-way pair alone - a 3.34 m stub ends the pair while the
        // overlap carries on into the next way, which shares no node with the partner and was checked from its start.)
        const auto chain_lov = [&](const std::vector<ChainLeg>& X, const std::vector<ChainLeg>& Y) {
            if (X.empty() || Y.empty()) return 0.0;
            const double total = X.back().to_m, hs = rules.shared_knot_min_step_m;
            double prev_d = 0, prev_ov = 0;
            for (double d = 0.0;; d += hs) {
                if (d > total + 1e-9) return prev_d > 0.0 ? total : 0.0;   // X ends abreast
                const LegPos lp = leg_at(X, d);
                if (!lp.leg) return 0.0;
                const WayData& dx = way(lp.leg->way_id);
                std::optional<double> ov;
                double bd = -1;
                for (const auto& ly : Y) {
                    double dist = 0;
                    const auto o = free_ov(dx, lp.s, way(ly.way_id), &dist);
                    if (o && (bd < 0 || dist < bd)) { bd = dist; ov = o; }
                }
                if (!ov) return d > 0.0 ? prev_d : 0.0;   // Y ends here: abreast to its end
                if (*ov <= 0.0) return d > 0.0 ? prev_d + (d - prev_d) * prev_ov / (prev_ov - *ov) : 0.0;
                prev_d = d; prev_ov = *ov;
            }
        };
        std::map<std::pair<std::int64_t, std::int64_t>, std::vector<std::pair<double, double>>> chain_skip;
        struct ReachLeg { double s0, from_m, reach; bool leaves; };
        std::map<std::pair<std::int64_t, std::int64_t>, std::vector<ReachLeg>> chain_reach;   // ruling X2
        for (const SharedInterval* si : intervals_of(c)) {
            const auto& S = si->secondary_legs;
            const auto& P = si->primary_legs;
            const double lov = std::max(chain_lov(S, P), chain_lov(P, S));
            for (int side = 0; side < 2; ++side) {
                const auto& X = side == 0 ? S : P;
                const auto& Y = side == 0 ? P : S;
                for (const auto& lx : X) {
                    for (const auto& ly : Y) {
                        if (lx.way_id == ly.way_id) continue;
                        if (!(lov > lx.from_m)) continue;
                        const WayData& d = way(lx.way_id);
                        if (!d.ok) continue;
                        const double s0 = node_station(d, lx.ref);
                        // the plan's legs are whole metres: a leg L_ov passes in full covers its way up to the way's end
                        const double room = lx.leaves ? d.length - s0 : s0;
                        const double l = lov >= lx.to_m && &lx != &X.back() ? room : std::min(lov, lx.to_m) - lx.from_m;
                        const double s1 = std::clamp(lx.leaves ? s0 + l : s0 - l, 0.0, d.length);
                        chain_skip[{lx.way_id, ly.way_id}].push_back({std::min(s0, s1), std::max(s0, s1)});
                    }
                }
            }
            // ROADS ruling X2: the interval's reach = the chain distance from the node to the end of its last part (ramp-out
            // included) on the secondary chain; the same distance on both chains. A V2 shared pair has both stations inside it.
            double reach = 0;
            for (const auto& lx : S) {
                const WayData& d = way(lx.way_id);
                if (!d.ok) continue;
                const WayProfile* wp = nullptr;
                for (const auto& x : cp.ways) if (x.way_id == lx.way_id) { wp = &x; break; }
                if (!wp) continue;
                const double s0 = node_station(d, lx.ref);
                const auto take = [&](const std::vector<ProfilePart>& v) {
                    for (const auto& q : v) {
                        if (q.rule != ProfileRule::Secondary || q.node_id != si->node_id) continue;
                        for (const auto& k : q.f.knots) reach = std::max(reach, lx.from_m + (lx.leaves ? k.s_m - s0 : s0 - k.s_m));
                    }
                };
                take(wp->offset);
                for (const auto& w : wp->width) take(w);
            }
            for (int side = 0; side < 2; ++side) {
                const auto& X = side == 0 ? S : P;
                const auto& Y = side == 0 ? P : S;
                for (const auto& lx : X) {
                    if (!(reach > lx.from_m)) continue;
                    const WayData& d = way(lx.way_id);
                    if (!d.ok) continue;
                    const double s0 = node_station(d, lx.ref);
                    for (const auto& ly : Y)
                        if (lx.way_id != ly.way_id) chain_reach[{lx.way_id, ly.way_id}].push_back({s0, lx.from_m, reach, lx.leaves});
                }
            }
        }
        const auto in_reach = [&](std::int64_t x, std::int64_t y, double st) {
            const auto it = chain_reach.find({x, y});
            if (it == chain_reach.end()) return false;
            for (const auto& r : it->second) {
                if (r.leaves ? st < r.s0 - 1e-9 : st > r.s0 + 1e-9) continue;   // behind the node on this way
                if (i1_station_in_reach(r.from_m + std::abs(st - r.s0), r.reach)) return true;
            }
            return false;
        };
        std::vector<std::vector<std::pair<double, double>>> skips(cp.ways.size());
        std::vector<char> have_skip(cp.ways.size());
        std::vector<std::pair<std::int64_t, std::int64_t>> free_pairs;
        for (const auto& pa : cp.ways) {
            const auto& da = way(pa.way_id);
            std::fill(have_skip.begin(), have_skip.end(), 0);
            for (double s = 0.0; s <= da.length; s += step) {
                if (open_at(pa.way_id, s, step, closed)) continue;
                const RefSample& a = sample_at(da, s);
                const auto ba = bounds(da, &pa, s);
                const double al = ba[da.first_band], ar = ba[da.last_band + 1];
                const double alx = a.x - al * a.sn, aly = a.y + al * a.cs, arx = a.x - ar * a.sn, ary = a.y + ar * a.cs;
                for (const auto& pb : cp.ways) {
                    if (pb.way_id == pa.way_id) continue;
                    const auto& db = way(pb.way_id);
                    if (a.x < db.min_x - 30 || a.x > db.max_x + 30 || a.y < db.min_y - 30 || a.y > db.max_y + 30) continue;
                    const auto ib = static_cast<std::size_t>(&pb - cp.ways.data());
                    if (!have_skip[ib]) {
                        shared_skip(da, db, skips[ib]);   // the J1 node skip, then the J1b chain skip on top (union)
                        const auto it = chain_skip.find({pa.way_id, pb.way_id});
                        if (it != chain_skip.end()) skips[ib].insert(skips[ib].end(), it->second.begin(), it->second.end());
                        have_skip[ib] = 1;
                    }
                    bool skipped = false;
                    for (const auto& iv : skips[ib]) if (s > iv.first - 1e-9 && s < iv.second - 1e-9) skipped = true;
                    if (skipped) continue;
                    double best = -1; std::size_t bk = 0;
                    for (std::size_t k = 0; k < db.samples.size(); ++k) {
                        const double qx = a.x - db.samples[k].x, qy = a.y - db.samples[k].y, dd = qx * qx + qy * qy;
                        if (best < 0 || dd < best) { best = dd; bk = k; }
                    }
                    if (best < 0) continue;
                    const RefSample& q = db.samples[bk];
                    if (q.s < 1.0 || q.s > db.length - 1.0) continue;
                    const double along = (a.x - q.x) * q.cs + (a.y - q.y) * q.sn;
                    if (std::abs(along) > 1.0 || std::abs(a.cs * q.cs + a.sn * q.sn) < 0.70710678118654752) continue;
                    if (open_at(pb.way_id, q.s, step, closed)) continue;
                    const auto bb = bounds(db, &pb, q.s);
                    const double bl = bb[db.first_band], br = bb[db.last_band + 1];
                    const double t1 = (alx - q.x) * -q.sn + (aly - q.y) * q.cs, t2 = (arx - q.x) * -q.sn + (ary - q.y) * q.cs;
                    const double ov = std::min(std::max(t1, t2), bl) - std::max(std::min(t1, t2), br);
                    // the same sample pair on the free (served map) geometry
                    const auto fa = bounds(da, nullptr, s);
                    const auto fb = bounds(db, nullptr, q.s);
                    const double fal = fa[da.first_band], far = fa[da.last_band + 1], fbl = fb[db.first_band], fbr = fb[db.last_band + 1];
                    const double f1 = (a.x - fal * a.sn - q.x) * -q.sn + (a.y + fal * a.cs - q.y) * q.cs;
                    const double f2 = (a.x - far * a.sn - q.x) * -q.sn + (a.y + far * a.cs - q.y) * q.cs;
                    const double ov_free = std::min(std::max(f1, f2), fbl) - std::max(std::min(f1, f2), fbr);
                    const bool shared_pair = in_reach(pa.way_id, pb.way_id, s) && in_reach(pb.way_id, pa.way_id, q.s);
                    if (!shared_pair && ov_free > otol)
                        free_pairs.emplace_back(std::min(pa.way_id, pb.way_id), std::max(pa.way_id, pb.way_id));
                    const double i1m = i1_pair_margin(otol, ov_free, ov, shared_pair);
                    wr.note(0, i1m, pa.way_id, s, 2);
                    if (r.worst_tag[0] == 2 && r.worst_way[0] == pa.way_id && r.worst_s[0] == s && r.margin[0] == i1m) {
                        r.i1_partner_way = pb.way_id; r.i1_partner_s = q.s; r.i1_free_ov = ov_free; r.i1_shared_pair = shared_pair;
                    }
                }
            }
        }
        std::sort(free_pairs.begin(), free_pairs.end());
        r.free_overlap_pairs = static_cast<std::size_t>(std::unique(free_pairs.begin(), free_pairs.end()) - free_pairs.begin());
        // I2 at the component nodes. ROADS ruling Q-b: a lane of a secondary end with a shared interval (not a junction) carries its
        // node target in the primary frame, so its edges are projected by cos(theta(0)) before the comparison.
        const auto i2_k = [&](std::int64_t n, const LaneAt& la) {
            if (!la.end.end || la.end.end->role != CarriagewayRole::Secondary) return 1.0;
            for (const auto& nt : cp.notes)
                if (nt.node_id == n && nt.secondary_way == la.lane.way_id && !nt.junction && nt.cos_node_valid)
                    return std::max(nt.cos_node, sr.shared_min_cos);
            return 1.0;
        };
        const auto i2_edges = [&](std::int64_t n, const LaneAt& la, const Profiles* prof) {
            Edges e = edges_of(la, prof);
            const double k = i2_k(n, la);
            if (k != 1.0) e = {e.left * k, e.right * k};
            return e;
        };
        for (const auto n : c.nodes) {
            const NodeLaneGraph& g = graph(n);
            const NodeLinks nl = node_links(g);
            for (const auto& [a, cc] : nl.cont) {
                const Edges ea = i2_edges(n, a, &pr), ec = i2_edges(n, cc, &pr);
                const double dv = std::max(std::abs(ea.left - ec.left), std::abs(ea.right - ec.right));
                // ROADS ruling P4a (2026-11-23, the L2 principle): the fallback serves the free cross sections, so a joint is bounded by
                // max(ctol, its free step); the solve may not add to a free step
                const Edges fa = i2_edges(n, a, nullptr), fc = i2_edges(n, cc, nullptr);
                const double dv_free = std::max(std::abs(fa.left - fc.left), std::abs(fa.right - fc.right));
                wr.note(1, i2_joint_margin(ctol, dv_free, dv), a.lane.way_id, station_of(a), 1);
            }
            // a Begin / End at a pass-through end is the same band of the same way on its other arm: continuous by construction.
            // Width 0 at the node only where the taper exists (ROADS ruling Q1, begin_end_tapers; shared: a placed interval)
            for (const auto& la : nl.begin_end) {
                if (la.end.which < 0) continue;
                bool shared = false;
                for (const auto& nt : cp.notes) if (nt.node_id == n && nt.secondary_way == la.lane.way_id && !nt.junction) shared = true;
                if (begin_end_tapers(nl, la, shared)) wr.note(1, ctol - std::abs(edges_of(la, &pr).width()), la.lane.way_id, station_of(la), 2);
            }
            for (const auto& gr : nl.groups) {
                const Edges es = i2_edges(n, gr.single, &pr);
                std::vector<Edges> pe;
                std::vector<double> pw, pk;
                for (const auto& p : gr.pair) { pe.push_back(i2_edges(n, p, &pr)); pw.push_back(edges_of(p, &pr).width()); pk.push_back(i2_k(n, p)); }
                const Edges eo = outer(pe);
                wr.note(1, ctol - std::max(std::abs(es.left - eo.left), std::abs(es.right - eo.right)), gr.single.lane.way_id, station_of(gr.single), 3);
                // ROADS ruling Y0': the shares as share() produced them, before the Q-b frame scaling
                const std::int64_t single_mm = std::llround(edges_of(gr.single, &pr).width() * i2_k(n, gr.single) * 1000.0);
                if (!i2_split_sum_exact(single_mm, pw, pk)) r.split_sum_exact = false;
            }
        }
        // I5 and I1 (c) along every live interval; the landings (a junction interval is no shared interval)
        auto iv = intervals_of(c);
        iv.erase(std::remove_if(iv.begin(), iv.end(), [&](const SharedInterval* si) {
            for (const auto& nt : cp.notes) if (nt.junction && nt.node_id == si->node_id && nt.secondary_way == si->secondary.way_id) return true;
            return false;
        }), iv.end());
        for (const auto n : c.nodes)
            for (const auto& e : graph(n).ends) {
                if (e.role != CarriagewayRole::Secondary || !std::binary_search(c.ways.begin(), c.ways.end(), e.way_id)) continue;
                ProfileLanding ld;
                ld.node_id = n;
                ld.secondary_way = e.way_id;
                const SharedInterval* si = nullptr;
                for (const auto* x : iv) if (x->node_id == n && x->secondary.way_id == e.way_id && x->secondary.ref == e.ref) si = x;
                const SharedInterval* any = si;
                if (!any) for (const auto& x : plan.intervals) if (x.node_id == n && x.secondary.way_id == e.way_id && x.secondary.ref == e.ref) any = &x;
                // centre residual at the node
                const SecAlign sa = secondary_targets(graph(n), e, pr);
                for (std::size_t k = 0; k < sa.lanes.size(); ++k)
                    ld.centre_m = std::max(ld.centre_m, std::abs(edges_of(sa.lanes[k], &pr).centre() - sa.want[k].centre()));
                if (any && !any->no_partner) {
                    ld.primary_way = any->primary.way_id;
                    ld.fork = any->fork;
                    const auto& sd = way(e.way_id);
                    const auto& pd = way(any->primary.way_id);
                    if (sd.ok && pd.ok) {
                        const bool sec_left_travel = any->fork ? any->secondary_left : !any->secondary_left;
                        // travel direction of each end at the node: fork leaves (with travel), merge arrives
                        const auto travel_edge = [&](const WayData& d, const WayProfile* p, const LaneGraphEnd& end, bool travel_left) {
                            const double s = node_station(d, end.ref);
                            const bool fwd = end.leaves_node == any->fork;   // the way's refs run with travel
                            const bool ref_left = travel_left == fwd;
                            const double t = driving_edge(d, p, s, ref_left);
                            return fwd ? t : -t;
                        };
                        const double ts = travel_edge(sd, find_profile(pr, e.way_id), e, !sec_left_travel);
                        const double tp = travel_edge(pd, find_profile(pr, any->primary.way_id), any->primary, sec_left_travel);
                        ld.node_valid = true;
                        ld.gap_node_m = sec_left_travel ? ts - tp : tp - ts;
                    }
                }
                if (si) {
                    // I4 (ii) (ROADS, binding): the rate along the primary's station of (secondary facing edge - primary outer driving-lane
                    // edge), i.e. of the solved gap, only between samples whose free gap is < 0 at both; beyond the overlap only I4 (i)
                    for (const auto& nt : cp.notes) {
                        if (nt.node_id != n || nt.secondary_way != e.way_id || nt.d_lo < 0) continue;
                        const auto pc = chain_samples(si->primary_legs);
                        // ROADS ruling L2 (2026-11-23): the bound of a pair is max(max_shift_per_m, the free gap's own rate over the same
                        // pair) - where the free gap closes faster than the limit the fallback serves that same free geometry, so the
                        // solve may not make the rate worse than free, and may not exceed the limit where free is under it
                        bool have = false;
                        double pt = 0, pf = 0, pa = 0, worst = 0;
                        for (double dd = nt.d_lo; dd <= nt.d_hi + 1e-9; dd += 1.0) {
                            const GapAt ga = gap_at(*si, pc, dd, pr);
                            if (!ga.valid || ga.g_free >= 0.0) { have = false; continue; }
                            if (have && std::abs(ga.a_sol - pa) >= 0.5) {
                                const double da = std::abs(ga.a_sol - pa);
                                const double rate = std::abs(ga.g_solved - pt) / da;
                                if (rate > worst) worst = rate;
                                wr.note(3, i4_pair_margin(rules.max_shift_per_m, pf, pt, ga.g_free, ga.g_solved, da), e.way_id, dd, 1);
                            }
                            if (!have || std::abs(ga.a_sol - pa) >= 0.5) { pt = ga.g_solved; pf = ga.g_free; pa = ga.a_sol; }
                            have = true;
                        }
                        for (auto& ss : cp.stretches)
                            if (ss.node_id == n && ss.secondary_way == e.way_id) ss.max_edge_rate = std::max(ss.max_edge_rate, worst);
                    }
                    ld.live = true;
                    for (const auto& nt : cp.notes) if (nt.node_id == n && nt.secondary_way == e.way_id && nt.clamped) ld.rate_clamped = true;
                    // ROADS ruling Z4: the nose rule 3 used
                    double vopen = si->secondary_open_m;
                    for (const auto& nz : cp.notes)
                        if (nz.node_id == n && nz.secondary_way == e.way_id && nz.nose_status == 1) vopen = nz.nose_m;
                    ld.open_m = vopen;
                    const auto pc = chain_samples(si->primary_legs);
                    bool first = true;
                    // ruling I5 (ii) and d_last' (2026-11-23): the nose_step_m samples before the located open end and, for a reached
                    // nose, the located station itself (dd <= open)
                    std::vector<double> at;
                    for (double dd = 0.0; dd < vopen - 1e-9; dd += step) at.push_back(dd);
                    if (si->reached && vopen > 0) at.push_back(vopen);
                    for (const double dd : at) {
                        const GapAt ga = gap_at(*si, pc, dd, pr);
                        // ROADS ruling d_last' (2026-11-23): I5 includes the nose station (dd <= open)
                        if (si->reached && dd == vopen && ga.valid) {
                            ld.nose_valid = true; ld.nose_residual_m = ga.g_solved - sr.nose_gap_m; ld.nose_free_m = ga.g_free; ld.nose_dshift_m = ga.d_shift;
                        }
                        if (!ga.valid) { ++ld.invalid; wr.note(4, -static_cast<double>(sr.nose_gap_m) - 1.0, e.way_id, dd); continue; }
                        if (first || ga.g_solved < ld.min_gap_m) ld.min_gap_m = ga.g_solved;
                        if (first || ga.g_solved > ld.max_gap_m) { ld.max_gap_m = ga.g_solved; ld.max_gap_at_m = dd; ld.max_gap_free_m = ga.g_free; ld.max_gap_dshift_m = ga.d_shift; }
                        if (si->reached && dd == vopen) { ld.nose_valid = true; ld.nose_residual_m = ga.g_solved - sr.nose_gap_m; }
                        first = false;
                        ld.gap_valid = true;
                        const double m1 = otol + ga.g_solved;
                        if (!r.measured[0] || m1 < r.margin[0]) i1_rate_worst = m1 < 0 && ld.rate_clamped;
                        wr.note(0, m1, e.way_id, dd, dd == 0.0 ? 3 : 4);
                        // ROADS ruling M2 (2026-11-23): the upper bound widens by nose_gap_excess_max_m at the nose and one step before it
                        wr.note(4, i5_station_margin(sr, otol, ga.g_solved, dd, vopen, si->reached), e.way_id, dd);
                    }
                    // ROADS ruling Y3b (2026-11-24): I1 also on the 1 m stations between the nose_step_m samples, tag 4, up to the
                    // located open end (I1 has no holes between two samples)
                    for (double dd = 1.0; dd < vopen - 1e-9; dd += 1.0) {
                        const double q = dd / step;
                        if (std::abs(q - std::round(q)) < 1e-9) continue;
                        const GapAt ga = gap_at(*si, pc, dd, pr);
                        if (!ga.valid) continue;
                        wr.note(0, otol + ga.g_solved, e.way_id, dd, 4);
                    }
                    // I1 (c) over the last metre before L_ov too (ROADS 2026-11-23: no holes in an invariant; the ramp-out from d_last'
                    // joins the data there), 0.1 m samples, tag 5; the census keeps its worst one per landing
                    for (const auto& nt : cp.notes) {
                        if (nt.node_id != n || nt.secondary_way != e.way_id || nt.junction || nt.open_m <= 0.0) continue;
                        for (int q = 0; q <= 10; ++q) {
                            const double dd = std::max(0.0, nt.open_m - 1.0 + 0.1 * q);
                            const GapAt ga = gap_at(*si, pc, dd, pr);
                            if (!ga.valid) continue;
                            const double m1 = otol + ga.g_solved;
                            wr.note(0, m1, e.way_id, dd, 5);
                            if (!ld.lov_valid || m1 < ld.lov_i1_margin_m) { ld.lov_i1_margin_m = m1; ld.lov_at_m = dd; }
                            ld.lov_valid = true;
                        }
                        if (trace) {
                            ld.trace_d_last_m = nt.d_last_loc; ld.trace_d_lo_m = nt.d_lo;
                            const double t0 = std::max(0.0, std::min(nt.d_lo >= 0 ? nt.d_lo : 1e300, std::floor(std::max(nt.d_last_loc, 0.0)) - 3.0));
                            for (double dd = t0; dd <= nt.open_m + 1.0 + 1e-9; dd += 0.25) {
                                ProfileLanding::TraceSample ts;
                                ts.dd = dd;
                                const GapAt ga = gap_at(*si, pc, dd, pr);
                                ts.valid = ga.valid; ts.g_free = ga.g_free; ts.g_cur = ga.g_cur; ts.g_solved = ga.g_solved;
                                ts.d_shift = ga.d_shift; ts.a_sol = ga.a_sol; ts.cos_theta = ga.cos_theta;
                                const LegPos lp = leg_at(si->secondary_legs, dd);
                                if (lp.leg) {
                                    ts.s = lp.s;
                                    ts.way_id = lp.leg->way_id;
                                    if (const WayProfile* sp = find_profile(pr, lp.leg->way_id))
                                        for (const auto& part : sp->offset)
                                            if (part.rule == ProfileRule::Secondary && part.node_id == n && ts.parts < 2 && !part.f.knots.empty()) {
                                                ts.v[ts.parts] = part.f.at(lp.s); ts.dv[ts.parts] = part.f.slope(lp.s); ++ts.parts;
                                            }
                                }
                                ld.trace.push_back(ts);
                            }
                        }
                    }
                    // ROADS items 2 / 3 (report only) and the gore polygon of the views, on the served geometry
                    {
                        const auto& sdw = way(si->secondary.way_id);
                        const auto& pdw = way(si->primary.way_id);
                        double band = 0.0;
                        if (sdw.cls) band = std::max(band, static_cast<double>(sdw.cls->taper.edge_band_m));
                        if (pdw.cls) band = std::max(band, static_cast<double>(pdw.cls->taper.edge_band_m));
                        const double total = si->secondary_legs.empty() ? 0.0 : si->secondary_legs.back().to_m;
                        const double open = vopen;
                        if (open > 0.0)
                            for (double dd = open; dd <= std::min(total, open + band) + 1e-9; dd += 0.5) {
                                const GapAt ga = gap_at(*si, pc, dd, pr, &closed);
                                if (!ga.valid || !ga.outer) continue;
                                if (ga.g_outer < -otol) ++ld.outer_overs;
                                if (!ld.outer_valid || ga.g_outer < ld.outer_min_m) { ld.outer_min_m = ga.g_outer; ld.outer_at_m = dd; }
                                ld.outer_valid = true;
                            }
                        double pdd = -1.0, pv = 0.0;
                        for (double dd = 0.0; dd <= total + 1e-9; dd += 0.5) {
                            const GapAt ga = gap_at(*si, pc, dd, pr, &closed);
                            if (!ga.valid || !ga.outer) { pdd = -1.0; continue; }
                            const double v = ga.g_solved - (ga.w_s + ga.w_p);
                            if (v >= 0.0) {
                                ld.full_wsum_m = ga.w_s + ga.w_p;
                                ld.full_m = pdd >= 0.0 && pv < 0.0 ? pdd + (dd - pdd) * -pv / (v - pv) : dd;
                                break;
                            }
                            pdd = dd; pv = v;
                        }
                        if (open > 0.0) {
                            std::vector<std::pair<double, double>> back;
                            for (double dd = 0.0;; dd += kGoreSampleStepM) {
                                const double x = std::min(dd, open);
                                const GapAt ga = gap_at(*si, pc, x, pr);
                                if (ga.valid) {
                                    ld.gore.push_back({ga.sx, ga.sy}); back.push_back({ga.px, ga.py});
                                    // R4: where the two facing edges of this sample lie (marking table gore sides)
                                    const LegPos sl = leg_at(si->secondary_legs, x);
                                    if (sl.leg) {
                                        ProfileLanding::GoreSample gs;
                                        gs.dd = x; gs.g_solved = ga.g_solved;
                                        gs.secondary_way = sl.leg->way_id; gs.secondary_s = sl.s;
                                        gs.secondary_left = (!si->secondary_left) == sl.leg->leaves;
                                        const LegPos pl = leg_at(si->primary_legs, std::max(0.0, ga.a_sol));
                                        if (pl.leg) {
                                            gs.primary_valid = true; gs.primary_way = pl.leg->way_id; gs.primary_s = pl.s;
                                            gs.primary_left = si->secondary_left == pl.leg->leaves;
                                        }
                                        ld.gore_samples.push_back(gs);
                                    }
                                }
                                if (x >= open) break;
                            }
                            ld.gore.insert(ld.gore.end(), back.rbegin(), back.rend());
                        }
                    }
                }
                if (ld.outer_overs > 0)
                    for (const auto& nt : cp.notes)
                        if (nt.node_id == n && nt.secondary_way == e.way_id && !nt.junction) { ++cp.outer_overlap_landings; break; }
                cp.landings.push_back(ld);
            }
        // rate: the worst I1 lies on an open side of a rate-clamped construction
        r.i1_rate = i1_rate_worst;
        if (!r.split_sum_exact && (!r.measured[1] || r.margin[1] > -0.001)) { r.measured[1] = true; r.margin[1] = -0.001; r.worst_tag[1] = 4; }
        // I6 (ROADS V3): the mesh as served (R5: facing non-counted bands absent on open sides, design 2.3) - boundaries on the way's
        // fitted reference samples (the census views draw the same)
        for (const auto& p : cp.ways) {
            const auto& d = way(p.way_id);
            const auto meshes = stretch_meshes(d);
            const std::size_t nb = p.free.bands.size() + 1;
            std::vector<double> ba(nb), bb(nb);
            const auto pt = [](const RefSample& q, double off) { return std::pair<double, double>{q.x - off * q.sn, q.y + off * q.cs}; };
            const auto area = [](std::pair<double, double> a, std::pair<double, double> b, std::pair<double, double> c) {
                return 0.5 * ((b.first - a.first) * (c.second - a.second) - (c.first - a.first) * (b.second - a.second));
            };
            for (const auto& ms : meshes)
            for (std::size_t i = 0; i + 1 < ms.size(); ++i) {
                const RefSample& qa = ms[i];
                const RefSample& qb = ms[i + 1];
                if (!served(p.way_id, &p, closed, qa.s, std::span<double>(ba)) || !served(p.way_id, &p, closed, qb.s, std::span<double>(bb))) continue;
                const auto ma0 = pt(qa, ba.front()), ma1 = pt(qa, ba.back()), mb0 = pt(qb, bb.front()), mb1 = pt(qb, bb.back());
                const double dx = (mb0.first + mb1.first - ma0.first - ma1.first) / 2.0, dy = (mb0.second + mb1.second - ma0.second - ma1.second) / 2.0;
                const double len = std::sqrt(dx * dx + dy * dy);
                if (len <= 0) continue;
                const double nx = -dy / len, ny = dx / len, ds = qb.s - qa.s > 0 ? qb.s - qa.s : 1.0;
                for (std::size_t k = 0; k + 1 < nb; ++k) {
                    const auto a0 = pt(qa, ba[k]), a1 = pt(qa, ba[k + 1]), b0 = pt(qb, bb[k]), b1 = pt(qb, bb[k + 1]);
                    const double w = (a0.first - a1.first) * nx + (a0.second - a1.second) * ny;
                    r.i6_measured = true;
                    double m = otol + w; int tag = 1;
                    if (w < -otol) ++r.i6_negative;
                    if (w > otol) {
                        const double t = std::min(area(a0, a1, b1), area(a0, b1, b0)) / ds;
                        if (t < -otol) ++r.i6_folds;
                        if (otol + t < m) { m = otol + t; tag = 2; }
                    }
                    if (r.i6_worst_tag == 0 || m < r.i6_margin) { r.i6_margin = m; r.i6_worst_way = p.way_id; r.i6_worst_s = qa.s; r.i6_worst_tag = tag; }
                }
            }
        }
        if (r.shear_measured && r.shear_margin < 0) { r.reason = ProfileFallback::Shear; return r; }
        for (int k = 0; k < 5; ++k) {
            if (!r.measured[k] || r.margin[k] >= 0) continue;
            r.reason = k == 0 ? (r.i1_rate ? ProfileFallback::Rate : ProfileFallback::I1) : static_cast<ProfileFallback>(static_cast<int>(ProfileFallback::I1) + k);
            break;
        }
        // ROADS ruling R-1: I6 is a meshing matter, counted (i6_margin) but not a fallback reason until the stretch meshing is ruled in
        return r;
    }
};

LaneProfileSolver::LaneProfileSolver(const RoadReferenceBuilder& builder, const RoadRules& road_rules, const LaneGraphRules& lg_rules,
                                     const SurfacePlanRules& surface_rules, const LaneProfileRules& rules, const SurfacePlan& plan)
    : impl_(std::make_unique<Impl>(builder, road_rules, lg_rules, surface_rules, rules, plan)) {}
LaneProfileSolver::~LaneProfileSolver() = default;
ComponentProfile LaneProfileSolver::construct(std::size_t index) const { return impl_->construct(impl_->plan.components[index]); }
std::vector<OpenInterval> LaneProfileSolver::served_open(std::int64_t way_id, const std::vector<std::int64_t>& closed) const {
    return impl_->served_open(way_id, closed);
}
double LaneProfileSolver::edge_band_m(std::int64_t way_id) const { return impl_->edge_band(way_id); }
bool LaneProfileSolver::served_boundaries(std::int64_t way_id, const WayProfile* p, const std::vector<std::int64_t>& closed, double s,
                                          std::span<double> out, double entry_cut_m, std::int64_t station_step_mm) const {
    return impl_->served(way_id, p, closed, s, out, entry_cut_m, station_step_mm);
}
std::vector<std::int64_t> LaneProfileSolver::junction_nodes(const ComponentProfile& profile) const { return impl_->junction_nodes(profile); }
ComponentMarkings LaneProfileSolver::markings(const SurfaceComponent& component, const ComponentProfile& profile, const MarkingTable& table,
                                                const WayEdgeStretches* shared) const {
    return impl_->markings(component, profile, table, shared);
}
void LaneProfileSolver::set_trace(bool on) { impl_->trace = on; }
InvariantReport LaneProfileSolver::check(std::size_t index, ComponentProfile& profile) const {
    return impl_->check(impl_->plan.components[index], profile);
}
ComponentProfile LaneProfileSolver::solve(std::size_t index) const { return solve(impl_->plan.components[index]); }
ComponentProfile LaneProfileSolver::solve(const SurfaceComponent& c) const {
    ComponentProfile cp = impl_->construct(c);
    cp.report = impl_->check(c, cp);
    if (cp.fallback == ProfileFallback::None) cp.fallback = cp.report.reason;
    return cp;
}
bool profile_part_support(const ProfilePart& part, double len, double& lo, double& hi) {
    const auto& k = part.f.knots;
    bool any = false;
    for (const auto& x : k) if (x.v_m != 0.0) any = true;
    if (!any) return false;
    lo = k.front().v_m != 0.0 ? 0.0 : std::clamp(k.front().s_m, 0.0, len);
    hi = k.back().v_m != 0.0 ? len : std::clamp(k.back().s_m, 0.0, len);
    return hi > lo;
}

namespace {
struct Live { std::size_t comp; double lo, hi; };
// way id -> the live supports of every component without a fallback, ascending (comp, lo)
std::map<std::int64_t, std::vector<Live>> live_supports(const std::vector<ComponentProfile>& profiles) {
    std::map<std::int64_t, std::vector<Live>> m;
    for (std::size_t i = 0; i < profiles.size(); ++i) {
        if (profiles[i].fallback != ProfileFallback::None) continue;
        for (const auto& w : profiles[i].ways) {
            double lo = 0, hi = 0;
            for (const auto& part : w.offset) if (profile_part_support(part, w.length_m, lo, hi)) m[w.way_id].push_back({i, lo, hi});
            for (const auto& band : w.width)
                for (const auto& part : band) if (profile_part_support(part, w.length_m, lo, hi)) m[w.way_id].push_back({i, lo, hi});
        }
    }
    return m;
}
std::size_t uf_find(std::vector<std::size_t>& p, std::size_t x) {
    while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; }
    return x;
}
} // namespace

MergedProfiles solve_components(const LaneProfileSolver& solver, const SurfacePlan& plan, const SurfacePlanRules& sr, const LaneProfileRules& rules) {
    std::vector<ComponentProfile> profiles;
    profiles.reserve(plan.components.size());
    for (std::size_t i = 0; i < plan.components.size(); ++i) {
        if (cancel_requested()) return MergedProfiles{};   // item K: the caller (solve_lane_surfaces) discards a cancelled solve
        profiles.push_back(solver.solve(i));
    }
    return merge_components(plan.components, std::move(profiles), [&](const SurfaceComponent& m) { return solver.solve(m); }, sr, rules);
}

MergedProfiles merge_components(std::vector<SurfaceComponent> components, std::vector<ComponentProfile> profiles,
                                const std::function<ComponentProfile(const SurfaceComponent&)>& resolve, const SurfacePlanRules& sr,
                                const LaneProfileRules& rules) {
    MergedProfiles out;
    out.components = std::move(components);
    out.profiles = std::move(profiles);
    out.merge_round.assign(out.components.size(), 0);
    for (std::int32_t round = 1;; ++round) {
        // conflicts: two components live over overlapping stations of one way
        std::vector<std::size_t> par(out.components.size());
        for (std::size_t i = 0; i < par.size(); ++i) par[i] = i;
        bool any = false;
        for (const auto& [way, v] : live_supports(out.profiles))
            for (std::size_t a = 0; a < v.size(); ++a)
                for (std::size_t b = a + 1; b < v.size(); ++b)
                    if (v[a].comp != v[b].comp && v[a].lo < v[b].hi && v[b].lo < v[a].hi) {
                        any = true;
                        const std::size_t ra = uf_find(par, v[a].comp), rb = uf_find(par, v[b].comp);
                        if (ra != rb) par[std::max(ra, rb)] = std::min(ra, rb);
                    }
        if (!any) break;
        ++out.rounds;
        std::map<std::size_t, std::vector<std::size_t>> groups;
        for (std::size_t i = 0; i < par.size(); ++i) groups[uf_find(par, i)].push_back(i);
        if (round > rules.max_merge_rounds) {   // still conflicting after the cap: every conflicting component takes the plan fallback
            for (const auto& [root, mem] : groups) {
                if (mem.size() < 2) continue;
                for (const auto i : mem) { out.profiles[i].fallback = ProfileFallback::Plan; out.profiles[i].plan_source = PlanFallbackSource::MergeCap; ++out.unresolved; }
            }
            --out.rounds;
            break;
        }
        std::vector<SurfaceComponent> nc;
        std::vector<ComponentProfile> np;
        std::vector<std::int32_t> nr;
        std::size_t merged = 0;
        for (const auto& [root, mem] : groups) {
            if (mem.size() < 2) {
                nc.push_back(std::move(out.components[mem[0]])); np.push_back(std::move(out.profiles[mem[0]])); nr.push_back(out.merge_round[mem[0]]);
                continue;
            }
            merged += mem.size();
            SurfaceComponent m;
            m.id = out.components[mem[0]].id;
            m.min_x = out.components[mem[0]].min_x; m.min_y = out.components[mem[0]].min_y;
            m.max_x = out.components[mem[0]].max_x; m.max_y = out.components[mem[0]].max_y;
            for (const auto i : mem) {
                const auto& c = out.components[i];
                m.id = std::min(m.id, c.id);
                m.ways.insert(m.ways.end(), c.ways.begin(), c.ways.end());
                m.nodes.insert(m.nodes.end(), c.nodes.begin(), c.nodes.end());
                m.min_x = std::min(m.min_x, c.min_x); m.min_y = std::min(m.min_y, c.min_y);
                m.max_x = std::max(m.max_x, c.max_x); m.max_y = std::max(m.max_y, c.max_y);
                m.truncated = m.truncated || c.truncated;
            }
            for (auto* v : {&m.ways, &m.nodes}) { std::sort(v->begin(), v->end()); v->erase(std::unique(v->begin(), v->end()), v->end()); }
            const double dx = m.max_x - m.min_x, dy = m.max_y - m.min_y;
            m.extent_m = std::sqrt(dx * dx + dy * dy);
            if (m.truncated) m.fallback = SurfaceFallback::Truncated;
            else if (static_cast<std::int64_t>(m.ways.size()) > sr.component_max_ways) m.fallback = SurfaceFallback::OverWays;
            else if (m.extent_m > static_cast<double>(sr.component_max_extent_m)) m.fallback = SurfaceFallback::OverExtent;
            if (cancel_requested()) return out;   // item K: partial, discarded by the caller
            np.push_back(resolve(m));
            nc.push_back(std::move(m));
            nr.push_back(round);
        }
        out.merged_per_round.push_back(merged);
        // ascending id
        std::vector<std::size_t> ord(nc.size());
        for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = i;
        std::sort(ord.begin(), ord.end(), [&](std::size_t a, std::size_t b) { return nc[a].id < nc[b].id; });
        out.components.clear(); out.profiles.clear(); out.merge_round.clear();
        for (const auto i : ord) { out.components.push_back(std::move(nc[i])); out.profiles.push_back(std::move(np[i])); out.merge_round.push_back(nr[i]); }
    }
    for (const auto& [way, v] : live_supports(out.profiles)) {
        bool hit = false;
        for (std::size_t a = 0; a < v.size() && !hit; ++a)
            for (std::size_t b = a + 1; b < v.size() && !hit; ++b)
                if (v[a].comp != v[b].comp && v[a].lo < v[b].hi && v[b].lo < v[a].hi) hit = true;
        if (hit) ++out.parts_overlap_across_components;
    }
    return out;
}
} // namespace g2m
