// Street fidelity P3 phase R5: roads.geom section 9 (road_lane_surface.h).
#include "g2m/layer/road_lane_surface.h"
#include "g2m/layer/road_lane_graph.h"
#include "strict_json.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <nlohmann/json.hpp>
#include <string>

namespace g2m {
namespace {
using json = nlohmann::json;
using strict::Reader;
Error bad(std::string message) { return make_error(ErrorCode::Malformed, "roads.geom section 9: " + message); }
bool on_grid(std::int64_t v, std::int64_t step) { return v % step == 0; }

// One {value, source} entry (same rules as the lane_graph / profile blocks).
template <class T>
bool limit_entry(Reader& rd, const json& block, const char* blk, const char* key, std::int64_t lo, std::int64_t hi, T& out) {
    const std::string path = std::string(blk) + "." + key;
    const auto* e = rd.field(block, blk, key); if (!e) return false;
    std::int32_t v = 0;
    if (!rd.keys(*e, path, {"value", "source"}) || !rd.integer(*e, path, "value", lo, hi, v)) return false;
    std::string src;
    if (!rd.text(*e, path, "source", src)) return false;
    if (src.rfind("[assumed]", 0) != 0 && src.rfind("[measured]", 0) != 0) return rd.fail(path + ".source must begin with [assumed] or [measured]");
    if (src.size() < 12) return rd.fail(path + ".source must give a reason");
    out = static_cast<T>(v);
    return true;
}

Result<void> check_part(const LanePartRecord& p, std::int64_t length_mm, const LaneSurfaceLimits& L) {
    if (p.kind != KnotKind::Step && p.kind != KnotKind::Hermite) return bad("part kind");
    if (p.rule != ProfileRule::Relax && p.rule != ProfileRule::Secondary) return bad("part rule");
    if (p.knots.empty() || p.knots.size() > static_cast<std::size_t>(L.max_knots)) return bad("knot count");
    for (std::size_t i = 0; i < p.knots.size(); ++i) {
        const auto& k = p.knots[i];
        // R5 frame (a): an entry is a cut of its way's profile, so a part keeps the knot that brackets each cut: only the first knot
        // may lie before the entry and only the last beyond it, each by at most max_length_mm
        if (k.s_mm < -L.max_length_mm || k.s_mm > length_mm + L.max_length_mm) return bad("knot station");
        if ((k.s_mm < 0 && i > 0) || (k.s_mm > length_mm && i + 1 < p.knots.size())) return bad("knot station");
        if (i > 0 && k.s_mm <= p.knots[i - 1].s_mm) return bad("knot order");
        if (k.v_mm < -L.max_value_mm || k.v_mm > L.max_value_mm) return bad("knot value");
        if (!on_grid(k.s_mm, L.station_step_mm) || !on_grid(k.v_mm, L.value_step_mm) || !on_grid(k.d_nm_per_m, L.slope_step_nm_per_m))
            return bad("knot off the quantisation grid");
        if (p.kind == KnotKind::Step && k.d_nm_per_m != 0) return bad("slope on a step part");
    }
    return {};
}
Result<void> check_parts(const std::vector<LanePartRecord>& parts, std::int64_t length_mm, const LaneSurfaceLimits& L) {
    if (parts.size() > static_cast<std::size_t>(L.max_parts)) return bad("part count");
    for (const auto& p : parts) { const auto r = check_part(p, length_mm, L); if (!r) return r; }
    return {};
}

void write_parts(ByteWriter& w, const std::vector<LanePartRecord>& parts) {
    w.varint(parts.size());
    for (const auto& p : parts) {
        // flags: bit 0 kind (hermite), bit 1 rule (secondary), bit 2 taper
        w.u8(static_cast<std::uint8_t>((p.kind == KnotKind::Hermite ? 1 : 0) | (p.rule == ProfileRule::Secondary ? 2 : 0) | (p.taper ? 4 : 0)));
        w.svarint(p.node_id);
        w.varint(p.knots.size());
        std::int64_t last = 0;
        for (const auto& k : p.knots) {
            // the first station signed (it may bracket the entry's start), then ascending deltas
            if (&k == &p.knots.front()) w.svarint(k.s_mm); else w.varint(static_cast<std::uint64_t>(k.s_mm - last));
            last = k.s_mm;
            w.svarint(k.v_mm);
            if (p.kind == KnotKind::Hermite) w.svarint(k.d_nm_per_m);
        }
    }
}
bool read_parts(ByteReader& r, std::vector<LanePartRecord>& parts, const LaneSurfaceLimits& L) {
    const auto n = r.varint(); if (!r.ok() || n > static_cast<std::uint64_t>(L.max_parts)) return false;
    for (std::uint64_t i = 0; i < n; ++i) {
        LanePartRecord p; const auto flags = r.u8(); if (!r.ok() || flags > 7) return false;
        p.kind = (flags & 1) ? KnotKind::Hermite : KnotKind::Step;
        p.rule = (flags & 2) ? ProfileRule::Secondary : ProfileRule::Relax;
        p.taper = (flags & 4) != 0;
        p.node_id = r.svarint();
        const auto knots = r.varint(); if (!r.ok() || knots == 0 || knots > static_cast<std::uint64_t>(L.max_knots) || knots > r.remaining() / 2) return false;
        std::int64_t last = 0;
        for (std::uint64_t j = 0; j < knots; ++j) {
            LaneKnotMm k;
            if (j == 0) {
                k.s_mm = r.svarint(); if (!r.ok() || k.s_mm < -L.max_length_mm || k.s_mm > 2 * L.max_length_mm) return false;
            } else {
                const auto ds = r.varint(); if (!r.ok() || ds > static_cast<std::uint64_t>(2 * L.max_length_mm)) return false;
                k.s_mm = last + static_cast<std::int64_t>(ds);
            }
            last = k.s_mm;
            k.v_mm = r.svarint();
            if (p.kind == KnotKind::Hermite) k.d_nm_per_m = r.svarint();
            p.knots.push_back(k);
        }
        if (!r.ok()) return false;
        parts.push_back(std::move(p));
    }
    return true;
}
} // namespace

Result<void> validate_lane_surface_section(const LaneSurfaceSection& section, std::span<const LaneSurfaceEntryShape> shapes,
                                           const LaneSurfaceLimits& L) {
    if (section.entries.size() != shapes.size()) return bad("entry count");
    for (std::size_t c = 0; c < section.components.size(); ++c) {
        const auto f = static_cast<unsigned>(section.components[c].fallback);
        if (f > static_cast<unsigned>(ProfileFallback::NoseOutsideComponent)) return bad("component fallback");
        if (c > 0 && section.components[c].id <= section.components[c - 1].id) return bad("component order");
    }
    for (std::size_t e = 0; e < shapes.size(); ++e) {
        if (!section.entries[e]) continue;
        const auto& rec = *section.entries[e]; const auto& sh = shapes[e];
        if (sh.bands == 0 || sh.length_mm <= 0) return bad("record on an entry without a cross-section");
        if (sh.length_mm > L.max_length_mm) return bad("entry length");
        if (rec.components.empty() || rec.components.size() > static_cast<std::size_t>(L.max_record_components)) return bad("record component count");
        for (std::size_t i = 0; i < rec.components.size(); ++i) {
            for (std::size_t j = 0; j < i; ++j) if (rec.components[j] == rec.components[i]) return bad("record component repeated");
            const auto comp = std::lower_bound(section.components.begin(), section.components.end(), rec.components[i],
                [](const LaneComponentRecord& x, std::int64_t id) { return x.id < id; });
            if (comp == section.components.end() || comp->id != rec.components[i]) return bad("record component not listed");
            if (comp->fallback != ProfileFallback::None) return bad("record of a fallback component");
        }
        if (auto r = check_parts(rec.offset, sh.length_mm, L); !r) return r;
        if (rec.width.size() != sh.bands) return bad("width band count");
        for (const auto& w : rec.width) if (auto r = check_parts(w, sh.length_mm, L); !r) return r;
        if (rec.edge_band_mm < 0 || rec.edge_band_mm > L.max_length_mm || !on_grid(rec.edge_band_mm, L.station_step_mm)) return bad("edge band");
        if (rec.open.empty() && rec.edge_band_mm != 0) return bad("edge band without an open interval");
        if (rec.open.size() > static_cast<std::size_t>(L.max_open)) return bad("open count");
        for (std::size_t i = 0; i < rec.open.size(); ++i) {
            const auto& o = rec.open[i];
            if (o.from_mm < -rec.edge_band_mm || o.from_mm >= o.to_mm || o.to_mm > sh.length_mm + rec.edge_band_mm) return bad("open interval");
            if (!on_grid(o.from_mm, L.station_step_mm) || !on_grid(o.to_mm, L.station_step_mm)) return bad("open interval off the grid");
            if (o.nodes.empty() || o.nodes.size() > static_cast<std::size_t>(L.max_open_nodes)) return bad("open nodes");
            for (std::size_t j = 1; j < o.nodes.size(); ++j) if (o.nodes[j] <= o.nodes[j - 1]) return bad("open node order");
            if (i > 0) {
                const auto& p = rec.open[i - 1];
                if (p.left == o.left ? p.to_mm > o.from_mm : (p.left && !o.left)) return bad("open order");
            }
        }
        if (rec.boundaries.size() > static_cast<std::size_t>(L.max_boundaries)) return bad("boundary count");
        for (std::size_t i = 0; i < rec.boundaries.size(); ++i) {
            const auto& b = rec.boundaries[i];
            if (b.boundary < 1 || b.boundary >= sh.bands) return bad("boundary index");
            if (i > 0 && b.boundary <= rec.boundaries[i - 1].boundary) return bad("boundary order");
            if (b.runs.empty() || b.runs.size() > static_cast<std::size_t>(L.max_runs)) return bad("run count");
            std::int64_t sum = 0;
            for (std::size_t j = 0; j < b.runs.size(); ++j) {
                const auto& run = b.runs[j];
                if (run.length_mm <= 0 || !on_grid(run.length_mm, L.station_step_mm)) return bad("run length");
                if (static_cast<unsigned>(run.kind) >= static_cast<unsigned>(kMarkingKinds)) return bad("run kind");
                if (j > 0 && run.kind == b.runs[j - 1].kind) return bad("run kinds repeat");
                sum += run.length_mm;
            }
            if (sum != sh.length_mm) return bad("runs do not tile the entry");
        }
    }
    for (std::size_t g = 0; g < section.gores.size(); ++g) {
        const auto& x = section.gores[g];
        if (x.widest_mm < 0 || x.widest_mm > L.max_length_mm) return bad("gore width");
        if (x.polygon.size() < 3 || x.polygon.size() > static_cast<std::size_t>(L.max_gore_points)) return bad("gore polygon");
        if (g > 0) {
            const auto& p = section.gores[g - 1];
            if (p.node_id > x.node_id || (p.node_id == x.node_id && p.secondary_way >= x.secondary_way)) return bad("gore order");
        }
    }
    return {};
}

Result<std::vector<std::uint8_t>> encode_lane_surface_section(const LaneSurfaceSection& section, std::span<const LaneSurfaceEntryShape> shapes,
                                                              const LaneSurfaceLimits& L) {
    if (auto v = validate_lane_surface_section(section, shapes, L); !v) return v.error();
    ByteWriter w;
    w.varint(section.components.size());
    std::int64_t last = 0;
    for (const auto& c : section.components) { w.svarint(c.id - last); last = c.id; w.u8(static_cast<std::uint8_t>(c.fallback)); }
    w.varint(section.entries.size());
    for (const auto& e : section.entries) {
        if (!e) { w.u8(0); continue; }
        w.u8(1);
        w.varint(e->components.size());
        for (const auto c : e->components) w.svarint(c);
        w.varint(static_cast<std::uint64_t>(e->edge_band_mm));
        write_parts(w, e->offset);
        for (const auto& band : e->width) write_parts(w, band);
        w.varint(e->open.size());
        for (const auto& o : e->open) {
            w.u8(o.left ? 1 : 0); w.svarint(o.from_mm); w.varint(static_cast<std::uint64_t>(o.to_mm - o.from_mm));
            w.varint(o.nodes.size()); for (const auto n : o.nodes) w.svarint(n);
        }
        w.varint(e->boundaries.size());
        for (const auto& b : e->boundaries) {
            w.u16(b.boundary); w.varint(b.runs.size());
            for (const auto& run : b.runs) { w.varint(static_cast<std::uint64_t>(run.length_mm)); w.u8(static_cast<std::uint8_t>(run.kind)); }
        }
    }
    w.varint(section.gores.size());
    for (const auto& g : section.gores) {
        w.svarint(g.node_id); w.svarint(g.secondary_way); w.u8(g.hatched ? 1 : 0); w.varint(static_cast<std::uint64_t>(g.widest_mm));
        w.varint(g.polygon.size());
        std::pair<std::int64_t, std::int64_t> prev{0, 0};
        for (const auto& p : g.polygon) { w.svarint(p.first - prev.first); w.svarint(p.second - prev.second); prev = p; }
    }
    return w.take();
}

Result<LaneSurfaceSection> decode_lane_surface_section(std::span<const std::uint8_t> bytes, std::span<const LaneSurfaceEntryShape> shapes,
                                                       const LaneSurfaceLimits& L) {
    ByteReader r(bytes);
    LaneSurfaceSection s;
    const auto comps = r.varint(); if (!r.ok() || comps > r.remaining() / 2) return bad("component count");
    std::int64_t last = 0;
    for (std::uint64_t i = 0; i < comps; ++i) {
        LaneComponentRecord c; c.id = last + r.svarint(); last = c.id;
        const auto f = r.u8(); if (!r.ok() || f > static_cast<unsigned>(ProfileFallback::NoseOutsideComponent)) return bad("component fallback");
        c.fallback = static_cast<ProfileFallback>(f); s.components.push_back(c);
    }
    const auto entries = r.varint(); if (!r.ok() || entries != shapes.size()) return bad("entry count");
    for (std::size_t e = 0; e < shapes.size(); ++e) {
        const auto kind = r.u8(); if (!r.ok() || kind > 1) return bad("record kind");
        if (kind == 0) { s.entries.emplace_back(); continue; }
        LaneSurfaceRecord rec;
        const auto nc = r.varint();
        if (!r.ok() || nc == 0 || nc > static_cast<std::uint64_t>(L.max_record_components)) return bad("record component count");
        for (std::uint64_t i = 0; i < nc; ++i) rec.components.push_back(r.svarint());
        if (!r.ok()) return bad("record components");
        const auto edge = r.varint(); if (!r.ok() || edge > static_cast<std::uint64_t>(L.max_length_mm)) return bad("edge band");
        rec.edge_band_mm = static_cast<std::int64_t>(edge);
        if (!read_parts(r, rec.offset, L)) return bad("offset parts");
        rec.width.resize(shapes[e].bands);
        for (auto& band : rec.width) if (!read_parts(r, band, L)) return bad("width parts");
        const auto open = r.varint(); if (!r.ok() || open > static_cast<std::uint64_t>(L.max_open)) return bad("open count");
        for (std::uint64_t i = 0; i < open; ++i) {
            LaneOpenRecord o; const auto side = r.u8(); if (!r.ok() || side > 1) return bad("open side");
            o.left = side == 1; o.from_mm = r.svarint();
            const auto span = r.varint(); if (!r.ok() || span > static_cast<std::uint64_t>(L.max_length_mm)) return bad("open interval");
            o.to_mm = o.from_mm + static_cast<std::int64_t>(span);
            const auto nodes = r.varint(); if (!r.ok() || nodes > static_cast<std::uint64_t>(L.max_open_nodes)) return bad("open nodes");
            for (std::uint64_t j = 0; j < nodes; ++j) o.nodes.push_back(r.svarint());
            rec.open.push_back(std::move(o));
        }
        const auto bounds = r.varint(); if (!r.ok() || bounds > static_cast<std::uint64_t>(L.max_boundaries)) return bad("boundary count");
        for (std::uint64_t i = 0; i < bounds; ++i) {
            LaneBoundaryRecord b; b.boundary = r.u16();
            const auto runs = r.varint(); if (!r.ok() || runs > static_cast<std::uint64_t>(L.max_runs) || runs > r.remaining() / 2) return bad("run count");
            for (std::uint64_t j = 0; j < runs; ++j) {
                LaneRunRecord run; const auto len = r.varint(); const auto k = r.u8();
                if (!r.ok() || len > static_cast<std::uint64_t>(L.max_length_mm) || k >= kMarkingKinds) return bad("run");
                run.length_mm = static_cast<std::int64_t>(len); run.kind = static_cast<MarkingKind>(k); b.runs.push_back(run);
            }
            rec.boundaries.push_back(std::move(b));
        }
        if (!r.ok()) return bad("truncated record");
        s.entries.emplace_back(std::move(rec));
    }
    const auto gores = r.varint(); if (!r.ok() || gores > r.remaining() / 4) return bad("gore count");
    for (std::uint64_t i = 0; i < gores; ++i) {
        LaneGoreRecord g; g.node_id = r.svarint(); g.secondary_way = r.svarint();
        const auto h = r.u8(); if (!r.ok() || h > 1) return bad("gore flag");
        g.hatched = h == 1; const auto wmm = r.varint(); if (!r.ok() || wmm > static_cast<std::uint64_t>(L.max_length_mm)) return bad("gore width");
        g.widest_mm = static_cast<std::int64_t>(wmm);
        const auto n = r.varint(); if (!r.ok() || n > static_cast<std::uint64_t>(L.max_gore_points) || n > r.remaining() / 2) return bad("gore polygon");
        std::pair<std::int64_t, std::int64_t> prev{0, 0};
        for (std::uint64_t j = 0; j < n; ++j) { prev.first += r.svarint(); prev.second += r.svarint(); g.polygon.push_back(prev); }
        s.gores.push_back(std::move(g));
    }
    if (!r.at_end()) return bad("truncated or trailing bytes");
    if (auto v = validate_lane_surface_section(s, shapes, L); !v) return v.error();
    return s;
}

KnotFunction lane_part_function(const LanePartRecord& part) {
    KnotFunction f; f.kind = part.kind;
    for (const auto& k : part.knots)
        f.knots.push_back({static_cast<double>(k.s_mm) / 1000.0, static_cast<double>(k.v_mm) / 1000.0,
                           part.kind == KnotKind::Hermite ? static_cast<double>(k.d_nm_per_m) / 1e9 : 0.0});
    return f;
}
namespace {
ProfileKnot knot_m(const LanePartRecord& part, const LaneKnotMm& k) noexcept {
    return {static_cast<double>(k.s_mm) / 1000.0, static_cast<double>(k.v_mm) / 1000.0,
            part.kind == KnotKind::Hermite ? static_cast<double>(k.d_nm_per_m) / 1e9 : 0.0};
}
} // namespace
double lane_part_value(const LanePartRecord& part, double s) noexcept {
    const auto& ks = part.knots;
    if (ks.empty()) return 0.0;
    if (s <= static_cast<double>(ks.front().s_mm) / 1000.0) return static_cast<double>(ks.front().v_mm) / 1000.0;
    if (s >= static_cast<double>(ks.back().s_mm) / 1000.0) return static_cast<double>(ks.back().v_mm) / 1000.0;
    const auto it = std::upper_bound(ks.begin(), ks.end(), s,
        [](double v, const LaneKnotMm& k) { return v < static_cast<double>(k.s_mm) / 1000.0; });
    return knot_segment_value(part.kind, knot_m(part, *(it - 1)), knot_m(part, *it), s);
}
// The same arithmetic as WayProfile::boundaries_at (the free widths plus the width parts, the anchor placed at the offset) and
// LaneProfileSolver::served_boundaries (the facing non-counted bands scaled by the smooth step of the distance to the nearest open
// interval of that side over the edge band), read from the record.
bool lane_surface_boundaries(const RoadCrossSection& xs, const LaneSurfaceRecord& lane, double s, std::span<double> out) noexcept {
    const std::size_t n = xs.bands.size();
    if (out.size() != n + 1 || n == 0 || xs.anchor.band >= n || lane.width.size() != n) return false;
    const auto width = [&](std::size_t band) {
        double w = static_cast<double>(xs.bands[band].width_mm) / 1000.0;
        for (const auto& p : lane.width[band]) w += lane_part_value(p, s);
        return std::max(0.0, w);
    };
    const std::size_t a = xs.anchor.band;
    const double wa = width(a);
    double t = 0.0;
    for (const auto& p : lane.offset) t += lane_part_value(p, s);
    double left = t;
    if (xs.anchor.edge == AnchorEdge::Centre) left = t + wa / 2.0;
    else if (xs.anchor.edge == AnchorEdge::Right) left = t + wa;
    out[a] = left;
    out[a + 1] = left - wa;
    for (std::size_t i = a; i-- > 0;) out[i] = out[i + 1] + width(i);
    for (std::size_t i = a + 1; i < n; ++i) out[i + 1] = out[i] - width(i);
    if (lane.open.empty()) return true;
    bool has_driving = false;
    std::size_t first = 0, last = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const auto& bd = xs.bands[i];
        if (!bd.counted || bd.kind == LaneKind::Parking) continue;
        if (!has_driving) first = i;
        last = i; has_driving = true;
    }
    if (!has_driving) return true;
    const double edge = static_cast<double>(lane.edge_band_mm) / 1000.0;
    double ml = 1.0, mr = 1.0;
    for (const auto& o : lane.open) {
        const double from = static_cast<double>(o.from_mm) / 1000.0, to = static_cast<double>(o.to_mm) / 1000.0;
        const double dist = s < from ? from - s : (s > to ? s - to : 0.0);
        double m = 1.0;
        if (dist <= 0.0) m = 0.0;
        else if (edge > 0.0 && dist < edge) { const double x = dist / edge; m = x * x * (3.0 - 2.0 * x); }
        double& side = o.left ? ml : mr;
        side = std::min(side, m);
    }
    if (ml < 1.0) {
        double po = out[first];
        for (std::size_t k = first; k-- > 0;) { const double o = out[k]; out[k] = out[k + 1] + ml * (o - po); po = o; }
    }
    if (mr < 1.0) {
        double po = out[last + 1];
        for (std::size_t k = last + 2; k < out.size(); ++k) { const double o = out[k]; out[k] = out[k - 1] + mr * (o - po); po = o; }
    }
    return true;
}
LanePartRecord lane_part_record(const ProfilePart& part, const LaneSurfaceLimits& L) {
    LanePartRecord r; r.kind = part.f.kind; r.rule = part.rule; r.taper = part.taper; r.node_id = part.node_id;
    const auto q = [](double units, std::int64_t step) { return std::llround(units / static_cast<double>(step)) * step; };
    for (const auto& k : part.f.knots)
        r.knots.push_back({q(k.s_m * 1000.0, L.station_step_mm), q(k.v_m * 1000.0, L.value_step_mm),
                           part.f.kind == KnotKind::Hermite ? q(k.d_m * 1e9, L.slope_step_nm_per_m) : 0});
    return r;
}
Result<LaneSurfaceLimits> load_lane_surface_limits(std::span<const std::byte> bytes) {
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "lane surface limits: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "lane surface limits: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "country", "note", "lane_graph", "surface", "profile", "lane_surface"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.lane_graph_rules/1") return make_error(ErrorCode::Unsupported, "lane surface limits: format '" + format + "'");
    const auto* p = rd.field(j, "root", "profile"); if (!p) return fail();
    const auto* b = rd.field(j, "root", "lane_surface"); if (!b) return fail();
    if (!rd.keys(*b, "lane_surface", {"max_parts", "max_open", "max_open_nodes", "max_boundaries", "max_runs", "max_gore_points", "max_record_components",
                                      "max_value_mm", "max_length_mm", "station_step_mm", "value_step_mm", "slope_step_nm_per_m"})) return fail();
    LaneSurfaceLimits r;
    constexpr std::int64_t kCountMax = 1000000, kMmMax = 1000000000;
    if (!limit_entry(rd, *p, "profile", "max_knots", 2, 100000, r.max_knots) ||
        !limit_entry(rd, *b, "lane_surface", "max_parts", 1, kCountMax, r.max_parts) ||
        !limit_entry(rd, *b, "lane_surface", "max_open", 0, kCountMax, r.max_open) ||
        !limit_entry(rd, *b, "lane_surface", "max_open_nodes", 1, kCountMax, r.max_open_nodes) ||
        !limit_entry(rd, *b, "lane_surface", "max_boundaries", 0, 65535, r.max_boundaries) ||
        !limit_entry(rd, *b, "lane_surface", "max_runs", 1, kCountMax, r.max_runs) ||
        !limit_entry(rd, *b, "lane_surface", "max_gore_points", 3, kCountMax, r.max_gore_points) ||
        !limit_entry(rd, *b, "lane_surface", "max_record_components", 1, 16, r.max_record_components) ||
        !limit_entry(rd, *b, "lane_surface", "max_value_mm", 1, kMmMax, r.max_value_mm) ||
        !limit_entry(rd, *b, "lane_surface", "max_length_mm", 1, kMmMax, r.max_length_mm) ||
        !limit_entry(rd, *b, "lane_surface", "station_step_mm", 1, 1000, r.station_step_mm) ||
        !limit_entry(rd, *b, "lane_surface", "value_step_mm", 1, 1000, r.value_step_mm) ||
        !limit_entry(rd, *b, "lane_surface", "slope_step_nm_per_m", 1, 1000000000, r.slope_step_nm_per_m))
        return fail();
    r.content_sha256 = Sha256::of(bytes);
    return r;
}
const LaneSurfaceLimits& builtin_lane_surface_limits_de() {
    static const LaneSurfaceLimits limits = [] {
        auto loaded = load_lane_surface_limits(builtin_lane_graph_rules_de_bytes());
        if (!loaded) {
            std::fprintf(stderr, "g2m: embedded data/road_rules/de_lane_graph.json lane_surface block is invalid: %s\n", loaded.error().message.c_str());
            std::abort();
        }
        return std::move(*loaded);
    }();
    return limits;
}
} // namespace g2m
