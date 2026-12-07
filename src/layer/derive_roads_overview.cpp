// g2m.roads.overview: geometry (cut points, clipping, Douglas-Peucker) and the deriver. See g2m/layer/roads_overview_tile.h.
#include "g2m/layer/roads_overview_tile.h"
#include "g2m/core/cancel.h"
#include "g2m/core/geom/project.h"
#include "g2m/core/hash.h"
#include "g2m/layer/places_tile.h"
#include "g2m/layer/src_osm.h"
#include <algorithm>
#include <cstdlib>
#include <map>
#include <optional>

namespace g2m {
namespace roads_overview {
namespace {
constexpr std::int64_t kMaxSegmentExtentMm = 1000000000;   // 1000 km: far beyond any real segment, keeps every product in int64

// floor(n / d) for d > 0
std::int64_t floor_div(std::int64_t n, std::int64_t d) { std::int64_t q = n / d; if ((n % d != 0) && ((n < 0) != (d < 0))) --q; return q; }


}

geom::PointMm cut_point(geom::PointMm a, geom::PointMm b, int axis, std::int64_t line) {
    // canonical order on the cut axis: the result is a function of the unordered segment
    if (axis == 0 ? a.x > b.x : a.y > b.y) std::swap(a, b);
    if (axis == 0) {
        const std::int64_t dx = b.x - a.x, dy = b.y - a.y;
        const std::int64_t num = dy * (line - a.x);
        return {line, a.y + floor_div(2 * num + dx, 2 * dx)};
    }
    const std::int64_t dx = b.x - a.x, dy = b.y - a.y;
    const std::int64_t num = dx * (line - a.y);
    return {a.x + floor_div(2 * num + dy, 2 * dy), line};
}

namespace {
}
// The part of segment p-q inside the closed rectangle, in p->q order; false when it has no length inside.
bool owned_by_neighbour(std::span<const geom::PointMm> piece, const ClipRect& r) {
    if (piece.empty()) return false;
    bool on_top = true, on_right = true;
    for (const auto& p : piece) { on_top = on_top && p.y == r.n; on_right = on_right && p.x == r.e; }
    return on_top || on_right;
}
bool clip_segment(geom::PointMm p, geom::PointMm q, const ClipRect& r, geom::PointMm& c0, geom::PointMm& c1) {
    if (std::abs(q.x - p.x) > kMaxSegmentExtentMm || std::abs(q.y - p.y) > kMaxSegmentExtentMm) return false;
    geom::PointMm cand[6]; int n = 0;
    if (r.has(p)) cand[n++] = p;
    if (r.has(q)) cand[n++] = q;
    for (const std::int64_t xl : {r.w, r.e})
        if (p.x != q.x && std::min(p.x, q.x) <= xl && xl <= std::max(p.x, q.x)) { const auto c = cut_point(p, q, 0, xl); if (r.has(c)) cand[n++] = c; }
    for (const std::int64_t yl : {r.s, r.n})
        if (p.y != q.y && std::min(p.y, q.y) <= yl && yl <= std::max(p.y, q.y)) { const auto c = cut_point(p, q, 1, yl); if (r.has(c)) cand[n++] = c; }
    if (n < 2) return false;
    const auto t = [&](geom::PointMm c) { return (c.x - p.x) * (q.x - p.x) + (c.y - p.y) * (q.y - p.y); };   // order along p->q
    int lo = 0, hi = 0;
    for (int i = 1; i < n; ++i) { if (t(cand[i]) < t(cand[lo])) lo = i; if (t(cand[i]) > t(cand[hi])) hi = i; }
    if (cand[lo] == cand[hi]) return false;
    c0 = cand[lo]; c1 = cand[hi];
    return true;
}

namespace {
// Squared-distance test of `m` against the chord a-b: true when it exceeds tolerance. Exact cross product, one double compare.
struct Deviation { double cross2; double len2; std::int64_t key; };
Deviation deviation(geom::PointMm a, geom::PointMm b, geom::PointMm m) {
    const std::int64_t dx = b.x - a.x, dy = b.y - a.y;
    const std::int64_t len2 = dx * dx + dy * dy;
    if (len2 == 0) { const std::int64_t ex = m.x - a.x, ey = m.y - a.y; return {0.0, 0.0, ex * ex + ey * ey}; }
    const std::int64_t cross = dx * (m.y - a.y) - dy * (m.x - a.x);
    return {static_cast<double>(cross) * static_cast<double>(cross), static_cast<double>(len2), cross < 0 ? -cross : cross};
}
}

std::vector<geom::PointMm> simplify(std::span<const geom::PointMm> points, std::span<const std::uint8_t> fixed, std::int64_t tolerance_mm) {
    std::vector<geom::PointMm> out;
    if (points.size() < 2) { out.assign(points.begin(), points.end()); return out; }
    std::vector<std::uint8_t> keep(points.size(), 0);
    keep.front() = keep.back() = 1;
    for (std::size_t i = 0; i < points.size(); ++i) if (fixed[i]) keep[i] = 1;
    const double tol2 = static_cast<double>(tolerance_mm) * static_cast<double>(tolerance_mm);
    std::vector<std::pair<std::size_t, std::size_t>> stack;
    std::size_t start = 0;
    for (std::size_t i = 1; i < points.size(); ++i) if (keep[i]) { if (i > start + 1) stack.emplace_back(start, i); start = i; }
    while (!stack.empty()) {
        const auto [a, b] = stack.back(); stack.pop_back();
        std::size_t far = 0; std::int64_t best = -1; bool exceeds = false;
        for (std::size_t i = a + 1; i < b; ++i) {
            const Deviation d = deviation(points[a], points[b], points[i]);
            if (d.key > best) { best = d.key; far = i; exceeds = d.len2 == 0.0 ? static_cast<double>(d.key) > tol2 : d.cross2 > tol2 * d.len2; }
        }
        if (far == 0 || !exceeds) continue;
        keep[far] = 1;
        if (far > a + 1) stack.emplace_back(a, far);
        if (b > far + 1) stack.emplace_back(far, b);
    }
    for (std::size_t i = 0; i < points.size(); ++i) if (keep[i]) out.push_back(points[i]);
    return out;
}
} // namespace roads_overview

namespace {
struct ListedWay {
    const osm::OsmData* data = nullptr;
    const osm::Way* way = nullptr;
    std::uint8_t cls = 0;
};
std::string clean_text(std::optional<std::string_view> v) {
    if (!v || v->empty() || v->size() > kRoadsOverviewMaxString || !places_valid_utf8(*v)) return {};
    return std::string(*v);
}
}

Result<RoadsOverviewTile> build_roads_overview_tile(std::span<const osm::OsmData* const> data, const TileKey& target,
                                                    const RoadsOverviewRules& rules, std::int64_t tolerance_override_mm) {
    if (!target.valid() || target.level < kRoadsOverviewMinLevel || target.level > kRoadsOverviewMaxLevel)
        return make_error(ErrorCode::InvalidArgument, "roads.overview: level 4..6 target required");
    const std::int64_t tolerance = tolerance_override_mm >= 0 ? tolerance_override_mm : rules.tolerance_for_level(target.level);
    // 1. the listed ways of the window, once per way id (every tile of a way holds the complete way)
    std::map<std::int64_t, ListedWay> ways;
    for (const osm::OsmData* d : data) {
        for (const auto& w : d->ways) {
            if (ways.count(w.id)) continue;
            const auto tags = d->tags_of(w);
            const auto highway = d->tag(tags, "highway"); if (!highway) continue;
            const auto* h = rules.find_highway(*highway); if (!h) continue;
            const auto* cls = rules.find_class(h->class_id);
            if (!cls || target.level > cls->max_level) continue;
            if (const auto area = d->tag(tags, "area"); area && *area == "yes") continue;
            ways.emplace(w.id, ListedWay{d, &w, h->class_id});
        }
    }
    // 2. junction nodes: used by two or more listed ways (or twice by one); every such node inside the target lies in the window,
    //    so all its ways are here and the decision is the same for the neighbouring tile
    std::vector<std::int64_t> refs;
    for (const auto& [id, lw] : ways) for (const auto ref : lw.data->refs_of(*lw.way)) refs.push_back(ref);
    std::sort(refs.begin(), refs.end());
    std::vector<std::int64_t> junctions;
    for (std::size_t i = 1; i < refs.size(); ++i) if (refs[i] == refs[i - 1] && (junctions.empty() || junctions.back() != refs[i])) junctions.push_back(refs[i]);
    const auto is_junction = [&](std::int64_t id) { return std::binary_search(junctions.begin(), junctions.end(), id); };
    // 3. clip every way to the closed square, simplify each piece with its ends and junctions fixed
    const geo::Utm utm(geo::kGRS80);
    const std::int64_t size = target.size_m() * 1000;
    const std::int64_t west = target.min_easting() * 1000, south = target.min_northing() * 1000;
    const roads_overview::ClipRect rect{west, south, west + size, south + size};
    RoadsOverviewTile out; out.key = target;
    struct Pt { geom::PointMm p; std::int64_t node; bool cut; };   // node 0 = a cut point
    std::vector<Pt> run, piece;
    std::vector<geom::PointMm> pts; std::vector<std::uint8_t> fixed;
    for (const auto& [way_id, lw] : ways) {
        if (cancel_requested()) return cancelled_error();
        const auto tags = lw.data->tags_of(*lw.way);
        const std::string ref = clean_text(lw.data->tag(tags, "ref")), name = clean_text(lw.data->tag(tags, "name"));
        std::uint32_t piece_index = 0;
        const auto flush = [&]() {
            if (piece.size() >= 2) {
                pts.clear(); fixed.clear();
                for (const auto& q : piece) pts.push_back(q.p);
                if (!roads_overview::owned_by_neighbour(pts, rect)) {   // wholly on the top or right border: the neighbour owns it
                    pts.clear(); fixed.clear();
                    for (const auto& q : piece) { pts.push_back(q.p); fixed.push_back(q.cut || (q.node != 0 && is_junction(q.node)) ? 1 : 0); }
                    fixed.front() = fixed.back() = 1;
                    auto kept = roads_overview::simplify(pts, fixed, tolerance);
                    if (kept.size() >= 2) {
                        RoadsOverviewPiece rp;
                        rp.way_id = way_id; rp.piece = piece_index++; rp.cls = lw.cls; rp.ref = ref; rp.name = name;
                        rp.points.reserve(kept.size());
                        for (const auto& k : kept) rp.points.push_back({k.x - west, k.y - south});
                        out.pieces.push_back(std::move(rp));
                    }
                }
            }
            piece.clear();
        };
        // the way's runs of projectable nodes
        run.clear();
        const auto process_run = [&]() {
            piece.clear();
            geom::PointMm last_end{}; bool open = false;
            for (std::size_t i = 0; i + 1 < run.size(); ++i) {
                geom::PointMm c0, c1;
                if (run[i].p == run[i + 1].p || !roads_overview::clip_segment(run[i].p, run[i + 1].p, rect, c0, c1)) { flush(); open = false; continue; }
                if (!open || !(last_end == c0)) { flush(); piece.push_back({c0, c0 == run[i].p ? run[i].node : 0, c0 != run[i].p}); }
                piece.push_back({c1, c1 == run[i + 1].p ? run[i + 1].node : 0, c1 != run[i + 1].p});
                last_end = c1; open = true;
            }
            flush();
            run.clear();
        };
        for (const auto ref_id : lw.data->refs_of(*lw.way)) {
            const osm::Node* node = lw.data->find_node(ref_id);
            const auto p = node ? geom::project_e7_to_mm(utm, target.zone, node->lat, node->lon) : std::nullopt;
            if (!p) { process_run(); continue; }
            if (!run.empty() && run.back().p == *p) continue;   // repeated position
            run.push_back({*p, ref_id, false});
        }
        process_run();
    }
    return out;
}

std::vector<InputTileRef> RoadsOverviewDeriver::inputs_for(const TileKey& target) const {
    std::vector<InputTileRef> result;
    if (!target.valid() || target.level < kRoadsOverviewMinLevel || target.level > kRoadsOverviewMaxLevel) return result;
    const int span = 1 << (target.level - 2);
    result.reserve(static_cast<std::size_t>(span) * span);
    for (int dy = 0; dy < span; ++dy) for (int dx = 0; dx < span; ++dx) {
        TileKey key = target; key.level = 2;
        key.x = target.x * span + dx; key.y = target.y * span + dy;
        if (key.valid()) result.push_back({std::string(kSrcOsmLayer), key});
    }
    std::sort(result.begin(), result.end());
    return result;
}

Result<DeriveResult> RoadsOverviewDeriver::derive(const DeriveRequest& request) const {
    if (cancel_requested()) return cancelled_error();
    const TileKey& target = request.target;
    if (!target.valid() || target.level < kRoadsOverviewMinLevel || target.level > kRoadsOverviewMaxLevel)
        return make_error(ErrorCode::InvalidArgument, "roads.overview: level 4..6 target required");
    const auto expected = inputs_for(target);
    if (request.inputs.size() != expected.size()) return make_error(ErrorCode::InvalidArgument, "roads.overview: incomplete dependency set");
    std::vector<OsmTile> tiles; tiles.reserve(request.inputs.size());
    std::size_t bytes = 0;
    for (std::size_t i = 0; i < request.inputs.size(); ++i) {
        const auto& input = request.inputs[i];
        if (!(input.ref == expected[i])) return make_error(ErrorCode::Malformed, "roads.overview: unexpected dependency");
        if (!input.header) {
            if (!input.body.empty()) return make_error(ErrorCode::Malformed, "roads.overview: absent input has bytes");
            continue;
        }
        if (input.body.size() > kMaxBodyRawSize - bytes) return make_error(ErrorCode::LimitExceeded, "roads.overview: input byte budget");
        bytes += input.body.size();
        if (input.header->key != input.ref.key || input.header->layer != input.ref.layer || input.header->layer_version != 1 ||
            input.header->body_size != input.body.size() || input.header->body_hash != content_hash(input.body))
            return make_error(ErrorCode::Malformed, "roads.overview: source header mismatch");
        const auto body = decode_body(input.body); if (!body) return body.error();
        auto tile = decode_src_osm(*body); if (!tile) return tile.error();
        tiles.push_back(std::move(*tile));
    }
    std::vector<const osm::OsmData*> data; data.reserve(tiles.size());
    for (const auto& t : tiles) data.push_back(&t.data);
    const auto built = build_roads_overview_tile(data, target, builtin_roads_overview_rules()); if (!built) return built.error();
    const auto body = encode_roads_overview(*built); if (!body) return body.error();
    auto encoded = encode_body(*body); if (!encoded) return encoded.error();
    return DeriveResult{std::move(*encoded), VerticalDatum::None, 0};
}
} // namespace g2m
