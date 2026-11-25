// src/import/osm_index_tiles.cpp - see g2m/import/osm_index_tiles.h and docs/formats/osm_index.md "Stage 2".
//
// S_tile is built with clip_osm's OWN selection rules (same projection function, same exact segment test), so the
// elements it contains are exactly the ones clip_osm would keep; the final clip_osm call on it is then the identity on
// the selection and re-canonicalises. Candidates come from the index: the nodes of the cells around the dilated box,
// the ways listed in those cells plus the long ways; the cell range is the lat/lon bounding box of the box (its boundary
// sampled through the inverse projection) widened by kCellMargin cells, which covers the corner cells way rasterisation
// can miss.
#include "g2m/import/osm_index_tiles.h"

#include "g2m/core/geo/utm.h"
#include "g2m/core/geom/exact.h"
#include "g2m/core/geom/project.h"
#include "g2m/import/ordered_parallel.h"
#include "g2m/layer/layer_id.h"
#include "g2m/layer/src_osm.h"
#include "g2m/layer/tile_container.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <unordered_map>

namespace g2m::import {
namespace {

constexpr int kCellMargin = 2;
constexpr int kBoundarySamples = 64;

std::int64_t floor_div64(std::int64_t a, std::int64_t b) {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
    return q;
}

struct NodeRec {
    std::int32_t lat = 0, lon = 0;
    std::size_t src = 0;   // reader that supplied it
};

struct CellRange {
    std::int64_t la0, la1, lo0, lo1;   // inclusive, offset cell coordinates
};

CellRange cell_range(const geo::Utm& utm, geo::UtmZone zone, double x0, double y0, double x1, double y1) {
    double lat_min = 1e9, lat_max = -1e9, lon_min = 1e9, lon_max = -1e9;
    const auto take = [&](double e, double n) {
        const geo::TmReverse r = utm.reverse(zone, e, n);
        lat_min = std::min(lat_min, r.lat);
        lat_max = std::max(lat_max, r.lat);
        lon_min = std::min(lon_min, r.lon);
        lon_max = std::max(lon_max, r.lon);
    };
    for (int i = 0; i <= kBoundarySamples; ++i) {
        const double t = static_cast<double>(i) / kBoundarySamples;
        const double e = x0 + (x1 - x0) * t, n = y0 + (y1 - y0) * t;
        take(e, y0);
        take(e, y1);
        take(x0, n);
        take(x1, n);
    }
    const auto lo_cell = [](double deg, std::int64_t off) { return floor_div64(static_cast<std::int64_t>(std::floor(deg * 1e7)), kOsmCellE7) + off; };
    CellRange c;
    c.la0 = std::max<std::int64_t>(0, lo_cell(lat_min, 9000) - kCellMargin);
    c.la1 = std::min<std::int64_t>(18000, lo_cell(lat_max, 9000) + kCellMargin);
    c.lo0 = std::max<std::int64_t>(0, lo_cell(lon_min, 18000) - kCellMargin);
    c.lo1 = std::min<std::int64_t>(36000, lo_cell(lon_max, 18000) + kCellMargin);
    return c;
}

osm::MemberType to_member(OsmIndexMemberType t) { return static_cast<osm::MemberType>(static_cast<std::uint8_t>(t)); }

#define G2M_TRY(expr)                 \
    do {                              \
        auto&& g2m_try_r = (expr);    \
        if (!g2m_try_r) return g2m_try_r.error(); \
    } while (0)

} // namespace

Result<osm::OsmData> osm_index_tile_set(std::span<OsmIndexReader* const> readers, const TileKey& key, std::uint32_t halo_m, OsmIndexTileStats* stats) {
    if (!key.valid()) return make_error(ErrorCode::InvalidArgument, "osm index tile: invalid tile key");
    if (readers.empty()) return make_error(ErrorCode::InvalidArgument, "osm index tile: no index");
    OsmIndexTileStats local;
    OsmIndexTileStats& st = stats != nullptr ? *stats : local;
    st = {};

    const geo::Utm utm(geo::kGRS80);
    const std::int64_t halo_mm = static_cast<std::int64_t>(halo_m) * 1000;
    const std::int64_t bx0 = key.min_easting() * 1000 - halo_mm;
    const std::int64_t by0 = key.min_northing() * 1000 - halo_mm;
    const std::int64_t bx1 = (key.min_easting() + key.size_m()) * 1000 + halo_mm;
    const std::int64_t by1 = (key.min_northing() + key.size_m()) * 1000 + halo_mm;
    using Pt = geom::PointMm;
    const auto in_box = [&](const Pt& p) { return p.x >= bx0 && p.x <= bx1 && p.y >= by0 && p.y <= by1; };

    const CellRange cr = cell_range(utm, key.zone, static_cast<double>(bx0) / 1000.0, static_cast<double>(by0) / 1000.0,
                                    static_cast<double>(bx1) / 1000.0, static_cast<double>(by1) / 1000.0);

    // Node lookup in priority order, cached for this tile.
    std::unordered_map<std::int64_t, std::optional<NodeRec>> node_cache;
    const auto resolve = [&](std::int64_t id) -> Result<std::optional<NodeRec>> {
        const auto it = node_cache.find(id);
        if (it != node_cache.end()) return it->second;
        std::optional<NodeRec> rec;
        for (std::size_t k = 0; k < readers.size() && !rec; ++k) {
            auto n = readers[k]->find_node(id);
            if (!n) return n.error();
            if (n->has_value()) rec = NodeRec{(*n)->lat_e7, (*n)->lon_e7, k};
        }
        node_cache.emplace(id, rec);
        return rec;
    };
    const auto position = [&](const NodeRec& n) { return geom::project_e7_to_mm(utm, key.zone, n.lat, n.lon); };

    // 1. nodes inside the dilated box (clip_osm step 1).
    std::map<std::int64_t, NodeRec> keep;   // node_keep
    {
        std::vector<OsmIndexNode> buf;
        for (std::int64_t la = cr.la0; la <= cr.la1; ++la)
            for (std::int64_t lo = cr.lo0; lo <= cr.lo1; ++lo) {
                const std::uint32_t cell = (static_cast<std::uint32_t>(la) << 16) | static_cast<std::uint32_t>(lo);
                for (std::size_t k = 0; k < readers.size(); ++k) {
                    buf.clear();
                    G2M_TRY(readers[k]->nodes_in_cell(cell, buf));
                    ++st.cells_read;
                    for (const OsmIndexNode& n : buf) {
                        bool shadowed = false;
                        for (std::size_t j = 0; j < k && !shadowed; ++j) {
                            auto e = readers[j]->find_node(n.id);
                            if (!e) return e.error();
                            shadowed = e->has_value();
                        }
                        if (shadowed) continue;
                        const NodeRec rec{n.lat_e7, n.lon_e7, k};
                        const auto p = position(rec);
                        if (p && in_box(*p)) {
                            keep.emplace(n.id, rec);
                            node_cache.emplace(n.id, rec);
                            ++st.nodes_in;
                        }
                    }
                }
            }
    }

    // 2. candidate ways: those listed in the cells plus the long ways, resolved to the first extract that has them.
    std::set<std::int64_t> cand_ids;
    {
        std::vector<std::uint64_t> offs;
        for (std::size_t k = 0; k < readers.size(); ++k) {
            offs.clear();
            for (std::int64_t la = cr.la0; la <= cr.la1; ++la)
                for (std::int64_t lo = cr.lo0; lo <= cr.lo1; ++lo)
                    G2M_TRY(readers[k]->way_offsets_in_cell((static_cast<std::uint32_t>(la) << 16) | static_cast<std::uint32_t>(lo), offs));
            G2M_TRY(readers[k]->long_way_offsets(offs));
            std::sort(offs.begin(), offs.end());
            offs.erase(std::unique(offs.begin(), offs.end()), offs.end());
            for (const std::uint64_t o : offs) {
                auto w = readers[k]->way_at(o);
                if (!w) return w.error();
                cand_ids.insert(w->id);
            }
        }
    }
    st.ways_candidates = cand_ids.size();

    std::vector<OsmIndexWay> ways_in;
    for (const std::int64_t id : cand_ids) {
        std::optional<OsmIndexWay> found;
        for (std::size_t k = 0; k < readers.size() && !found; ++k) {
            auto off = readers[k]->way_offset(id);
            if (!off) return off.error();
            if (!off->has_value()) continue;
            auto w = readers[k]->way_at(**off);
            if (!w) return w.error();
            found = std::move(*w);
        }
        if (!found) continue;
        // clip_osm step 2 on the resolved positions.
        std::vector<std::optional<Pt>> pos(found->refs.size());
        std::vector<char> inn(found->refs.size(), 0);
        bool complete = true;
        for (std::size_t i = 0; i < found->refs.size(); ++i) {
            auto n = resolve(found->refs[i]);
            if (!n) return n.error();
            if (!n->has_value()) { complete = false; break; }
            pos[i] = position(**n);
            inn[i] = (pos[i] && in_box(*pos[i])) ? 1 : 0;
        }
        if (!complete) continue;
        bool hit = false;
        for (std::size_t i = 0; i < found->refs.size() && !hit; ++i) {
            if (inn[i]) { hit = true; break; }
            if (i + 1 < found->refs.size() && pos[i] && pos[i + 1])
                hit = geom::segment_touches_box(pos[i]->x, pos[i]->y, pos[i + 1]->x, pos[i + 1]->y, bx0, by0, bx1, by1);
        }
        if (hit) ways_in.push_back(std::move(*found));
    }
    st.ways_in = ways_in.size();
    for (const OsmIndexWay& w : ways_in)
        for (const std::int64_t ref : w.refs) {
            auto n = resolve(ref);
            if (!n) return n.error();
            keep.emplace(ref, **n);
        }

    // 3. relations reaching the kept nodes / included ways, closed upwards (clip_osm step 4).
    std::set<std::int64_t> rel_ids;
    std::vector<std::int64_t> work;
    const auto add_parents = [&](OsmIndexMemberType type, std::int64_t ref) -> Result<void> {
        std::vector<std::int64_t> out;
        for (OsmIndexReader* r : readers) {
            if (auto x = r->relations_with_member(type, ref, out); !x) return x;
        }
        for (const std::int64_t id : out)
            if (rel_ids.insert(id).second) work.push_back(id);
        return {};
    };
    for (const auto& [id, rec] : keep) { (void)rec; G2M_TRY(add_parents(OsmIndexMemberType::Node, id)); }
    for (const OsmIndexWay& w : ways_in) G2M_TRY(add_parents(OsmIndexMemberType::Way, w.id));
    while (!work.empty()) {
        const std::int64_t id = work.back();
        work.pop_back();
        G2M_TRY(add_parents(OsmIndexMemberType::Relation, id));
    }
    std::vector<OsmIndexRelation> rels;
    for (const std::int64_t id : rel_ids) {
        std::optional<OsmIndexRelation> best;
        for (std::size_t k = 0; k < readers.size(); ++k) {
            auto r = readers[k]->find_relation(id);
            if (!r) return r.error();
            if (r->has_value() && (!best || (*r)->members.size() > best->members.size())) best = std::move(**r);
        }
        if (best) rels.push_back(std::move(*best));
    }
    st.relations_in = rels.size();

    // 4. assemble.
    osm::OsmBuilder b;
    for (const auto& [id, rec] : keep) {
        auto tags = readers[rec.src]->node_tags(id);
        if (!tags) return tags.error();
        osm::OsmBuilder::TagList tl(tags->begin(), tags->end());
        b.add_node(id, rec.lat, rec.lon, std::move(tl));
    }
    for (OsmIndexWay& w : ways_in) b.add_way(w.id, std::move(w.refs), osm::OsmBuilder::TagList(w.tags.begin(), w.tags.end()));
    for (OsmIndexRelation& r : rels) {
        std::vector<osm::OsmBuilder::MemberIn> ms;
        ms.reserve(r.members.size());
        for (auto& m : r.members) ms.push_back({to_member(m.type), m.ref, std::move(m.role)});
        b.add_relation(r.id, std::move(ms), osm::OsmBuilder::TagList(r.tags.begin(), r.tags.end()));
    }
    auto built = b.build();
    if (!built) return make_error(ErrorCode::Malformed, "osm index tile: " + built.error().message);
    return std::move(*built);
}

Result<OsmTile> osm_index_clip(std::span<OsmIndexReader* const> readers, const TileKey& key, std::uint32_t halo_m, OsmIndexTileStats* stats) {
    auto set = osm_index_tile_set(readers, key, halo_m, stats);
    if (!set) return set.error();
    return clip_osm(*set, key, halo_m);
}

Result<OsmImportReport> import_osm_from_index(std::span<const std::shared_ptr<const OsmIndex>> indices, std::span<const TileKey> keys, ITileSink& sink,
                                               const OsmIndexImportOptions& options) {
    const auto t0 = std::chrono::steady_clock::now();
    OsmImportReport report;
    if (keys.empty()) return report;
    if (indices.empty()) return make_error(ErrorCode::InvalidArgument, "osm index import: no index");
    unsigned jobs = options.jobs;
    if (jobs == 0) jobs = std::max(1u, std::thread::hardware_concurrency());

    // The node cache budget is a TOTAL: split over the workers and indexes (8 workers x 256 MB each pushed Hessen to 2.5 GB RSS).
    const std::uint64_t per_reader_cache = options.node_cache_bytes / std::max<std::size_t>(1, std::max<std::size_t>(1, options.jobs) * indices.size());
    // A pool of reader sets, one in use per running produce().
    struct ReaderSet {
        std::vector<std::unique_ptr<OsmIndexReader>> own;
        std::vector<OsmIndexReader*> ptrs;
    };
    std::mutex mu;
    std::vector<std::unique_ptr<ReaderSet>> idle;
    const auto take = [&]() {
        {
            std::lock_guard<std::mutex> lock(mu);
            if (!idle.empty()) {
                auto s = std::move(idle.back());
                idle.pop_back();
                return s;
            }
        }
        auto s = std::make_unique<ReaderSet>();
        for (const auto& ix : indices) {
            s->own.push_back(std::make_unique<OsmIndexReader>(ix, per_reader_cache));
            s->ptrs.push_back(s->own.back().get());
        }
        return s;
    };
    const auto give = [&](std::unique_ptr<ReaderSet> s) {
        std::lock_guard<std::mutex> lock(mu);
        idle.push_back(std::move(s));
    };

    struct Outcome {
        bool empty = true;
        std::vector<std::uint8_t> body;
    };
    const auto produce = [&](std::size_t i) -> Outcome {
        auto set = take();
        auto tile = osm_index_clip(set->ptrs, keys[i]);
        give(std::move(set));
        if (!tile) throw std::runtime_error("osm index import: " + tile.error().message);
        Outcome o;
        if (tile->data.nodes.empty() && tile->data.ways.empty() && tile->data.relations.empty()) return o;
        const Result<TileBody> body = encode_src_osm(*tile);
        if (!body) throw std::runtime_error("osm: encode_src_osm: " + body.error().message);
        const Result<std::vector<std::uint8_t>> enc = encode_body(*body);
        if (!enc) throw std::runtime_error("osm: encode_body: " + enc.error().message);
        o.empty = false;
        o.body = *enc;
        return o;
    };
    const auto consume = [&](std::size_t i, Outcome&& o) {
        if (o.empty) {
            ++report.tiles_empty;
            return;
        }
        ++report.tiles_written;
        TileHeader h;
        h.layer = std::string(kSrcOsmLayer);
        h.layer_version = kSrcOsmEncodingVersion;
        h.key = keys[i];
        h.datum = VerticalDatum::None;
        const Result<void> r = sink.put(h.layer, keys[i], h, o.body);
        if (!r) throw std::runtime_error("osm: sink.put: " + r.error().message);
    };
    try {
        ordered_for(keys.size(), static_cast<int>(jobs), produce, consume);
    } catch (const std::exception& e) {
        return make_error(ErrorCode::Io, std::string("osm index import: ") + e.what());
    }
    report.wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return report;
}

} // namespace g2m::import
