// g2m.roads.overview tile body (encode / decode / validate), layer descriptor and config text. See
// g2m/layer/roads_overview_tile.h and docs/formats/roads_overview.md.
#include "g2m/layer/roads_overview_tile.h"
#include "g2m/core/bytes.h"
#include "g2m/core/hash.h"
#include "g2m/layer/places_tile.h"   // places_valid_utf8
#include <algorithm>
#include <limits>

namespace g2m {
namespace {
Error bad(const std::string& message) { return make_error(ErrorCode::Malformed, "roads.overview: " + message); }
}

Result<void> validate_roads_overview_tile(const RoadsOverviewTile& tile) {
    if (!tile.key.valid() || tile.key.level < kRoadsOverviewMinLevel || tile.key.level > kRoadsOverviewMaxLevel) return bad("level 4..6 key required");
    if (tile.pieces.size() > kRoadsOverviewMaxPieces) return make_error(ErrorCode::LimitExceeded, "roads.overview: piece count");
    const std::int64_t size = tile.key.size_m() * 1000;
    std::size_t total = 0;
    const RoadsOverviewPiece* previous = nullptr;
    for (const auto& p : tile.pieces) {
        if (previous && !(previous->way_id < p.way_id || (previous->way_id == p.way_id && previous->piece < p.piece))) return bad("pieces not strictly ascending by (way id, piece)");
        previous = &p;
        if (p.cls > kRoadsOverviewClassMax) return bad("class out of range");
        if (p.points.size() < 2) return bad("piece with fewer than 2 points");
        total += p.points.size();
        if (total > kRoadsOverviewMaxPoints) return make_error(ErrorCode::LimitExceeded, "roads.overview: point count");
        for (const std::string* s : {&p.ref, &p.name}) {
            if (s->size() > kRoadsOverviewMaxString) return bad("string too long");
            if (!places_valid_utf8(*s)) return bad("string is not UTF-8");
        }
        for (std::size_t i = 0; i < p.points.size(); ++i) {
            const auto& pt = p.points[i];
            if (pt.x < 0 || pt.y < 0 || pt.x > size || pt.y > size) return bad("point outside the tile");
            if (i > 0 && pt == p.points[i - 1]) return bad("equal neighbouring points");
        }
    }
    return {};
}

Result<TileBody> encode_roads_overview(const RoadsOverviewTile& tile) {
    const auto valid = validate_roads_overview_tile(tile); if (!valid) return valid.error();
    ByteWriter meta, ids, attrs, counts, xy, strings;
    std::int64_t previous_way = 0; std::size_t total = 0;
    for (std::size_t i = 0; i < tile.pieces.size(); ++i) {
        const auto& p = tile.pieces[i];
        if (i == 0) ids.svarint(p.way_id); else ids.svarint(p.way_id - previous_way);
        ids.varint(p.piece);
        previous_way = p.way_id;
        attrs.u8(p.cls);
        counts.varint(p.points.size());
        total += p.points.size();
        xy.varint(static_cast<std::uint64_t>(p.points[0].x)); xy.varint(static_cast<std::uint64_t>(p.points[0].y));
        for (std::size_t k = 1; k < p.points.size(); ++k) { xy.svarint(p.points[k].x - p.points[k - 1].x); xy.svarint(p.points[k].y - p.points[k - 1].y); }
        for (const std::string* s : {&p.ref, &p.name}) { strings.varint(s->size()); strings.bytes(s->data(), s->size()); }
    }
    meta.u32(static_cast<std::uint32_t>(tile.pieces.size()));
    meta.u32(static_cast<std::uint32_t>(total));
    TileBody body;
    body.encoding = static_cast<std::uint16_t>(LayerEncoding::RoadsOverview);
    body.encoding_version = kRoadsOverviewEncodingVersion;
    body.sections.push_back(Section{roads_overview::kMeta, SectionCodec::None, meta.take()});
    body.sections.push_back(Section{roads_overview::kIds, SectionCodec::Zstd, ids.take()});
    body.sections.push_back(Section{roads_overview::kAttrs, SectionCodec::Zstd, attrs.take()});
    body.sections.push_back(Section{roads_overview::kCounts, SectionCodec::Zstd, counts.take()});
    body.sections.push_back(Section{roads_overview::kXy, SectionCodec::Zstd, xy.take()});
    body.sections.push_back(Section{roads_overview::kStrings, SectionCodec::Zstd, strings.take()});
    return body;
}

Result<RoadsOverviewTile> decode_roads_overview(const TileBody& body, const TileKey& key) {
    if (body.encoding != static_cast<std::uint16_t>(LayerEncoding::RoadsOverview)) return make_error(ErrorCode::Unsupported, "not a roads.overview body");
    if (body.encoding_version != kRoadsOverviewEncodingVersion) return make_error(ErrorCode::Unsupported, "roads.overview: encoding version");
    if (body.sections.size() != 6) return bad("sections");
    const Section* s[6] = {body.find(roads_overview::kMeta), body.find(roads_overview::kIds), body.find(roads_overview::kAttrs),
                           body.find(roads_overview::kCounts), body.find(roads_overview::kXy), body.find(roads_overview::kStrings)};
    for (auto* x : s) if (!x) return bad("sections");
    ByteReader meta(s[0]->data);
    const std::uint32_t n = meta.u32(), total = meta.u32();
    if (!meta.ok()) return make_error(ErrorCode::Truncated, "roads.overview: meta truncated");
    if (!meta.at_end()) return bad("meta has trailing bytes");
    if (n > kRoadsOverviewMaxPieces || total > kRoadsOverviewMaxPoints) return make_error(ErrorCode::LimitExceeded, "roads.overview: counts");
    if (std::size_t{n} * 2 > s[1]->data.size() || n > s[2]->data.size() || n > s[3]->data.size() || std::size_t{total} * 2 > s[4]->data.size() ||
        std::size_t{n} * 2 > s[5]->data.size() || total < std::size_t{n} * 2) return bad("section sizes");
    RoadsOverviewTile tile; tile.key = key; tile.pieces.resize(n);
    ByteReader ids(s[1]->data), attrs(s[2]->data), counts(s[3]->data), xy(s[4]->data), strings(s[5]->data);
    std::int64_t way = 0; std::size_t points_seen = 0;
    for (std::uint32_t i = 0; i < n; ++i) {
        auto& p = tile.pieces[i];
        const std::int64_t delta = ids.svarint();
        if (i == 0) way = delta;
        else {
            if (delta < 0 || (delta > 0 && way > std::numeric_limits<std::int64_t>::max() - delta)) return bad("way id order or overflow");
            way += delta;
        }
        p.way_id = way;
        const std::uint64_t piece = ids.varint();
        if (piece > std::numeric_limits<std::uint32_t>::max()) return bad("piece index");
        p.piece = static_cast<std::uint32_t>(piece);
        p.cls = attrs.u8();
        const std::uint64_t count = counts.varint();
        if (!counts.ok() || count < 2 || count > total - points_seen) return bad("point count");
        points_seen += static_cast<std::size_t>(count);
        p.points.resize(static_cast<std::size_t>(count));
        const std::uint64_t x0 = xy.varint(), y0 = xy.varint();
        if (x0 > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max()) * 4 || y0 > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max()) * 4) return bad("position");
        p.points[0] = {static_cast<std::int64_t>(x0), static_cast<std::int64_t>(y0)};
        for (std::size_t k = 1; k < p.points.size(); ++k) {
            const std::int64_t dx = xy.svarint(), dy = xy.svarint();
            if (!xy.ok()) return make_error(ErrorCode::Truncated, "roads.overview: truncated column");
            p.points[k] = {p.points[k - 1].x + dx, p.points[k - 1].y + dy};
            if (std::abs(p.points[k].x) > (std::int64_t{1} << 40) || std::abs(p.points[k].y) > (std::int64_t{1} << 40)) return bad("position");
        }
        for (std::string* str : {&p.ref, &p.name}) {
            const std::uint64_t len = strings.varint();
            if (!strings.ok() || len > kRoadsOverviewMaxString) return bad("string length");
            *str = std::string(strings.string(static_cast<std::size_t>(len)));
        }
        if (!ids.ok() || !attrs.ok() || !counts.ok() || !xy.ok() || !strings.ok()) return make_error(ErrorCode::Truncated, "roads.overview: truncated column");
    }
    if (points_seen != total) return bad("point total");
    if (!ids.at_end() || !attrs.at_end() || !counts.at_end() || !xy.at_end() || !strings.at_end()) return bad("trailing bytes in a column");
    const auto valid = validate_roads_overview_tile(tile); if (!valid) return valid.error();
    return tile;
}

LayerDesc roads_overview_desc() {
    return {{std::string(kRoadsOverviewLayer), 1}, LayerKind::Baked, static_cast<std::uint16_t>(LayerEncoding::RoadsOverview), kRoadsOverviewEncodingVersion,
        level_bit(4) | level_bit(5) | level_bit(6), {std::string(kSrcOsmLayer)},
        "simplified road centre lines per tile (motorway ... residential by level), clipped to the tile square, with class, ref and name"};
}

std::string roads_overview_config_text() {
    const auto& rules = builtin_roads_overview_rules();
    return "g2m.roads.overview/1 enc=1 clip=closed-square-canonical-cut-points simplify=dp-fixed-ends-cuts-junctions order=way-id-piece"
           " window=level2-descendants-src.osm rules=" + to_hex(std::span<const std::uint8_t>(rules.content_sha256.data(), rules.content_sha256.size()));
}
ContentHash RoadsOverviewDeriver::config_hash() const { return Sha256::of(roads_overview_config_text()); }
} // namespace g2m
