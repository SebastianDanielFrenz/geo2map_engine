// g2m.places tile body (encode / decode / validate), layer descriptor and config text. See g2m/layer/places_tile.h and
// docs/formats/places.md.
#include "g2m/layer/places_tile.h"
#include "g2m/core/bytes.h"
#include "g2m/core/hash.h"
#include <algorithm>
#include <limits>

namespace g2m {
namespace {
Error bad(const std::string& message) { return make_error(ErrorCode::Malformed, "places: " + message); }
std::int64_t size_mm(const TileKey& key) { return key.size_m() * 1000; }
}

bool places_valid_utf8(std::string_view s) {
    std::size_t i = 0;
    while (i < s.size()) {
        const auto c = static_cast<unsigned char>(s[i]);
        if (c < 0x80) { ++i; continue; }
        std::size_t n = 0; std::uint32_t cp = 0, min = 0;
        if ((c & 0xE0) == 0xC0) { n = 1; cp = c & 0x1F; min = 0x80; }
        else if ((c & 0xF0) == 0xE0) { n = 2; cp = c & 0x0F; min = 0x800; }
        else if ((c & 0xF8) == 0xF0) { n = 3; cp = c & 0x07; min = 0x10000; }
        else return false;
        if (i + n >= s.size()) return false;   // needs n continuation bytes after index i
        for (std::size_t k = 1; k <= n; ++k) {
            const auto d = static_cast<unsigned char>(s[i + k]);
            if ((d & 0xC0) != 0x80) return false;
            cp = (cp << 6) | (d & 0x3F);
        }
        if (cp < min || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return false;
        i += n + 1;
    }
    return true;
}

Result<void> validate_places_tile(const PlacesTile& tile) {
    if (!tile.key.valid() || tile.key.level < kPlacesMinLevel || tile.key.level > kPlacesMaxLevel) return bad("level 4..6 key required");
    if (tile.places.size() > kPlacesMaxPerTile) return make_error(ErrorCode::LimitExceeded, "places: record count");
    const std::int64_t size = size_mm(tile.key);
    const PlaceRecord* previous = nullptr;
    for (const auto& p : tile.places) {
        if (previous && !(previous->osm_id < p.osm_id)) return bad("records not strictly ascending by node id");
        previous = &p;
        if (p.x_mm < 0 || p.y_mm < 0 || p.x_mm >= size || p.y_mm >= size) return bad("position outside the tile");
        if (p.kind > kPlacesKindMax || p.rank > kPlacesKindMax) return bad("kind or rank out of range");
        if (p.name.empty() && p.name_de.empty() && p.name_en.empty()) return bad("record without a name");
        for (const std::string* s : {&p.name, &p.name_de, &p.name_en}) {
            if (s->size() > kPlacesMaxName) return bad("name too long");
            if (!places_valid_utf8(*s)) return bad("name is not UTF-8");
        }
    }
    return {};
}

Result<TileBody> encode_places(const PlacesTile& tile) {
    const auto valid = validate_places_tile(tile); if (!valid) return valid.error();
    ByteWriter meta, ids, attrs, pos, names;
    std::int64_t previous = 0;
    for (std::size_t i = 0; i < tile.places.size(); ++i) {
        const auto& p = tile.places[i];
        if (i == 0) ids.svarint(p.osm_id); else ids.varint(static_cast<std::uint64_t>(p.osm_id) - static_cast<std::uint64_t>(previous));
        previous = p.osm_id;
        attrs.u8(p.kind); attrs.u8(p.rank); attrs.varint(p.population);
        pos.varint(static_cast<std::uint32_t>(p.x_mm)); pos.varint(static_cast<std::uint32_t>(p.y_mm));
        for (const std::string* s : {&p.name, &p.name_de, &p.name_en}) { names.varint(s->size()); names.bytes(s->data(), s->size()); }
    }
    meta.u32(static_cast<std::uint32_t>(tile.places.size()));
    TileBody body;
    body.encoding = static_cast<std::uint16_t>(LayerEncoding::Places);
    body.encoding_version = kPlacesEncodingVersion;
    body.sections.push_back(Section{places::kMeta, SectionCodec::None, meta.take()});
    body.sections.push_back(Section{places::kIds, SectionCodec::Zstd, ids.take()});
    body.sections.push_back(Section{places::kAttrs, SectionCodec::Zstd, attrs.take()});
    body.sections.push_back(Section{places::kPos, SectionCodec::Zstd, pos.take()});
    body.sections.push_back(Section{places::kNames, SectionCodec::Zstd, names.take()});
    return body;
}

Result<PlacesTile> decode_places(const TileBody& body, const TileKey& key) {
    if (body.encoding != static_cast<std::uint16_t>(LayerEncoding::Places)) return make_error(ErrorCode::Unsupported, "not a places body");
    if (body.encoding_version != kPlacesEncodingVersion) return make_error(ErrorCode::Unsupported, "places: encoding version");
    if (body.sections.size() != 5) return bad("sections");
    const Section* s[5] = {body.find(places::kMeta), body.find(places::kIds), body.find(places::kAttrs), body.find(places::kPos), body.find(places::kNames)};
    for (auto* x : s) if (!x) return bad("sections");
    ByteReader meta(s[0]->data);
    const std::uint32_t n = meta.u32();
    if (!meta.ok()) return make_error(ErrorCode::Truncated, "places: meta truncated");
    if (!meta.at_end()) return bad("meta has trailing bytes");
    if (n > kPlacesMaxPerTile) return make_error(ErrorCode::LimitExceeded, "places: record count");
    // Every record costs at least one byte per column: reject a count a section cannot hold before reserving.
    if (n > s[1]->data.size() || std::size_t{n} * 3 > s[2]->data.size() || std::size_t{n} * 2 > s[3]->data.size() || std::size_t{n} * 3 > s[4]->data.size())
        return bad("section sizes");
    PlacesTile tile; tile.key = key; tile.places.resize(n);
    ByteReader ids(s[1]->data), attrs(s[2]->data), pos(s[3]->data), names(s[4]->data);
    std::int64_t id = 0;
    for (std::uint32_t i = 0; i < n; ++i) {
        auto& p = tile.places[i];
        if (i == 0) id = ids.svarint(); else {
            const std::uint64_t delta = ids.varint();
            if (delta == 0 || delta > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) || id > std::numeric_limits<std::int64_t>::max() - static_cast<std::int64_t>(delta))
                return bad("node id order or overflow");
            id += static_cast<std::int64_t>(delta);
        }
        p.osm_id = id;
        p.kind = attrs.u8(); p.rank = attrs.u8();
        const std::uint64_t population = attrs.varint();
        if (population > std::numeric_limits<std::uint32_t>::max()) return bad("population");
        p.population = static_cast<std::uint32_t>(population);
        const std::uint64_t x = pos.varint(), y = pos.varint();
        if (x > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max()) || y > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max())) return bad("position");
        p.x_mm = static_cast<std::int32_t>(x); p.y_mm = static_cast<std::int32_t>(y);
        for (std::string* str : {&p.name, &p.name_de, &p.name_en}) {
            const std::uint64_t len = names.varint();
            if (!names.ok() || len > kPlacesMaxName) return bad("name length");
            *str = std::string(names.string(static_cast<std::size_t>(len)));
        }
        if (!ids.ok() || !attrs.ok() || !pos.ok() || !names.ok()) return make_error(ErrorCode::Truncated, "places: truncated column");
    }
    if (!ids.at_end() || !attrs.at_end() || !pos.at_end() || !names.at_end()) return bad("trailing bytes in a column");
    const auto valid = validate_places_tile(tile); if (!valid) return valid.error();
    return tile;
}

LayerDesc places_desc() {
    return {{std::string(kPlacesLayer), 1}, LayerKind::Baked, static_cast<std::uint16_t>(LayerEncoding::Places), kPlacesEncodingVersion,
        level_bit(4) | level_bit(5) | level_bit(6), {std::string(kSrcOsmLayer)},
        "place nodes (city, town, village, suburb, hamlet) with name, kind, rank and population, owned by the tile that holds their position"};
}

std::string places_config_text() {
    const auto& rules = builtin_places_rules();
    return "g2m.places/1 enc=1 owner=position-in-square-mm window=level2-descendants-src.osm records=sorted-by-node-id"
           " rules=" + to_hex(std::span<const std::uint8_t>(rules.content_sha256.data(), rules.content_sha256.size()));
}
ContentHash PlacesDeriver::config_hash() const { return Sha256::of(places_config_text()); }
} // namespace g2m
