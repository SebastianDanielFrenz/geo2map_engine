// g2m.places deriver: place nodes of the level-2 g2m.src.osm descendants of a level 4..6 target. See g2m/layer/places_tile.h.
#include "g2m/layer/places_tile.h"
#include "g2m/core/cancel.h"
#include "g2m/core/geom/project.h"
#include "g2m/core/hash.h"
#include "g2m/layer/src_osm.h"
#include <algorithm>
#include <map>

namespace g2m {
namespace {
constexpr int kInputLevel = 2;

Result<void> check_header(const InputTile& in) {
    if (in.header->key != in.ref.key || in.header->layer != in.ref.layer || in.header->layer_version != 1 ||
        in.header->body_size != in.body.size() || in.header->body_hash != content_hash(in.body))
        return make_error(ErrorCode::Malformed, "places: source header mismatch");
    return {};
}
// Plain decimal digits only (no sign, separators, units or ranges); anything else or above uint32 is "unknown" = 0.
std::uint32_t parse_population(std::string_view text) {
    if (text.empty() || text.size() > 10) return 0;
    std::uint64_t value = 0;
    for (const char c : text) { if (c < '0' || c > '9') return 0; value = value * 10 + static_cast<std::uint64_t>(c - '0'); }
    return value > 0xFFFFFFFFull ? 0 : static_cast<std::uint32_t>(value);
}
std::string clean_name(std::optional<std::string_view> v) {
    if (!v || v->empty() || v->size() > kPlacesMaxName || !places_valid_utf8(*v)) return {};
    return std::string(*v);
}
}


std::vector<InputTileRef> PlacesDeriver::inputs_for(const TileKey& target) const {
    std::vector<InputTileRef> result;
    if (!target.valid() || target.level < kPlacesMinLevel || target.level > kPlacesMaxLevel) return result;
    const int span = 1 << (target.level - kInputLevel);
    result.reserve(static_cast<std::size_t>(span) * span);
    for (int dy = 0; dy < span; ++dy) for (int dx = 0; dx < span; ++dx) {
        TileKey key = target; key.level = kInputLevel;
        key.x = target.x * span + dx; key.y = target.y * span + dy;
        if (key.valid()) result.push_back({std::string(kSrcOsmLayer), key});
    }
    std::sort(result.begin(), result.end());
    return result;
}

Result<DeriveResult> PlacesDeriver::derive(const DeriveRequest& request) const {
    if (cancel_requested()) return cancelled_error();
    const TileKey& target = request.target;
    if (!target.valid() || target.level < kPlacesMinLevel || target.level > kPlacesMaxLevel)
        return make_error(ErrorCode::InvalidArgument, "places: level 4..6 target required");
    const auto expected = inputs_for(target);
    if (request.inputs.size() != expected.size()) return make_error(ErrorCode::InvalidArgument, "places: incomplete dependency set");
    const auto& rules = builtin_places_rules();
    const geo::Utm utm(geo::kGRS80);
    const std::int64_t size_mm = target.size_m() * 1000;
    const std::int64_t west = target.min_easting() * 1000, south = target.min_northing() * 1000;
    // Ordered by node id: the halo repeats a node in neighbouring inputs, the map keeps the first (identical) copy.
    std::map<std::int64_t, PlaceRecord> found;
    std::size_t bytes = 0;
    for (std::size_t i = 0; i < request.inputs.size(); ++i) {
        const auto& input = request.inputs[i];
        if (!(input.ref == expected[i])) return make_error(ErrorCode::Malformed, "places: unexpected dependency");
        if (!input.header) {
            if (!input.body.empty()) return make_error(ErrorCode::Malformed, "places: absent input has bytes");
            continue;
        }
        if (input.body.size() > kMaxBodyRawSize - bytes) return make_error(ErrorCode::LimitExceeded, "places: input byte budget");
        bytes += input.body.size();
        if (const auto ok = check_header(input); !ok) return ok.error();
        const auto body = decode_body(input.body); if (!body) return body.error();
        const auto tile = decode_src_osm(*body); if (!tile) return tile.error();
        const osm::OsmData& d = tile->data;
        for (const auto& node : d.nodes) {
            if (node.tags_count == 0 || found.count(node.id)) continue;
            const auto tags = d.tags_of(node);
            const auto place = d.tag(tags, "place"); if (!place) continue;
            const PlaceKindRules* kind = rules.find(*place);
            if (!kind || target.level > kind->max_level) continue;
            PlaceRecord r;
            r.name = clean_name(d.tag(tags, "name"));
            r.name_de = clean_name(d.tag(tags, "name:de"));
            r.name_en = clean_name(d.tag(tags, "name:en"));
            if (r.name.empty() && r.name_de.empty() && r.name_en.empty()) continue;
            const auto p = geom::project_e7_to_mm(utm, target.zone, node.lat, node.lon);
            if (!p) continue;
            const std::int64_t x = p->x - west, y = p->y - south;
            if (x < 0 || y < 0 || x >= size_mm || y >= size_mm) continue;   // another tile owns it
            r.osm_id = node.id; r.x_mm = static_cast<std::int32_t>(x); r.y_mm = static_cast<std::int32_t>(y);
            r.kind = kind->id; r.rank = kind->rank;
            if (const auto pop = d.tag(tags, "population")) r.population = parse_population(*pop);
            found.emplace(node.id, std::move(r));
        }
    }
    PlacesTile out; out.key = target;
    out.places.reserve(found.size());
    for (auto& [id, r] : found) out.places.push_back(std::move(r));
    const auto body = encode_places(out); if (!body) return body.error();
    auto encoded = encode_body(*body); if (!encoded) return encoded.error();
    return DeriveResult{std::move(*encoded), VerticalDatum::None, 0};
}
} // namespace g2m
