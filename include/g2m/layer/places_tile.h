// g2m.places: the place points (OSM place=* nodes) of a map-release tile (docs/formats/places.md, docs/pipeline/places.md).
//
// A tile of level 4, 5 or 6 (4096 / 8192 / 16384 m) lists every served place node whose position lies inside its square.
// Ownership is the square alone: a node belongs to exactly one tile of a level (floor of its projected UTM position, in the
// tile's zone, divided by the tile size), so a game that merges the tiles of one level never sees a place twice. Which
// kinds a level lists comes from data/places_rules/default.json (PlacesRules). Records are sorted by OSM node id.
#pragma once
#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/deriver.h"
#include "g2m/layer/places_rules.h"
#include "g2m/layer/tile_container.h"
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {
inline constexpr std::string_view kPlacesLayer = "g2m.places";
inline constexpr std::uint16_t kPlacesEncodingVersion = 1;
inline constexpr std::size_t kPlacesMaxPerTile = 200000, kPlacesMaxName = 1024;

struct PlaceRecord {
    std::int64_t osm_id = 0;        // the OSM node id
    std::int32_t x_mm = 0;          // easting offset from the tile's south-west corner, millimetres, [0, size)
    std::int32_t y_mm = 0;          // northing offset likewise
    std::uint8_t kind = 0;          // PlaceKindRules::id
    std::uint8_t rank = 0;          // PlaceKindRules::rank (0 = most important)
    std::uint32_t population = 0;   // the population=* tag when it is plain digits, else 0
    std::string name;               // name=*, UTF-8 as in OSM ("" when absent)
    std::string name_de;            // name:de=*
    std::string name_en;            // name:en=*
    friend bool operator==(const PlaceRecord&, const PlaceRecord&) = default;
};
struct PlacesTile {
    TileKey key;                    // level 4..6
    std::vector<PlaceRecord> places;   // strictly ascending osm_id; at least one of the three names non-empty
    friend bool operator==(const PlacesTile&, const PlacesTile&) = default;
};
// True for well-formed UTF-8 (no overlong forms, no surrogates, nothing above U+10FFFF).
bool places_valid_utf8(std::string_view text);
Result<void> validate_places_tile(const PlacesTile& tile);
Result<TileBody> encode_places(const PlacesTile& tile);
Result<PlacesTile> decode_places(const TileBody& body, const TileKey& key);

namespace places {
inline constexpr std::uint16_t kMeta = 1, kIds = 2, kAttrs = 3, kPos = 4, kNames = 5;
}

LayerDesc places_desc();
std::string places_config_text();

// g2m.places: the tile's level-2 g2m.src.osm descendants (4^(level-2) of them, absent ones contribute nothing); every node
// with a served place=* and a name is looked up in the tile that holds it, deduplicated by node id (the halo repeats
// nodes), and kept when its projected position lies in the target's square and its kind is listed at the target's level.
class PlacesDeriver final : public IDeriver {
public:
    PlacesDeriver() : desc_(places_desc()) {}
    const LayerDesc& output() const override { return desc_; }
    ContentHash config_hash() const override;
    std::vector<InputTileRef> inputs_for(const TileKey& target) const override;
    Result<DeriveResult> derive(const DeriveRequest& request) const override;
private:
    LayerDesc desc_;
};
} // namespace g2m
