// g2m.places rules as data (data/places_rules/default.json), embedded at build time like the rail rules: which place=* kinds
// the layer serves, each kind's rank (0 = most important) and the highest tile level that still lists it. The file's SHA-256
// enters the layer's config hash, so a change of any number is a new release id.
#pragma once
#include "g2m/core/result.h"
#include "g2m/layer/tile_container.h"
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {
inline constexpr int kPlacesMinLevel = 4, kPlacesMaxLevel = 6;   // the layer's tile levels
inline constexpr std::uint8_t kPlacesKindMax = 15;                // kind ids and ranks are 0..15
struct PlaceKindRules {
    std::string place;            // OSM value of place=*
    std::uint8_t id = 0;          // the encoded kind byte, append-only
    std::uint8_t rank = 0;        // 0 = most important
    std::int32_t max_level = 0;   // listed in tiles of level <= max_level (within kPlacesMinLevel..kPlacesMaxLevel)
    friend bool operator==(const PlaceKindRules&, const PlaceKindRules&) = default;
};
struct PlacesRules {
    std::vector<PlaceKindRules> kinds;   // ascending id
    ContentHash content_sha256{};        // of the file bytes
    const PlaceKindRules* find(std::string_view place) const;
    const PlaceKindRules* find_id(std::uint8_t id) const;
    friend bool operator==(const PlacesRules&, const PlacesRules&) = default;
};
// Strict: unknown keys, wrong types, out-of-range numbers and duplicate place values or ids are rejected with the key path.
Result<PlacesRules> load_places_rules(std::span<const std::byte> bytes);
std::span<const std::byte> builtin_places_rules_bytes();
const PlacesRules& builtin_places_rules();
} // namespace g2m
