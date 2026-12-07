// g2m.roads.overview rules as data (data/roads_overview_rules/default.json), embedded at build time: the road classes the
// overview layer serves, the highest tile level that still lists each class, the OSM highway values that map to a class and
// the Douglas-Peucker tolerance per tile level. The file's SHA-256 enters the layer's config hash.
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
inline constexpr int kRoadsOverviewMinLevel = 4, kRoadsOverviewMaxLevel = 6;
inline constexpr std::uint8_t kRoadsOverviewClassMax = 15;   // class ids are 0..15
inline constexpr std::int32_t kRoadsOverviewMaxToleranceMm = 100000;
struct RoadsOverviewClass {
    std::string name;
    std::uint8_t id = 0;           // the encoded class byte, append-only
    std::int32_t max_level = 0;    // listed in tiles of level <= max_level
    friend bool operator==(const RoadsOverviewClass&, const RoadsOverviewClass&) = default;
};
struct RoadsOverviewHighway {
    std::string highway;           // OSM highway=* value
    std::uint8_t class_id = 0;
    friend bool operator==(const RoadsOverviewHighway&, const RoadsOverviewHighway&) = default;
};
struct RoadsOverviewRules {
    std::vector<RoadsOverviewClass> classes;     // ascending id
    std::vector<RoadsOverviewHighway> highways;  // file order
    std::int32_t tolerance_mm[3] = {0, 0, 0};    // simplification tolerance of levels 4, 5, 6
    ContentHash content_sha256{};
    const RoadsOverviewHighway* find_highway(std::string_view value) const;
    const RoadsOverviewClass* find_class(std::uint8_t id) const;
    std::int32_t tolerance_for_level(int level) const { return tolerance_mm[level - kRoadsOverviewMinLevel]; }
    friend bool operator==(const RoadsOverviewRules&, const RoadsOverviewRules&) = default;
};
// Strict: unknown keys, wrong types, out-of-range numbers, duplicate names / ids / highway values and a highway naming an
// unknown class are rejected with the key path.
Result<RoadsOverviewRules> load_roads_overview_rules(std::span<const std::byte> bytes);
std::span<const std::byte> builtin_roads_overview_rules_bytes();
const RoadsOverviewRules& builtin_roads_overview_rules();
} // namespace g2m
