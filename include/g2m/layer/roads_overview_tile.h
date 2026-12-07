// g2m.roads.overview: simplified road centre lines of a map-release tile (docs/formats/roads_overview.md,
// docs/pipeline/roads_overview.md). Levels 4, 5, 6 (4096 / 8192 / 16384 m squares).
//
// Each record is one PIECE of one OSM way: the part of the way inside the tile, as a polyline in millimetres from the tile's
// south-west corner. A way that leaves and re-enters the tile makes several pieces (piece index 0, 1, ... in way order).
// Records are sorted by (way id, piece index). Which highway classes a level lists and the Douglas-Peucker tolerance per
// level come from data/roads_overview_rules/default.json.
//
// SEAMS. The way's ORIGINAL segments are clipped to the tile's closed square; the cut point of a segment on a tile border is
// computed from the segment alone (canonical endpoint order, integer arithmetic, round half up), so the two tiles that share
// the border compute the identical point. Simplification then runs inside the tile with the piece ends (cut points, way
// ends) and every junction node (a node used by two or more listed ways, or twice by one) fixed. A piece lying wholly on a
// tile's top or right border belongs to the neighbour (its bottom / left border) and is dropped here.
#pragma once
#include "g2m/core/geom/exact.h"
#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/layer/deriver.h"
#include "g2m/layer/osm_data.h"
#include "g2m/layer/roads_overview_rules.h"
#include "g2m/layer/tile_container.h"
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {
inline constexpr std::string_view kRoadsOverviewLayer = "g2m.roads.overview";
inline constexpr std::uint16_t kRoadsOverviewEncodingVersion = 1;
inline constexpr std::size_t kRoadsOverviewMaxPieces = 500000, kRoadsOverviewMaxPoints = 4000000, kRoadsOverviewMaxString = 1024;

struct RoadsOverviewPiece {
    std::int64_t way_id = 0;
    std::uint32_t piece = 0;           // 0, 1, ... within the way in this tile
    std::uint8_t cls = 0;              // RoadsOverviewClass::id
    std::string ref, name;             // ref=* and name=* (UTF-8, "" when absent)
    std::vector<geom::PointMm> points; // >= 2, millimetres from the tile SW corner, 0 <= v <= size, no equal neighbours
    friend bool operator==(const RoadsOverviewPiece&, const RoadsOverviewPiece&) = default;
};
struct RoadsOverviewTile {
    TileKey key;                       // level 4..6
    std::vector<RoadsOverviewPiece> pieces;   // strictly ascending (way_id, piece)
    friend bool operator==(const RoadsOverviewTile&, const RoadsOverviewTile&) = default;
};
Result<void> validate_roads_overview_tile(const RoadsOverviewTile& tile);
Result<TileBody> encode_roads_overview(const RoadsOverviewTile& tile);
Result<RoadsOverviewTile> decode_roads_overview(const TileBody& body, const TileKey& key);

namespace roads_overview {
inline constexpr std::uint16_t kMeta = 1, kIds = 2, kAttrs = 3, kCounts = 4, kXy = 5, kStrings = 6;

// The point where the segment a-b crosses the line x = x_line (axis 0) or y = y_line (axis 1): computed from the segment alone,
// endpoints taken in lexicographic order, exact rational with half-up rounding. Precondition: the segment spans the line
// (min <= line <= max on that axis, not parallel to it).
geom::PointMm cut_point(geom::PointMm a, geom::PointMm b, int axis, std::int64_t line);
// A closed axis-aligned rectangle in absolute millimetres.
struct ClipRect { std::int64_t w, s, e, n; bool has(geom::PointMm p) const { return p.x >= w && p.x <= e && p.y >= s && p.y <= n; } };
// The part of segment p-q inside the closed rectangle in p->q order (cut points via cut_point); false when it has no length inside.
bool clip_segment(geom::PointMm p, geom::PointMm q, const ClipRect& r, geom::PointMm& c0, geom::PointMm& c1);
// True when every point of the piece lies on the rectangle's top border, or every point on its right border: the neighbour tile (whose
// bottom / left border it is) owns such a piece and the builder drops it. A piece touching a border at only some points is kept.
bool owned_by_neighbour(std::span<const geom::PointMm> piece, const ClipRect& r);
// Douglas-Peucker on `points` with the entries flagged in `fixed` (same size, first and last must be flagged) kept; the
// distance test is exact integer arithmetic up to one double comparison (deterministic). Returns the kept points.
std::vector<geom::PointMm> simplify(std::span<const geom::PointMm> points, std::span<const std::uint8_t> fixed, std::int64_t tolerance_mm);
}

// The tile of `target` from the decoded src.osm data of the level-2 tiles under it. tolerance_override_mm >= 0 replaces the
// rules' tolerance (0 = no simplification; for measurements and tests).
Result<RoadsOverviewTile> build_roads_overview_tile(std::span<const osm::OsmData* const> data, const TileKey& target,
                                                    const RoadsOverviewRules& rules, std::int64_t tolerance_override_mm = -1);

LayerDesc roads_overview_desc();
std::string roads_overview_config_text();

// g2m.roads.overview: reads the level-2 g2m.src.osm descendants of the target (like g2m.places), coverage follows src.osm.
class RoadsOverviewDeriver final : public IDeriver {
public:
    RoadsOverviewDeriver() : desc_(roads_overview_desc()) {}
    const LayerDesc& output() const override { return desc_; }
    ContentHash config_hash() const override;
    std::vector<InputTileRef> inputs_for(const TileKey& target) const override;
    Result<DeriveResult> derive(const DeriveRequest& request) const override;
private:
    LayerDesc desc_;
};
} // namespace g2m
