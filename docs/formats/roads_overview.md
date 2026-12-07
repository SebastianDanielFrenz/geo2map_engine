# g2m.roads.overview (encoding 14, version 1)

Simplified road centre lines of the **map release** (decision G2M-040 A), one tile per level 4, 5, 6 (4096 / 8192 / 16384 m squares), for the
fullscreen map. Code: `g2m/layer/roads_overview_tile.h`, `src/layer/roads_overview_tile.cpp`, `derive_roads_overview.cpp`; rules
`data/roads_overview_rules/default.json` (`roads_overview_rules.h`). Pipeline notes: [../pipeline/roads_overview.md](../pipeline/roads_overview.md).

## Body (TileBody, encoding 14, encoding version 1)

Sections strictly ascending by type, all canonical (a decoder re-validates and rejects anything else):

| Type | Codec | Content |
|---|---|---|
| 1 meta | none | `u32` piece count `n` (<= 500000), `u32` total point count (<= 4000000), nothing after |
| 2 ids | zstd | per piece: `svarint` OSM way id (first absolute, then the difference to the previous, >= 0), `varint` piece index |
| 3 attrs | zstd | per piece `u8` class (0..15, `classes[].id` of the rules) |
| 4 counts | zstd | per piece `varint` point count (>= 2) |
| 5 xy | zstd | per piece: first point `varint x`, `varint y` (mm from the tile's SW corner), then per further point `svarint dx`, `svarint dy` |
| 6 strings | zstd | per piece two strings `ref`, `name`: `varint` byte length (<= 1024) + UTF-8 bytes, length 0 = absent |

Pieces are strictly ascending by (way id, piece index). Points satisfy `0 <= x, y <= size_m * 1000` (the closed square); consecutive points differ.
Strings are valid UTF-8 (anything else is stored as absent by the deriver). An empty tile is legal.

## Content

* A **piece** is the part of one OSM way inside the tile, in way order; a way that leaves and re-enters makes pieces 0, 1, ...
* Classes by level come from the rules: `max_level` is the highest tile level that still lists the class (motorway, trunk, primary 6; secondary,
  tertiary 5; minor = unclassified, residential = residential + living_street 4). A `*_link` shares its parent class. Ways with `area=yes` and every
  highway value not in the rules (service, track, footway, ...) are not listed.
* **Seams**: the way's original segments are clipped to the tile's CLOSED square. A segment's cut point on a border is computed from the segment alone
  (canonical endpoint order on the cut axis, exact integer interpolation, round half up), so the tiles on both sides of a border compute the same
  point and the polylines meet exactly. A piece lying wholly on a tile's top or right border belongs to the neighbour and is dropped here.
* **Simplification**: Douglas-Peucker inside the tile, tolerance per level from the rules (3 m / 8 m / 20 m), exact integer cross product with one
  deterministic double comparison. Fixed (never dropped): piece end points (cut points, way ends) and every junction node - a node used by two or
  more listed ways of the window, or twice by one. Every junction inside the tile has all its ways in the window, so the decision is identical in
  the neighbouring tile.

## Rules file (`g2m.roads_overview_rules/1`)

`{"format", "source", "tolerance_mm": {"level4","level5","level6"}, "classes": [{"name","id","max_level"}], "highways": [{"highway","class"}]}`. Strict:
unknown keys, duplicate class names / ids / highway values, ids above 15, `max_level` outside 4..6, tolerances outside 0..100000 mm, a highway naming
an unknown class or trailing bytes are rejected at load. The file's SHA-256 is part of the layer's config hash.
