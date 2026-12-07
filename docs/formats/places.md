# g2m.places (encoding 13, version 1)

Place points of the **map release** (decision G2M-040 A): one tile per level 4, 5 and 6 (4096 / 8192 / 16384 m squares), listing the
OSM `place=*` nodes whose position lies inside the tile. Code: `g2m/layer/places_tile.h`, `src/layer/places_tile.cpp`,
`derive_places.cpp`; rules `data/places_rules/default.json` (`places_rules.h`). Pipeline notes: [../pipeline/places.md](../pipeline/places.md).

## Body (TileBody, encoding 13, encoding version 1)

Sections strictly ascending by type, all canonical (a decoder re-validates and rejects anything else):

| Type | Codec | Content |
|---|---|---|
| 1 meta | none | `u32` record count `n` (<= 200000), nothing after it |
| 2 ids | zstd | first record `svarint` OSM node id, then `varint` deltas, strictly positive (ids strictly ascending) |
| 3 attrs | zstd | per record `u8 kind`, `u8 rank` (both 0..15), `varint population` (0 = unknown) |
| 4 pos | zstd | per record `varint x_mm`, `varint y_mm`: millimetres east / north of the tile's south-west corner, `0 <= v < size_m * 1000` |
| 5 names | zstd | per record three strings `name`, `name:de`, `name:en`, each `varint byte length` + UTF-8 bytes (length 0 = absent, at most 1024) |

A record has at least one non-empty name. All strings are valid UTF-8 (no overlong forms, no surrogates, nothing above U+10FFFF).
Records are sorted ascending by OSM node id; there is no other order. An empty tile (n = 0) is legal.

## Ownership and filtering

* A node belongs to exactly one tile of a level: its UTM position (the target tile's zone, `geom::project_e7_to_mm`, floor to mm) lies in
  the half-open square `[west, west + size) x [south, south + size)`. The 1e-7 degree OSM grid is about 1 cm, so a place within a
  centimetre of an edge sits on whichever side its stored coordinate projects to; it is never in two tiles.
* `kind` / `rank` come from the rules file: `place` value -> `id`, `rank` (0 = most important, 15 = least), `max_level` (the highest
  tile level that still lists the kind: city, town 6; village 5; suburb, hamlet 4). A node whose `place` value is not in the rules is not listed.
* `population` is the `population=*` tag when it is plain decimal digits and fits `uint32`, else 0. It is stored, it does not decide the rank.

## Rules file (`g2m.places_rules/1`)

`{"format": "g2m.places_rules/1", "source": "...", "kinds": [{"place": "city", "id": 0, "rank": 0, "max_level": 6}, ...]}`. Strict: unknown
keys, duplicate `place` or `id`, `id` / `rank` above 15, `max_level` outside 4..6, an empty kinds list, a wrong type or trailing bytes are rejected
at load. The file's SHA-256 is part of the layer's config hash (and so of the map release id).
