# Roads overview (g2m.roads.overview, map release)

| | |
|---|---|
| Layer | `g2m.roads.overview` v1, encoding 14 ([../formats/roads_overview.md](../formats/roads_overview.md)), levels 4, 5, 6, input `g2m.src.osm`, coverage follows `src.osm` |
| Release | the **map release** (decision G2M-040 A), same scope rules as [places.md](places.md): `ordered(..., include_places, include_roads_overview)` returns exactly the requested subset of `{places, roads.overview}`; `g2m_tiler bake --layers g2m.places,g2m.roads.overview` (either alone or both together; any other layer in the same bake is refused). Part B: `TerrainServiceConfig::layers.places / roads_overview` and `TerrainService::places(key, priority)` / `roads_overview(key, priority)` |
| Derivation | directly from the 16 / 64 / 256 level-2 `src.osm` tiles under the target: listed ways deduplicated by id (every tile holds the complete way), junction nodes counted over the window, ways clipped to the closed tile square with canonical cut points, Douglas-Peucker per piece with piece ends and junctions fixed |
| Determinism | pieces sorted by (way id, piece); nothing depends on input node order or thread count (test) |
| Config hash | `g2m.roads.overview/1 enc=1 clip=closed-square-canonical-cut-points simplify=dp-fixed-ends-cuts-junctions order=way-id-piece window=level2-descendants-src.osm rules=<sha256 of data/roads_overview_rules/default.json>` |
| Absent layer | `TerrainService::places()` / `roads_overview()` answer Failed at once on a release without the layer, like `fields()` and `soil()`; the Failed-vs-Absent inconsistency of the other layers is not widened |
| Not done | no road-class styling data, no bridges / tunnels flags, no names for unnamed ways from relations, no merging of the two directions of a dual carriageway |
| Tests | `tests/layer/test_roads_overview.cpp` (recorded sabotage lines printed), `tests/world/test_terrain_service.cpp` "a map-only release serves places and roads.overview", hidden real-data case with `G2M_PLACES_SOURCE` / `_SCOPE` / `_DERIVED` / `_RID` |
