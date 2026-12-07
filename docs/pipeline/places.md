# Places (g2m.places, map release)

| | |
|---|---|
| Layer | `g2m.places` v1, encoding 13 ([../formats/places.md](../formats/places.md)), levels 4, 5, 6, input `g2m.src.osm`, coverage follows `src.osm` |
| Release | the **map release** (decision G2M-040 A): same source scope as the drive release, layer set = map layers only. `BuiltinTerrainDerivers::ordered(..., include_places, include_roads_overview)` returns the requested subset of the map set `{places, roads.overview}` and nothing else; `bake --layers g2m.places` (alone or together with `g2m.roads.overview`; any other layer in the same bake is refused; see [roads_overview.md](roads_overview.md)); the raw source layers are in the manifest as for every local release |
| Derivation | direct from the 16 / 64 / 256 level-2 `src.osm` tiles under the target (the halo repeats nodes, deduplicated by node id in an ordered map); only nodes with `place=*`, a listed kind (rules `max_level >= target level`) and at least one valid name; owner = tile whose square holds the position |
| Determinism | output sorted by OSM node id, no unordered iteration; the bytes do not depend on input node order or thread count (test) |
| Config hash | `g2m.places/1 enc=1 owner=position-in-square-mm window=level2-descendants-src.osm records=sorted-by-node-id rules=<sha256 of data/places_rules/default.json>` (`places_config_text()`) |
| Absent layer | a release without the layer answers like every other layer not in its manifest (the server's usual unknown-layer answer); the Failed-vs-Absent inconsistency of the other layers is not widened |
| Not done | no typed `TerrainService` ticket yet (server path only), no place polygons (`place=*` ways/relations), no population-driven rank |
| Tests | `tests/layer/test_places.cpp` (recorded sabotage lines printed), hidden real-data case with `G2M_PLACES_STORE` |

## Map release opt-in and errors

`LayerOptIn::places` / `roads_overview` select a map-only release. Combining either with a terrain opt-in (`roads`, `geometry`,
`carved`, `classes`, `rail`, `fields`, `soil`) is refused at construction: `TerrainService::open` returns `InvalidArgument` naming the extra
layers (nothing is silently ignored). `roads` and `geometry` default to on, so a map config clears them explicitly. Ticket-time errors are
separate: a missing map layer or a level outside 4..6 is Failed at once on the first `places()` / `roads_overview()` ticket.
