# geo2map pipeline: from raw geodata to a finished map

This is the one entry point. Start here if you have never seen the code.
It shows the whole path with diagrams, then links to the detail pages.
Illustrated companion for terrain and roads (cross-sections, which repo runs each step, the physics seam): [terrain_and_roads.html](terrain_and_roads.html), text twin for agents [terrain_and_roads.md](terrain_and_roads.md). This README stays the single central pipeline doc.

- Status date: 2026-10-31. Verified against the code of `geo2map_engine` master at 2026-10-05 plus the field polygon layer (branch `claude/field-polygons`, section 2.7) and the soil layer (branch `claude/field-soil`, section 2.8).
- Scope: `geo2map_engine` (this repo) and how its two consumers use it: `racing_game` (render + game) and `physics_sim` (terrain tiles for the physics heightfield). Both consumers are separate repos and are only described here.
- Rule: any change that adds or changes a pipeline stage, layer, encoding, data source or consumer updates this folder in the same commit (also in `CLAUDE.md`).
- Reading the diagrams: **green** = implemented and in use. **amber dashed** = downloaded or designed, not used yet. **grey dashed** = planned. Mermaid renders on GitHub and in most editors.

Contents:

1. [Overview diagram](#1-overview)
2. [Stages, one by one](#2-stages-one-by-one)
3. [Layer dependencies](#3-layer-dependencies)
4. [Runtime: what happens when a tile is requested](#4-runtime-tile-request)
5. [Data sources](#5-data-sources)
6. [Roadmap](#6-roadmap)
7. [How to rebuild and run](#7-how-to-rebuild-and-run)
8. [Glossary](#8-glossary)
9. [Open questions and contradictions](#9-open-questions-and-contradictions)
10. [Index of all other documents](#10-index-of-all-documents)

---

## 1. Overview

The idea in one paragraph. Raw files (a height model, an OSM extract, a land cover raster) are **imported once** into a store of small tiles. Everything else is **derived** from those tiles by pure functions: same input, same bytes, on every machine. A server (in-process today) answers "give me layer X, tile Y" by looking in the cache, deriving the tile if missing, or asking an upstream. The game then turns tiles into render meshes and physics heightfields on its own side.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 440, "useMaxWidth": false}}}%%
flowchart TB
  SRC["<b>1. Raw sources</b> - files on S:<br/>DGM1 1 m heights - HVBG<br/>OSM Hessen extract - Geofabrik<br/>ESA WorldCover 10 m<br/>SoilGrids 2.0 250 m - ISRIC (soil)<br/><i>downloaded, not used yet:</i> GLO-30, LoD2, DOM1, DOP20, Basis-DLM, tree data"]
  IMP["<b>2. Import</b> - g2m_tiler import<br/>resolve region to level-2 tiles<br/>import-dem, import-osm, import-landcover, import-soil"]
  RAW["<b>3. Raw layers</b> - level 2, 1024 m, source store<br/>g2m.src.elev.dgm1 / g2m.src.osm / g2m.src.landcover / g2m.src.soil"]
  BAKE["<b>4. Derived layers</b> - pure derivers, g2m_tiler bake<br/>g2m.elev.base L0 / g2m.terrain.height L0-L6<br/>g2m.roads.graph L2 / g2m.roads.geom L2<br/>g2m.terrain.carved L0-L6, g2m.terrain.class L0-L6 (opt-in; consumer helpers exist, the game has not switched)<br/>g2m.rail.geom L2 (opt-in, railways)<br/>g2m.fields.geom L2 (opt-in; farm field polygons, no consumer yet)<br/>g2m.soil.grid L2 (opt-in; soil facts per 32 m cell, no consumer yet)<br/><i>planned:</i> buildings, trees, markings"]
  SRV["<b>5. Server and cache</b> - in-process (the game), or HTTP sidecar g2m_server<br/>g2m::Server: cache, derive on miss, upstream<br/>tiles.sqlite3 + blob files, release id<br/><i>planned:</i> hosted server, CDN (G7)"]
  GAME["<b>6a. racing_game</b> WorldTerrain<br/>render chunks, road raster and grip,<br/>road carving at L0, NPC traffic"]
  PHYS["<b>6b. physics_sim</b><br/>g2m_ps_bridge G2mTerrainSource<br/>TileManager Jolt heightfield pool"]
  SRC --> IMP --> RAW --> BAKE --> SRV --> GAME --> PHYS
  RAW -. "src.osm and src.landcover are also served raw" .-> SRV

  classDef done fill:#d8f0d8,stroke:#2e7d32,color:#000,text-align:left;
  class SRC,IMP,RAW,BAKE,SRV,GAME,PHYS done;
```

What the diagram hides, in short:

- **Two height layers.** `g2m.terrain.height` is the plain DGM1 pyramid and stays the default. `g2m.terrain.carved` (street fidelity P2 slice 9, [design](../street_fidelity/p2_junction_design.md) section 6) is the same pyramid with the roads carved in on the server: smoothed DEM, junction and approach cores, blends, deck clearance. No consumer reads it yet: `racing_game` still carves its own copy of the level-0 tile (stage "client derivations" below) until it switches; then its carve step is removed, not kept as a fallback (owner decision 2026-10-05). `g2m.terrain.class` (slice 10, section 2.4) classifies the same points under the same ownership for grip and colour. A `roads.geom` tile that fails to resolve counts as absent for both (G-1): the carved and class tiles are still served, without that tile's roads, and their headers name it with a rejected-input marker.
- **`g2m.fields.geom` (farm field polygons, section 2.7) is opt-in and independent of the roads.** It reads `g2m.src.osm` only.
- **`g2m.soil.grid` (soil facts, section 2.8) is opt-in and independent of every other derived layer.** It reads `g2m.src.soil` and, when present, `g2m.src.landcover` (to mask built-up and water cells). The soil source is not part of the one-call `import`: `import-soil` reads separate GeoTIFF sets.
- **`roads.graph`, `roads.geom` and `terrain.carved` are opt-in.** They are only added to a release when asked for, so the release id of terrain-only releases did not change when they were added. Asking for `terrain.carved` adds both road layers; asking for `terrain.class` adds `terrain.carved` too (a carved-only release keeps its identity, D49).
- **Some things never travel over the wire.** Render meshes, LOD selection, the road colour raster and physics surface ids are computed in the client from tiles.

---

## 2. Stages, one by one

Each stage has: inputs, code, output, versioning, tiling, tests and consumers. Detail pages hold the long text:
[raw layers](raw_layers.md), [terrain](terrain.md), [roads](roads.md), [client side](client_side.md).

### 2.0 Common rules (apply to every stage)

| Rule | Where |
|---|---|
| Layer = name + version + level set + encoding + inputs. Raw layers are imported. Baked layers are made by an `IDeriver`. | `include/g2m/layer/layer_id.h`, `deriver.h` |
| A deriver is a pure function of its input tile bytes and its config hash. No clock, no libm, integer geometry, sorted iteration. | `include/g2m/layer/deriver.h`, `CLAUDE.md` (determinism rules) |
| A tile is a `g2m.tile/1` container: header + body, typed zstd sections, zstd pinned (1.5.7, level 12). | [formats/tile_container.md](../formats/tile_container.md) |
| Tile key: UTM zone + level + x + y. Level L is a square of 256 * 2^L m. Raw layers live at level 2 (1024 m). | `include/g2m/core/tile_key.h`, [formats/README.md](../formats/README.md) |
| A release = a frozen set of tiles and layer versions. Its id is a SHA-256. | [formats/release_manifest.md](../formats/release_manifest.md) |
| Golden hashes must match on Windows and Linux. | `testdata/golden/*.txt`, `tests/golden/` |

### 2.1 Region resolve and import (raw layers)

| | |
|---|---|
| Inputs | A region definition (`g2m.regions/1` JSON, for the home area `racing_game/data/world/regions.json#home`; parts `osm_admin`, `utm_bbox`, `utm_corridor`), one or more OSM PBFs (`--pbf` repeatable), the Hessen DGM1 ZIPs (`--dem-data`) and optionally the Baden-Wuerttemberg DGM1 ZIPs (`--bw-data`), the WorldCover GeoTIFFs. |
| Code | `apps/g2m_tiler/main.cpp` (subcommands `find-admin`, `resolve`, `import-dem`, `import-osm`, `import-landcover`, `import`); `include/g2m/import/{dem,osm,landcover}.h`; decoders in `include/g2m/decode/`. |
| Output | Three raw layers, level 2, in the **source store** (`tiles.sqlite3` + `tiles_blobs/`), scope e.g. `home-2026-09r1`. An `import_report_<scope>.json` is written next to the store. |
| Encodings | `g2m.src.elev.dgm1` body encoding 1 ([src_elev.md](../formats/src_elev.md)); `g2m.src.landcover` encoding 2 ([src_landcover.md](../formats/src_landcover.md)); `g2m.src.osm` encoding 3 ([src_osm.md](../formats/src_osm.md)). |
| Tiling | Level 2 only (1024 m). DGM1: 1024 x 1024 samples per tile, 1/256 m int32, NoData = INT32_MIN. OSM: ways are clipped with a 128 m halo but kept complete. Landcover: 4 m cells, 256 x 256 samples, nearest neighbour. |
| Config hash / release id | Raw tiles are content-addressed (SHA-256 of body). They are the input of the release id. `--pin` marks a scope as a finished release source. |
| Tests | `tests/unit/test_import_*.cpp`, `test_decode_*.cpp`, `tests/layer/test_osm.cpp`, `test_raster_encodings.cpp`, `test_region.cpp`, fuzz targets in `tests/fuzz` and `tests/fuzz_formats`. Goldens: `g1_golden.txt`, `g1c_golden.txt`. |
| Consumers | Every derived layer; `racing_game` also reads `g2m.src.osm` directly for road classes, grip and render colours, and `g2m.src.landcover` for terrain colour and grip. |

Details: [raw_layers.md](raw_layers.md).

### 2.2 Terrain heights: `g2m.elev.base` and `g2m.terrain.height`

| | |
|---|---|
| Inputs | `g2m.src.elev.dgm1` (level 2). |
| Code | `src/layer/derive_terrain.cpp`, `src/layer/terrain_layers.cpp`, `include/g2m/layer/{terrain_layers,derive_terrain,height_tile}.h`. |
| Output | `g2m.elev.base` v1: level 0 only, a direct 256 m window of DGM1 (no resampling). `g2m.terrain.height` v1: levels 0 to 6. Level 0 is byte-identical to `elev.base`. Levels 1 to 6 are the mean of the 4 child tiles of the layer below (half-to-even rounding). Both use body encoding 1. |
| Tile shape | 256 x 256 samples at every level, cell-registered (sample at the cell centre). 1 m cells at level 0, 64 m cells at level 6. |
| Config hash | `ElevBaseDeriver`: `g2m.elev.base/1 dgm1-only`. `TerrainHeightDeriver`: `g2m.terrain.height/2 L0-passthrough-of-elev.base; L1-L6 mean-of-4 half-even pyramid`. The config text is hashed into the release id. |
| Halo | None. Neighbouring tiles are not read. A missing child counts as all-NoData. |
| Tests | `tests/layer/test_derive_terrain.cpp`, `test_terrain_pyramid.cpp`; golden `g2_golden.txt`. |
| Consumers | `racing_game` `WorldTerrain` (render and physics); `g2m_ps_bridge` (physics). |
| Not done | No multi-source blending (GLO-30 etc.) and no halo blending: PLAN.md 6.1 describes more than the code does. The carved heights and `g2m.terrain.class` (street fidelity P2 slices 9-10) are separate layers, section 2.4; `terrain.height` stays the bare default. |

Details: [terrain.md](terrain.md).

### 2.3 Roads: `g2m.roads.graph` and `g2m.roads.geom`

| | |
|---|---|
| Inputs | `roads.graph`: `g2m.src.osm` for the 3 x 3 level-2 neighbourhood. `roads.geom`: the same-tile `roads.graph`, the `roads.graph` tiles that hold every way incident to a node of its ways (stretch context), plus every `g2m.elev.base` level-0 tile the road segments touch (margin 65 m), plus (7a-1, portal anchors) the DEM within 8.5 m of every node a tunnel stretch ends at and along the first 9 m of each ground way that joins there (`road_portal_dependencies`, stage 2 next to the bridge dependencies), plus (7a-2, design floor) the component walk: the `roads.graph` tiles of every connected tunnel component and the DEM along every floor station (`road_component_dependencies`, iterated by `component_dependencies` inside the 24 discovery stages, `kMaxDiscoveryStages` 32), plus (D57, underpass decks) the `roads.graph` tiles every tile-way segment passes through (crossing context, never stretch context), and (D63) those touching the 61 m square around the first and last node of every tile way, so a covered crossing just past a way boundary is complete for both ways. |
| Code | `src/layer/derive_road_graph.cpp`, `road_graph.cpp`, `road_attributes.cpp`, `osm_roads.cpp`; `derive_road_geom.cpp`, `road_reference.cpp`, `road_profile.cpp`, `vertical_profile.cpp`, `road_dem_dependencies.cpp`, `road_dem_sampler.cpp`; `road_rules.cpp` with `data/road_rules/de.json` (embedded, loader only so far; P2 slice 1 added its `junction` and `furniture` blocks), `carve_params.cpp` with `data/carve/carve_default.json` and `landcover_classifier.cpp` with `data/classifiers/esa_worldcover_v200.json` (embedded, loaders only, no stage uses them yet), `road_surface.cpp` (P2 slice 2: `road_surface_height_m`, pure), `road_junction.cpp` (P2 slices 3-5: `build_node_junction`, `build_road_junctions` with clusters, `junction_height_m`, `adjust_features_for_junctions`, pure), `road_completion.cpp` (P2 slice 6), `road_furniture.cpp` (slice 7), the encoding-7 sections, ownership filter and validation in `road_geom_tile.cpp` (slice 8; encoding 8 since terrain migration phase 4, D47). Builtin wiring: `include/g2m/server/builtin_release.h` (`BuiltinTerrainDerivers::ordered(include_roads, include_geometry)`). |
| Output | `roads.graph` v1, encoding 6 (nodes carry whitelisted tags; the tile also carries the turn restrictions whose via node or via way it holds, G4 slice 3; 5 and 4 still decode; [road_graph.md](../formats/road_graph.md)), level 2. `roads.geom` v1, encoding 8 ([road_geom.md](../formats/road_geom.md); street fidelity P2 slice 8, terrain migration phase 4), level 2: reference line, vertical profile, declined stretches with reasons, plus (street fidelity P1 slice 5) one lane-aware cross-section per profiled stretch (bands, anchor, ramps, offset correction, join records) and a feature section for vertical traffic-calming features (slice 7: carved bumps, humps, tables, dips; lateral kinds render only). Encoding 7 adds the junctions the tile owns (polygons in three ring layers, approaches with trims, raised tables), junction furniture (crossings, stop and give-way lines, signals) and the profile provenance of the completion tier, which the deriver now runs (completed bridge and ground stretches get profiles). Encoding 8 (D47) adds tunnel floors (provenance TunnelFloor: the DEM along the tunnel, or one straight grade between the portals for a stretch of at least de.json's `tunnel.straight_grade_min_length_m`, served 200 m since the owner's ruling, D52; never carved) and the game's accepted-bridge anchors; encoding 7 still decodes. Encoding 9 (D53-D58, the deriver writes it) adds section 8, the underpass decks: the span of a ground stretch over a lower road in a DEM cutting, where the profile follows the rim chord and the game builds a deck; outside it the road stays on the ground. Encoding 6 bodies still decode (no junctions, furniture, provenance), encoding 5 too (no cross-sections). |
| Halo | `roads.graph` uses a 128 m halo and complete ways. An edge belongs to the tile that contains its midpoint (integer mm). `roads.geom` reads DEM tiles up to 65 m outside the road. |
| Config hash | graph: `g2m.roads.graph/1 complete-ways default-RoadStyle halo=128 midpoint-mm-owner raw-nine-neighbours node-tags=1 enc=6 restrictions=1 via-way=1`. geom: `g2m.roads.geom/1 class-policy-2026-10-02 spacing=5 max-samples=2048 iterations=4096 curvature-exceptions=true sloping-plane-r3 approach=32 height-correction=.25 merge-agreement=.5 incline-soft=5 dependency-margin=65 coverage=graph xs=1 enc=9 rules=de:<sha256 of de.json> join-bisector=1 context=nodes junction=1 furniture=1 completion=1 completion-retry=20/16384 completion-abutment=32/200 completion-ground=40/32 strict-anchor=1 ring-nesting=2mm bridge-far-end=1 ground-ease=8/0.05 corner-fillet=1 width-taper=5 tunnel-floor=5/0.29999999999999999/20/chord:200 tunnel-cut=80/1/8 bridge-anchor-reuse=1 bridge-walk-margin=205 underpass=1 crossing-context=1 underpass-tags=D61 underpass-join=D63/61000 overpass-mask=D64 reference-chord=G2M-024/100/3000 portal-anchor=7a1 tunnel-design-floor=7a2/<clearance>/<roof>/<max_grade>/reach:0.9 component-walk=1` (the last two tokens only with the design floor; clearance and roof in m, grade as a fraction, from the de.json `structure` block) with `enc=9` (`road_geom_config_text()`; the completion values come from `served_road_completion_options()`). The rules hash ties a release id to the exact `data/road_rules/de.json` bytes. |
| Tests | `tests/layer/test_road_*.cpp`, `test_vertical_profile.cpp`; goldens `g2roads_golden.txt`, `g3xs_golden.txt` (served encoding-7 bodies and cross-section boundaries of the two committed OSM fixtures) and `g3j_golden.txt` (their junction, furniture and provenance sections), compared Windows = Linux; `test_road_geom_enc7.cpp` (T7 ownership invariance, T8 one rejection per encoding-7 validation rule); probe `tools/road_probe`. |
| Consumers | `racing_game`: road surface patch (carving into the level-0 height tile), road visuals, bridge structures, NPC traffic and trucks. `g2m.terrain.carved` (section 2.4). |
| Status | Slices A and B of G3 implemented. C has a tested foundation, acceptance open. D to F open. D is designed as street fidelity P2 ([design](../street_fidelity/p2_junction_design.md)); slices 1-7 are library functions (rules, road surface height, junction rings and clusters, junction heights and raised tables, the profile completion tier, junction furniture) and slice 8 serves them: `roads.geom` encoding 7 with junction, furniture and profile-provenance sections, the completion tier on. Slice 9 carves them into `terrain.carved` (section 2.4); slice 10 classifies them into `terrain.class`; the consumer switch is next. See [roads.md](roads.md) and [../g3_road_pipeline.md](../g3_road_pipeline.md). |

### 2.3a Railways: `g2m.rail.geom`

| | |
|---|---|
| Inputs | Stage 1: `g2m.src.osm` for the 3 x 3 level-2 neighbourhood. Stage 2 (`additional_inputs_for`): every `g2m.elev.base` level-0 tile within 4 m of a segment of an owned piece and of both chain anchors of every owned bridge or tunnel piece (at most 1024). |
| Code | `src/layer/rail_geom_tile.cpp` (codec, validator, descriptor), `rail_geom_build.cpp` (attributes, pieces, chains, ground profile), `derive_rail_geom.cpp`; `rail_rules.cpp` with `data/rail_rules/de.json` (embedded). Builtin wiring: `BuiltinTerrainDerivers::ordered(..., include_rail)`, `bake --layers g2m.rail.geom`, `LayerOptIn{rail}` of `TerrainService`. |
| Output | `g2m.rail.geom` v1, encoding 1, level 2 ([rail_geom.md](../formats/rail_geom.md)): pieces (<= 512 m) of OSM railway ways (`rail`, `light_rail`, `subway`; `tram` off, construction ways on): centreline in integer mm, height in 1/256 m from the line itself (bridge and tunnel chains linear between their two ground anchors, ground pieces smoothed and grade-limited with both ends pinned to the DEM), class, condition, bridge / tunnel / embankment / cutting / electrified flags, layer, tracks, gauge, service, usage. A piece belongs to the tile of its first vertex. A piece without usable DEM is declined (all z = 0). |
| Halo | Complete OSM ways; the 3 x 3 window holds a piece and its chain walk. |
| Config hash | `g2m.rail.geom/1 enc=1 owner=first-vertex-mm piece=cut-at-first-vertex-ge-max-length profile=ground:smoothed-triangular+grade-limit-pinned-ends structure:chain-linear-dem-anchors window=src.osm-3x3 portal-anchor=7a1 rules=de:<sha256 of rail de.json>` (`rail_geom_config_text()`). |
| Tests | `tests/layer/test_rail_geom.cpp` (recorded sabotages), `tests/world/test_terrain_service.cpp` (rail case), fuzz target `railGeom`, golden `g3rail_golden.txt` (Windows = Linux). |
| Consumers | `racing_game` rail bridges (deck and parapets over roads), ballast and rails on the ground, tunnel portals later. |
| Status | Served and opt-in; no existing release id changed. Numbers on the home region: [rail.md](rail.md). Not done: earthwork geometry, carving under bridges, level-crossing records, `rail.graph` topology, catenary, trains, tram. |

### 2.4 Carved terrain: `g2m.terrain.carved`

| | |
|---|---|
| Inputs | Level 0: the 3 x 3 `g2m.elev.base` neighbourhood of the tile (absent = NoData; an absent centre is NotFound) and every `g2m.roads.geom` level-2 tile intersecting the tile grown by 192 m (one typically, at most four; absent = no roads). Levels 1-6: the 4 same-layer children. |
| Code | `src/layer/terrain_carve.cpp`, `include/g2m/layer/terrain_carve.h` (`CarveTerrain`, `CarveModel`, `carve_terrain_tile`, `carve_road_geom_keys`, `TerrainCarvedDeriver`); parameters `data/carve/carve_default.json` via `carve_params.cpp`; surfaces from `road_surface.cpp` and `road_junction.cpp` (`junction_height_m`). Builtin wiring: `BuiltinTerrainDerivers::ordered(include_roads, include_geometry, include_carved)`. |
| Output | `g2m.terrain.carved` v1, levels 0-6, body encoding 1 like `terrain.height` ([terrain_carved.md](../formats/terrain_carved.md)). Level 0 per cell (centre E + 0.5, N + 0.5): the DEM smoothed by the game's kernel as integers; junction cores (Shepard junction surface, D42: the blend mixes the approach bases, each approach's crown and verge relief fades out from its trim over 3-15 m and 1.5 m) beat approach cores, among approach cores the road whose paved surface (not only its verge) holds the cell wins (G2M-032), then the lowest core; else the blend (3-15 m, widened to 1:1.5) of largest weight, ties to the lowest z; then the deck clearance clamp (0.55 m under bridges, ramped over 4 m from each end); `round_half_even(z * 256)`. Bridges and tunnels are never carved, `OnStructure` junctions neither; one exception (D65): a short straight tunnel floor (a chord of at most `tunnel.cut_max_length_m` under a bank, see roads.geom) is carved as an open cut with the ordinary approach core and blend. Levels 1-6: mean-of-4 half-even of the carved level below. |
| Config hash | `g2m.terrain.carved/1 smooth+carve L0 roads.geom enc=9 radius=192 junction=D42 underpass-deck=1 underpass-walls=steep/1 carve=<sha256 of carve_default.json>; L1-L6 mean-of-4 half-even` (`terrain_carved_config_text()`). |
| Halo | No shared samples: every cell is a function of its world position, so neighbouring tiles agree at their edge (tested across L0 and L2 seams). DEM reads (smoothing, blend widths) stay inside the 3 x 3 window; a junction blend knot whose DEM point falls outside it uses the class width and is counted (0 on the fixtures). |
| Cost | 0.2-0.45 s per level-0 tile on 1 worker on the fixtures (about 0.1 s of it serial: smoothing and model build), against a copy for `terrain.height` L0; numbers in the design's slice 9 record. |
| Rejected input (G-1) | A `roads.geom` input whose resolution fails with an error (e.g. utm32n/2/452/5428, rejected by its own validation: "reference endpoints") is treated like an absent one: no roads from it, the tile is Found, and the header lists `rejected_input_marker(ref)` in its inputs (`IDeriver::rejected_input_is_absent`, `server.cpp`). Errors are not cached, so each dependent request derives the failing tile again. A failing `elev.base` input still fails the tile. |
| Tests | `tests/layer/test_terrain_carve.cpp` (T12-T15, T17, T19, tile invariance, smoothing parity, grade limits, served path, G-1 rejected roads.geom with a strict negative control); `test_junction_gradient.cpp` (D42: junction gradient within the bound its trim data allow, flat and tilted DEM); golden `g3d_golden.txt`, Windows = Linux. |
| Consumers | None yet. `racing_game` switches to it (request `g2m.terrain.carved` L0-L6 instead of `g2m.terrain.height`, no fallback) and deletes its own carving: [P2 design section 10](../street_fidelity/p2_junction_design.md#10-consumer-switch-what-racing_game-needs-and-deletes). |
| Not done | The game switch to the served layers (the render class window from `terrain.class` exists since slice 11 / D62, `chunk_terrain_classes.h`); home-region measurement (slice 12; the G-6 underpass census exists as `road_underpass_census` and `g2m_road_probe --underpasses`, not yet run on the home store). |

**`g2m.terrain.class`** (slice 10, terrain migration phase 6; [terrain_class.md](../formats/terrain_class.md)): 257 x 257 nodes at integer metres (both edges; level 0 = the physics cell centres), four u8 planes land_class, surface, role, rank. Level 0 runs the carve's `CarveModel::evaluate` and `classify` at every node (road bed / sidewalk / verge by the served footprint bands, junction rings, blends, bridge footprints) and takes the `g2m.src.landcover` class through the embedded ESA classifier where no road owns the node; levels 1-6 keep the highest-rank sample of each 3 x 3 neighbourhood (ties to the centre, then row-major). Inputs (D49): level 0 = the carved inputs + the land cover level-2 tiles holding any of its nodes; level L = the 4 x 4 same-layer tiles of level L-1. Header datum None. Code `include/g2m/layer/terrain_class.h`, `src/layer/terrain_class.cpp`; opt-in `BuiltinTerrainDerivers::ordered(..., include_classes)`, `bake --layers g2m.terrain.class`, `LayerOptIn{classes}` of `TerrainService`. Tests `tests/layer/test_terrain_class.cpp` (encoding, T16 with the cell-centre negative control, L0 and L2 seam equality with the D49 ancestor-only control, T17 rank-max vs a brute-force reference, served path), golden `g3c_golden.txt`, fuzz target `terrainClass`. Physics class mode (requests G-2/G-5): `TransportHeightTileFetch(transport, rid, g2m.terrain.carved, g2m.terrain.class)` fetches both, `LoaderConfig::require_classes`, `ResidentHeightSet` keeps the class tile beside the heights and the RoadSegment metadata, `fill_physics_classes` resolves every cell centre through the full `SurfaceIdTable`, and `G2mTerrainSource(grid, resident, ClassSurfaceConfig{table, fallback})` fills with it and supports the Snapshot prefetch (class tile identity compared). Render (slice 11, D62): `TerrainService::terrain_class(key)` hands out the decoded tile; `g2m::world::fill_chunk_terrain_classes` builds a chunk's `ClassWindow` from the class tile of the chunk's level (the vertex at (64 cx + i) 2^L + 0.5 m takes its south-west node, road nodes filtered by the caller's `RenderRoadLod` on the rank plane), and `ViewSource::terrain_classes` makes the view streamer use it instead of the OSM road raster.

### 2.5 Client-side derivations (not served)

| What | Where | Note |
|---|---|---|
| Render chunk mesh (65 x 65 vertices from a 67 x 67 halo window, same triangle diagonal as Jolt) | `include/g2m/mesh/terrain_chunk.h`, `src/mesh/terrain_chunk.cpp` | Bit-identical across chunk borders (test). |
| LOD quadtree selection | `include/g2m/mesh/lod_select.h` | |
| OSM road raster (colour) and per-cell road surface ids (grip) | `include/g2m/layer/osm_roads.h`: `extract_road_segments`, `rasterize_road_segments`, `paint_road_segments`, `RoadStyle` table; goldens `g2roads`, `g2paint` | Colour and grip come from `g2m.src.osm` (+ `g2m.src.landcover` for the base class), not from a baked layer. |
| Physics tile fill (255 m tiles, 256 samples, node-registered, anchored on DGM1 cell centres by integer offset copy) | `include/g2m/phys/fill_physics_heights.h` | No interpolation. |
| Physics surface ids per cell | `include/g2m/phys/fill_physics_surfaces.h` (road mode), `fill_physics_classes.h` (class mode, from `g2m.terrain.class`) | |
| Residency, gate, prefetch, look-ahead | `include/g2m/phys/{resident_heights,height_tile_loader,physics_streamer}.h` | |
| Engine-neutral consumer helpers (`g2m_world`, terrain migration phase 1, vault G2M-020): container decode with `height_offset`, double-checked fetch caches for height tiles and `g2m.src.osm` road segments, two point height samplers (`sample_height_exact` = the Jolt/render triangulation, `sample_height_bilinear` = render only), per-chunk OSM road classes (owner rule), `SurfaceIdTable` | `include/g2m/world/{tile_fetch,height_sampler,chunk_road_classes,surface_id_table}.h`, `src/world/` | Ported bit for bit from `racing_game/core/src/world_terrain.cpp`, `route_check.cpp`, `road_classes.cpp` (pinned in `tests/world/`); the game and the physics bridge switch in the next phases. No change to any layer or release id. Phase 2 adds `TerrainService` (`include/g2m/world/terrain_service.h`, `ticket.h`, `products.h`; `src/world/terrain_service.cpp`, `job_scheduler.cpp`): stores, layer opt-ins, in-process server and one priority worker pool behind `Ticket<T>` requests, per-tile derive-once dedup (also inside the server resolver), `warm()` and `physics_fetch()`; details in [client_side.md](client_side.md). The server resolver (`server.h`) deduplicates concurrent resolutions of one (release, layer, key). |
| Ribbon drape on the terrain triangulation (`RibbonDrape::Lattice`, vault G2M-025) | `include/g2m/world/road_ribbons.h` (`RoadRibbonOptions`), `src/world/lattice_drape.{h,cpp}`, `tools/ribbon_census/` | Road ribbons are cut on the terrain mesh's own 1 m lattice and its NW-SE diagonals, so no terrain triangle stands above the road inside the carriageway (the old bilinear drape left up to 0.38 m on steep banks). Only lattice node heights are read, so the game benefits on the next pin bump with no change; `PointSampled` keeps the old behaviour for the pinned parity tests. Details and measured cost in [client_side.md](client_side.md). Diagnostics: `g2m_ribbon_census --box ... --spots` prints the served cross sections, joins, ramps and ribbon rows of every stretch end in the box; at every node where a link landed it also prints an `E` record (ROADS stage 3a: in the node's cross frame, the single arm's outer lane and road-bed edges against those of the through arm and the link together, the worst interior lane-boundary mismatch of the served bands and of the equal division the shader draws, and the gap between the through arm's and the link's facing lanes); `tools/ribbon_census/spots.py` reports square steps (edge move > 0.5 m within 1 m) and slivers (carriageway overlap > 0.5 m over > 10 m, layers not separated, so a bridge crossing counts too); `shade.py --ann RECORDS --size N` draws them over a render. |
| Merge lanes and exits: lane-add taper, landing and broken edge (vault G2M-028) | `src/layer/road_cross_section_join.cpp` (`classify_merge_node`), `include/g2m/layer/road_rules.h` (`MergeLaneRules`), `data/road_rules/de.json` (`merge_lane`), `src/world/road_ribbons.cpp` (marking zone), `tools/xs_probe/` (`--merge-census`; with `list` one reason code per refused candidate, link node and untapered lane-count change, from `diagnose_merge_node` / `CrossSectionTrace` - diagnostics only; fits with the served reference limits by default; `list strict` fits with `ReferenceFitLimits{}` and reports stretches the served `roads.geom` draws as declined; `--diag-0b` prints per stretch the strict and served fit and the failing corner, per degree-2 lane-count change both ends' ramps and the lane-edge jump at the node, per link node the lane pattern and lane tags) | A one-way link that meets two one-way carriageways at a degree-3 node with balanced lanes gets the lane-add / lane-drop join of the through pair, a landing on the added lane's centre line (`JoinKind::Landing`) and a broken edge line along it. Gore shoulders (ROADS stage 1, `apply_gore_shoulders`, `merge_lane.gore_max_m` / `gore_step_m`): at every landed node the link and the through carriageway are one pavement up to the gore nose - the first station (sampled every `gore_step_m`, capped at `gore_max_m` and the stretch length) where the gap between their facing lane edges holds both full facing shoulders - and each facing shoulder widens from 0 at the node to full width at the nose (one smoothstep width ramp at that band end, shortened so that it plus the longest ramp reaching in from the far end - any band or the offset - fits the stretch, as the section format requires); outer shoulders, lanes, offsets and the single arm stay as they were, lanes that cross before the nose are reported in `CrossSectionTrace` (`gore_min_gap_mm`) and `g2m_ribbon_census --spots` (`G` records), not changed. Clearance landing (ROADS stage 2a, `apply_clearance_landing`, `merge_lane.landing_clear_max_m`): the link's landing lasts at least until its own unshifted line keeps its facing lane edge outside the through lanes (`L_clear`, sampled every `gore_step_m`) and grows in `gore_step_m` steps while the landed lanes still cross by more than 0.05 m and a step still narrows the crossing, up to `landing_clear_max_m` and what the stretch fits; `landing_max_m` bounds only the slope-derived length; the trace (`landing_*`) and `--spots` `L` records report it. Overlap-free gore ramp (ROADS stage 2b, `merge_lane.gore_overlap_tol_mm`): both facing shoulders of a node ramp in over one shared length `L_g`, computed by each way from the link's gap profile and both pre-gore sections: the smallest multiple of `gore_step_m` at or past the link's nose where the smoothstep of both full shoulders stays within the gap plus the tolerance at every sample, capped by `gore_max_m` and what both stretches fit (the shorter wins); the shoulders reach full width past the nose; a cap that stops the condition is traced (`gore_capped`, `gore_overlap_mm`) and printed in the `G` records. Landing widths (ROADS stage 3b, config marker `landing-widths=ROADS-3c` since stage 3c, which also changed the served output): only the link adapts at the node. Its counted lanes start at the total width of the single arm's added lanes (shared in proportion to their own widths), and its outer shoulder starts at the single arm's shoulder beyond them. A link without an outer shoulder band gets one there (ROADS stage 3c-2, `CrossSectionTrace` `landing_shoulder_added`): width 0, starting at the single arm's shoulder width at the node and ramping to 0 over the same length; no band anywhere else on the link. Both ramp to the link's own widths over the landing length (one smoothstep at the landed end, lengthened with the clearance landing, shortened with it by the stretch fit); when the link stretch's other end is a junction (a node of degree > 2 without a join; a dead end does not count) they end before it by a far-end clearance, so the junction meets the link's own widths at its trim (the offset keeps the full landing). The clearance (ROADS stage 3c-3, `CrossSectionTrace` `far_trim_estimate_mm`, `far_clear_mm`) is a resolve-time estimate of that junction's trim on the link plus `merge_lane.landing_width_far_margin_m`, at most `merge_lane.landing_width_far_max_m`: the estimate takes every arm at the far node (outward chord at `direction_probe_m`, edge offsets from the base sections' carve footprint per layer) and, for the link's two angular neighbours, the station where the facing edges meet, shortened by the class corner fillet as the junction surface rounds it, then the trim floor; the maximum also stands in where no estimate can be made, and bounds far nodes in a junction cluster, whose trim the node's own arms cannot tell (detecting a cluster needs neighbouring nodes, which is not tile-invariant at resolve time), and a remainder shorter than `gore_step_m` makes no landing widths at that end (`CrossSectionTrace` `landing_width_mm`, `landing_widths_skipped`; `--spots` `TJ` records list the far-end trims of landed stretches with the estimate in the last field; `g2m_ribbon_census --trimsteps` (needs `--box`) carves on a flat window every level-0 tile holding such a far-end junction and prints per landed approach the largest junction-core / approach-core height step on its trim line (`TS` records, `TSUM` summary) - the design-T12 trim quantity region-wide; since ROADS stage 5a a step is counted only where the approach's own core meets the junction core - a neighbouring road's core met in a sliver past the trim line goes to separate `NB` records and an `NBSUM` summary, and `G2M_TRIMDUMP="node way"` dumps the cross section at the trim station +-1 m and every core at the measured point). `--spots` `OV` records (ROADS stage 8b) also give the overlap inside both ways' counted lanes, the deck height difference, the heading difference, the travel direction and the two bed centres' distance against the summed half beds, and `W` records the bridge/tunnel/layer tags; `spots.py --overlaps` splits the slivers without a shared node into crossings on different layers (not counted as slivers), same-level parallel one-way pairs (heading difference <= 15 deg) and others. `g2m_ribbon_census --refusals` (needs `--box`; ROADS stage 5a) lists every degree-3 node whose three arms are one-way major or link ways: landed or the classifier's refusal reason with S/T/R ways, lanes, classes, through deflection, ramp angle and landing offset (`RF` records, from `diagnose_merge_node`'s `MergeNodeDiagnosis` - diagnostics only), and for each landed end and each landing_too_far ramp the far-end stop of its stretch and the length a chain through consecutive degree-2 same-road one-way nodes would give (`CH` records, `RFSUM` summary). Since ROADS stage 9 it also prints `LC` records - every landed node whose served landing's worst lane-edge gap to the through lanes is below `-merge_lane.accept_min_gap_mm`, with S/T/R, lane-add or taper, the worst gap and its station from the node, the gap there with the landing offset 0 (`CrossSectionTrace` `landing_raw_gap_at_worst_mm`, diagnostics only) and at-node / in-zone, summed in `LCSUM` - and `HG` records for every node whose hint gap was checked. The landing puts the link's counted-lane centre on the added lanes' centre as the single arm serves them AT the node (its other lanes at their join widths), so the lane edges meet up to the angle's cos residue. The angle and the single arm's frame come from the fitted references' poses at the node (ROADS stage 3c-1): the landing is (target - lateral offset of the link's reference point in the single arm's frame) / cos phi of the two fitted headings, so the link's counted-lane centre lands exactly on the target at the node; a stretch that does not fit falls back to the 10 m chords (`direction_probe_m`). `--spots` `E` records end with `rCtr`, that centre's error at the node. At a node of degree > 2 where a stretch end carries a join (only the merge-lane rule gives one there), the ribbons keep the markings to the node instead of the 3-11 m junction fade. Merge-zone markings (ROADS stage 4a, `road_ribbons.cpp`): at every landed node, whatever the through arm's join kind (lane change or inferred alignment), the through arm's edge on the link's side is drawn broken and the link's facing edge line is hidden from the node to the gore nose (the link's facing gore shoulder ramp, stage 2b; without one its landing length); the one broken line is owned by the through ribbon and continues into the single arm's lane line at the node, and both edges are solid beyond the nose (`--spots` `E` records end with `zoneL zoneG`, the link's landing and gore ramp lengths at the landed end). `spots.py` compares the single arm with the through arm and the link together at a landed node (the `E` record's outer bed deltas; the record also gives the ramp angle, the cos residue of the link's ramp-side lane and bed edge, the link's landing-width ramp length and whether the far-end clearance skipped it) instead of pairing ends. `g2m_ribbon_census` prints a tile whose `roads.geom` fails (`tile x y failed: ...`) instead of skipping it silently. Taper nodes (ROADS stages 6 and 6r, `merge_lane.taper_length_m` / `taper_max_angle_deg` / `taper_min_length_m`, config marker `merge-taper=ROADS-6r`): where the single arm has as many counted lanes as the through arm (no added lane) and the link has exactly one counted lane, the node is accepted as a taper (deflection within the same limit; a way passing through the node gives the single and the through arm - its stretch on the through side is the through arm) only if the link meets the carriageway at most `taper_max_angle_deg` - both the chord to the link's first node `direction_probe_m` away and the link's fitted reference line at the node, so a link kinking in its last metres is caught (else `taper_angle`) and its stretch leaves an available length A = stretch - far-end clearance - the landing claimed by the stretch's other end of at least `taper_min_length_m` (else `taper_no_room`); a link that is a taper at both ends gives each half its stretch, and both are refused when that is below the minimum; a taper whose landing offset is held (`taper_offset_held`) is refused too. A taper is also refused when the link's own first metres (the chord `direction_probe_m` out) lie on the other side of the through arm than the side it lands on (`taper_side`): a link that meets a carriageway from across it, or a passing way whose far side the link reaches first, is a junction. A refused node is served as before stage 6: a junction with its patch. A link with more lanes is refused (`taper_ramp_lanes`). The taper yields: a lane-add landing at the other end of the link keeps its full length, and the taper end is laid onto the section resolved with that end as a junction. The link lands with counted width 0, its centre on the through arm's ramp-side outermost counted-lane edge; its lane widens from 0 to its own width with one smoothstep over `L_t` = max(`taper_length_m`, the clearance-landing length), capped at `landing_clear_max_m` and by A, and the landing offset uses the same `L_t`; the gore shoulders run as at any landed node (which side the other way lies on is read from the centre of a way's own counted lanes 10 m out, not from its reference line, which at a taper still lies inside the through lanes); at a taper the through arm's ramp-side bed - its shoulder and any verge beyond it - is the facing bed (ROADS stage 8a-1, config marker `taper-bed=ROADS-8a`): it starts at width 0 at the node and ramps to full width over the same overlap-free length `L_g` as at a landed node and the link's outer shoulder starts at the through arm's ramp-side shoulder. Over `[node, L_t]` the through arm's ramp-side edge is broken and the link's facing edge hidden, both solid beyond (ROADS stage 8a-2, `road_ribbons.cpp`: where a section's counted lanes have width 0, as at the taper's landed end, the ribbon's counted span is a zero-width span at their first edge instead of the attribute width, so the link adds no geometry there and the through arm's outer edge line runs through the node unbroken); no lane line is added on the single arm and the node gets no junction patch. `diagnose_merge_node` sets `MergeNodeDiagnosis::taper`; `--refusals` `RF` records tag such nodes `/taper` and `TR` records give every taper candidate's reason, ramp angle, stretch, far-end clearance, the other end's claim, A, two-taper and held flags and the fitted ramp angle, and `--spots` `E` records end with `taper dRl dRr` (the link's lane edges against the through arm's ramp-side lane edge; S and T may be the two ends of one passing way). Non-link merge arms (ROADS stage 7b, `merge_lane.non_link_arm_classes` / `fork_tie_deg`, config marker `non-link-arms=ROADS-7b`): a ramp arm that is not a `_link` way is accepted when the single, through and ramp arm are all `_link` ways or of a class listed in `non_link_arm_classes` (de.json: motorway, trunk, primary, secondary, tertiary; `[]` turns the rule off) and the lanes add up exactly (single = through + ramp counted lanes); otherwise it is refused `ramp_not_link`. Deflection, ramp angle and every later gate are the same as for a link, and the landing S-curve is checked against the ramp arm's own class radius (`min_edge_radius_m`; ROADS stage 8a-3, refusal `landing_curvature`, config marker `landing-curv=ROADS-8a3`), and it gets the same lane-add landing, gore and markings; it is never a taper. At a fork where neither of two non-link arms is clearly the through arm (their deflections from the single arm differ by at most `fork_tie_deg`), the through arm is the one with more counted lanes, and with equal lanes the left one. At a lane-add candidate (single = through + ramp counted lanes, classes and angles pass, not a taper) the through pair is joined with the ramp side as a hint (ROADS stage 8a-4, config marker `ramp-side-join=ROADS-8a4`): the through arm's lanes are matched to the single arm's lanes on the side away from the ramp, so the added lanes lie on the ramp's side; width matching only breaks ties among such placements, and turn tokens that name the other side keep the node refused (`added_not_on_ramp_side`). Every other join resolves as before. Hint gap (ROADS stage 9, `merge_lane.accept_min_gap_mm`, config marker `hint-gap=ROADS-9`): where the hint changes the through pair's join, the classifier resolves the ramp's stretch with it (room gates, no second check) and keeps the hint only if the landed lanes keep a lane-edge gap of at least `-accept_min_gap_mm` (250 mm) to the through lanes over the whole landing - the clearance landing's worst sampled gap; otherwise the node is classified, and every arm served, exactly as without the hint (landed or refused, e.g. `added_not_on_ramp_side`). The verdict is a function of the node alone, so an accepted node is landed in every tile; `MergeNodeDiagnosis` reports `hint_checked` / `hint_gap_mm` / `hint_dropped`. Fork roles (ROADS stages 10 and 10r, `merge_lane.role_tag_max_deflection_deg`, config marker `fork-role=ROADS-10r`): where both candidate arms deflect at most that many degrees (20) from the single arm and no way passes through the node, the through/ramp roles follow the tags before the geometry: S's `turn:lanes` decide where its tagged lanes hold through/none lanes and lanes turning only to one side (the arm on that side is the ramp; at a merge the arm whose tagged lanes carry only `merge_to_*` tokens is the ramp), else, at a fork only, ref continuity (exactly one arm shares a `;`-separated `ref` value with S; never a `_link` arm as the through arm when the other arm is no link), else the geometry and fork tie as above; at a fork where the tokens and the ref name different arms the geometry decides. A tag role that differs from the geometry's is kept only if the node, resolved with it, lands and the ramp's landing keeps a worst lane-edge gap of at least `-accept_min_gap_mm` (the stage 9 hint-gap measurement; an unknown gap keeps it); otherwise the node is classified, and every arm served, exactly as with the geometric roles - so the rule never refuses a node the geometry lands. Every later gate is unchanged, and the hint-gap check runs on the roles chosen. `MergeNodeDiagnosis` reports both candidates' deflections, the arm each signal names (`role_*`) and the role check (`role_checked` / `role_gap_mm` / `role_dropped`), and `--refusals` prints them as `RO` records (with name continuity, diagnostics only). Landed-merge lane mapping (ROADS stage 14, config marker `landed-align=ROADS-14`, `MergeLaneRules::landed_align` - code only, no de.json key): at a node classified as a lane-add landing (not a taper) the through pair's join takes the merge's lane mapping - its residual counts the single arm's added lanes (the ramp's lanes at the node, unmatched counted bands) at their full width instead of width 0, so the through arm's lanes continue the single arm's other lanes and the whole lateral delta goes to the absorbing side through the existing offset correction (prio first, then more counted lanes); before, a one-lane through arm met a three-lane single arm half a lane off and the ramp landed across its lane. Join widths, added-lane detection and ramps are unchanged; a split join, a placement conflict or an unchanged join leaves the node as before. Guard (same style as stages 9 / 10r, a function of the node alone): the mapping is kept only if the node still lands and the ramp's worst landing lane gap with it is known, not worse than without it and at least `-accept_min_gap_mm`; a node the mapping would refuse (ramp backward, landing too far, landing curvature) or that fails the guard is classified, and every arm served, exactly as without it. The stage 9 hint check and the stage 10r role check measure without the mapping, so their verdicts are those of stage 12. `MergeNodeDiagnosis` reports `align_changed` / `align_checked` / `align_applied` / `align_dropped` and both gaps, `--refusals` prints them as `AL` records. Landing centre on short links (ROADS stage 16, config marker `landed-centre=ROADS-16`, `MergeLaneRules::landed_centre` - code only, no de.json key): the landing offset subtracts the link's counted-lane centre at the node, probed with this end's offset at 0. On a link landed at both ends whose two ends' longest ramps (any band or the offset) sum to more than the stretch, the probe uses the lengths the stretch serves (both scaled as the section format requires), so the other end's offset ramp, which in the served section no longer reaches this end, is not subtracted; before, its unscaled contribution was, and the start's correction fed into the end's. Both ends are probed alike, independent of their order; a link whose unscaled ramps do not reach the other end is unchanged. Guard (stages 9 / 10r / 14 style): the stretch keeps it only if every changed end still lands and its worst landing lane gap is not worse than with the unscaled probe; otherwise the stretch is exactly as before (resolved again without the rule). `CrossSectionTrace` reports `landing_centre_scaled` / `landing_centre_unscaled_mm` / `landing_centre_dropped` and both gaps. The census `LC` records (ROADS stage 16-2) also judge the node on the single arm's normal at the node (the `E` record's measure) and the rest of the landing from `gore_step_m` on (`CrossSectionTrace` `landing_min_gap_beyond_node_mm`, diagnostics only): each record gives both verdicts, `LCSUM` keeps the old count and `LCSUM16` gives the new one. A `roads.geom` re-derive (new config hash and release id) is the only thing the game needs to pick it up; the ribbons read the joins and offsets from the served section, no game code changes. |
| Road carving into a copy of the level-0 height tile | `racing_game/core/src/world_terrain.cpp` (`fetch_and_decode`) | Stays in the game until it switches to the served `g2m.terrain.carved` (section 2.4, available since P2 slice 9); then the game step is removed, not kept as a fallback (owner decision 2026-10-05). The full delete list (smoothing, `RoadSurfacePatch`, deck clearance cut, `complete_road_profiles` and its retry, the src.osm grip and colour raster, junction fades) and the switch gate are in [P2 design section 10](../street_fidelity/p2_junction_design.md#10-consumer-switch-what-racing_game-needs-and-deletes). |

Details: [client_side.md](client_side.md).

### 2.6 Server, cache, releases

| | |
|---|---|
| Code | `include/g2m/server/{server,builtin_release,protocol,tile_store}.h`, `src/server/*.cpp`, `include/g2m/client/{cache,in_process_transport}.h`; HTTP (G6): `include/g2m/http/{http_wire,http_transport,http_server}.h`, `src/http/`, `apps/g2m_server/`. |
| Behaviour | `Server::handle()` routes a protocol v1 request. Resolver chain per layer: Cache (derived store under the release id), Derive (inputs resolved recursively), Upstream (local source store, later network). Results of Derive are written to the derived store. |
| Store | SQLite + blob files, content-addressed: [formats/cache_db.md](../formats/cache_db.md). |
| Release | Release id = SHA-256 over source tile hashes, layer versions and config hashes, classifiers and the world seed: [formats/release_manifest.md](../formats/release_manifest.md). Manifest `g2m.release/1`; server manifest `g2m.server/1` in [formats/protocol.md](../formats/protocol.md). |
| Status | In-process in the game. G6: protocol v1 over HTTP (`g2m_http`: `HttpTransport` = an `ITransport` client, `HttpServer` = a front end for any `ITransport`; binding in [../protocol/README.md](../protocol/README.md)) and the sidecar `apps/g2m_server` (one local release over a read-only source store, offline by construction, 127.0.0.1 by default; same release id as the in-process server for the same store and opt-ins). Not wired into racing_game. No served byte or release id changed. `g2m_cli` does not exist yet. Offline mode returns 503 degraded instead of touching the network. |
| Tests | `tests/server/test_server.cpp`, `test_tile_store.cpp`, `test_protocol.cpp`, `test_client_cache.cpp`, `tests/layer/test_release.cpp`, `test_pack.cpp`; `tests/http/test_http_wire.cpp`, `test_http_server.cpp` (`g2m_http_tests`: HTTP vs in-process byte-identical round trip of every endpoint and status, status mapping, malformed requests, concurrency); fuzz targets `packDirectory`, `httpRequest`, `httpResponse`. |

### 2.7 Farm fields: `g2m.fields.geom`

| | |
|---|---|
| Inputs | `g2m.src.osm`: the target's own level-2 tile; `additional_inputs_for` (four discovery stages) names the tiles covering each block's bounding box plus the widest cut, and the tile of every open chain end of a multipolygon relation. |
| Code | `include/g2m/layer/{field_tile,field_subdivide,field_rules}.h`, `src/layer/{field_tile,field_subdivide,field_rules,derive_fields}.cpp`; rules `data/field_rules/de.json` (embedded, SHA-256 in the config hash); wiring `builtin_release.h` (`include_fields`), `bake.cpp`, `apps/g2m_server --fields`, `TerrainService` (`LayerOptIn::fields`, `fields()`, `peek_fields`, `field_at`). |
| Output | `g2m.fields.geom` v1, encoding 10 ([fields_geom.md](../formats/fields_geom.md)), level 2: per tile every field touching it (id, OSM source, piece, land use, `crop=*`, area, row direction, flags, outline with holes, anchor) plus declined blocks. |
| Method | OSM `landuse=farmland/meadow/orchard/vineyard/farmyard` ways and multipolygon relations are cut along tracks, paths, roads, railways, ditches, streams, hedges, walls and tree rows and around water, wood, buildings and other land use, on a 1 m integer raster; small slivers are dropped; uncut blocks keep the exact OSM outline. All thresholds in `de.json`. |
| Ids | source (2 bits), OSM id (46 bits), piece (16 bits); stable across re-bakes as far as OSM allows; `match_field` finds a saved field again. What breaks an id: [fields.md](fields.md). |
| Config hash | `g2m.fields.geom/1 enc=10 impl=2 rules=<SHA-256 of de.json> raster=cell-centre-scanline-evenodd ... stages=4 candidates=ring1`. |
| Inputs | `g2m.src.osm` of the target and its eight neighbours (the candidate ring: a whole-tile field and a deep piece of a subdivided block are listed in the tiles they touch), then the cover tiles of each candidate block by discovery. |
| Tests | `tests/layer/test_fields_geom.cpp`, `tests/world/test_terrain_service.cpp` (fields case); golden `g3f_golden.txt`; fuzz target `fieldsGeom`. |
| Consumers | None yet. `racing_game` or the fork enables the layer (`LayerOptIn::fields`, bake layer name, or `g2m_server --fields`), reads `fields()`/`field_at`, stores the polygon copy and `FieldRef` in its saves. |
| Parcel data | Seam designed (source kind 2, reserved), not used. Hessen reference parcels are CC BY 4.0 per a third-party listing: [fields.md](fields.md). |
| Outline export | `g2m_fields_probe outlines DERIVED_DIR RELEASE_HEX out.bin` writes every field's outer ring, holes and anchor (owned copy, ascending id, checksummed, 5.04 MB for 26,432 fields) into one import file for a consumer that must not open the tile store; `outlines-check` compares a file with the layer. Not a layer, not part of the bake: [fields_geom.md](../formats/fields_geom.md) "Outline export". The farming game reads it next to `fields.csv`. |

Details: [fields.md](fields.md).

### 2.8 Soil: `g2m.src.soil` and `g2m.soil.grid`

| | |
|---|---|
| Inputs | `g2m.src.soil` (raw, level 2: the window of the global 1/480 degree lattice covering the tile plus one cell, 42 planes = 7 properties x 6 depths) and, optionally, `g2m.src.landcover` of the same tile. Coverage follows `g2m.src.soil`. |
| Code | `include/g2m/layer/{src_soil,soil_tile,soil_rules}.h`, `src/layer/{src_soil,soil_tile,soil_rules,derive_soil}.cpp`, importer `include/g2m/import/soil.h` + `src/import/soil.cpp`; rules `data/soil_rules/default.json` (embedded, SHA-256 in the config hash); fetch `tools/soil_fetch/fetch_soilgrids.py`; wiring `builtin_release.h` (`include_soil`), `bake.cpp`, `apps/g2m_server --soil`, `apps/g2m_tiler import-soil`, `TerrainService` (`LayerOptIn::soil`, `soil()`, `peek_soil`, `soil_at`, `soil_at_grid`, `field_soil`). |
| Output | `g2m.src.soil` v1, encoding 11 ([src_soil.md](../formats/src_soil.md)); `g2m.soil.grid` v1, encoding 12 ([soil_grid.md](../formats/soil_grid.md)), level 2: 32 x 32 cells of 32 m, per cell a state (Ok, NoSource, BuiltUp, Water) and for topsoil (0-30 cm) and subsoil (30-100 cm) sand / silt / clay (permille, sum 1000), USDA texture class (12), organic carbon, pH, coarse fragments, bulk density. |
| Method | Cell centre -> deterministic UTM reverse -> source lattice cell (one floor, then integers) -> thickness-weighted integer means per horizon -> renormalised texture -> ordered integer clauses give the class. Land cover class 50 / 80 at the centre -> BuiltUp / Water. A cell is a function of its position alone. |
| Source | ISRIC SoilGrids 2.0 (250 m, CC BY 4.0), fetched through the ISRIC WCS on the 1/480 degree lattice. Chosen by measurement against the Hessian soil survey BFD50: it separates loess from valley-floor soils, not aeolian sands; a regional source is a second raw scheme (seam designed, not used). Numbers, alternatives and attribution: [soil.md](soil.md). |
| Per field | `summarise_field_soil` / `TerrainService::field_soil`: area-mean values, dominant and mean texture class, class mask and sand/clay spread, over a fixed absolute 16 m lattice inside the polygon (tile-invariant). |
| Config hash | `g2m.soil.grid/1 enc=12 impl=1 rules=<SHA-256 of default.json> ...` (cell rule, landcover rule, view rule). |
| Tests | `tests/layer/test_soil.cpp`, `tests/world/test_terrain_service.cpp` (soil case), golden `g3s_golden.txt`, fuzz targets `srcSoil` and `soilGrid`. Sabotages S1-S20: `CLAUDE.md`. |
| Consumers | None yet. The farming game enables `LayerOptIn::soil` and reads `soil_at` / `field_soil`; it derives field capacity and wilting point from the texture itself. Root depth is not provided (SoilGrids has none): [soil.md](soil.md). |

Details: [soil.md](soil.md).

### 2.9 Buyer and supply-store candidates (site export)

Not a layer: a read-only tool, `g2m_site_export` (`tools/site_export/main.cpp`), reads every `g2m.src.osm` tile of a scope and writes one JSON file for the farming game, which places grain buyers and farm-supply stores from it. Details: [site_export.md](site_export.md).

---

## 3. Layer dependencies

Which tile of which layer is needed to build a tile of another layer. The labels carry the halo and neighbour rules.

```mermaid
flowchart TD
  OSM["g2m.src.osm - L2 1024 m"]
  DEM["g2m.src.elev.dgm1 - L2 1024 m"]
  LC["g2m.src.landcover - L2 1024 m"]
  EB["g2m.elev.base - L0 256 m"]
  H0["g2m.terrain.height L0 - copy of elev.base"]
  H1["g2m.terrain.height L1 to L6"]
  RG["g2m.roads.graph - L2"]
  RM["g2m.roads.geom - L2"]
  RL["g2m.rail.geom - L2 - opt-in"]
  TC["g2m.terrain.class - L0 to L6 - P2 slice 10"]
  FLD["g2m.fields.geom - L2 - farm fields"]
  SSRC["g2m.src.soil - L2 1024 m"]
  SOIL["g2m.soil.grid - L2 - soil facts"]
  CARVE["g2m.terrain.carved L0 - smoothed and carved"]
  CARVE1["g2m.terrain.carved L1 to L6"]
  BLD["buildings from LoD2 - planned"]
  TRE["trees and vegetation - planned"]

  DEM -->|"one L2 ancestor tile, 16 L0 tiles per source tile"| EB
  EB -->|"same key, byte-identical"| H0
  H0 -->|"4 children of the level below"| H1
  OSM -->|"own tile + the tiles covering each block, 4 discovery stages"| FLD
  SSRC -->|"same key"| SOIL
  LC -->|"same key, optional: built-up and water cells"| SOIL
  OSM -->|"own tile + 8 neighbours, 128 m halo"| RG
  RG -->|"same key"| RM
  OSM -->|"own tile + 8 neighbours, 128 m halo"| RL
  EB -->|"L0 tiles under owned pieces and chain anchors, margin 4 m"| RL
  EB -->|"every L0 tile near a road, margin 65 m"| RM
  LC -.->|"planned: L2 ancestor"| TC
  RM -->|"L2 tiles within 192 m, 1 to 4"| CARVE
  EB -->|"3 x 3 L0 neighbourhood"| CARVE
  CARVE -->|"4 children of the level below"| CARVE1
  RM -.->|"planned: same CarveModel"| TC
  EB -.-> TC
  OSM -.-> BLD
  DEM -.-> TRE

  classDef done fill:#d8f0d8,stroke:#2e7d32,color:#000;
  classDef plan fill:#eeeeee,stroke:#888888,stroke-dasharray:4 3,color:#000;
  class OSM,DEM,LC,EB,H0,H1,RG,RM,RL,CARVE,CARVE1,FLD,SSRC,SOIL done;
  class TC,BLD,TRE plan;
```

Tile-level rules worth remembering:

- `elev.base` has **no halo**. Two neighbouring tiles share no samples. Seams are handled by the consumers (render halo window, physics edge weld).
- The terrain pyramid needs all four children even for a tile at the data edge. A missing child counts as NoData, never as an error.
- `roads.geom` is the only built-in layer whose input list depends on the data (`additional_inputs_for`), in two discovery stages (D35): stage 1 names the DEM tiles under the complete ways and the `roads.graph` tiles holding every way incident to their nodes; stage 2, once those are resolved, names the DEM along every bridge incident to those nodes (65 m margin) and the `roads.graph` tiles of its nodes, so the far end of a bridge span is always an input, and (D48) the elev.base and `roads.graph` tiles of a 205 m square around every node of those bridges, which bound the 200 m abutment walk. Stage 1 also names (D57) the `roads.graph` tiles every segment of a tile way passes through, so every road crossing a tile way without a shared node (an underpass) is complete in the crossing graph, and (D63) the `roads.graph` tiles of a 61 m square around the end nodes of every tile way, which bound the way-boundary support of a covered crossing. Other derivers use one stage.
- A `terrain.carved` L0 tile (and a `terrain.class` L0 tile, which also reads the land cover level-2 tiles holding its 257 x 257 nodes) reads its own and its 8 neighbouring `elev.base` tiles and every `roads.geom` tile within 192 m (one typically, at most four). Each junction is stored only in the `roads.geom` tile holding its smallest node id; the 192 m radius is what makes that sufficient ([design section 5](../street_fidelity/p2_junction_design.md#5-tile-invariance)).
- `g2m.fields.geom` is the second layer (after `roads.geom`) whose input list depends on the data: stage 1 names the tiles covering every block of the tile (bounding box + widest cut), later stages the tile of each open relation chain end. A field is the same record in every tile it touches ([fields.md](fields.md)).
- `g2m.soil.grid` reads exactly its own tile of `g2m.src.soil` (the raw tile already holds the lattice window with a margin) and optionally its own `g2m.src.landcover` tile: no neighbours, no halo. A cell does not depend on which window it was read from ([soil.md](soil.md)).
- `roads.geom` at the DEM edge, on loops and on over-wide bands (ROADS stage 12, config marker `geom-edge=ROADS-12`): no tile is refused whole for one stretch. An `elev.base` input the release's coverage excludes (the server sets `InputTile::outside_coverage` from the manifest, never from store state or timing) is explicitly absent like an outside-coverage context graph: every stretch (and bridge / tunnel walk) whose samples need it declines with the existing stretch decline record (`NotFound`, "road DEM: missing elevation dependency"); an `elev.base` input inside coverage that cannot be resolved still fails the tile ("required dependency absent"). A closed loop way (first node = last node, one stretch) fitted by the rounded-corner fallback keeps its shared node sharp, so both anchors lie on that node (the fallback used to round it and start and end 0.7-1.4 m off, failing "reference endpoints"). A stretch whose cross-section has a band wider than de.json's `max_band_mm` (20000, the format cap) declines (`LimitExceeded`, "roads.geom: cross-section band width ..."), e.g. a 45 m `width` split over two lanes. Encoding unchanged (10); the decline messages are new values of the free-text reason, not a new code.
- `rail.geom` has two discovery stages like `roads.geom`: stage 1 the 3 x 3 `src.osm` tiles, stage 2 (`additional_inputs_for`) the `elev.base` level-0 tiles near the pieces the tile owns and near both ends of their bridge or tunnel chains. A missing DEM tile declines the piece, it does not fail the tile.
- A tile in the 1 km halo of the region may have no DGM1 coverage: 85 such tiles were skipped at import (`import_report_home-2026-09r1.json`).

---

## 4. Runtime tile request

What happens when the game needs a terrain tile. This is the physics path with prefetch. The render path is the same up to "decode"; it then builds a chunk mesh instead.

```mermaid
sequenceDiagram
  participant PS as physics_sim TileManager
  participant SRC as G2mTerrainSource
  participant STR as PhysicsTerrainStreamer
  participant LD as HeightTileLoader worker
  participant WT as racing_game WorldTerrain
  participant SV as g2m::Server
  participant ST as tile store
  participant DV as deriver

  Note over STR: every tick between World steps: update()
  STR->>LD: request L0 keys of keep set, gate keys first
  LD->>WT: fetch height tile
  WT->>SV: TileRequest terrain.height L0 key
  SV->>ST: cache lookup under release id
  alt hit
    ST-->>SV: container bytes
  else miss
    SV->>DV: derive from inputs, resolved recursively
    DV-->>SV: new tile
    SV->>ST: write tile
  end
  SV-->>WT: container
  WT->>WT: decode, smoothing, carve road patch at L0
  WT-->>LD: HeightTile
  LD-->>STR: poll() completion, Ready or Absent or Failed
  STR->>STR: install in ResidentHeightSet
  STR-->>PS: gate ready, World may step
  PS->>SRC: acquire_prefetch_inputs(key) on tick thread
  SRC-->>PS: immutable snapshot of resident tiles
  PS->>SRC: fill_tile_from(snapshot) on background lane
  SRC-->>PS: 256 x 256 heights, node-registered
  PS->>PS: install spare into Jolt heightfield body
  Note over PS,SRC: stale snapshot - prefetch_inputs_current false - falls back to a synchronous fill
```

Notes:

- The tick-time path never calls the server. Only the loader workers do.
- The gate (clock freeze) is a function of position and radius only. Velocity and timing never change which tiles are required, so the simulation stays deterministic.
- Render chunks use the same decoded tile from `WorldTerrain::height_tile()` (cached, mutex-guarded), then `gather_window` and `build_chunk`.
- Code: `include/g2m/phys/physics_streamer.h` (the header comment documents the order), `bridges/physics_sim/include/g2m/ps_bridge/g2m_terrain_source.h`, `racing_game/core/src/world_terrain.cpp`, `physics_sim` `core/src/terrain/tile_manager.cpp` (prefetch tickets). Test: `bridges/physics_sim/tests/test_prefetch_snapshot.cpp`.

---

## 5. Data sources

Files are under `S:\claude_code\geo2map_data\downloads\` (not in git). The full licence and URL text is in `S:\claude_code\geo2map_data\SOURCES.md`; this table is the summary. "Used" means a pipeline stage reads it today.

| Dataset | Provider | Licence | Attribution duty | Local path | Stage | Status |
|---|---|---|---|---|---|---|
| DGM1, 1 m terrain heights | HVBG Hessen | dl-de/zero-2.0 | Optional (we keep it) | `downloads/dgm1/PKT_*.zip` (8 files, 8.5 GB) | `import-dem` -> `g2m.src.elev.dgm1` | **Used** |
| DGM1, 1 m terrain heights (Mannheim/Viernheim strip) | LGL Baden-Wuerttemberg | dl-de/by-2.0 | **Required**: "Datenquelle: LGL, www.lgl-bw.de" | `downloads/lgl_bw_dgm1/dgm1_32_*_2_bw.zip` (59 files) | `import-dem --bw-data` -> `g2m.src.elev.dgm1` (merged with Hessen at the border) | **Used** (corridor region) |
| OSM Regierungsbezirk Karlsruhe extract | Geofabrik / OpenStreetMap | ODbL 1.0 | **Required** | `downloads/karlsruhe-regbez-latest.osm.pbf` | `import-osm` (second `--pbf`), merged with the Hessen extract | **Used** (corridor region) |
| OSM Hessen extract | Geofabrik / OpenStreetMap | ODbL 1.0 | **Required**: (c) OpenStreetMap contributors; share-alike for derived databases (affects served packs, G7) | `downloads/hessen-latest.osm.pbf` | `import-osm` -> `g2m.src.osm`; roads, grip, colours, farm fields (`g2m.fields.geom`) | **Used** |
| ESA WorldCover 2021 v200 | ESA | CC BY 4.0 | **Required** | `downloads/ESA_WorldCover_10m_2021_v200_N48E006_Map.tif` | `import-landcover` -> `g2m.src.landcover` | **Used** |
| Copernicus GLO-30 DEM tiles N49 and N50 | Copernicus / ESA | Copernicus DEM licence | **Required** (DLR, Airbus, EU, ESA text in SOURCES.md) | `downloads/Copernicus_DSM_COG_10_N49_00_E008_00_DEM.tif`, `..._N50_...` | Planned fallback for DGM1 gaps | Downloaded, not used |
| HVBG LoD2 3D buildings | HVBG | **dl-de/by-2.0** | **Required** (HVBG source line, SOURCES.md) | `downloads/hvbg_lod2/` (1.2 GB) | Planned: buildings (street fidelity P4) | Downloaded, not used |
| HVBG DOM1 surface model | HVBG | dl-de/zero-2.0 | Optional | `downloads/hvbg_dom1/` (4.2 GB) | Planned: trees (P5) | Downloaded, not used |
| HVBG DOP20 orthophotos | HVBG | dl-de/zero-2.0 | Optional | `downloads/hvbg_dop20/` (4.8 GB) | Planned: colours, QA (P5, P6) | Downloaded, not used |
| ATKIS Basis-DLM Hessen | HVBG | dl-de/zero-2.0 | Optional | `downloads/hvbg_basis_dlm/` (298 MB) | Planned: road width, lanes (P1) | Downloaded, not used |
| Frankfurt Baumkataster | Stadt Frankfurt | dl-de/by-2.0 | **Required** | `downloads/frankfurt_baumkataster/` | Planned: trees (P5) | Downloaded, not used |
| Thuenen dominant tree species | Thuenen Institute | CC BY 4.0 | **Required** (citation with DOI in SOURCES.md) | `downloads/thuenen_tree_species/` | Planned: trees (P5, P6) | Downloaded, not used |
| Copernicus HRL tree cover and leaf type | Copernicus Land Monitoring Service / EEA | Free and open (Regulation (EU) 1159/2013) | **Required** (EU, Copernicus, EEA) | `downloads/copernicus_hrl/` | Planned: trees (P5) | Downloaded, not used |
| ISRIC SoilGrids 2.0 (sand, silt, clay, organic carbon, pH, coarse fragments, bulk density at six depths, mean predictions, 250 m) | ISRIC - World Soil Information | CC BY 4.0 (ISRIC README; WCS: no fees, no access constraints) | **Required**: "Soil data: SoilGrids 2.0, ISRIC - World Soil Information, CC BY 4.0 (Poggio et al. 2021, SOIL 7, 217-240, doi:10.5194/soil-7-217-2021)" | `S:\geo_data\soil\soilgrids_rmh\` (42 GeoTIFFs, 5.1 MB, fetched 2026-10-30 by `tools/soil_fetch/fetch_soilgrids.py`, manifest with SHA-256) | `import-soil` -> `g2m.src.soil`; `g2m.soil.grid` | **Used** (opt-in layer) |
| HLNUG BFD50 Hessen soil survey 1:50 000 (soil units and substrate text) | HLNUG Hessen (ArcGIS REST service `boden/bfd50`) | Believed CC BY; **not confirmed at the source** | Unknown until confirmed | not downloaded (400 point queries only) | Reference to judge SoilGrids; candidate regional source and the only candidate for usable root depth | Measured 2026-10-31, not used |
| BGR BUEK200 / BUEK1000 soil maps | BGR | Not confirmed at the source | Unknown until confirmed | not downloaded | Candidate Germany-wide regional source | Not measured |
| Hessen reference parcels (InVeKoS Feldblöcke, FLIK) | Land Hessen (geoportal.hessen.de, WFS) | CC BY 4.0 per a third-party listing (source.coop `de_he`); confirm at the source | **Required**: "(c) Land Hessen, CC BY 4.0" | not downloaded | Seam for `g2m.fields.geom` (source kind Parcel) | Researched 2026-10-31, not used |
| DWD phenology | Deutscher Wetterdienst | GeoNutzV | **Required**: source reference | `downloads/dwd_phenology/` | Planned: seasons (P6) | Downloaded, not used |

Attribution status in the game: the `racing_game` manifest lists only the DGM1 attribution today. OSM, WorldCover and the others are not in a credits screen yet (R5 is not done). See [open questions](#9-open-questions-and-contradictions).

---

## 6. Roadmap

Two plans meet here: the engine phases G0 to G8 (in `racing_game/PLAN.md` section 12 and `PLAN.md` here) and the street fidelity phases P0 to P8 ([../street_fidelity/plan.md](../street_fidelity/plan.md)).

```mermaid
flowchart TB
  G0["G0 skeleton, geodesy - done"]
  G1["G1 server core, raw layers, tiler, cache - done"]
  G2["G2 terrain pyramid, render chunks, physics bridge - done for height"]
  G2C["G2 terrain.class deriver - done"]
  G3A["G3 A,B roads.graph and roads.geom codec - done"]
  G3C["G3 C profile acceptance - in progress"]
  G3D["G3 D junction surfaces and carving - served, consumer switch open"]
  G3E["G3 E ribbons, markings, bridge bodies - open"]
  G3F["G3 F route acceptance - open"]
  G4["G4 routing - slices 1, 2, 4, 5 of 5 done"]
  G5["G5 land cover, buildings, water, vegetation - planned"]
  G6["G6 HTTP transport and sidecar server - done"]
  G7["G7 hosted server - planned"]
  G8["G8 worldwide - planned"]
  P0["P0 OSM tag coverage probe - done"]
  P1["P1 lane-aware cross-section - slices 1-7 done"]
  P2["P2 junction surfaces, carving, furniture - slices 1-9 of 12 done"]
  P3["P3 markings - planned"]
  P4["P4 buildings - planned"]
  P5["P5 trees - planned"]
  P6["P6 seasons - planned"]
  P7["P7 facades - planned"]
  P8["P8 imagery QA - optional"]

  G0 --> G1 --> G2 --> G3A --> G3C --> G3D --> G3E --> G3F
  G2 -.-> G2C
  G3F -.-> G4
  G3D -.-> G5
  G1 -.-> G6 --> G7 --> G8
  P0 --> P1 --> P2 --> P3
  P1 -.-> G3D
  P2 -.->|"P2 is G3-D"| G3D
  P2 -.->|"terrain.class deriver"| G2C
  P4 --> P5 --> P6 --> P7 --> P8

  classDef done fill:#d8f0d8,stroke:#2e7d32,color:#000;
  classDef part fill:#fff3cd,stroke:#b58900,stroke-dasharray:4 3,color:#000;
  classDef plan fill:#eeeeee,stroke:#888888,stroke-dasharray:4 3,color:#000;
  class G0,G1,G2,G3A,G6,P0,P1 done;
  class G3C,G3D,G4,P2 part;
  class G2C,G3E,G3F,G5,G7,G8,P3,P4,P5,P6,P7,P8 plan;
```

| Item | Status | Where it is described |
|---|---|---|
| Terrain pyramid, render chunks, physics bridge, prefetch ring | Implemented | [terrain.md](terrain.md), `racing_game/PLAN.md` G2/R2 |
| `terrain.carved` deriver | Implemented (street fidelity P2 slice 9), opt-in, no consumer yet | section 2.4, [../street_fidelity/p2_junction_design.md](../street_fidelity/p2_junction_design.md) section 6 |
| `terrain.class` deriver | Implemented (street fidelity P2 slice 10, terrain migration phase 6), opt-in, no consumer yet; physics class mode in `g2m_phys` and the bridge | section 2.4, [../formats/terrain_class.md](../formats/terrain_class.md), [../street_fidelity/p2_junction_design.md](../street_fidelity/p2_junction_design.md) section 6.5 |
| G3 A: identity-preserving graph | Implemented | [../g3_road_pipeline.md](../g3_road_pipeline.md) |
| G3 B: graph and geom tile encoding, derivation, opt-in serving | Implemented | [../g3_road_pipeline.md](../g3_road_pipeline.md), [../formats/road_geom.md](../formats/road_geom.md) |
| G3 C: reference lines and vertical profiles | Foundation implemented, acceptance open | [../g3_profile_foundation.md](../g3_profile_foundation.md), [../g3_reference_lines.md](../g3_reference_lines.md) |
| G3 D: junction surfaces and server-side carving | In progress as street fidelity P2: junction surfaces served (slice 8), carved heights served (slice 9), terrain.class served and the physics class mode wired (slices 10-11, terrain migration phase 6; the render class window D62); the home census and the game switch open | [../g3_road_pipeline.md](../g3_road_pipeline.md) section D, [../street_fidelity/p2_junction_design.md](../street_fidelity/p2_junction_design.md) |
| G3 E: ribbons, markings, bridge bodies | Open; turn-lane arrows fixed by an explicit token table (merge_to_*, slight_*, sharp_* get their own glyphs, vault G2M-024) | section E, [client_side.md](client_side.md) |
| G3 F: route acceptance | Open | section F |
| Street fidelity P0 (tag probe) | Done | [../osm_tag_coverage_home.md](../osm_tag_coverage_home.md) |
| Street fidelity P1 (lane-aware cross-section) | Slices 1 to 7 implemented (context, node tags, base and join resolution, encoding 6, consumer API: carve footprint, lane queries, grip-raster envelope, carved profile features) | [../street_fidelity/p1_cross_section_design.md](../street_fidelity/p1_cross_section_design.md) |
| Street fidelity P2 (junction surfaces, carving, furniture = G3-D) | Slices 1-9 of 12 done: rules, surface height, junction rings and clusters, junction heights, the completion tier and furniture as library functions, served since slice 8 in `roads.geom` encoding 7 (junctions, furniture, provenance); slice 9 serves the carved heights `g2m.terrain.carved`; slice 10 serves `g2m.terrain.class`, slice 11 wires the physics class mode and the render class window (D62), slice 12's G-6 underpass census exists and underpass decks are served (roads.geom encoding 9, D53-D58), home run open; both owner questions answered 2026-10-05 (switch gate not zero gaps, relaxed profiles served flagged) | [../street_fidelity/p2_junction_design.md](../street_fidelity/p2_junction_design.md) |
| Street fidelity P3 to P8 | Planned, nothing written | [../street_fidelity/plan.md](../street_fidelity/plan.md) section 6 |
| G4: routing, guidance, map geometry | Slices 1-2 implemented (routable graph, edge-based A* with ALT, oneway, via-node restrictions, heading-aware snapping, region graph from roads.graph tiles; `g2m_route`), slice 4 (guidance manoeuvre list, with lane hints from `turn:lanes`) and slice 5 (client map tiles at three LODs); slice 3 turn restrictions in `roads.graph` encoding 6 and via-way rules in the search | [../routing_design.md](../routing_design.md) |
| G6: protocol v1 over HTTP, sidecar `g2m_server` | Implemented (plain HTTP, localhost by default; not wired into racing_game) | [../protocol/README.md](../protocol/README.md), [../formats/protocol.md](../formats/protocol.md), [../formats/pack.md](../formats/pack.md) |
| G7: hosted server (TLS, auth, rate limits, upstream chaining, CDN) | Planned; prerequisites listed in [../protocol/README.md](../protocol/README.md) "Not in G6" | `PLAN.md` |

---

## 7. How to rebuild and run

Only commands that exist in the code as of this date. Run from `S:\claude_code\geo2map_engine` in a VS 2022 developer shell (`tools\ci.ps1` enters one itself).

### 7.1 Build and test the library

```powershell
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure
```

**Test temp directories.** Tests never create folders in the system temp dir. `tests/support/test_tmp.h` is the one helper: each test process gets its own root `<base>/g2m_run_<pid>_<time>` (`temp_root()`, `fresh_path(tag)`, RAII `ScopedTempDir` that retries removal on Windows and reports a leftover on stderr), removed when the process ends, pass or fail (Catch listener in `catch_main.cpp` plus `atexit`). `<base>` is env `G2M_TEST_TMP`, else `<build tree>/test_tmp` (compile definition), else the system temp dir. A test that needs a temp path uses these; a new `std::filesystem::temp_directory_path()` in a test is a leak.

CI (see `tools/ci.ps1` header and `CLAUDE.md` for the exact legs):

```powershell
tools\ci.ps1                 # default fast run
tools\ci.ps1 -Full           # every leg, every test
```

There is no docs-only mode in `tools/ci.ps1`. A docs-only change needs no build.

### 7.2 Import raw data into a store

The tiler is built by default (`G2M_BUILD_APPS` is ON). All subcommands are in `apps/g2m_tiler/main.cpp` (`usage()`).

```powershell
g2m_tiler resolve regions.json#home --pbf hessen-latest.osm.pbf --out home.resolved.json
g2m_tiler import regions.json#home --pbf hessen-latest.osm.pbf --store STORE_DIR --scope SCOPE `
    --dem-data DGM1_DIR --wc-data WORLDCOVER_DIR --jobs N --pin
g2m_tiler stats --store STORE_DIR --scope SCOPE
g2m_tiler index-hash --store STORE_DIR --scope SCOPE
```

`import` runs resolve + `import-dem` + `import-osm` + `import-landcover` and writes `import_report_<scope>.json`. `--pbf` may be given several times and `--bw-data DIR` adds the Baden-Wuerttemberg DEM (see [raw_layers.md](raw_layers.md) "Two DEM sources"); `--dem-data` becomes optional when `--bw-data` is given. The individual `import-*` subcommands take `--resolved` instead of the region argument. `import-soil --resolved R --store S --scope X --data DIR [--data DIR2] [--jobs N] [--pin]` imports the soil source (not part of `import`; the data sets come from `tools/soil_fetch/fetch_soilgrids.py`, see [soil.md](soil.md); Rhein-Main-Hessen: 2173 tiles in 1.9 s). `diff-scopes` compares two stores tile by tile. `check-dem-nodata` reports DEM tiles with no data. The real home import (scope `home-2026-09r1`) took 131 s and wrote 3170 tiles (807 MB) per its report.

### 7.3 Bake derived layers

```powershell
g2m_tiler bake --store STORE_DIR --scope SCOPE --derived DERIVED_DIR `
    --layers g2m.elev.base,g2m.terrain.height [--levels 0-6] [--jobs N] [--pin] [--keep-going]
```

Without `--keep-going` the bake stops with the first failing tile (exit 1; the failing level is still attempted in full first, and the tiles that worked stay in the derived store). With `--keep-going` it bakes every other tile, lists each failure (layer, level, key, x/y, message) in the JSON report's `"failures"` and on stderr, counts them per level (`"failed"`) and layer (`"failed_total"`), and exits 3 if any failed. The release id does not depend on the flag.

`--store` must be a finished, `--pin`ned scope. The result does not depend on `--jobs`. Without `bake`, a consumer derives tiles on demand through `g2m::Server` into its own derived store (`racing_game` does this for the home region, store `S:\claude_code\geo2map_cache\home-r1\baked`). Levels a layer does not have are skipped (`roads.*` exist only at level 2). Naming `g2m.roads.graph` in `--layers` adds the road graph deriver to the release; naming `g2m.roads.geom` adds both; naming `g2m.terrain.carved` adds the carved deriver and both road derivers; naming `g2m.terrain.class` adds the class deriver and everything carved needs; naming `g2m.rail.geom` adds only the rail deriver (it needs `elev.base` and `src.osm`, not the road layers) (`src/import/bake.cpp`: `include_roads` / `include_geometry` / `include_carved` / `include_classes` / `include_rail`). Adding them changes the release id; terrain-only bakes keep the old one.

Farm fields: `--layers g2m.fields.geom --levels 2` (level 2 only; the layer has no other level). Rhein-Main-Hessen, 2173 tiles: 68 s with `--jobs 6`.

Soil: `--layers g2m.soil.grid --levels 2-2` (adds the soil deriver; needs `g2m.src.soil`, uses `g2m.src.landcover` when present; coverage follows the soil tiles). Rhein-Main-Hessen, 2173 tiles: 0.77 s, 3.4 MB.

Carrying rows across a release id change, and checking a store (`carry`, `check-store`, `manifest`; full rules in [terrain.md](terrain.md) "Carrying rows across a release id change"):

```powershell
g2m_tiler carry --store STORE_DIR --scope SCOPE --derived DERIVED_DIR `
    --layers g2m.terrain.height,g2m.roads.graph --old-rid OLD_RID_HEX [--old-manifest M.json] [--dry-run]
g2m_tiler check-store --store STORE_DIR --scope SCOPE --derived DERIVED_DIR `
    --layers g2m.elev.base,g2m.terrain.height [--levels 0-6] [--require-complete]
g2m_tiler manifest --store STORE_DIR --scope SCOPE --layers L[,L...] [--out M.json] [--derived DERIVED_DIR]
```

Merging a finished bake of the same release id from another derived store (`import-store`, see [terrain.md](terrain.md) "Importing a finished bake"):

```powershell
g2m_tiler import-store --from SOURCE_DERIVED_DIR --derived TARGET_DERIVED_DIR --rid RID_HEX [--layers g2m.roads.graph,g2m.roads.geom] [--dry-run]
```

### 7.4 Probes

```powershell
g2m_osm_tag_probe --pbf F --region REGIONS.json#NAME --out-md F --out-json F
g2m_road_probe STORE_DIR SCOPE utm32n/2/455/5421 out.csv [--exceptions] [--profiles]
g2m_fields_probe stats DERIVED_DIR RELEASE_HEX [fields.csv]
g2m_fields_probe png DERIVED_DIR RELEASE_HEX SOURCE_DIR SCOPE out.png [--tile X,Y] [--tiles N] [--mpp M]
g2m_soil_probe stats SOIL_DIR SOIL_RELEASE FIELDS_DIR FIELDS_RELEASE [fields_soil.csv]
g2m_soil_probe png SOIL_DIR SOIL_RELEASE FIELDS_DIR FIELDS_RELEASE out.png [--tile X,Y] [--tiles N] [--mpp M] [--horizon 0|1] [--lonlat LON,LAT]
g2m_osm_near STORE SCOPE ZONE E N RADIUS [--nodes]          # OSM ways (tags) and, with --nodes, nodes within RADIUS m of a UTM point
g2m_spot_dump STORE SCOPE SCRATCH_DIR ZONE E N RADIUS [--way ID] [--step M] [--cross S] [--grid HALF REF_Z] [--census HALF_M [--csv F] [--portals F] [--bridge-ends F] [--baseline]]
g2m_rail_census STORE_DIR SCOPE ZONE EMIN EMAX NMIN NMAX [CSV] [--spot E N] [--baked DERIVED_DIR RID]
```

All are under `G2M_BUILD_APPS`. See `tools/osm_tag_probe`, `tools/road_probe/README.md`, `tools/rail_census/main.cpp` (railway census: ways, bridges, tunnels, rail-bridge-over-road crossings; numbers in [rail.md](rail.md)), `tools/osm_near` and `tools/spot_dump` (the served roads.geom entries at a spot, profile / DEM / carved height along a way, the declined-entry census of a box, and with `--census HALF --portals FILE.csv` the 7a-1 portal census: tunnel floor end vs ground profile end per portal node; `--baseline` switches D64/D65 off for a before/after; `--bridge-ends F` is the bridge-end census: per node a non-tunnel bridge stretch ends at, the deck end against the profiled ground stretches, declined stretches, and the deck end against the bare DEM and against `terrain.carved` 1.5 m along each approach, paved / unpaved; `--grid HALF REF_Z` prints the carved terrain minus REF_Z in cm on a 1 m grid). The probes never write to the tile cache (spot_dump derives into its own SCRATCH_DIR).

### 7.5 Use it from the game

`racing_game` reads `data/world/world_config.json`: source store `${RG_G2M_HOME}` (default `S:\claude_code\geo2map_cache\home-r1`), scope `home-2026-09r1`, derived store `${RG_G2M_HOME}/baked`. Nothing in that repo bakes it. See `racing_game/CLAUDE.md` section "World config".

### 7.6 Where the release id changes

The rail layer is opt-in like the carved one: a release without `g2m.rail.geom` keeps its id (tested against the manifest built without the flag). A release with it has another id, and editing `data/rail_rules/de.json` changes it too (the file hash is in the config hash).

Any change to a deriver's config text, a layer version, an encoding version, a classifier or a source tile changes the release id. That is by design: a new id means new derived tiles. Changing only docs or tests does not.

---

## 8. Glossary

| Term | Meaning |
|---|---|
| Layer | A named, versioned set of tiles, e.g. `g2m.terrain.height`. Raw (imported) or baked (derived). |
| Raw layer | Imported from a source file. Names start with `g2m.src.`. Level 2. |
| Baked layer | Made by a pure deterministic deriver from other layers. |
| Deriver (`IDeriver`) | A pure function: input tiles + config -> output tile bytes. |
| Tile | One cell of a layer, stored as a `g2m.tile/1` container. |
| Tile key | `utm<zone>n/<level>/<x>/<y>`. Packed into 64 bits for storage. |
| Tile level | Level L covers 256 * 2^L metres per side. Level 0 = 256 m, level 2 = 1024 m, level 6 = 16384 m. |
| Cell-registered | A sample sits at the centre of its cell (half-metre offsets for 1 m cells). Used by render and the stored height tiles. |
| Node-registered | A sample sits on a lattice corner. Used by the physics heightfield tiles (255 m, 256 samples). |
| Halo | Extra data around a tile that is read but not owned, so neighbours agree. `roads.graph`: 128 m. Render chunk: a 67 x 67 window around 65 x 65 vertices. |
| Stretch | A section of one road between two junctions or structure boundaries. The unit of horizontal and vertical fitting in `roads.geom`. |
| Reference line | The fitted horizontal centre line of a stretch (straights, clothoids, arcs). |
| Profile | The vertical line of a road: height along the reference line, bounded by class grade and curvature. |
| Complete way | An OSM way with all its nodes, even outside the tile. Needed so a profile never fits a clipped fragment. |
| Declined stretch | A stretch the fitter refused, kept in `roads.geom` with an explicit reason. |
| Encoding | The byte format of a tile body (1 elev, 2 landcover, 3 osm, 4 road graph, 5 road geom). |
| Config hash | SHA-256 of a deriver's own config text. Part of the release id. |
| Release | A frozen, named set of layers and source tiles that the server serves. |
| Release id (rid) | SHA-256 over source tile hashes, layer versions and config hashes, classifiers, world seed. |
| Scope | A name for one import into a store, e.g. `home-2026-09r1`. |
| Source store / derived store | The imported raw tiles / the cache of derived tiles. |
| Pin | Marks a scope as finished and protected from eviction. |
| Resolve | Turn a region definition into a list of level-2 tiles (interior runs + halo). |
| Resolver chain | Cache, then Derive, then Upstream, inside `g2m::Server`. |
| Gate | The set of physics tiles that must be resident before the simulation clock may advance. |
| Prefetch ring | Extra tiles loaded around the gate set, plus a look-ahead square along the velocity. |
| Snapshot input | An immutable copy of resident tiles that a background thread uses to fill a physics tile. |
| Golden hash | A recorded hash of an encoder or deriver output. Must equal on Windows and Linux. |
| NoData | `INT32_MIN` in height tiles. |
| Datum | Vertical reference: DHHN2016 normal heights for DGM1. |
| Street fidelity P0 to P8 | The phased plan for lane, marking, building and tree detail. |

---

## 9. Open questions and contradictions

These are listed, not resolved. Each needs an owner decision or a check.

1. **G3 endpoint heights vs class grade.** [../g3_road_pipeline.md](../g3_road_pipeline.md) (checkpoint, top) says the priority between endpoint heights and class grade "needs an owner choice". [../g3_profile_foundation.md](../g3_profile_foundation.md) says endpoint heights and class bounds "retain priority". `racing_game/PLAN.md` G3 status says the grade-policy question "is withdrawn" (it came from reading an underpass as a deck slope). The geo2map docs still show it pending. **Resolved 2026-10-05 (owner):** measured endpoint heights win. Where honouring them needs a grade steeper than the class bound, the profile keeps the endpoint heights and the stretch is flagged as a grade exception (the existing exception mechanism), not clamped. [../g3_road_pipeline.md](../g3_road_pipeline.md) and [../g3_profile_foundation.md](../g3_profile_foundation.md) say so now; the `racing_game` note about a withdrawn question stays true for the underpass case.
2. **HVBG LoD2 licence.** `geo2map_data/SOURCES.md` records dl-de/**by**-2.0 (attribution required) after reading the primary metadata. [../street_fidelity/plan.md](../street_fidelity/plan.md) and `PLAN.md` 3.9, 5.3 and 13 plan with dl-de/**zero**-2.0 for HVBG products. **Resolved 2026-10-05 (documents):** `street_fidelity/plan.md` and `PLAN.md` 3.9, 5.3 and 13 now plan with dl-de/by-2.0 and attribution for LoD2; the attribution list must include it before buildings ship.
3. **Attribution is not shown to players.** `racing_game`'s manifest lists only the DGM1 attribution. OSM (ODbL), WorldCover (CC BY 4.0) and Copernicus are in use or downloaded, but the credits screen (R5) is not built.
4. **Where road carving lives.** Today `racing_game` carves a road patch into the level-0 height tile after decode. The roadmap (G3-D) says the server derives carved heights and `terrain.class` from the same geometry. Until G3-D, two consumers that skip the game's step would see uncarved terrain. **Resolved 2026-10-05 (owner):** carving stays in `racing_game` (`WorldTerrain::fetch_and_decode`, level 0) until G3-D ships server-side carved heights. When G3-D lands, the game consumes the server's carved heights and its own carve step is REMOVED, not kept as a fallback: one source of truth for render and physics (same principle as the G2M-010 grip rule). The P2 design ([section 10](../street_fidelity/p2_junction_design.md#10-consumer-switch-what-racing_game-needs-and-deletes)) lists what the game needs and deletes. Status: the server layer `g2m.terrain.carved` exists since P2 slice 9 (section 2.4); the game has not switched yet. It also moves the game's profile completion to the server. Owner question Q1 is answered (2026-10-05): work-in-progress states are acceptable, so the switch does not wait for zero uncarved stretches; the census lists the remaining ones.
5. **`CLAUDE.md` of this repo is partly stale.** It still describes `elev.base`, `terrain.height`, `bake`, roads and the road probe as not built or planned in places. This docs folder is checked against code; `CLAUDE.md` should be reconciled.
6. **PLAN.md vs code, terrain.** PLAN.md 6.1 describes multi-source blending and a 16 m halo for `elev.base`. The code is DGM1-only without halo. (`g2m.terrain.class` has its deriver since P2 slice 10.)
7. **PLAN.md vs code, CLI.** PLAN.md 3.10 and 5.5 describe a CLI that differs from the real `g2m_tiler` subcommands. `apps/g2m_server` and `g2m_cli` are not built.
8. **`LayerEncoding` enum.** Resolved 2026-10-05: the enum now lists the road encodings (`RoadGraph` 4, `RoadGraphNodeTags` 5, `RoadGeom` 5, `RoadGeomCrossSection` 6). Ids are per layer, so the same number can name two layers' encodings.
9. **Height quantiser unification (Q3).** PLAN.md records it as undecided: the half-even quantiser (DGM1 importer) and the older ties-away-from-zero `quantise_height` (everything else) both exist.
10. **85 DGM1 halo tiles without coverage.** Accepted until the GLO-30 fallback exists. Heights there are NoData.
11. **Pin values differ between documents.** `bridges/physics_sim/physics_sim.pin` holds `b90a531...`; older PLAN text mentions `5c648a5` and `be36545`; `racing_game` pins other commits. Which is the supported combination? Check `git submodule status` in `racing_game`.
12. **Is roads baked for the home store?** `bake` accepts the road layers (code verified), but this review did not run it and did not check whether `S:\claude_code\geo2map_cache\home-r1\baked` already holds `roads.*` tiles.
13. **Street fidelity plan is partly outdated.** Resolved 2026-10-05: its section 9 now says what has been downloaded. Since 2026-10-05 LoD2, DOM1, DOP20, Basis-DLM, tree datasets, HRL and phenology are downloaded ([section 5](#5-data-sources)).
14. **Road curvature exceptions: decided or not?** `tools/road_probe/README.md` says the owner must choose how served geometry represents curvature exceptions. [../g3_reference_lines.md](../g3_reference_lines.md) says the owner continuation selects "preservation with explicit curvature exceptions", and the `roads.geom` config hash text contains `curvature-exceptions=true`. The probe README reads as undecided, the other two as decided.
15. **Stale bake flags in a format doc.** Resolved 2026-10-05: road_graph.md and g3_road_pipeline.md now say `--levels 2-2` (the real tiler flag, `apps/g2m_tiler/main.cpp`).

---

## 10. Index of all documents

| Topic | Document |
|---|---|
| This overview | `docs/pipeline/README.md` |
| Farm fields | [fields.md](fields.md), [../formats/fields_geom.md](../formats/fields_geom.md) |
| Soil | [soil.md](soil.md), [../formats/src_soil.md](../formats/src_soil.md), [../formats/soil_grid.md](../formats/soil_grid.md) |
| Places (map release) | [places.md](places.md), [../formats/places.md](../formats/places.md) |
| Roads overview (map release) | [roads_overview.md](roads_overview.md), [../formats/roads_overview.md](../formats/roads_overview.md) |
| Detail pages | [raw_layers.md](raw_layers.md), [terrain.md](terrain.md), [roads.md](roads.md), [rail.md](rail.md), [client_side.md](client_side.md) |
| Terrain and roads, illustrated (cross-sections, owner per step, physics seam) | [terrain_and_roads.html](terrain_and_roads.html), text twin [terrain_and_roads.md](terrain_and_roads.md) |
| Terrain migration plan (racing_game -> geo2map) | [../terrain_migration_plan.md](../terrain_migration_plan.md) |
| Byte formats | [../formats/README.md](../formats/README.md): [tile_container](../formats/tile_container.md), [src_elev](../formats/src_elev.md), [src_landcover](../formats/src_landcover.md), [src_osm](../formats/src_osm.md), [pack](../formats/pack.md), [release_manifest](../formats/release_manifest.md), [regions](../formats/regions.md), [protocol](../formats/protocol.md), [cache_db](../formats/cache_db.md), [road_graph](../formats/road_graph.md), [road_geom](../formats/road_geom.md), [rail_geom](../formats/rail_geom.md), [places](../formats/places.md) |
| G3 road pipeline | [../g3_road_pipeline.md](../g3_road_pipeline.md), [../g3_profile_foundation.md](../g3_profile_foundation.md), [../g3_reference_lines.md](../g3_reference_lines.md) |
| Street fidelity | [../street_fidelity/plan.md](../street_fidelity/plan.md), [../street_fidelity/p1_cross_section_design.md](../street_fidelity/p1_cross_section_design.md), [../street_fidelity/p2_junction_design.md](../street_fidelity/p2_junction_design.md), [../osm_tag_coverage_home.md](../osm_tag_coverage_home.md) |
| Design plan | `PLAN.md` (this repo), `racing_game/PLAN.md` section 12 (milestones) |
| Architecture map and rules | `CLAUDE.md` |
| Road probe | `tools/road_probe/README.md` |
| Source data, licences | `S:\claude_code\geo2map_data\SOURCES.md` |

## Remote TerrainService consumer (2026-10-22)

`TerrainServiceConfig::remote_transport` plus `remote_manifest` selects a remote,
release-pinned data source. It skips local source/derived stores and derivation;
the existing job scheduler, priorities, coalescing, decoders and decoded LRU
cache remain the same. The caller supplies and owns a shared thread-safe
`ITransport` (for example HTTP wrapped in `ClientCache`) and checks the manifest
identity before opening. Required layer flags are checked against the manifest.
`nullptr` retains the existing local-store pipeline. The library adds no HTTP
dependency: racing_game constructs the HTTP transport and its disk cache.

Geographic elevation ingestion primitive: [COG sampling and reprojection](geographic_elevation.md).

Offline canonical elevation preparation: [combined pipeline](elevation_preparation.md), [Terrarium sampling](terrarium_elevation.md), [Mapterhorn WebP preparation](mapterhorn_preparation.md), [source blending](elevation_blending.md).

Bounded local Mapterhorn archive extraction: [PMTiles v3](mapterhorn_pmtiles.md).
On-demand acquisition of Mapterhorn and OSM (in progress, data files and loaders only so far): [acquisition](acquisition.md).

Bridge visual limits and clearance: [bridge_appearance.md](bridge_appearance.md).
