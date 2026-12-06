# Terrain heights

Back to [pipeline overview](README.md). Code: `include/g2m/layer/{terrain_layers,derive_terrain,height_tile}.h`, `src/layer/{terrain_layers,derive_terrain,height_tile}.cpp`.

## Layers

| Layer | Version | Levels | Encoding | Input | Config hash text |
|---|---|---|---|---|---|
| `g2m.elev.base` | 1 | 0 | 1 (SrcElev) | `g2m.src.elev.dgm1` (the one level-2 ancestor tile) | `g2m.elev.base/1 dgm1-only` |
| `g2m.terrain.height` | 1 | 0 to 6 | 1 (SrcElev) | L0: `g2m.elev.base` same key. L1 to L6: the 4 children of the same layer one level down | `g2m.terrain.height/2 L0-passthrough-of-elev.base; L1-L6 mean-of-4 half-even pyramid` |
| `g2m.terrain.carved` | 1 | 0 to 6 | 1 (SrcElev) | L0: `g2m.elev.base` 3 x 3 neighbourhood + `g2m.roads.geom` L2 tiles within 192 m. L1 to L6: the 4 children of the same layer | `g2m.terrain.carved/1 smooth+carve L0 roads.geom enc=9 radius=192 junction=D42 underpass-deck=1 underpass-walls=steep/1 carve=<sha256>; L1-L6 mean-of-4 half-even` ([format](../formats/terrain_carved.md)) |
| `g2m.terrain.class` | 1 | 0 to 6 | 7 (TerrainClass) | L0: the carved L0 inputs + `g2m.src.landcover` L2 tiles holding any of its nodes. L1 to L6: the 4 x 4 same-layer tiles of level L-1 around the children (D49) | `g2m.terrain.class/1 nodes=257 L0 carve-ownership ...; L1-L6 rank-max 3x3 centre-then-row-major window=4x4` ([format](../formats/terrain_class.md)) |

```mermaid
flowchart TD
  SRC["g2m.src.elev.dgm1 L2: 1024 m, 1024 x 1024 samples"]
  EB["g2m.elev.base L0: 256 m, 256 x 256, 1 m cells"]
  L0["terrain.height L0: same bytes as elev.base"]
  L1["terrain.height L1: 512 m, 2 m cells"]
  L2["L2: 1024 m, 4 m cells"]
  L6["L6: 16384 m, 64 m cells"]
  RG["g2m.roads.geom L2: tiles within 192 m"]
  C0["terrain.carved L0: smoothed, roads carved"]
  C1["terrain.carved L1 to L6: mean of 4"]
  SRC -->|"16 windows"| EB --> L0
  L0 -->|"mean of 4, half-even"| L1 -->|"mean of 4"| L2 -->|"..."| L6
  EB -->|"3 x 3 neighbourhood"| C0
  RG --> C0
  C0 -->|"mean of 4, half-even"| C1
  LC["g2m.src.landcover L2"]
  K0["terrain.class L0: 257 x 257 nodes, carve ownership"]
  K1["terrain.class L1 to L6: rank-max 3 x 3"]
  EB --> K0
  RG --> K0
  LC --> K0
  K0 --> K1
  classDef done fill:#d8f0d8,stroke:#2e7d32,color:#000;
  class SRC,EB,L0,L1,L2,L6,RG,C0,C1,LC,K0,K1 done;
```

## Carrying rows across a release id change

The release id covers every layer's version and config hash, the classifier tables and the source snapshot ([README](README.md) 2.3). Switching one opt-in layer on (roads, fields, soil, rail) or changing one deriver moves EVERY derived row to a new scope, although the elevation rows would be re-derived byte for byte. `g2m_tiler carry` (`include/g2m/import/carry.h`, `src/import/carry.cpp`) re-scopes those rows instead of deriving them again, and only when it can prove the result would be identical.

- **What is carried.** `g2m.elev.base` and `g2m.terrain.height` (all levels). They read only raw source layers or each other, have one discovery stage and no additional inputs. `g2m.roads.graph/geom`, `terrain.carved/class` and the opt-in layers are not carried: the roads layers add dynamic inputs that are only known after resolution, and the rest read them. The list is a table in `carry.cpp` (`kEligible`).
- **Strict acceptance, per row.** All of: the layer's version and config hash in the OLD manifest equal the target release's; the row's header `layer_version` equals it and its `rid` is the old release id; the target release's coverage covers the tile; and the sorted input body hashes the target would resolve equal `header.inputs` exactly. Raw inputs are looked up in the source store at the source scope, derived inputs in the target scope (rows planned in the same call count; pyramid levels are processed in ascending order). An input inside coverage but not present in the target scope is unknown, not absent: the row is skipped. A mismatch anywhere means skip, never carry.
- **What is written.** One new row per carried tile in the target scope that refers to the SAME stored body (content-addressed; reference count + 1, no body bytes copied), with the header re-encoded with the new rid and every other field untouched. All rows of a call go in one sqlite transaction (`TileStore::carry_rows`); a row whose source changed in between or whose target address is taken is skipped and counted, never replaced. Pins are copied. The old scope stays as it is; evict it separately when it is no longer wanted.
- **The old config hashes.** A tile header carries the layer version but not the config hash, so the old release's manifest is needed. `bake` and `TerrainService::open` write it next to the derived store as `<derived dir>/releases/<rid hex>.json` (`write_release_manifest_file`); `carry` also writes the target's, so the next change can carry from it. A store written before this has none: pass `--old-manifest` (`g2m_tiler manifest` prints and, with `--out`, writes the manifest that the CURRENT code derives for a layer list; for an old release use the build that created it) or nothing is carried.
- **Dry run.** `--dry-run` plans everything and prints, per layer, the rows carried, already there and skipped, with one line per skip reason ("input body hashes differ", "an input is inside coverage but not present in the target scope", "outside the target release's coverage", "header layer_version differs", ...), and a whole layer skipped with its reason ("config hash differs", "layer version differs", "layer is not carry-eligible"). It writes nothing, not even the manifest file.
- **Proof.** `tests/unit/test_carry.cpp` `[import][carry]`: bake `terrain.height` (release R1), switch the roads graph on (R2), carry R1 to R2 into a copy of the store, bake R2 fresh into an empty store and require every carried container (header and body) to equal the fresh one byte for byte, with the same row counts; a changed raw input body must be skipped (and the pyramid ancestors above it with it), a changed config hash must skip the whole layer, a second carry finds everything already there, and the store stays consistent (`check_consistency`).

**Checking a store.** `g2m::import::check_store(derived, manifest, layers, min_level, max_level)` (and `g2m_tiler check-store`, exit 4 with `--require-complete`) counts the rows under the release's scope per (layer, level) against what its coverage lists, from the index only. A client calls it at start so a half-baked or wrongly scoped store is reported instead of silently derived into. `manifest` for it is `TerrainService::manifest()`.

**The pre-bake rule.** A supported region is fully baked for the exact release the game uses (the release id of its layer list and source snapshot); a start check (`check_store` / `g2m_tiler check-store --require-complete`) enforces it, and on-demand derivation happens only outside the region. `g2m.roads.geom` is never derived on the drive path: a missing tile there must fail fast or fall back, never block the gate (a cold derive costs 12-19 s per tile, see the load-speed report). The drive path asks with `never_derive` (`TerrainService::road_geom(key, priority, DerivePolicy::Never)`, wire header `G2M-Derive: never`, status 424 / `TileState::NotBaked`; docs/protocol/README.md "never_derive") and treats NotBaked as "not baked" rather than waiting. Inside a product job the same call is `ProductContext::road_geom(key, DerivePolicy::Never)` (the game reads roads.geom there): the join carries the policy in its job key (Derive = option 0, Never = option 1), so a Never and a Derive join of one tile are separate jobs - the Never caller never waits for a derive, the Derive caller never sees NotBaked, a baked tile is served to both from the store - and a NotBaked arrives in the product as `Outcome::state == TileState::NotBaked`, not Failed. After a release id change the unchanged elevation rows are carried (above); `roads.geom` is baked again.

**Pre-bake checklist (one place).** (1) The bake names the release's FULL layer set: the opt-in layers are part of the release id, so `g2m_tiler bake --layers g2m.terrain.height` alone writes under ANOTHER rid than a game that also uses roads/fields/soil/rail, and the game then finds an empty scope (the trap Racing hit); pass `--expect-rid HEX` (the game's rid) so the bake refuses before writing. (2) Verify with `g2m_tiler check-store --require-complete` after the bake and with `TerrainService::check_release_complete` at game start. (3) `roads.geom` on the drive path is asked with `G2M-Derive: never` / `DerivePolicy::Never`. (4) Finished rows move between stores with `carry` (same layers, new rid, unchanged inputs) and `import-store` (same rid, any layer); neither derives.

**The start check in the game (no tiler needed).** `TerrainService::check_release_complete(layers, min_level, max_level)` (local mode; empty `layers` = every derived layer of the manifest) runs `g2m::check_release_store` (`g2m/server/store_check.h`): one pass over the scope's index, bodies never read, nothing derived or written. Per (layer, level) it reports `expected` (tiles of the layer's coverage), `present` (of those, the tiles that have a row - a stray row elsewhere cannot hide a hole), `missing` and `extra` (rows the coverage does not name); `complete()` is true when nothing is missing. Chosen: compute it at open, no cached summary in the manifest file - a cached summary has to be invalidated by every row change (bake, carry, import-store, a put from another process), and a stale "complete" is exactly the failure the check exists to prevent, while the live pass costs about 1 us per row. Measured (release, scratch copy of the baked drive_home store, 21224 rows, 4 layers x 7 levels, warm file cache): 20-27 ms per call including the coverage enumeration; a store ten times larger is therefore a few hundred ms, which fits once at start. `g2m_tiler check-store` prints the same report with its own timing (`check N ms`).

**Resolve counters and failed puts.** `Server::layer_counters()` / `TerrainService::layer_counters()` (`include/g2m/server/layer_counters.h`) return, per layer and summed over the live releases: `hit` and `miss` of the derived-store Cache step, `derive` and `derive_ns` (the `derive()` call only, not the resolution of its inputs), `put_ok` and `put_fail` of the derived-store writes. The resolve path costs relaxed atomic adds (one block per release layer, fixed at `add_release`); only the call allocates, so poll it at 1 Hz. A failed put no longer vanishes: it is counted and printed once per distinct error text on stderr (layer, key, release id, message). `g2m_tiler bake`, `carry` and `check-store` print the release id and the layers it contains to stderr, and `--expect-rid HEX` makes them refuse before writing anything when the layer list defines another release (the opt-in layers are part of the id: `--layers g2m.terrain.height` alone is not the release of a game that also uses the road layers). `carry --dry-run` and `check-store` open the derived store read-only.

## Importing a finished bake from another store (same release id)

`g2m_tiler import-store --from DIR --derived DIR --rid HEX [--layers L[,L...]] [--dry-run] [--expect-rid HEX]` merges the rows of a finished derived store into another store that has the **same release id** - any layer, including `roads.graph` and `roads.geom` - without re-deriving anything (`include/g2m/import/store_import.h`, `TileStore::import_rows`). `--from` is opened read-only; with `--dry-run` the target is opened read-only too.

Per row of the source scope: its header rid must equal `--rid` and the body must hash to the header's body hash (checked from the bytes, not from the index); a row that fails either aborts the whole import and leaves the target as it was (exit 1). An address the target already holds with the same body is counted as `already equal` (so a re-run is a no-op); an address that holds **another** body is a conflict: listed, never overwritten, exit 5 (the other rows are still imported). Everything is one SQLite transaction of the target; bodies go in like `put` stores them (small ones inline, large ones as blob files, a body already present is shared with reference count +1, the size total is kept); pins are copied; the target's size cap is not applied. A blob file written before an abort stays as an orphan, never a row without its body.

`check-store --require-complete` on the target afterwards counts rows per (layer, level) against the release's coverage, for the roads layers as for the others (counts, not keys).

## Lattice and units

- Every terrain tile has 256 x 256 samples, **cell-registered** (sample at the cell centre) and **row 0 = south** (`HeightTile`, `height_tile.h`). Sample (i, j) of tile `key` is at `(min_easting + (i + 0.5) * 2^level, min_northing + (j + 0.5) * 2^level)`.
- Heights: int32, 1/256 m. NoData = `kHeightNoData` = INT32_MIN. A tile header can carry a `height_offset` that the reader adds to every non-NoData sample (racing_game decodes it that way).
- Datum: DHHN2016 normal heights (as delivered by DGM1).
- Downsampling: mean of 4, half-to-even rounding. A child that is missing (no coverage) counts as all NoData. An output sample is NoData if any of its 4 source samples is NoData (`downsample_2x2()`, `height_tile.h`).

## What is NOT here

- No road carving in `terrain.height`: it serves raw DGM1 heights. The carved heights are the separate opt-in layer `g2m.terrain.carved` (street fidelity P2 slice 9; section 2.4 of the [overview](README.md), [format](../formats/terrain_carved.md)), which no consumer reads yet.
- No blending with other elevation sources, no halo. (PLAN.md 6.1 describes both; the code does not.)
- `terrain.class` tiles exist (opt-in, [format](../formats/terrain_class.md)) but no consumer reads them yet: land colour and grip in the game still come from `g2m.src.landcover` and `g2m.src.osm` directly, see [client_side.md](client_side.md). The physics bridge can already fill from them (class mode), and `g2m_world` builds the render `ClassWindow` from them (`chunk_terrain_classes.h`, `ViewSource::terrain_classes`, `TerrainService::terrain_class`; D62).

## Consumers

1. `racing_game` `rg::WorldTerrain` (`core/src/world_terrain.cpp`) fetches `g2m.terrain.height` tiles, decodes them, optionally smooths (all levels), and at levels 0-2 (`carve_max_level`, default 2) carves a road patch from `g2m.roads.geom`. The result feeds both render chunks and physics. Step-by-step comparison with the served carve: [terrain_and_roads.md](terrain_and_roads.md) T4/T5.
2. `g2m_ps_bridge` (`bridges/physics_sim`) exposes the same tiles to `physics_sim` as an `ITerrainSource` ([client_side.md](client_side.md)).

## Tests and goldens

`tests/layer/test_derive_terrain.cpp`, `test_terrain_pyramid.cpp`; goldens `testdata/golden/g2_golden.txt`; carved layer: `tests/layer/test_terrain_carve.cpp`, golden `g3d_golden.txt`; mesh and physics seam tests in [client_side.md](client_side.md). Acceptance in `racing_game/PLAN.md` G2: heights equal DGM1 within 1/256 m, chunk borders bit-identical, `fill_tile` allocation-free and worker-count invariant.

### Cancelling running derives (quit and world switch)

`JobScheduler::shutdown` only cancels jobs that have not started; a running job used to finish, and a derive can take 10-30 s
(`roads.geom`, `terrain.carved`), so quitting with derives in flight waited for all of them (Racing measured 271 s). Derives are
now cancelled cooperatively:

- **One flag per service.** `Server::cancel_derives(bool)` / `TerrainService::cancel_derives(bool)` set an atomic flag; the
  `TerrainService` destructor sets it before the scheduler shuts down. A world switch calls `cancel_derives(true)`, lets the running
  jobs drain and calls `cancel_derives(false)`.
- **How it reaches deep code.** The server installs a `CancelScope` (`g2m/core/cancel.h`, a thread-local pointer to the flag)
  around every deriver call; deriver code asks `cancel_requested()` (one relaxed load, nothing when no scope is installed) and
  returns `cancelled_error()` (`ErrorCode::Cancelled`). `IDeriver` and `DeriveRequest` are unchanged. The checks sit BETWEEN steps,
  never in an innermost loop: the server checks before every input resolve and discovery stage and before the derive; `roads.geom`
  checks per closure round, discovery stage, decoded input, build stage, stretch, cross-section entry, plan way / shared node,
  lane component (solve and markings), merge round and junction node; every other deriver checks first thing in `derive()`.
  Partial results of a cancelled plan/solve never escape: the caller checks `cancel_requested()` right after the call and returns
  the error before reading them.
- **What a cancelled derive leaves.** Nothing: the server never reaches `cache_put` for it (no row, no blob), the roads.geom
  closure memo drops the target's rounds, nothing is counted as a derive, and the result is not cached as a failure
  (`TileState::Cancelled` is never stored in the product cache). Flights waiting on it get the same answer. On the wire it is a 503
  with the message `kCancelledMessage` ("cancelled") and `TerrainService` maps it to `TileState::Cancelled`. A request served from the
  derived store is unaffected while the flag is set; one that would derive answers cancelled at once. After `cancel_derives(false)` the
  same tile derives normally.
- **Measured** (empty derived dir, 12 tiles incl. the three heaviest, 4 workers, quit at 13 different moments between 0.7 and 13 s):
  quit-to-exit 19-261 ms (was 15.5 s with 12 tiles and 4 workers in the same scenario). The longest step between two checks is one lane
  component solve / one plan loop iteration; see the numbers in the item-K hand-over.

Contract details:

- **Scopes nest.** `CancelScope` restores the previous pointer, so a derive that resolves another on the same thread keeps the right flag.
  The `terrain.carved` carve pass runs on its own threads; it captures the caller's flag and checks it once per row (256 rows per
  tile, a few ms each), so it ends within one row.
- **Retry rule.** With a plain flag, requests submitted while it is set are cancelled too (Cancelled at once, nothing written). A caller
  that switches worlds calls `cancel_derives(true)`, waits until its running jobs have returned, and only then `cancel_derives(false)`
  and resubmits; it never clears the flag while a job still runs. Shutdown never clears it.
- **Counters.** `LayerCounters::cancelled` counts abandoned derives; they are neither `derive` nor `put_fail`. Nothing is negative-cached:
  flights, `TerrainService` tickets (`TileState::Cancelled`, not stored in the product cache) and product jobs all answer a later request
  by deriving normally (tests `[world][terrain_service][cancel]`).
- **What a flag cannot interrupt**: a blocking upstream HTTP fetch, a sqlite call waiting on `busy_timeout` (5 s default) in a store read
  or put, a source tile decode, and one lane component solve / one stretch profile. None of them exceeded 2 s in the measured scenario
  (local sources, no upstream; worst quit-to-exit 261 ms); they are not interrupted inside, only before the next step.
- **Caches that outlive a derive** stay valid: the roads.geom closure memo is dropped per target at derive end or cancel (never holds a
  half-built round: an entry is inserted only after its round completed); `DecodedElevMemo` inserts a decoded tile only after the decode
  returned; the derived store and the memory cache are written only by a derive that reached `cache_put`.

### Ribbon LOD (item M): a coarser road mesh with distance

`build_road_ribbons` (road ribbons, `include/g2m/world/road_ribbons.h`) cuts every ground-drawn ribbon triangle where the terrain bends and emits it whole when its edges and the lattice nodes inside it stay within `RoadRibbonOptions::drape_tolerance_m` (8 mm) of its plane. The LOD makes that tolerance a per-step choice:

- **API (additive).** `RoadRibbonOptions::lod_step` (0 = default = the mesh as before, bit-identical), `lod_drape_tolerance_m` (the tolerances of steps 1..n) and `lod_seam_band_m`. `g2m/world/ribbon_lod.h`: `load_ribbon_lod_file(path)` reads the table (format `g2m.ribbon_lod/1`, `data/ribbon_lod/ribbon_lod_default.json`, integers in mm, strictly ascending, unknown keys rejected) and `apply_ribbon_lod(options, table, step)` fills the three fields. A step beyond the list throws `std::invalid_argument`. Shipped table: steps 1/2 = 20/50 mm, seam band 2 m ([AS], from the measurement below). No number is in code.
- **Junction patch cells (junction LOD, branch claude/junction-lod).** A junction patch is cut on the 1 m terrain lattice whatever the step - at step 2 the cut loop, not the tolerance, was the cost (tile 458,5431: 203k cells, 672k lattice-cell clips; `ribbons.junction_surfaces.{arms,triangulate,clip,height,emit,flat_test}` StageTimer sub-stages). The optional table key `lod_junction_cell_m` (whole metres, 1..64, one per step, non-decreasing; shipped `[2, 4]` [AS]; absent = 1 everywhere) lets a step emit a lattice-aligned cell of that size as ONE piece when every lattice node in it stays within the step's tolerance of the plane through its four corners (else it falls back to 1 m cells inside it). Not applied: in a junction where the paving changes (its paving edge is split per 1 m cell by a near-linear distance) and in a cell within `lod_seam_band_m` of a tile grid line (a neighbour tile may sit at another step), so the outline against the ribbons keeps its 1 m vertices there. A coarse cell carries every lattice node on those of its polygon edges that lie on its box lines and is fanned from its centre (fan from a boundary vertex would hide collinear nodes in one long edge), so it shares vertices exactly with 1 m and coarse neighbours: no T-junction (test: no vertex inside another triangle's edge, more than the 1 m patch has - sabotage "no node insertion" fails it); the outline against a RIBBON is still only tolerance-closed, like ribbon against ribbon. Triangles: a 2 m cell is no smaller than its four 1 m cells (step 1 saves time, not triangles), a 4 m cell is about half; elsewhere the patch deviates from the terrain by at most the step's tolerance, the same bound the ribbons keep. Independent of the step: the ring-triangle loop clips each lattice column once and skips rows a column strip cannot reach (same polygons as clipping every cell from the triangle, step 0 byte-identical: 14 real tiles, `HASH` unchanged vs 3351c8b). Test: `tests/world/test_ribbon_lod.cpp` "coarser junction cells ..." (step-0 identity, area equal to the 1 m patch, every vertex and triangle centre within the tolerance, plane and bumpy ground, recorded sabotages).
- **Allocation cut in the drape (branch claude/drape-batch).** The cost of `LatticeDrape::add` was not the height lookup (the node window answers all but ~100 reads per tile) but per-call temporaries: `cut_emit` copied every slab and cell polygon into a fresh vector and every piece got an index vector, and the vertex-sharing `unordered_map` allocated one node per vertex (tile 458,5431 step 0: ~12 M allocations, drape.add 34 per call). Now `cut_emit` keeps its polygons in member scratch (two point arenas plus reused split buffers, same cuts in the same order) and the vertex table is an open-addressing map; allocations per tile fall 50-58 % at step 0 (A 5.9 -> 2.5 M, B 10.0 -> 5.2 M, C 12.1 -> 6.0 M) and the whole-tile build 25-29 % (interleaved A/B, release, 1 thread, best of 6: 777/1245/1423 -> 550/929/1036 ms at step 0, 442/799/860 -> 391/669/734 ms at step 2 for the 12-tile box mean, tile B, tile C). Output byte-identical: all 14 census tiles at steps 0, 1 and 2 hash-equal to b119bdb (`--threads N --thread-step S` prints `REFHASH`). The census can attribute allocations per stage (`threads.cpp`, `StageTimer` + `t_alloc_counter`). What is left is the junction patch's own per-cell vectors (clip / emit / height sub-stages, ~2.8 M of the remaining ~6 M on tile C).
- **Allocation cut in the junction patch (branch claude/junction-alloc).** `add_junction_surfaces` kept a fresh vector for every 1 m cell clip, split, twist part, emit id list and a `std::map` node per patch vertex. Now one `JScratch` per call holds every polygon/list (capacity kept across cells and patches; `clip_into` writes into it) and the vertex table is an open-addressing `PatchVertices` (generation-stamped clear, lookup and insert only, so no output order depends on it). Allocations per tile: step 0 A 2.46 M -> 52 k, B 5.16 M -> 86 k, C 6.03 M -> 86 k; step 2 A 1.83 M -> 52 k, B 3.46 M -> 86 k, C 4.49 M -> 86 k. Whole-tile build (interleaved A/B, release, 1 thread, best of 6, 12-tile box mean / tile B / tile C): step 0 552/925/1037 -> 436/692/760 ms, step 2 387/670/733 -> 302/514/532 ms. Output byte-identical: all 14 census tiles at steps 0, 1, 2 hash-equal (REFHASH); `--threads 1,2,3,6` buffers identical. Test: `test_ribbon_lod.cpp` "junction patches built together equal the same patches built alone" (each junction twice in a row, recorded sabotages S1/S2).
- **Road paint cost (branch claude/road-paint-cost).** `build_road_paint` (called per served tile by the game, not part of the ribbon build) cost 251/423/369 ms (12-tile box mean / tile B / tile C, step 0; 133/260/207 ms at step 2) and 5.1/9.1/8.0 M allocations per tile: `clip` returned a fresh vector per call (several growth allocations each, ~20 clips per overlay triangle) and every triangle/band/dash piece kept its own `Poly`. Now one set of polygon buffers per call (`clip_into`, reused from triangle to triangle and band to band; output order and every float operation unchanged): 68/117/93 ms at step 0, 36/72/53 ms at step 2, 31 allocations per tile. Paint follows the LOD step only through the input mesh (a coarser ribbon has fewer triangles to paint); nothing about what is painted changed. Output byte-identical: the paint mesh of all 14 census tiles at steps 0, 1, 2 hash-equal before/after, `--threads 1,2,3,6` identical. Census: `G2M_CENSUS_PAINT=1` times, counts and hashes `build_road_paint` of each tile (the ribbon build runs untimed); stages `paint.{copy,validate,band,emit,finish}`. Test `test_road_paint.cpp` "paint scratch reuse" (a mixed tile paints like each ribbon alone, recorded sabotage P1).
- **Unit of choice.** One step per `build_road_ribbons` call, i.e. per level-2 tile (the `RoadRibbonTile` product the game's producer builds; the key of a game-side product job must include the step). A finer unit than the tile is not supported: the seam rule below is defined on the level-2 tile grid.
- **What a step changes.** Only the plain drape: road bed, verge, junction patch (including the junction cell twist test). Markings keep `drape_mark_tolerance_m` (3 mm) at every step, they sit a few mm above the bed. Considered and rejected: coarser station spacing and lane-marking detail - the triangle count is dominated by the lattice cuts, which the tolerance removes; the physics road surface is a different product and is not touched (nothing in `src/layer/road_*` or the physics tiles reads these options).
- **Seams (closed, no skirt).** `LatticeDrape::near_tile_grid(box)` is true when the axis-aligned box of an edge's two end points, grown by `lod_seam_band_m`, reaches a line of the global grid (multiples of `key.size_m()` in absolute metres, both axes). An edge for which it is true is judged with the finest tolerance (`drape_tolerance_m`), at any step. The predicate depends only on the edge's end points and the global grid, so the two tiles that share an edge decide it identically and insert the same vertices on it. Rows are assigned to a tile by their centre, so a shared row edge is always within about 1 m of the grid line (band 2 m). Interior decisions (the flatness test of the uncut shortcut) stay per triangle.
- **Measured** (`g2m_ribbon_census ... --box ... --lod data/ribbon_lod/ribbon_lod_default.json`, release, 1 thread, 12 tiles with roads around tile 454,5422 incl. the heaviest of the three load-speed tiles; tools/ribbon_census/lod.cpp):

| step | tol | triangles | vs step 0 | build ms/tile mean (max) |
|---|---|---|---|---|
| 0 | 8 mm | 10,272,418 | 100 % | 1129 (2139) |
| 1 | 20 mm | 6,891,037 | 67 % | 820 (1622) |
| 2 | 50 mm | 5,494,359 | 53 % | 693 (1450) |

  Terrain vs ribbon on 0.5 m probes over every non-paint triangle within 10 cm of the terrain surface (decks, ramps and tunnels at their own height are excluded): the verge strips never stand off the terrain by more than the step's tolerance (8 / 20 / 50 mm, both directions); the junction patch deviates by at most 12 mm at step 2 (0 mm at step 0); on the road bed the probes with the terrain more than 5 cm above the ribbon are 8873 / 8873 / 8878 of 29 / 19 / 15 million (the same pre-existing spots at every step - bridge approaches, not the drape), more than 2 cm 18179 / 18187 / 160838, more than 1 cm 24310 / 257185 / 428149. A ribbon is lifted a few mm above the terrain by design, so "below the terrain" means exactly the terrain-above columns.
- **Seams measured** (17 edge-adjacent tile pairs of the same box, every step combination; same-kind free edges within 2 m of the shared grid line, collinear and overlapping): the largest height difference along such an edge pair is 5.1 mm at 0|0 (the pre-existing baseline: 512 vertices of one tile fall inside an edge of the other with the strips cut at different places), 7.3 mm for every combination in which the first tile is coarse (0|1, 0|2, 1|2, 2|2, ...) - never above the finest tolerance (8 mm) and independent of the neighbour's step. So the seams are not vertex-identical even at step 0 (an existing property of the strips, not of the LOD); the LOD adds at most 2.2 mm to the largest step across a seam and no crack.
- **Step 0 is byte-identical to the pre-LOD mesh**: vertex and index buffers (FNV hash over both) of 14 real tiles with roads - the 12 of the box above and the other two heavy tiles 444,5415 (1.42 M triangles) and 458,5431 (1.62 M) - are equal between 4ee4f42 and this build (`g2m_ribbon_census` prints `HASH` lines in both). Heavy tiles per step, ms: 444,5415 1403 / 1057 / 957; 458,5431 1678 / 1542 / 1479; 454,5422 (the slowest of the box) 2139 / 1622 / 1450; triangles of the first two: 1.42 M / 1.02 M / 0.90 M and 1.62 M / 1.12 M / 0.93 M.
- **Not covered by a unit test**: that `build_road_ribbons` hands the finest tolerance to `set_seam` (the census above measures it); the unit tests cover the predicate, the two-tile edge on a gentle terrain (with the sabotage that turns the rule off failing it), the table loader and the bound on the deviation.
- **Upgrading a tile.** The game builds one level-2 tile per call (racing_game `world_terrain.cpp`, cached per (L2 key, lift)), so a tile that comes closer is rebuilt at the finer step; the build time per step is in the table above (a rebuild costs the finer step's full time, 0.7 s coarse to 1.1 s fine per tile on average, up to 2.1 s for the heaviest tile on one thread). A coarse mesh cannot be refined in place: the cut vertices of a coarser triangle are not a subset of the finer one's decisions (the uncut triangle has no lattice vertices), so refinement would re-run the same drape on the same ribbon triangles anyway.
