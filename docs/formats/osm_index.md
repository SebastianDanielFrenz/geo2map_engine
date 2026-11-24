# osm_index (format `g2m.osm_index/1`)

The on-disk, tile-addressable index of one OSM extract file (docs/pipeline/acquisition.md, "OSM index"; ROADS ruling
2026-11-25). **Derived data**: a pure function of the extract's bytes and the format version. It is never pinned and may be
deleted and rebuilt at any time; a rebuilt index is byte-identical. Tiles are built from it on demand
(`clip_osm(S_tile, key)`, the same bytes as a whole-extract import: the oracle).

Status: increment 8.1 fixed the layout and the rules below; 8.2 (done) implements the node files and `tagged_nodes.*`, 8.3 (done) ways
and relations, 8.4 the tile build. Each increment updates this file together with its code.

## Location and lifetime
`<work_dir>/osm_index/<pbf sha256 hex>/`. The directory is complete only when `index.json` exists (it is written last, by
rename). A directory without it is a crashed build: removed on the next open. The total size of all index directories is bounded
by `osm.index_disk_budget_bytes` (limits.json): over it the least recently used index (by the mtime of `index.json`, touched when
a tile build opens it, never one in use) is deleted; a single index alone over the budget fails the acquire with an error
status and leaves no partial index.

## Canonical rules (determinism)
- Every file is little-endian, fixed-width records, **sorted** with the key named below and the OSM id as the last tie-break.
  No hash-map iteration, no timestamps, no pointers, no thread count or timing in any file: 1 and N workers write the same
  bytes (tested).
- A record's cell is `cell(lat_e7, lon_e7) = (u32)(floor(lat_e7 / 100000) + 9000) << 16 | (u32)(floor(lon_e7 / 100000) + 18000)`:
  a fixed 0.01 degree grid (about 1.1 km north-south), independent of any UTM zone, so one index serves every zone.
  Positions are OSM's 1e-7 degree integers; floor division is exact (no floating point).
- `index.json` carries, per file, its byte size and SHA-256. Opening an index re-checks sizes always and the hashes on request;
  any mismatch rejects the index (it is rebuilt), never a partial read.

## Files
| File | Content | Sorted by |
|---|---|---|
| `index.json` | `{"format": "g2m.osm_index/1", "pbf_sha256", "pbf_size", "cell_e7": 100000, "counts": {"nodes","tagged_nodes","ways","ways_incomplete","long_ways","relations"}, "files": {name: {"bytes", "sha256"}}}` | - |
| `nodes_by_id.tbl` | header + records `{i64 id, i32 lat_e7, i32 lon_e7}` (16 B), one per node of the PBF. Lookup by id: a sparse directory (every 4096th id) is derived when the file is opened, then one binary search inside a page | id (the PBF order; a violation is `Malformed`) |
| `nodes_by_cell.tbl` | header + the same 16 B records | (cell, id) |
| `cells.dir` | header + records `{u32 cell, u32 count, u64 first_record}` for every non-empty cell of `nodes_by_cell.tbl` | cell |
| `tagged_nodes.dir` | header + `{i64 id, u64 offset}` (16 B) per node that has tags | id |
| `tagged_nodes.dat` | header (record size 1, count = bytes) + per tagged node `u32 n` then n times `u32 klen, key, u32 vlen, value` (UTF-8, inline strings, no string table) | file order = id order |
| `ways.dat` | header (record size 1) + per COMPLETE way a framed record `u32 len, i64 id, u32 nrefs, nrefs x zigzag-delta varint ref, u32 ntags, tags` (tags as in tagged_nodes.dat). A way with a ref the PBF lacks is dropped and counted (`ways_incomplete`); a way without refs is skipped | PBF order = id order |
| `ways.dir` | header + `{i64 id, u64 offset}` (16 B) per stored way; offset = byte offset of its record in the file | id |
| `way_by_cell.tbl` | header + `{u32 cell, u32 0, u64 way_offset}` (16 B): one record per (way, cell its polyline passes through) | (cell, way_offset) |
| `way_cells.dir` | header + `{u32 cell, u32 count, u64 first_record}` for every non-empty cell of `way_by_cell.tbl` | cell |
| `long_ways.tbl` | header + `u64 way_offset` (8 B) for every way with a segment spanning more than 64 cells (always candidates, additionally to their cells) | offset |
| `rels.dat` | header (record size 1) + framed record `u32 len, i64 id, u32 nmembers, members (u8 type 0 node/1 way/2 relation, i64 ref, u32 rolelen, role), tags` | PBF order = id order |
| `rels.dir` | header + `{i64 id, u64 offset}` per relation | id |
| `rel_members.tbl` | header + `{i64 key, i64 relation_id}` with `key = (member_id << 2) \| type`, a member listed twice by one relation once | (key, relation_id) |

Way cells: segments are sampled every quarter cell of their longer cell span in exact integer arithmetic (`floor_div`
interpolation, both end cells always), so a cell a segment merely clips at a corner may be missing; every point of the polyline
is within one sample step of a listed cell, and stage 2 reads a margin of two cells around a tile. A segment spanning more than
64 cells (`kOsmLongSegmentCells`) is not rasterised: its way is a long way. The reverse member index finds the relations that
contain a node, way or relation (stage 2 closes relations transitively over it).

Every file starts with a 32-byte header: 8-byte magic (`G2MNID01` nodes_by_id, `G2MNCL01` nodes_by_cell, `G2MCDR01` cells.dir,
...), `u32 version` (= 1), `u32 record_size`, `u64 record_count`, 8 reserved zero bytes. A wrong magic, version, record size or a
size that is not `32 + count * record_size` is `Malformed`.

## Stage 1 memory
Peak resident memory is bounded by `osm.import_rss_budget_bytes` (2 GiB) whatever the extract size:
decode buffers + the partition spill buffers (`index_spill_buffer_bytes`) + one partition sorted at a time
(`index_sort_chunk_bytes`) + the node page cache (`index_node_cache_bytes`). Nothing is kept per node in memory.

## Golden list of the whole-extract import (gate b)
`tools/acquire_smoke/golden/hessen_260101_tiles.txt`: one line per `g2m.src.osm` raw tile the PRE-INDEX whole-extract import
(commit d993b05, `extract_region_set` + `import_osm`, halo 128 m) wrote for the Hessen extract `hessen-260101.osm.pbf`
(sha256 `d47545d160a78bc791b09391cc34b56fe331cbce16fd51159e8ee1b4d40e9aaa`): `<TileKey::packed() as 16 hex digits> <body sha256>`,
sorted by key, 17,763 lines. SHA-256 of the file: `908078c5597b4a411ce8f5c90cc7d8fc8640272c2bde41336512a290efab1309`.
The index path must reproduce every line (opt-in smoke, not CTest).
