# acquisition.sqlite3 (schema version 1)

The on-demand acquisition store (`g2m/server/acquisition_store.h`, docs/pipeline/acquisition.md). One SQLite file
(WAL, `synchronous = NORMAL`, `foreign_keys = ON`) plus the directory `origin_blobs/<hh>/<sha256 hex>` next to it.
`PRAGMA user_version` is 1; a newer value is refused (`Unsupported`). All times are **unix seconds** (INTEGER)
supplied by the caller. `raw_key` is `TileKey::packed()`, which **includes the level**.

| Table | Content |
|---|---|
| `origin(hash PK, size, data, pinned, stored_at)` | content-addressed fetched bytes. `data` holds the bytes when `size <= origin_inline_max_bytes` (limits.json, default 65536), else NULL and the bytes are the file `origin_blobs/<hh>/<hash>`. `pinned` = referenced by a ledger row; pinned blobs are never evicted |
| `origin_fetch(id, source_id, url, hash, etag, status, fetched_at)` | one row per **successful** fetch; a transient failure writes nothing |
| `source_pin(id, source_id, identity, detail, created_at)` | a source's identity hash (Mapterhorn: SHA-256 over header + root directory + metadata as stored; OSM: whole-file SHA-256), unique per `(source_id, identity)`; `detail` is JSON text |
| `world(id, versions, settings, world_id, sealed, created_at)` | a world's start state. `world_id` is NULL until sealed: SHA-256 over `"g2m.world/1"`, `versions`, `settings`, then the pins ordered by source id (each as source id + identity); strings are length-prefixed. Triggers forbid any change to a sealed world |
| `world_pin(world, source_id, pin)` | one pin per source per world; triggers forbid insert/update/delete once sealed |
| `acquisition(seq, source_id, raw_key, pin, kind, reason, created_at)` | the **append-only ledger**, `UNIQUE(source_id, raw_key)`: a key is acquired once. `kind` 0 = data, 1 = tombstone (definitive absence, `reason` required, no origins). Triggers forbid UPDATE and DELETE |
| `acquisition_origin(seq, hash)` | the origin blobs a data row was built from (append-only); inserting one sets `origin.pinned` in the same transaction |
| `served(world, layer, key, etag, first_served_at)` | the served-tile ledger (increment 5): written the first time a tile of a SEALED world is handed out; `etag` = the body hash; append-only (triggers), a served key is never changed |
| `served_source(world, layer, key, source_id)` | the acquisition sources whose data went into a served tile (credits query); append-only; created on open if missing (`CREATE ... IF NOT EXISTS`, no schema version change) |

## Crash order

One acquisition runs in this order (`AcquisitionStore::commit_acquisition`):

1. origin blobs (file: temp name + rename; or inline in the database) - `put_origin`;
2. **one transaction**: ledger row, its `acquisition_origin` links, `pinned = 1` on those blobs;
3. the source-store write of the raw tile (the caller's apply function).

State after a crash:

| Crash point | State | Repair |
|---|---|---|
| after 1 | blobs without a ledger row: unpinned garbage | `evict_unpinned` removes it; the key can still be acquired |
| after 2 | ledger row without its source-store row | `reconcile()` lists it; re-import from the origin blobs (no network). A repeat of the same acquisition also heals it (`AlreadyPresent`, apply runs again) |
| inside 3 | as after 2 | as after 2 |

Hard errors, never repaired silently: a source-store row without a ledger row (`Malformed`), a ledger origin whose
blob is missing or whose hash does not match (`HashMismatch`), a key already in the ledger with a different pin, kind
or origin set (`HashMismatch`: a key is never re-imported with different content), a sealed world whose id no longer
recomputes (`check_consistency`).

## Growth

The ledger and the blobs it references are never evicted: the store grows with the visited area (about the
downloaded bytes of every raw tile ever acquired), not with time. `origin_store_cap_bytes` only bounds unreferenced
garbage; the operator's lever is the size of the visited world, or starting a fresh world.

### Source events (increment 6)

`source_event(seq, source_id, pin, kind, detail, created_at)`, `UNIQUE(source_id, pin, kind)`, append-only (triggers), created on
open if missing like the served tables (no schema version change). `kind` "frozen" is written when a source reports that
the remote file changed; `detail` is JSON with the reason. A repeat of the same event is `AlreadyPresent`.

Source event kinds used so far: `frozen` (any source), `downloaded:<extract id>:<epoch>` (osm; detail JSON with url, size,
etag, md5, sha256 - the origin hash of the extract file).
