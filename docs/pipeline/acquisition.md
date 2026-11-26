# On-demand acquisition of Mapterhorn elevation and OSM data

Status: started in increment 0 of the acquisition plan (branch `claude/acquisition`). Only the data files and their
loaders exist so far; later increments extend this page. The full design, facts with sources and the decisions with
their alternatives are in `physics_sim/out/road_rewrite/acquisition_plan.md` (vault ticket after increment 3).

## Idea in one paragraph

A raw-layer tile miss goes to a network upstream, the **acquirer**. It fetches only the remote bytes it needs
(Mapterhorn: byte ranges of pinned PMTiles archives; OSM: one dated Geofabrik extract), stores them content-addressed
in an **origin store**, records the fetch in an append-only **acquisition ledger**, runs the same deterministic importer
as the offline tiler and writes the raw tile pinned. There is no whole-world release id for acquired data: the server
tracks each tile it hands out by content hash and never changes it (plan 5.4). Aerial imagery is never an input.

```mermaid
flowchart LR
  A[tile miss on a raw layer] --> B{origin store has the bytes?}
  B -- yes --> D[importer]
  B -- no --> C[fetch under the source pin\nRange + If-Match / dated file]
  C --> E[origin store + ledger row]
  E --> D
  D --> F[raw tile, pinned]
```

Status of the boxes: the configuration files (increment 0) and the HTTP fetcher (increment 1, http only) and the PMTiles reader (increment 3) exist.

## Data files (increment 0)

Both files are read by bytes (`g2m/server/acquisition_config.h`, `src/server/acquisition_config.cpp`); there is no
embedded copy and no number in code. Every number is an integer.

### `data/acquisition/limits.json`, format `g2m.acquisition_limits/1`

| Block | Keys |
|---|---|
| `global` | `origin_store_cap_bytes`, `origin_inline_max_bytes` (blobs up to this size are stored inside the SQLite file, larger ones as files; default 65536), `acquisition_queue_max`, `tile_batch_max_keys` (most keys one batched tile request may carry; 64 [M], see "Batch size measurement"), `tile_batch_max_response_bytes` (the largest batched answer that size was chosen under; 8 MiB [assumed]; documentation only, never enforced), `on_remote_changed` (only `"freeze"`), `user_agent`, `user_agent_contact`, `tls_ca_bundle_path` (PEM CA bundle for https; empty = the Windows system store, or `/etc/ssl/certs/ca-certificates.crt` elsewhere) |
| `defaults` | `max_concurrent_requests_per_host`, `max_requests_per_second_per_host`, `max_bytes_per_hour_per_source`, `max_bytes_per_day_per_source`, `range_merge_gap_bytes`, `max_range_bytes`, `max_file_bytes`, `request_timeout_s`, `retry_max_attempts`, `retry_base_s`, `retry_max_s`, `circuit_open_after_failures`, `circuit_open_s`, `directory_cache_bytes`, `prefetch_radius_m` |
| `sources.<id>` | any subset of the `defaults` keys; the source's block is the defaults with these overrides (OSM: one connection, 1 request per second, 4 GiB per hour, 1800 s timeout, 20 km prefetch) |
| `pmtiles` | the PMTiles v3 reader's safety limits (`max_archive_bytes` 1 TiB for the 355.6 GB planet archive, `max_root_bytes`, `max_directory_bytes`, `max_directory_entries`, `max_leaf_directory_bytes`, `max_tile_bytes`, `max_leaf_depth`); the Python reference's total-leaf caps are replaced by `directory_cache_bytes` |

Rules checked at load: every key is required, unknown keys are rejected, every value is range checked (the message names
the key path, for example `sources.osm.request_timeout_s out of range`), the per-day budget is at least the per-hour
budget, `retry_max_s >= retry_base_s`, `user_agent` and `user_agent_contact` are printable ASCII (no header injection).

**Local overlay.** `load_acquisition_limits(base, overlay)` merges an optional overlay of the same format by JSON merge
patch (RFC 7396) before validation, so an operator changes one key without a code change or rebuild. The overlay lives
in the server's own data folder, never in the repo or the shipped game. The contact for the User-Agent is only ever
put there: `{"global": {"user_agent_contact": "..."}}`; the header is then `geo2map/0.1 (+contact)`, empty contact means
no contact. A player-side overlay (smaller budgets for the integrated server) uses the same mechanism.

### `data/acquisition/sources.json`, format `g2m.acquisition_sources/1`

One entry per source: `id`, `kind` (`pmtiles` or `osm_extract`), `index_url` (Mapterhorn `download_urls.json`,
Geofabrik `index-v1.json`), `coverage` (`global` in this version), `raw_layer`, and per kind: Mapterhorn
`attribution_url` and `max_zoom` (16); OSM `halo_m` (2000) and `epoch_rule` (`latest_january_first`: one world-wide
epoch on the newest 1 January extract, a new epoch is an operator action and a new world id). Changing this file changes
which tiles can be acquired, not the bytes of tiles already acquired.

## Fetcher (increment 1)

`IFetcher` (`g2m/server/fetcher.h`) gained optional request fields (`range`, `if_match`, `user_agent`, `timeout_s`,
`max_body_bytes`) and response fields (`etag`, `last_modified`, `content_length`, `range_start`/`range_total` from
`Content-Range`); a plain `FetchRequest{url}` behaves as before. `g2m::http::make_http_fetcher`
(`g2m/http/http_fetcher.h`) implements it over http:// (cpp-httplib) and https:// (libcurl, below): every HTTP status is a response (412,
416, 429, 503 included, `Retry-After` read in seconds only), a truncated body, a timeout, a refused connection and a
body over the cap are errors by value, redirects are not followed. Tests: `tests/http/test_http_fetcher.cpp` against a local fixture server, no outside network.

## PMTiles reader (increment 3)

`g2m_acquire` (`src/acquire/`, `include/g2m/acquire/`, built with `G2M_BUILD_IMPORT` because gzip is libdeflate)
reads PMTiles v3 archives by byte ranges. It is the C++ counterpart of `tools/extract_mapterhorn_pmtiles.py`, which
stays the reference: the header, directory, varint and Hilbert-id rules are the same, and the safety limits are the
`pmtiles` block of `limits.json`.

- `IRangeSource` is random access to one file. `FetcherRangeSource` implements it over an `IFetcher` (Range, `If-Match`
  with the pinned or first-seen ETag, total size checked on every answer) and counts requests and bytes. Anything that
  says the remote is not the pinned file (412, a 200 answer to a range request, a different ETag or total) is
  `ErrorCode::HashMismatch` with the message prefix `remote changed`; 429/5xx are `Busy`, 404 is `NotFound`.
- `PmtilesReader::open` reads the first 16 KiB (header, root directory and usually the metadata) in one request,
  validates it and computes the **identity hash** = SHA-256 of the 127 header bytes + the stored root directory +
  the stored metadata. `locate(tile_id)` walks root and leaf directories (each leaf read once, then served from an
  LRU cache bounded by `directory_cache_bytes`); `read_tiles(ids, plan)` sorts the wanted tiles by file offset, merges
  ranges closer than `range_merge_gap_bytes` up to `max_range_bytes`, reads each merged range once, inflates gzip tiles
  and checks the RIFF/WEBP signature. A tile id the archive does not list is `nullopt`: a definitive "no data here".
- Fixtures: `testdata/pmtiles/{small,deep}.pmtiles` and `expected.json`, written by `tools/pmtiles_fixture_gen.py`
  (the expectations come from the Python reference reader, never from the generator). `tests/acquire/test_pmtiles.cpp`
  serves them over a local HTTP server and compares directories, leaf entries, identity hashes, tile offsets and tile
  bytes (SHA-256) with the reference. Measured on the fixture: opening an archive is 1 request (1269 and 14108 bytes);
  a key of 9 neighbouring tiles is 2 requests (one leaf directory, one merged tile range, 2513 bytes) and 1 request
  the second time (directory cached).

## Rules that apply to every increment

- Fetched bytes are pinned by content hash at first fetch and never silently replaced (vault G2M-031).
- `on_remote_changed` is `freeze`: a changed remote file never changes a tile already served; a new source pin is an
  explicit operator action and gives a new world id.
- No network in tests; fixtures are served from a local HTTP server.

## Acquisition store (increment 2)

`g2m/server/acquisition_store.h` keeps what was fetched and what it was fetched for in `acquisition.sqlite3`
(schema, crash order, repair table and growth in docs/formats/acquisition_db.md): the origin store (content addressed,
small blobs inline in SQLite up to `origin_inline_max_bytes`, larger ones as files), source pins, worlds (sealed, with
an id over versions, settings and the pins they started with), and the append-only acquisition ledger with tombstones
for definitive absence. `commit_acquisition` fixes the crash order: blobs, then one ledger transaction, then the
source-store write; `reconcile` lists ledger rows whose source row is missing and refuses orphans. Tests
(`[acquisition]`): both crash points by fault injection, apply failure and healing repeat, atomic ledger append,
append-only triggers, world id and seal, damaged blob, schema version.

## HTTPS (TLS) in the fetcher

`https://` URLs go through libcurl (`src/http/curl_fetch.cpp`), `http://` (local fixtures) through cpp-httplib. The TLS
backend is Schannel on Windows (the system certificate store, nothing to ship) and a pinned mbedTLS everywhere else,
which needs the CA bundle named by `tls_ca_bundle_path` (default `/etc/ssl/certs/ca-certificates.crt`). Both pins
are in `cmake/deps_tls.cmake` (libcurl 8.23.0, mbedTLS 3.6.8, commit ids, HTTP/HTTPS only, no other protocol or
compression library). Certificate and host verification are always on and have no switch: an untrusted or wrong-host
certificate, an unreadable bundle or a missing bundle where the platform has no store fail the fetch with
`ErrorCode::Io` ("TLS verification failed") or `InvalidArgument`, never silently proceed. On Schannel revocation checking is best effort (`CURLSSLOPT_REVOKE_BEST_EFFORT`): an
unknown status (no CRL/OCSP information, unreachable responder) passes, a revoked certificate does not. Redirects are
not followed and only the https scheme is allowed on that path. Test (`[tls]`, tests/http/test_http_tls.cpp): a local TLS server
(tools/tls_fixture_server.py with a test-only CA in testdata/tls/) is refused by default, accepted
once its certificate is named as the CA, refused again for a bundle that is not its certificate; a CA-signed leaf whose
SAN names only `wrong.test` is refused for the host name `localhost`, a leaf naming `localhost` is accepted; the test skips with a
message where no Python is on the path.

## Mapterhorn acquirer (increment 4)

`MapterhornAcquirer` (`g2m/acquire/mapterhorn.h`) builds one level-2 key of the raw layer `g2m.src.elev.mapterhorn` on
demand. Per key: the key's lon/lat box (grown by `sampling_margin_m`, 8 m, so bilinear sampling at the edge has all four
pixels) picks an archive from `download_urls.json` (among archives that contain the box and have `min_zoom` at or below
the cap, the deepest usable zoom `min(cap, max_zoom)`; ties: smaller file, then name; the cap is the source's `max_zoom`
in sources.json, 16). The Web Mercator tiles of that zoom covering the box are mapped to PMTiles ids and read as merged
byte ranges (`range_merge_gap_bytes`, `max_range_bytes` from limits.json), every read after the first with `If-Match`
carrying the pinned ETag. The stored WebP bytes are kept as origin blobs, decoded (libwebp, size and pixel limits),
turned into heights (Terrarium: `R*256 + G + B/256 - 32768`), reprojected bilinearly onto the key's 1 m cell-registered
UTM raster (`TerrariumDem`), and written as an `src.elev` body; the tile header lists the blob hashes and the pin
identity as inputs. The archive pin is `mapterhorn:<archive name>` (identity = SHA-256 over the 127 header bytes, root
directory and metadata as stored). `download_urls.json` and `attribution.json` are stored as origin blobs at creation.
A key whose tiles are absent, or whose samples are all NoData, gets a ledger tombstone (`NoData`, definitive, no
request when repeated). A remote change (412, a 200 to a range request, an ETag or size that differs) freezes the
source: acquired tiles stay, a known key still answers `AlreadyPresent`, every other key answers `Frozen` with no request.

**Transport.** Outbound requests go directly over HTTPS with the built TLS path (verification always on); there is no
outbound proxy and no URL rewriting (a config that could swap the origin behind a pinned https URL does not exist). The
acquirer only talks to an `IFetcher`; the fetcher accepts `http://` for the local fixture servers of the tests, but a
source in `sources.json` must be `https://` (the loader rejects `http://`). The *inbound* side is separate: `g2m::Server`
speaks plain HTTP and a reverse proxy in front terminates HTTPS for clients.

Tests (`[acquisition][mapterhorn]`, tests/acquire/test_mapterhorn.cpp): an in-memory fetcher double (Range, If-Match,
ETag, request log) serves a PMTiles v3 archive the test builds itself from lossless WebP Terrarium tiles of a terrain
that is linear in pixel coordinates, so every expected height is analytic (tolerance 0.02 m); the checks cover heights at
seven samples, request and If-Match counts, the ledger answer without new requests, two stores byte-identical, the
tombstone, the freeze, archive choice and index parsing. Recorded sabotage: dropping `If-Match` fails the count check.


## Live smoke run (manual, opt-in)

`tools/acquire_smoke` (`g2m_acquire_smoke`, built with `G2M_BUILD_APPS` + `G2M_BUILD_HTTP`, never a CTest test, never run
by CI) fetches a handful of real keys through the acquirer, under a hard total-byte cap (`--max-total-bytes`, default
50 MB, enforced by the wrapping fetcher: a request is capped to the bytes left) and a request rate limit
(`--max-requests-per-s`, default 2). It refuses to start without `--i-understand-this-uses-the-network`. The User-Agent is
the limits file's `user_agent` with an empty contact. With `--local-store` the keys are taken from a local source store
and 20 heights per key are compared with that store's tile; the run prints requests, bytes, time, the pin identity hash
and the comparison. `--index-url` overrides the index URL (default the shipped Mapterhorn one, over HTTPS).

## Per-tile identity (increment 5)

The world has no content id that moves while it is explored. Its **world id** (`seal_world`) is SHA-256 over the layer
versions, the settings and the source pins the world started with, so it changes when a layer version, a setting or a
pin changes and does not change when tiles are added or served. What is handed out is tracked per tile instead:

- **Served ledger** (`AcquisitionStore::record_served`, table `served` + `served_source`, docs/formats/acquisition_db.md):
  the first time a tile of a sealed world is handed out, its body hash is recorded. The same hash again is
  `AlreadyServed`; another hash for a served key is `HashMismatch` and nothing changes (append-only triggers also forbid
  an UPDATE/DELETE behind the API). `list_served` gives the rows in (layer, key) order.
- **Serve only complete tiles** (`ServedGate`, `g2m/server/served_gate.h`): `serve(layer, key, body_hash, inputs, sources, at)`
  answers `Pending` (nothing recorded, with the list of inputs that are not final; the server answers 503 Retry-After and
  the client degrades) while any input the tile reads, its halo neighbours included (`halo_keys(key, ring)`), has no
  ledger row; a tombstone counts as final. When everything is final the tile is recorded and answers `Serve`; an already
  served key answers `Serve` (same hash) or `Refused` (different hash, the served hash is returned so the caller keeps
  handing out the served bytes) whatever happened to its inputs since. A race between workers that propose different
  bytes for one key records exactly one of them.
- **ETag and revalidation** already exist in the protocol (`Server::tile`: ETag = body hash, `If-None-Match` -> 304); the
  served ledger is what makes the hash stable for the life of the world.
- **Credits** (`ServedGate::credits(layer, keys)`): the distinct source ids behind the served tiles asked for (all served
  tiles of the layer when `keys` is empty); none for an area that was never served. The licence texts per source and the
  loading-screen presentation are increment 9.

Wiring `ServedGate` into `Server::tile` (503 for Pending, the acquirer behind the request path) is increment 8's server
status work; this increment is the library and its guarantees.

Tests (`[acquisition][served]`, tests/server/test_served_gate.cpp): record once / refuse a different hash / unsealed world;
no UPDATE or DELETE on the ledger; a 3x3 halo pending until the last neighbour is acquired or tombstoned, then served,
then immutable (a "re-imported" different body is refused, later neighbours change nothing); the world id moves with a
version, setting or pin and stays put while 20 tiles are acquired and served; credits for asked keys only; 1 vs 12
racing workers record identical served hashes, and 12 workers that disagree about every body produce exactly one winner
per key. Recorded sabotages: answering `AlreadyServed` without the hash comparison and skipping the missing-inputs check
each fail their cases.

## Failure behaviour (increment 6)

**Remote changed -> freeze** (plan 5.5, `on_remote_changed` = `freeze`). Every range read carries `If-Match` with the
pinned ETag; a 412, a 200 to a range request, an ETag or size that differs, or (with `MapterhornConfig::expected_pins`,
the pins the world started with) an archive identity that differs freezes the source: `acquire()` answers `Frozen`,
acquired tiles are untouched, known keys still answer `AlreadyPresent`, nothing else leaves the machine. The freeze is
written to the acquisition store as a source event (`source_event`, append-only, one row per source/pin/kind), and a new
acquirer on the same stores starts frozen without a single request, so a restart does not forget it. The world id does
not change (it never contained the tiles). A new pin is an operator action and a new world.

**GovernedFetcher** (`g2m/server/request_governor.h`) wraps any `IFetcher` and applies the source's limits.json block:
`max_requests_per_second_per_host` (token bucket, burst one second), `max_concurrent_requests_per_host`,
`max_bytes_per_hour_per_source` and `..._per_day_...` (sliding windows; a request is admitted only if its reserved size
- range length, `max_body_bytes` or `max_file_bytes` - fits, and is settled with the real size, so a window never exceeds
its budget; a request larger than a budget alone is an error), and retries on transport errors, 408, 429 and 5xx
(`retry_max_attempts` including the first, `retry_base_s` doubling to `retry_max_s` with full jitter from a seeded
generator, a larger `Retry-After` wins; no other 4xx is retried). `circuit_open_after_failures` consecutive failed
fetches (retries exhausted) to a host open its circuit for `circuit_open_s`; while open nothing leaves and the answer is
a synthetic 503 with `retry_after_s` and `FetchResponse::local_refusal = true`; the first request after that is a
half-open probe (success closes, failure re-opens). A budget refusal is the same synthetic 503 with the time until
enough old bytes leave the window. Time goes through `IGovernorClock`, so tests run on a fake clock. The range source
maps 429/5xx to `ErrorCode::Busy` ("Unavailable, ask again"); Busy never freezes and writes no ledger row.

**AcquisitionQueue** (`g2m/server/acquisition_queue.h`): pending raw keys ordered by squared distance from the key's
centre to the nearest interest point, ties by (packed key, source id), so the drain order is the same for any insertion
order and thread count; single flight per (source, key) including the one being worked on; `acquisition_queue_max` bounds
queued plus in flight (`Full` -> Unavailable); `reprioritize` re-sorts for new interest points.

Tests (`[acquisition][governor]`, `[acquisition][queue]`, tests/server/test_request_governor.cpp; `[acquisition][mapterhorn]`):
retries and Retry-After and seeded jitter, no retry for 400/403/404/412, the attempt limit, the circuit through open,
refusal, failed probe and closing probe, byte budgets over 30 simulated hours measured on what the fake network actually
delivered (no hour or day window above its budget, and the day budget is used), the rate limit on a fake clock, 12 threads
against a concurrency limit of 3, queue order for 20 shuffled insertion orders and 12 pushing threads, single flight,
size limit, reprioritising; the freeze persisting across a restart and leaving the world id alone; an archive rebuilt
behind an unchanged ETag frozen by its identity; transient 503s retried behind the governor and a down source Busy, not
frozen. Recorded sabotages (each fails its cases): retrying 404, no byte-budget check, a circuit that never opens,
skipping the identity comparison, ignoring the stored freeze.

Known limit: the identity of a Mapterhorn archive covers header, root directory and metadata, so a rebuild that keeps
every tile length and the directory structure is not noticed by it (the ETag usually is).

## OSM acquirer (increment 7)

`g2m/acquire/osm_acquirer.h`, `src/acquire/osm_acquirer.cpp`. A level-2 key of the raw layer `g2m.src.osm` is built on
demand from one Geofabrik regional extract (two at an extract border); `OsmAcquirer::acquire` has the same outcomes as the
Mapterhorn acquirer (`Imported`, `AlreadyPresent`, `NoData`, `Frozen`).

```mermaid
flowchart TD
  K[key + halo_m] --> C{extract whose polygon contains the halo box?}
  C -- yes, smallest --> S1[extract set = 1]
  C -- no, border --> S2[greedy cover of a 5x5 sample grid: the smallest extracts that together cover it]
  S1 & S2 --> D[per extract: dated file YYMMDD, .md5 first, chunked Range + If-Match, SHA-256 pin, origin file]
  D --> X[stage 1: build_osm_index once per file, derived data in work_dir/osm_index/sha256]
  X --> I[stage 2: the key and its ring from the index, clip_osm on S_tile]
  I --> L[ledger row per built tile: data, or tombstone for an empty tile; raw tile pinned]
```

- **One epoch for the world** (plan 7.2): `OsmAcquirerConfig::epoch` ("YYMMDD"), default the latest 1 January of the UTC
  year (`osm_epoch_for`: "260101" for any day of 2026). The URL is the index entry's `...-latest.osm.pbf` with `-latest`
  replaced by `-<epoch>` (`dated_pbf_url`); the moving `-latest` file is never fetched. Changing the epoch is an operator
  action and a new world, never automatic.
- **Extract choice** (`choose_set`): the index (`index-v1.json`, stored as an origin blob; one request at create) gives each
  extract's outer polygon. The key's halo box (key + `halo_m` 2000) is tested against the polygons projected to the key's UTM
  zone with the exact integer predicates of `g2m::geom` (`classify_square` Interior = the whole box inside): the smallest
  such extract (polygon area, ties by id) serves the key. A key near a border has no containing extract; then the smallest
  extracts that together cover the sample points are used (Regierungsbezirk + state, never "the country" while smaller ones
  cover it), merged by the existing `merge_osm_data` rule (earlier file wins ties, files in id order). Holes in a polygon are kept (a key inside a hole is not served by that extract; they were ignored before. The offline `import_osm` path has no extract polygons at all, it takes a tile list, so there was no second behaviour to match; sabotage: holes dropped fails `[osm][holes]`).
A key no extract covers gets a tombstone ("no extract of the index covers this key") and no request.
- **Download**: the published `<file>.md5` is fetched first (a missing dated file fails there, `NotFound`, with no big
  transfer), then the file is read in `max_range_bytes` chunks through `FetcherRangeSource` (first read learns the ETag, the
  rest carry `If-Match`; a 412, 200-to-range, ETag or size change is "remote changed"). The size is checked against
  `max_file_bytes` after the first chunk (`LimitExceeded`). The file never sits in memory: chunks go to a `.part` file in
  `work_dir` while SHA-256 and MD5 are computed; MD5 must equal the published one (`HashMismatch`, nothing stored), then
  `AcquisitionStore::put_origin_file` moves the file into `origin_blobs/` (new: streaming hash, no in-memory copy;
  `origin_file_path` gives the blob). The SHA-256 is the pin identity (`osm:<extract id>`); a `downloaded:<id>:<epoch>` source
  event records URL, size, ETag, md5 and sha256, so a restart or a second key of the same extract downloads nothing.
- **Index** (stage 1, `docs/formats/osm_index.md`): every downloaded file gets a derived on-disk index in
  `work_dir/osm_index/<sha256>/`, built once (one streaming pass, memory bounded by the `import_rss_budget_bytes`
  family of limits whatever the file size) and reused by every later key of the extract, also after a restart; a damaged
  index is deleted and rebuilt. Disk: `index_disk_budget_bytes` bounds all indexes together; before a build the least
  recently used index that this acquire does not use is deleted until the estimate (5x the PBF) fits, and a build whose
  result still exceeds the budget is deleted again (`LimitExceeded`, "above index_disk_budget_bytes"): never a partial
  index, and the ledger keeps its rows because tiles are not derived from the index once written.
- **Tiles** (stage 2): `acquire(key)` builds the key and its ring - every level-2 tile within ceil(`halo_m` / tile size)
  = 2 tiles (25 tiles) that exactly this extract set serves (a border tile has its own set) and that has no ledger row -
  from the index (`import_osm_from_index`: S_tile via clip_osm's own rules, then clip_osm; byte-identical to the
  whole-extract import, gates in `[import][osm][index][tiles]`). The other tiles of the extract stay pending until a
  client asks for them (any zone: the index cells are geographic); `osm.background_build` (default 0) only controls stage 1, see "Background". Per tile: a ledger row (`Data`
  with the origin hashes of the files, or a `Tombstone` when the clip is empty) first, then the pinned raw tile - the crash
  order of the store. `import_jobs` threads do not change the output. A border tile is built only after BOTH files are
  present and indexed. `acquire(key)` therefore means "this key and its ring are written".
- **Frozen**: a remote change during a download, or a file whose SHA-256 differs from `expected_pins` (the world's pin),
  freezes the source exactly as for Mapterhorn (source event `frozen`, persists across a restart, no request after it,
  known keys still answer `AlreadyPresent`).
- **Status** (`OsmAcquirer::status()`, any thread, increment 8's progress line): phase Idle/Downloading/Indexing/Ready/Frozen/
  Failed, extract id, `detail` while indexing (`nodes`, `sorting nodes`, `ways`, `sorting ways`, `relations`, `sorting
  relations`), `bytes_done/bytes_total` of the download, `tiles_done/tiles_total` of the key + ring being built, last error.
  Wire phases: `downloading`, `indexing`, `ready` (building the ring and afterwards), `frozen`, `failed`, `idle`.

Memory: stage 1 and stage 2 hold no per-node structure, so peak memory does not scale with the extract (the previous
whole-extract import needed 11.7 GB for Hessen; the measured index numbers are in the Hessen smoke note, increment 8.6).
The whole-extract path (`extract_region_set` + `import_osm`) remains as the offline tiler and the test oracle.

Tests (`[acquisition][osm]`, tests/acquire/test_osm_acquirer.cpp): a Geofabrik double serves the committed Frankfurt-Hoechst
fixture PBF under dated URLs with Range, If-Match, ETag and `.md5`; index parsing, dated URLs and the epoch rule (boundary
seconds); MD5 RFC vectors; a key imports the whole extract once, every data tile equals a direct import of the same file,
one origin file with the file's SHA-256, md5 before the first range, `If-Match` on every chunk after the first, no `-latest`
request, a second key and a far key make no request; two adjacent extracts at a border (both fetched, tile equal to the direct
import, deep-interior tiles of the other extract still pending); a wrong md5 refused with nothing stored; a missing dated file
`NotFound` and an oversize file refused after the first chunk; a file replaced mid-download freezes, restart stays frozen without
a request; a pin mismatch freezes; progress through the status; 1 vs 4 import threads. Recorded sabotages (each fails its
cases): fetching the `-latest` URL, skipping the md5 comparison, using one extract at a border, ignoring the world's pin,
ignoring the persisted freeze.

Live smoke (manual, `g2m_acquire_smoke --source osm`, 2026-11-24, Bremen, the smallest sensible extract): epoch 260101,
extract `bremen`, 4 requests (index, md5, two 16 MB chunks), 24,282,905 bytes (the index is 3.5 MB, the file 20,804,576),
25.6 s from create to the last ledger row (84 data tiles, 0 tombstones), SHA-256
`f53e7d31150ddb34a6464282ec58422c1dd8f16a7f69f7dee060d44a8fac9b51`, not frozen.

## Server integration (increment 8)

`g2m/server/acquiring_upstream.h` (`AcquiringUpstream`), `g2m/server/acquisition_status.h`, `g2m/acquire/raw_acquirers.h`
(`make_osm_acquiring_source`, `make_mapterhorn_acquiring_source`), and three additions to `ServerConfig`.

```mermaid
flowchart LR
  C[client tile request] --> S[Server::tile]
  S --> R{resolve: cache, derive, upstream}
  R -->|offline server| D[503 degraded: AcquiringUpstream is never called, no fetcher]
  R -->|online| A[AcquiringUpstream::fetch]
  A -->|disabled| NF[NotFound]
  A -->|ledger: data| F[Found: raw tile from the raw store]
  A -->|ledger: tombstone, or source frozen| NF
  A -->|missing| Q[queue, nearest interest point first; one worker thread] --> U[Unavailable + Retry-After]
  Q --> W[IRawAcquirer: Mapterhorn / OSM acquirer, created lazily with the server's fetcher]
  F --> G{ServedGate}
  G -->|an input not final| P[503 Retry-After, nothing recorded]
  G -->|serve| OK[200]
  G -->|served before with other bytes| E[500, key never changes]
```

- **Switched off by default.** `AcquiringUpstreamConfig::enabled` is the player's settings checkbox (plan Q1, default
  off). Disabled: no thread, no acquirer, no request; a miss is `NotFound`. Enabled with no request yet: still nothing is
  created or fetched - the acquirer of a source is created on the worker thread when its first key is queued, with
  `ctx.fetcher`, the server's own (governed) fetcher.
- **Offline stays structural.** `needs_network()` is true, so an offline `Server` never calls it and never gives it a
  fetcher; the answer for an uncached tile is the existing 503 degraded.
- **Answers.** Ledger row with data -> `Found` (header and body from the raw store, checked by the server as for any
  upstream); tombstone -> `NotFound`; a frozen source -> `NotFound` for keys not acquired before (known keys keep
  answering); anything else is queued (single flight per source and key, `AcquisitionQueue`: nearest `set_interest_points`
  first, ties by packed key and source id) and answered `Unavailable` with `retry_after_s` (5 s); a key whose last attempt
  failed answers `Unavailable` with `failure_retry_after_s` (30 s) and is not retried before that time; a full queue
  (`acquisition_queue_max`) answers the same way.
- **Served gate.** `ServerConfig::served_gate` + `served_inputs` (per layer: the raw inputs the tile reads, halo
  included, and the acquisition source ids): before a tile is handed out the server asks `ServedGate::serve`. Pending ->
  503 + `Retry-After` (`retry_after_s` of the config), nothing recorded, the client degrades; Serve -> 200 and the key is
  recorded once; Refused (the key was served with other bytes) -> 500 and the served bytes stay what they were. Packs and
  hashes treat a gated tile like an unavailable one.
- **Status query.** `Server::acquisition_status()` (also `AcquiringUpstream::acquisition_status()`, any thread) returns
  `AcquisitionStatus{enabled, sources[]}`; each source has `phase` (`idle`, `starting`, `downloading`, `indexing`,
  `ready`, `frozen`, `failed`), `detail` (extract or archive), `queued`, `imported`, `no_data`, `failed`, `bytes_done/total`,
  `tiles_done/total`, `frozen`, `last_error`. The OSM acquirer fills the byte and tile counters of its progress; Mapterhorn
  reports `downloading` while a key is being read (a key is a few MB of ranges).

### Interface note for racing_game (not implemented there)

- **Settings checkbox** "Download missing map data" -> `AcquiringUpstreamConfig::enabled` (default false); changing it
  needs a new `AcquiringUpstream` (a restart of the integrated server). The same page shows the player budget overlay
  of `acquisition.json` (a local overlay of the limits; `user_agent_contact` only there).
- **Progress display.** While a tile request answers 503 with `Retry-After`, poll `Server::acquisition_status()` (about
  once a second): "Downloading map data for <detail>: bytes_done of bytes_total" in phase `downloading`, "Indexing <detail>" in phase
  `indexing`, "Building roads: tiles_done of tiles_total" in phase `ready`, a retry notice for `failed` (with `last_error`), and "map data
  changed upstream, no new areas" for `frozen`. `queued` is the number of keys waiting.
- **Interest points.** Call `AcquiringUpstream::set_interest_points` with the players' positions (UTM) so the area under
  the player is acquired first.
- **Tiles.** 503 with `retry_after_s` is not an error: draw the area as "loading" and ask again after the delay; 404 is
  final (no data there, or acquisition off).
- **Wire route**: `GET /g2m/v1/acquisition/status` exists (see "Status over HTTP"); the integrated server is in-process, a
  hosted g2m server serves it. The GLO-30 fallback upstream is built in a later increment (see below).

Tests (`[acquisition][upstream]`, tests/server/test_acquiring_upstream.cpp, plus the OSM adapter case in tests/acquire):
scripted fake acquirers and a counting fetcher, no network. Disabled: 0 acquirers and 0 requests; enabled with no request:
0; a missing tile 503 then 200 with the server's fetcher; an offline server never calls it; the same key requested twice is
acquired once; queue order nearest first; tombstone 404; frozen source; failure back-off and retry; creation failure;
status progress; the gate (Pending 503 records nothing, then 200 recorded once, Refused 500, pack 503); the real OSM adapter
through the upstream over the Geofabrik double. Recorded sabotages (each fails its cases): the `enabled` check removed,
`needs_network()` false, the gate skipped, an empty interest list, the frozen flag ignored, the failure back-off ignored.

### Zones (OSM acquirer)

One `acquire` imports the extract set's tiles in the key's own zone and then in every other standard UTM zone the extract
reaches (`zones_of`: the standard zones of a half-degree sample of the extract's bounding box). In the other zones only
tiles whose centre lies in that zone's own standard band are imported, so a zone never imports its neighbour's extended
strip (a client standing there asks for its own zone's tiles; a key of the extended strip is still acquired when it is
requested, as before). Before this change a tile in another zone than the first key was not in the group: its client saw
503 + Retry-After while its own request ran a second import pass over the stored file (never 404 or wrong data, and no new
download), and the first visit of every zone of a big extract cost a pass. Test `[osm][zones]`: a box from Hoechst to
12.4 deg E straddles the 12 deg boundary; after ONE acquire every tile of zone 33 east of the boundary inside the polygon
has a ledger row, tiles of the extended strip and outside the polygon have none, and asking for a zone-33 tile is
`AlreadyPresent` with no request. Recorded sabotage: `zones_of` returning no zones fails it.

### The index is pinned per epoch (OSM acquirer)

The first `create` of an epoch fetches `index-v1.json`, stores it as an origin blob (`record_fetch` row with its hash) and
records the source event `index:<epoch>` (detail: url and SHA-256). Every later `create` of the same epoch reads that
blob and makes no request; a remote index that changed in between (a new or removed extract) is ignored until the next
epoch and nothing freezes, because the index is not served data. The index blob is a **pinned** origin blob
(`AcquisitionStore::pin_origin`): the eviction cap applies to unpinned bytes only, so it stays while its epoch is live.
If it is missing anyway (store damage) the index is fetched again and compared with the SHA-256 of the `index:<epoch>`
event: equal -> used; different -> not used, the source reports phase `failed` with `last_error` naming both hashes, every
`acquire` answers `HashMismatch`, nothing served freezes. Tests `[osm][index]`; recorded sabotages: ignoring the event,
skipping the hash compare.

### Status over HTTP, and Mapterhorn byte progress

`HttpServerConfig::acquisition` (an `IAcquisitionStatus`: a `Server` is one, so is an `AcquiringUpstream`) makes the front
end answer `GET {base}/g2m/v1/acquisition/status` with `acquisition_status_json` (format `g2m.acquisition_status/1`,
docs/protocol/README.md "Acquisition status"); read-only, no auth change, 200 with `enabled:false` when no source is set.
Mapterhorn now reports `bytes_done/bytes_total` while a key is read: `PmtilesReader::read_tiles` plans its merged ranges from
the directories (lengths are known before any tile byte moves) and calls `ReadPlanParams::on_progress(0, total)` first, then
`(done, total)` after every range; `MapterhornAcquirer::status()` and the adapter surface it as phase `downloading` + bytes.
Tests: `[http][acquisition]` (exact JSON over a real socket, base path, 405 on POST, HEAD, 404 outside the base path, a real
Server as the source) and `[mapterhorn][status]`. Recorded sabotages: dropping the method check, dropping the first
progress call.

### Measured: OSM import memory and time (increment 8, live, 2026-11-24)

One live run per extract with `tools/acquire_smoke --source osm` (release build, Windows, one key, whole-extract import, the
byte cap set just above the file). Peak RSS is the process peak working set.

| Extract | File | Requests | Wall time | Tiles written | Peak RSS |
|---|---|---|---|---|---|
| Bremen | 24.3 MB | 4 | 19.3 s | 84 | 462 MB |
| Hessen (home region) | 331.3 MB | 22 | 429.5 s | 17763 | **11,697 MB** |

Hessen's peak is above the `import_peak_rss_warn_bytes` warning threshold of 8 GiB (`limits.json`, osm block, [AS]; the
smoke tool prints a WARNING, nothing is refused). Peak memory is roughly 35x the file size at this size, so a larger extract
(e.g. a country) would need a different import strategy; no change made, owner/coordinator decision.

## GLO-30 fallback (increment 8b)

`Glo30Acquirer` (`include/g2m/acquire/glo30_acquirer.h`, source id `glo30`, kind `cog_dem`, raw layer
`g2m.src.elev.glo30`) builds a level-2 key from the public Copernicus DEM GLO-30 COGs on AWS
(`https://copernicus-dem-30m.s3.amazonaws.com/<name>/<name>.tif`, no account, https range reads).

- **When it acts.** `sources.json` gives it `fallback_for: "mapterhorn"`. `AcquiringUpstream::fetch` queues a `glo30` key only
  when Mapterhorn's ledger row for that key is a **tombstone**, or Mapterhorn is frozen (acquirer flag or a `frozen` source
  event) and has no row. Where Mapterhorn has data the answer is NotFound and GLO-30 is never contacted; where Mapterhorn
  has not answered yet it is Unavailable (503 + Retry-After) and nothing is acquired. The acquirer repeats the check, so a
  caller that bypasses the upstream still cannot mix sources. GLO-30 is a **separate raw layer**, never relabelled as
  Mapterhorn; a tile is built from GLO-30 samples only, never mixed with Mapterhorn samples inside one tile.
- **What it reads.** The key's box plus 40 m (one post is 20-31 m) touches up to four 1 degree COGs
  (`Copernicus_DSM_COG_10_N50_00_E008_00_DEM`, name = south-west post). Per COG: a first read of 64 KiB (header and IFD; the
  size and ETag are learned there and pinned as source pin `glo30:<name>`), then aligned range reads of the 1024 x 1024
  deflate blocks `GeographicDem` asks for; every read carries `If-Match`. A 404 is a missing object (ocean, not released):
  no object at all gives a tombstone of ours, with the bucket as the pin.
- **What it writes.** The 1 m cell-registered UTM lattice of `g2m.src.elev.dgm1`, sampled bilinearly by
  `GeographicDem::reproject`, datum **EGM2008** (header), and a ledger row whose `reason` is JSON:
  `served_by`, `fallback_for`, `fallback_because` (the primary's tombstone reason, or "frozen"), `tiles`, `native_post_m`
  (`north_south` 30.9, `east_west` = 30.9 x the band's longitude factor x cos(lat); 29.8 at 50.07 N where GLO-30 has 1.5
  arc second spacing), `lattice_m` 1, `resampling`, `vertical_datum`, `surface` "DSM" (forests are canopy-height plateaus).
  So the resolution difference sits next to every served tile. Origin blobs are the exact ranges read.
- **Remote changed.** A COG whose ETag/size differ from its pin freezes the source like Mapterhorn (event `frozen`, remembered
  across restarts); acquired tiles stay.
- **Cost.** Live (2026-11-24, release, Windows): Nairobi 2 keys 6 requests 9.96 MB 3.3 s, peak RSS 76 MB (one 1024 x 1024
  deflate block of a COG is about 4-5 MB, so a key costs one to four blocks); Hessen 1 key 2 requests 1.57 MB 1.3 s.
  The Hessen/Nairobi keys came from `acquire_smoke --source glo30`, which writes a stand-in tombstone for the primary into
  its scratch store (Mapterhorn answers a real tombstone only offshore, where GLO-30 has no tile either).
- **Licence.** The notices are in `data/acquisition/credits.json` (copied verbatim from the Copernicus Data Space page, with
  the citation of where). Tests `tests/acquire/test_glo30_acquirer.cpp` (7 cases, synthetic COG over a fake fetcher) and
  `[fallback]` in `tests/server/test_acquiring_upstream.cpp`. Recorded sabotages: fallback condition removed, datum left
  Unspecified, pinned ETag not passed (each fails its case); the upstream gate disabled fails `[fallback]` (7 assertions).

## Batched fetch (item 10)

Owner decision 2026-11-25 (Q4): the client may fetch several tiles in one request. Wire: docs/protocol/README.md "Batched tile
fetch" (`GET .../releases/{rid}/batch?t=<layer>/<tile>[@<etag>]&t=...`, answer `application/vnd.g2m.tile-batch`).

- **Implementation.** `run_tile_batch(transport, request, max_keys)` (`g2m/server/tile_batch.h`) sends each item, in order, as the
  ordinary `TileRequest` through the same `ITransport` the single call uses, and maps the status to a state
  (200 data, 304 not_modified, 404 tombstone, 503 pending, else error). It is not a second resolver: bodies, ETags, the
  ServedGate (a halo that is not final is a 503 = `pending`, nothing recorded; a key served with other bytes is a 500 =
  `error`) and the served ledger are the single call's by construction. The HTTP codec is `g2m/http/batch_wire.h`
  (`parse_batch_target`, `encode_batch_response`, `decode_batch_response`); the route is in `HttpServer`
  (`HttpServerConfig::tile_batch_max_keys`; the sidecar sets it with `--limits data/acquisition/limits.json`).
- **Cap.** `limits.json global.tile_batch_max_keys` = 64 [M] (1..4096; "Batch size measurement"). Over the cap, or no key: one clear error, nothing fetched.
- **Pending.** A key not acquired yet queues exactly like a single request (nearest an interest point first, single flight); the
  batch answers `pending` with the single call's `retry_after_s` and never waits for it, so a pending key cannot fail or delay
  the others beyond the work of resolving them. The OSM background job (`osm.background_build`) is untouched: a batch is a
  request like any other and takes priority over it by the same step rule.
- **Tests.** `[batch]` in `tests/http/test_http_batch.cpp` (codec round trip and every refusal; a mixed batch over a real socket
  equals N single calls byte for byte: data, derived data, tombstones, degraded and retry pending, 500, 304, a duplicate, a retired
  release's 410s; the cap, 405, the route off) and in `tests/server/test_acquiring_upstream.cpp` (a gated batch equals N single
  calls incl. the served ledger rows and a pending ring; 8 concurrent batches leave the single-worker ledger). Recorded sabotage:
  `run_tile_batch` stopping at the first non-data item fails both mixed-batch cases.

## Batch size measurement (`tile_batch_max_keys`)

`tools/batch_bench` (target `g2m_batch_bench`, Windows only, never in CTest or CI; a wall-time tool) measured the batch endpoint on
2026-11-26. Store: 6000 real Hessen `g2m.src.osm` tiles (stage 2 of the on-disk index, mean 54 KB per tile), served by the real
`g2m_server` sidecar on localhost with the limit raised to 4096 through a private copy of limits.json. Client: the shipped codec
(`batch_target` + `decode_batch_response`) over one keep-alive connection, one request in flight. 4096 seeded keys per run; per size
a fresh sidecar: one cold run (server just started), three warm runs, one run with every second key carrying its matching ETag.
Rerun: `g2m_batch_bench build-store ...`, `list-keys ...`, `run ...` (the header of `tools/batch_bench/main.cpp`; README there).

Warm tiles/s (mean of 3): 1: 1684, **4: 1863**, 8: 1889, 16: 1749, 32: 1765, 64: 1821, 128: 1795. 256 (and 128 with ETags) are refused by
the request-target limit (HTTP 414: about 36 bytes per item, 101 with an ETag, 8000 bytes allowed), so the target length, not the
cap, bounds a request at about 220 keys (about 79 with ETags). Rule: the smallest size within 5 % of the best (8: 1889) whose largest
body stays under `tile_batch_max_response_bytes` (8 MiB [assumed]: one answer is held whole in memory by client and server; 128 keys
is 7.9 MB) and whose p99 per request is under 250 ms (worst 94 ms at 128): 4 by the smallest-size rule. Differences between 4 and 128 are inside
the run-to-run spread (about +-4 %), so localhost cannot choose and the shipped value is **64** (ROADS, owner deployment = a server
reached over the network, where the round-trip count decides; 64 is under the ~79 keys of an ETag-bearing target and its 4.5 MB body
under the 8 MiB cap). The table, the cold and ETag runs and the effect of network latency are in the note `acquisition_batch_bench.md`.
Localhost has no round trip, so it favours small batches: with a 30 ms round trip 4 keys per request is about 124 tiles/s and 64 keys
about 1000 tiles/s. The request-target limit is never reachable through the key: the client side cuts a batch by key count AND by
target length (`split_batch_request`, `g2m/http/batch_wire.h`, the same `kMaxBatchTargetLength` the server checks).

## Credits and licences (increment 9)

What a world shows the player about the data behind it.

- **Catalogue.** `data/acquisition/credits.json` (`g2m.credits/1`, loader `load_credits` in `g2m/server/credits.h`, strict:
  unknown keys, a non-https licence URL, a missing notice or a bad date are rejected). One entry per acquisition source id
  (`glo30`, `mapterhorn`, `osm`) with the notice text copied verbatim from the cited page (`cited_from`, `retrieved`). No
  text is reworded. Nothing in it is a legal opinion.
- **Query.** `CreditsService(store, world, catalogue)::credits_json({layer, key})` answers `g2m.credits_result/1` for a sealed
  world: the distinct source ids of the served ledger (all served tiles, one layer, or one tile) joined with the catalogue,
  sorted by id. A served source the catalogue has no text for is listed with `"no_text": true`, never dropped. For
  Mapterhorn the entry carries `catalogue`: the per-source attributions (`source`, `name`, `producer`, `license`, `website`,
  `license_pdf`, `resolution`, `access_year`) of the `attribution.json` this world fetched, with its sha256 and a count. That
  blob is a pinned origin blob (the Mapterhorn acquirer pins it when it fetches it), so the eviction cap cannot remove it.
  Mapterhorn publishes no per-tile source list, so every source in the file is credited for a served Mapterhorn tile
  (over-credit, accepted by the owner 2026-11-24).
- **Wire.** `GET {base}/g2m/v1/credits[/<layer>[/<utm>/<level>/<x>/<y>]]` (docs/protocol/README.md), `HttpServerConfig::credits`.
- **Tests.** `tests/server/test_credits.cpp` (5 cases: shipped texts pinned, loader rejections, layer/tile narrowing,
  Mapterhorn catalogue incl. survival of the eviction cap, unsealed world) and two route cases in
  `tests/http/test_http_server.cpp`. Recorded sabotages: layer filter ignored, https check removed (each fails its case).
  The Mapterhorn `latest_fetch` sabotage was not run.

### Owner decisions (2026-11-25, item 9)

1. **ODbL.** The baked tiles are a Produced Work, not a Derived Database: OSM contributor attribution stays; no
   derived-database offer is owed.
2. **Mapterhorn over-credit.** The per-tile credit is "(c) Mapterhorn" only (short form: `source_id`, `name`, `notice`,
   `licence_url`); the whole `attribution.json` list is returned only by the credits-screen call (a query without a key).
3. **Geofabrik** is not named in player-facing text (the OSM entry's name is "OpenStreetMap"); it stays in the ledger and
   origin metadata (the download URL, pins, events).
4. **Query granularity:** the client may fetch several tiles or layers in one request: "Batched fetch" above.
5. **DSM vs DTM.** The credits screen shows one GLO-30 line saying it is a surface model (canopy and buildings in its
   heights): `credits_screen_note` of the glo30 entry in `data/acquisition/credits.json`, a data text, not a literal.
6. **OSM peak memory.** Settled: the per-extract on-demand on-disk index (item 8) is the strategy; its size (about 450 GB
   estimated for a whole-world bake, linear extrapolation of Hessen, not measured) is accepted.

Tests: `[credits]` "a tile credit is the short form" (per-tile = exactly the four fields, no attribution list, no Geofabrik;
credits-screen call lists every source of the pinned catalogue and carries the GLO-30 note). Recorded sabotage: the per-tile
query returning the full entry fails it.

### OSM index (item 8)
Big extracts are no longer imported whole (11.7 GB peak RSS for Hessen): stage 1 streams the PBF once into a derived on-disk
index (`docs/formats/osm_index.md`), stage 2 builds a requested tile and its ring from it (`g2m/import/osm_index_tiles.h`;
byte-identical to the whole-extract clip). Hessen: stage 1 47.8 s / 486 MB, stage 2 487 s for all 17,763 tiles / 657 MB peak,
every tile hash equal (smoke `g2m_acquire_smoke --source osm-index`). Details above under "Index" and "Tiles".

### Background download + stage 1 (`osm.background_build`)

With `osm.background_build` = 1, `OsmAcquirer::set_interest_point(key)` (a world was opened / an interest point set) downloads and
indexes the extract set of that key on one background thread before any tile request. It produces only the pinned PBF (pin +
`downloaded:` event in the acquisition store, the origin blob) and the derived index: **never a ledger row, never a tile** (tiles
exist only on request: key + ring). The job takes one step at a time (a download, an index build) under the same mutex as
`acquire()` and yields to a waiting `acquire()` before each step; a step in progress is not cancelled (a request waits for it, so
no download is repeated). Shutdown abandons a background download at the next range chunk. Status while it runs: phase
`indexing` with detail `background: <stage>` (wire fields unchanged); after it the phase returns to `idle`. Budgets are the
foreground ones (`index_disk_budget_bytes`, the stage 1 memory limits); the job never evicts the index of an extract a waiting
request needs. Same code path as the on-request build, so the index bytes are identical (test `[background]`). A newer interest
point replaces a pending one that has not started.
