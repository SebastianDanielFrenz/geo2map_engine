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
| `global` | `origin_store_cap_bytes`, `origin_inline_max_bytes` (blobs up to this size are stored inside the SQLite file, larger ones as files; default 65536), `acquisition_queue_max`, `on_remote_changed` (only `"freeze"`), `user_agent`, `user_agent_contact`, `tls_ca_bundle_path` (PEM CA bundle for https; empty = the Windows system store, or `/etc/ssl/certs/ca-certificates.crt` elsewhere) |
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
