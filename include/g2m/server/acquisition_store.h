// g2m/server/acquisition_store.h - the on-demand acquisition store (docs/pipeline/acquisition.md, increment 2):
// the origin store (content-addressed bytes fetched from a remote source), source pins, worlds, and the append-only
// acquisition ledger. One SQLite file `acquisition.sqlite3` plus a blob directory `origin_blobs/` in `dir`; it is
// separate from the tile stores so its life cycle (never evicted, only grows with the visited area) is its own.
//
// Crash order of one acquisition (commit_acquisition): origin blobs (temp file + rename, or inline in the database)
// -> ONE transaction with the ledger row, its origin links and the pinned flags -> the source-store write (the raw
// tile, done by the caller's apply function). A crash after the blobs leaves unreferenced, unpinned garbage; a crash
// after the ledger row leaves a ledger entry whose source row is missing, which reconcile() lists for re-import from
// the origin blobs (no network). A source-store row without a ledger row, or a ledger row whose origin blob is gone
// or corrupt, is a hard error: it is never repaired silently.
//
// Times are unix seconds (INTEGER), always supplied by the caller (no clock inside, so tests are deterministic).
// Thread safety: every call is serialised by one mutex; errors are values.
#pragma once

#include "g2m/core/hash.h"
#include "g2m/core/result.h"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace g2m {

struct AcquisitionStoreConfig {
    std::filesystem::path dir;
    std::int32_t inline_max_bytes = 65536;   // limits.json origin_inline_max_bytes: <= this lives inside the database
    std::int32_t busy_timeout_ms = 5000;
    // Test hook: called with a fault point name ("after_blobs", "after_ledger"); true aborts the operation there with
    // ErrorCode::Io "injected fault", leaving exactly the state a crash at that point would.
    std::function<bool(std::string_view)> fault;
};

using OriginHash = Sha256::Digest;

struct OriginInfo {
    OriginHash hash{};
    std::uint64_t size = 0;
    bool inline_in_db = false;
    bool pinned = false;
};

struct SourcePin {
    std::int64_t id = 0;
    std::string source_id;
    OriginHash identity{};      // the source's own identity hash (Mapterhorn header+root+metadata; OSM whole file)
    std::string detail;         // JSON text: URL, ETag, size, extract date ...
    std::int64_t created_at = 0;
};

struct WorldInfo {
    std::int64_t id = 0;
    std::string versions;       // JSON text: layer versions, importer versions
    std::string settings;       // JSON text: settings the world started with
    bool sealed = false;
    std::optional<OriginHash> world_id;   // set at seal
    std::int64_t created_at = 0;
};

enum class AcquisitionKind : std::uint8_t { Data = 0, Tombstone = 1 };

// The served-tile ledger (plan 5.4): the first time a tile of a sealed world is handed out its body hash (the HTTP ETag)
// is recorded, and from then on that key is that hash for the life of the world.
struct ServedRecord {
    std::int64_t world = 0;
    std::string layer;
    std::uint64_t key = 0;                 // TileKey::packed()
    OriginHash etag{};
    std::int64_t first_served_at = 0;
    std::vector<std::string> sources;      // acquisition source ids whose data went into the tile, sorted, distinct
    friend bool operator==(const ServedRecord&, const ServedRecord&) = default;
};

enum class ServedOutcome : std::uint8_t { Recorded = 0, AlreadyServed = 1 };

// What happened to a source, append-only (plan 5.5: "records the event in the ledger"): e.g. kind "frozen" when the
// remote file changed. One row per (source, pin, kind); a repeat is AlreadyPresent.
struct SourceEvent {
    std::int64_t seq = 0;
    std::string source_id;
    std::int64_t pin_id = 0;            // 0 = not tied to a pin
    std::string kind;
    std::string detail;                 // free text or JSON
    std::int64_t created_at = 0;
    friend bool operator==(const SourceEvent&, const SourceEvent&) = default;
};

struct LedgerEntry {
    std::int64_t seq = 0;
    std::string source_id;
    std::uint64_t raw_key = 0;           // TileKey::packed(): includes the level
    std::int64_t pin_id = 0;
    AcquisitionKind kind = AcquisitionKind::Data;
    std::string reason;                  // tombstone: why the key definitively has no data; data: free note, may be empty
    std::int64_t created_at = 0;
    std::vector<OriginHash> origins;     // sorted, distinct; at least one for Data, none for Tombstone
    friend bool operator==(const LedgerEntry&, const LedgerEntry&) = default;
};

struct LedgerRequest {
    std::string source_id;
    std::uint64_t raw_key = 0;
    std::int64_t pin_id = 0;
    AcquisitionKind kind = AcquisitionKind::Data;
    std::string reason;
    std::int64_t created_at = 0;
};

enum class AppendOutcome : std::uint8_t { Inserted = 0, AlreadyPresent = 1 };

struct SourceRowKey {
    std::string source_id;
    std::uint64_t raw_key = 0;
};

struct Reconciliation {
    std::vector<LedgerEntry> missing_source_rows;   // ledger entries to re-import into the source store
};

class AcquisitionStore {
public:
    static Result<std::unique_ptr<AcquisitionStore>> open(const AcquisitionStoreConfig& config);
    ~AcquisitionStore();

    // ---- origin store -------------------------------------------------------------------------------------------
    // Stores the bytes (idempotent, content addressed) and returns their SHA-256. Unreferenced blobs are unpinned.
    Result<OriginHash> put_origin(std::span<const std::uint8_t> bytes, std::int64_t at);
    // A large download that already is a file (never held in memory): hashes it in chunks, then MOVES it into the blob
    // directory (copy if the volumes differ) and registers it; a file at or below inline_max_bytes is stored inline.
    // The source file is gone afterwards. Idempotent: a hash already stored removes the source file and returns it.
    Result<OriginHash> put_origin_file(const std::filesystem::path& file, std::int64_t at);
    // The blob file of a stored origin that is not inline (nullopt: unknown hash or inline). The file is read-only
    // for the caller; its hash is not re-checked here.
    Result<std::optional<std::filesystem::path>> origin_file_path(const OriginHash& hash);
    Result<std::optional<std::vector<std::uint8_t>>> get_origin(const OriginHash& hash);   // verifies the hash
    Result<std::vector<OriginInfo>> list_origin();                                          // ascending hash
    // A successful fetch only (transient failures write no row).
    Result<std::int64_t> record_fetch(const std::string& source_id, const std::string& url, const OriginHash& hash,
                                      const std::string& etag, int http_status, std::int64_t at);
    // The blob of the newest successful fetch of `url` by `source_id` (nullopt: never fetched, or its blob was evicted).
    Result<std::optional<OriginHash>> latest_fetch(const std::string& source_id, const std::string& url);
    // Removes unpinned blobs, least recently stored first, until the unpinned bytes are <= target_bytes.
    Result<std::uint64_t> evict_unpinned(std::uint64_t target_bytes);
    // Pins an existing blob (idempotent): eviction never removes it. NotFound when the blob is not stored.
    Result<void> pin_origin(const OriginHash& hash);

    // ---- pins and worlds ----------------------------------------------------------------------------------------
    // Idempotent per (source_id, identity). Returns the pin.
    Result<SourcePin> put_source_pin(const std::string& source_id, const OriginHash& identity, const std::string& detail,
                                     std::int64_t at);
    Result<std::optional<SourcePin>> get_source_pin(std::int64_t id);
    Result<WorldInfo> create_world(const std::string& versions, const std::string& settings, std::int64_t at);
    // One pin per source per world; refused once sealed.
    Result<void> add_world_pin(std::int64_t world, const SourcePin& pin);
    // Computes the world id over versions, settings and the pins (ascending source id) and seals the world.
    Result<OriginHash> seal_world(std::int64_t world);
    Result<std::optional<WorldInfo>> get_world(std::int64_t world);
    Result<std::vector<SourcePin>> world_pins(std::int64_t world);
    // Recomputes the id of a world from its stored content (what seal_world computes).
    Result<OriginHash> compute_world_id(std::int64_t world);

    // ---- ledger -------------------------------------------------------------------------------------------------
    // One transaction: the entry, its origin links, and the origin blobs pinned. Every origin blob must exist. A key
    // already in the ledger returns AlreadyPresent when pin, kind and origins are identical, else HashMismatch (a
    // key is never re-imported with different content).
    Result<AppendOutcome> append_ledger(const LedgerRequest& request, std::span<const OriginHash> origins);
    Result<std::optional<LedgerEntry>> find_ledger(const std::string& source_id, std::uint64_t raw_key);
    Result<std::vector<LedgerEntry>> ledger(std::int64_t after_seq, std::size_t limit);

    // The whole crash-ordered acquisition: put blobs, append the ledger row, then run `apply` (the source-store
    // write). `apply` runs only after the ledger row is committed, also for AlreadyPresent (so a repeat heals a
    // missing source row); an error from it leaves the ledger row in place for reconcile().
    struct Blob { std::span<const std::uint8_t> bytes; };
    Result<LedgerEntry> commit_acquisition(const LedgerRequest& request, std::span<const Blob> blobs, std::int64_t at,
                                           const std::function<Result<void>(const LedgerEntry&)>& apply);

    // Lists ledger entries whose source row is missing (`source_has` says whether a source row exists) and refuses
    // source rows without a ledger row (ErrorCode::Malformed) and ledger origins that are missing or corrupt
    // (ErrorCode::HashMismatch).
    Result<Reconciliation> reconcile(const std::function<bool(const LedgerEntry&)>& source_has,
                                     std::span<const SourceRowKey> source_rows);

    // ---- source events ------------------------------------------------------------------------------------------
    Result<AppendOutcome> record_source_event(const std::string& source_id, std::int64_t pin_id, const std::string& kind,
                                              const std::string& detail, std::int64_t at);
    Result<std::vector<SourceEvent>> source_events(const std::string& source_id);   // ascending seq

    // ---- served-tile ledger -------------------------------------------------------------------------------------
    // One transaction. The world must exist and be sealed (InvalidArgument otherwise). The same etag again is
    // AlreadyServed (nothing changes); another etag for a served key is HashMismatch: a served key is never changed.
    Result<ServedOutcome> record_served(std::int64_t world, const std::string& layer, std::uint64_t key, const OriginHash& etag,
                                        std::span<const std::string> sources, std::int64_t at);
    Result<std::optional<ServedRecord>> find_served(std::int64_t world, const std::string& layer, std::uint64_t key);
    // Every served tile of a world, ascending (layer, key).
    Result<std::vector<ServedRecord>> list_served(std::int64_t world);
    // The distinct, sorted source ids behind the served tiles of `layer` listed in `keys` (empty = all of that layer).
    Result<std::vector<std::string>> served_sources(std::int64_t world, const std::string& layer, std::span<const std::uint64_t> keys);

    // Whole-store checks: schema version, sealed worlds' ids recompute, every ledger origin present and hash-true.
    Result<void> check_consistency();

private:
    struct Impl;
    explicit AcquisitionStore(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m
