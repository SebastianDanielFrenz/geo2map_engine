// g2m/server/acquisition_config.h - the data files of on-demand acquisition (docs/pipeline/acquisition.md):
// data/acquisition/limits.json (g2m.acquisition_limits/1) and data/acquisition/sources.json
// (g2m.acquisition_sources/1). Loaders take bytes (no file access, no embedded copy): the server reads the shipped
// file at start and may merge an operator overlay of the same format on top, so a limit or the User-Agent contact
// changes without a code change or rebuild. Every number is an integer; every key is range checked; unknown keys,
// missing keys and wrong types fail by value with a message naming the key path.
#pragma once
#include "g2m/core/result.h"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace g2m {

// Per-source budgets and retry rules (one block of defaults, overridden per source id).
struct SourceLimits {
    std::int32_t max_concurrent_requests_per_host = 0;
    std::int32_t max_requests_per_second_per_host = 0;
    std::int64_t max_bytes_per_hour_per_source = 0;
    std::int64_t max_bytes_per_day_per_source = 0;
    std::int64_t range_merge_gap_bytes = 0;
    std::int64_t max_range_bytes = 0;
    std::int64_t max_file_bytes = 0;
    std::int32_t request_timeout_s = 0;
    std::int32_t retry_max_attempts = 0;
    std::int32_t retry_base_s = 0;
    std::int32_t retry_max_s = 0;
    std::int32_t circuit_open_after_failures = 0;
    std::int32_t circuit_open_s = 0;
    std::int64_t directory_cache_bytes = 0;
    std::int32_t prefetch_radius_m = 0;
    // Peak resident memory of one import of this source above which a measurement tool warns (acquire_smoke). A
    // warning threshold only, nothing is refused; 0 = none.
    std::int64_t import_peak_rss_warn_bytes = 0;
    // OSM on-disk index (docs/formats/osm_index.md; ROADS ruling 2026-11-25), all [AS]; 0 = not used by this source.
    std::int64_t import_rss_budget_bytes = 0;     // peak resident memory the index stages are sized to; the smoke tool measures against it
    std::int64_t index_disk_budget_bytes = 0;     // disk of all extract indexes together; over it the least recently used one is deleted
    std::int64_t index_spill_buffer_bytes = 0;    // stage 1: partition spill buffers (all partitions together)
    std::int64_t index_node_cache_bytes = 0;      // node page cache (stage 1 way pass and stage 2)
    std::int64_t index_sort_chunk_bytes = 0;      // stage 1: one partition sorted in memory at a time
    std::int32_t background_build = 0;            // 1 = OsmAcquirer::set_interest_point downloads + indexes (stage 1) the interest key's extract set in the background; tiles are always built on request (key + ring)
    friend bool operator==(const SourceLimits&, const SourceLimits&) = default;
};

// Safety limits of the PMTiles v3 reader (the Python reference's constants, tools/extract_mapterhorn_pmtiles.py).
struct PmtilesLimits {
    std::int64_t max_archive_bytes = 0;
    std::int32_t max_root_bytes = 0;
    std::int32_t max_directory_bytes = 0;
    std::int32_t max_directory_entries = 0;
    std::int32_t max_leaf_directory_bytes = 0;
    std::int32_t max_tile_bytes = 0;
    std::int32_t max_leaf_depth = 0;
    friend bool operator==(const PmtilesLimits&, const PmtilesLimits&) = default;
};

enum class OnRemoteChanged : std::uint8_t { Freeze = 0 };   // the only policy of the plan; adding one is a format change

struct AcquisitionLimits {
    std::int64_t origin_store_cap_bytes = 0;
    std::int32_t origin_inline_max_bytes = 0;   // origin blobs up to this size live inside the SQLite file, larger ones as files
    std::int32_t acquisition_queue_max = 0;
    std::int32_t tile_batch_max_keys = 0;       // most keys one batched tile request may carry (HttpServerConfig::tile_batch_max_keys)
    std::int32_t tile_batch_max_response_bytes = 0; // largest batched answer the key cap was chosen under (documentation of the measurement; not enforced)
    OnRemoteChanged on_remote_changed = OnRemoteChanged::Freeze;
    std::string user_agent;            // product part, e.g. "geo2map/0.1"
    std::string user_agent_contact;    // operator's contact, empty = none
    std::string tls_ca_bundle_path;    // PEM CA bundle for https; empty = system store (Windows) / /etc/ssl/certs/ca-certificates.crt
    SourceLimits defaults;
    std::map<std::string, SourceLimits> sources;   // id -> defaults with that source's overrides applied
    PmtilesLimits pmtiles;

    // The limits of one source id; unknown ids get the defaults.
    const SourceLimits& for_source(const std::string& id) const;
    // "geo2map/0.1" or "geo2map/0.1 (+contact)".
    std::string user_agent_header() const;
    friend bool operator==(const AcquisitionLimits&, const AcquisitionLimits&) = default;
};

// `overlay` (optional, same format, every key optional) is merged onto `base` by JSON merge patch (RFC 7396) before
// validation, so a source block or one key can be overridden alone; null removes a key and therefore fails.
Result<AcquisitionLimits> load_acquisition_limits(std::span<const std::byte> base,
                                                  std::optional<std::span<const std::byte>> overlay = std::nullopt);

enum class AcquisitionSourceKind : std::uint8_t { Pmtiles = 0, OsmExtract = 1, CogDem = 2 };

struct AcquisitionSource {
    std::string id;                     // "mapterhorn", "osm"
    AcquisitionSourceKind kind = AcquisitionSourceKind::Pmtiles;
    std::string index_url;              // download_urls.json / index-v1.json
    std::string attribution_url;        // Mapterhorn only, else empty
    std::string coverage;               // "global" (region lists come with a later format version)
    std::int32_t max_zoom = 0;          // pmtiles only
    std::int32_t halo_m = 0;            // osm_extract only: the extract must contain the key plus this margin
    std::string epoch_rule;             // osm_extract only: "latest_january_first"
    std::string raw_layer;
    // cog_dem only: index_url is the bucket base URL (tiles at <base>/<name>/<name>.tif); fallback_for names the source whose
    // tombstone (or frozen state) this one answers for, and only that: it never serves a key that source has data for.
    std::string fallback_for;
    friend bool operator==(const AcquisitionSource&, const AcquisitionSource&) = default;
};

struct AcquisitionSources {
    std::vector<AcquisitionSource> sources;   // ascending id
    const AcquisitionSource* find(const std::string& id) const;
    friend bool operator==(const AcquisitionSources&, const AcquisitionSources&) = default;
};

Result<AcquisitionSources> load_acquisition_sources(std::span<const std::byte> bytes);

} // namespace g2m
