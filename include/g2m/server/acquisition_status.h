// g2m/server/acquisition_status.h - what the server tells a client about on-demand acquisition (docs/pipeline/
// acquisition.md, increment 8; plan 7.3): the data behind a progress line such as "Downloading map data for Hessen:
// 210 of 348 MB" and then "Building roads: 1,240 of 21,300 tiles". Read from the acquirers, never inferred by the client.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace g2m {

struct AcquisitionSourceStatus {
    std::string source_id;               // "osm", "mapterhorn"
    std::string layer;                   // the raw layer it fills
    std::string phase = "idle";          // "idle", "starting", "downloading", "indexing", "importing", "ready", "frozen", "failed"
    std::string detail;                  // the extract or archive being worked on, "" if none
    std::uint64_t queued = 0;            // keys waiting for this source
    std::uint64_t imported = 0;          // keys acquired with data since the server started
    std::uint64_t no_data = 0;           // keys answered with a tombstone since the server started
    std::uint64_t failed = 0;            // acquisition attempts that failed since the server started
    std::uint64_t bytes_done = 0, bytes_total = 0;   // the download in progress (0 / 0 when none)
    std::uint64_t tiles_done = 0, tiles_total = 0;   // the import in progress (0 / 0 when none)
    bool frozen = false;
    std::string last_error;              // the message of the last failed attempt, "" if none; frozen: the reason
};

struct AcquisitionStatus {
    bool enabled = false;                // false: acquisition is switched off (nothing leaves the machine)
    std::vector<AcquisitionSourceStatus> sources;   // ascending source id
};

// The wire form (GET {base}/g2m/v1/acquisition/status): {"format": "g2m.acquisition_status/1", "enabled": bool,
// "sources": [{every AcquisitionSourceStatus field under its own name}]}. Stable key order, no whitespace.
inline constexpr const char* kAcquisitionStatusFormat = "g2m.acquisition_status/1";
std::string acquisition_status_json(const AcquisitionStatus& status);

class IAcquisitionStatus {
public:
    virtual ~IAcquisitionStatus() = default;
    // Safe from any thread while acquisition runs.
    virtual AcquisitionStatus acquisition_status() const = 0;
};

} // namespace g2m
