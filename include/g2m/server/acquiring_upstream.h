// g2m/server/acquiring_upstream.h - AcquiringUpstream: the network upstream that makes a raw tile appear on demand
// (docs/pipeline/acquisition.md, increment 8; plan 5.2). A g2m::Server calls it in its upstream chain like any other
// network upstream: it needs_network(), so an OFFLINE server never calls it and never gives it a fetcher (the structural
// offline guarantee is unchanged), and `enabled = false` (the player's settings checkbox, default off) makes it answer
// NotFound without a thread and without a request.
//
// fetch(layer, key) for a raw layer it serves:
//   - the key is in the acquisition ledger with data  -> the raw tile (header + body) from the source store: Found;
//   - the key is a tombstone (definitely no data)       -> NotFound;
//   - the source is frozen (the remote changed)         -> NotFound for every key not acquired before;
//   - otherwise the key is queued (deterministic order: nearest an interest point first, plan 5.8; single flight) and the
//     answer is Unavailable + retry_after_s: the server answers 503 Retry-After and the client degrades.
// One worker thread drains the queue and calls the source's IRawAcquirer, which is created lazily with the server's own
// fetcher on the first queued key (so nothing exists, and nothing runs, before a key is actually missing).
//
// Thread safety: every public member is safe from any thread. The destructor stops and joins the worker.
#pragma once

#include "g2m/core/tile_key.h"
#include "g2m/server/acquisition_queue.h"
#include "g2m/server/acquisition_status.h"
#include "g2m/server/acquisition_store.h"
#include "g2m/server/fetcher.h"
#include "g2m/server/tile_store.h"
#include "g2m/server/upstream.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace g2m {

enum class RawOutcome : std::uint8_t { Imported = 0, AlreadyPresent = 1, NoData = 2, Frozen = 3 };   // = AcquireOutcome

struct RawProgress {
    std::string phase = "idle";   // see AcquisitionSourceStatus::phase
    std::string detail;
    std::uint64_t bytes_done = 0, bytes_total = 0, tiles_done = 0, tiles_total = 0;
    std::string last_error;
};

// One acquisition source behind a raw layer (the OSM and Mapterhorn acquirers, wrapped by make_*_raw_acquirer).
class IRawAcquirer {
public:
    virtual ~IRawAcquirer() = default;
    virtual Result<RawOutcome> acquire(const TileKey& key, std::int64_t now) = 0;   // called by the one worker thread only
    virtual bool frozen() const = 0;                                               // any thread
    virtual std::string frozen_reason() const = 0;
    virtual RawProgress progress() const = 0;                                      // any thread, while acquire() runs
};

struct AcquiringSource {
    std::string source_id;        // the ledger source id: "osm"
    std::string layer;            // the raw layer it serves: "g2m.src.osm"
    std::string scope;            // the scope of its raw tiles in the raw store
    // Fallback source (GLO-30): the id of the primary source whose answer this one replaces. fetch() queues a key only
    // when the primary's ledger row is a tombstone, or the primary is frozen and has no row; a key the primary has data
    // for answers NotFound, a key it has not decided yet answers Unavailable (nothing is acquired). Empty = no gate.
    std::string fallback_for;
    // Called on the worker thread when the first key of this source is queued; the fetcher is the server's.
    std::function<Result<std::unique_ptr<IRawAcquirer>>(IFetcher&, std::int64_t now)> create;
};

struct AcquiringUpstreamConfig {
    bool enabled = false;                       // the settings checkbox: false = no thread, no request, misses are NotFound
    AcquisitionStore* store = nullptr;          // must outlive the upstream
    TileStore* raw = nullptr;                   // where the acquirers put the raw tiles; must outlive the upstream
    std::vector<AcquiringSource> sources;
    std::uint32_t retry_after_s = 5;            // answer for a queued or running key
    std::uint32_t failure_retry_after_s = 30;   // answer for a key whose last attempt failed (and no new attempt before)
    std::size_t queue_max = 4096;               // limits.json acquisition_queue_max
    std::function<std::int64_t()> clock;        // unix seconds; empty = std::time
};

class AcquiringUpstream final : public IUpstream, public IAcquisitionStatus {
public:
    explicit AcquiringUpstream(AcquiringUpstreamConfig config);
    ~AcquiringUpstream() override;

    std::string_view name() const override { return "acquiring"; }
    bool needs_network() const override { return true; }
    UpstreamReply fetch(const UpstreamContext& ctx, std::string_view layer, const TileKey& key) override;

    // Where the players are: drives the order of the queue (nearest first). Re-sorts what is queued.
    void set_interest_points(std::vector<InterestPoint> points);

    AcquisitionStatus acquisition_status() const override;

    // Waits until nothing is queued or running (or the timeout passes); true if idle. For tests and orderly shutdown.
    bool wait_idle(std::chrono::milliseconds timeout) const;

private:
    struct SourceState;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace g2m
