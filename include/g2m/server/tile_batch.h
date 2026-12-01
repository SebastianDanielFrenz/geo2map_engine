// g2m/server/tile_batch.h - the batched tile fetch (docs/pipeline/acquisition.md "Batched fetch", owner decision
// 2026-11-25): one request carries a list of (layer, tile key) items of one release and is answered with one result per
// item in request order. It is NOT a second resolver: every item goes through the same ITransport::send(TileRequest) the
// single call uses, in order, so bodies, ETags, the resolver, the ServedGate (a ring that is not ready is a 503 = pending,
// nothing recorded) and the served ledger are the single call's by construction. A pending or failed item never fails the
// others, and nothing here waits for an acquisition: a missing tile queues exactly as a single request would.
#pragma once

#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/server/protocol.h"
#include "g2m/server/transport.h"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace g2m {

struct BatchItem {
    std::string layer;
    TileKey key;
    std::optional<ContentHash> if_none_match;   // the item's own If-None-Match (answered as NotModified)
    friend bool operator==(const BatchItem&, const BatchItem&) = default;
};

struct BatchRequest {
    ReleaseId rid{};
    std::vector<BatchItem> items;
    bool never_derive = false;   // one flag for the whole batch: every item is a TileRequest with never_derive (wire: G2M-Derive: never)
    friend bool operator==(const BatchRequest&, const BatchRequest&) = default;
};

// What the single call's status means for a client that wants tiles:
//   Data         200: the container is in the result
//   NotModified  304: the item's if_none_match equals the body hash
//   Tombstone    404: definitively no data for this release (a tile no store, deriver or upstream has, outside coverage)
//   NotBaked     424: the batch said never_derive and the derived store does not hold the item (see protocol.h); asking again
//                without the flag derives it
//   Pending      503: not available NOW; meta.retry_after_s > 0, or meta.degraded (offline: retrying will not help)
//   Error        400 / 410 / 500 (meta.status, meta.message, 410: meta.newest_rid)
enum class BatchState : std::uint8_t { Data = 0, NotModified = 1, Tombstone = 2, Pending = 3, Error = 4, NotBaked = 5 };

struct BatchResult {
    std::string layer;
    TileKey key;
    BatchState state = BatchState::Error;
    ResponseMeta meta;                    // the single call's meta (etag on Data and NotModified)
    std::vector<std::uint8_t> container;  // Data only: the g2m.tile/1 container, byte-identical to the single call's body
};

BatchState batch_state_of(Status s);

// 1..max_keys items (else InvalidArgument naming the cap; nothing is fetched). Duplicates are legal: each is answered.
Result<std::vector<BatchResult>> run_tile_batch(ITransport& transport, const BatchRequest& request, std::size_t max_keys);

} // namespace g2m
