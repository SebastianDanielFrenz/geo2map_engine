// g2m/server/served_gate.h - per-tile identity of a world that grows (docs/pipeline/acquisition.md, increment 5; plan 5.4).
//
// A world is named by its sealed world id (versions, settings, the source pins it started with: AcquisitionStore), not by
// which tiles exist. The server keeps track of each processed tile it hands out instead: the served ledger records
// (world, layer, key) -> body hash (the HTTP ETag) the first time a tile is served, and from then on that key returns
// exactly those bytes. ServedGate is the one decision point in front of "hand out a tile":
//
//   - Pending : some input the tile reads (its halo neighbours included) is neither acquired nor definitively absent
//               (no ledger row, no tombstone); nothing is recorded, the server answers 503 Retry-After and the client
//               degrades. A tile is never handed out in a state that would later change.
//   - Serve   : every input is final and the tile is new (recorded now) or already served with this very hash.
//   - Refused : the key was served with a different hash; the caller keeps handing out the served bytes (a re-import with
//               a changed importer is a new world id, never a silent change of a served key).
//
// Thread safety: every call is safe from any thread; the decision is made inside one store transaction per step.
#pragma once

#include "g2m/core/hash.h"
#include "g2m/core/result.h"
#include "g2m/core/tile_key.h"
#include "g2m/server/acquisition_store.h"

#include <cstdint>
#include <string>
#include <vector>

namespace g2m {

// One raw input a derived tile reads: a key of an acquisition source.
struct RequiredInput {
    std::string source_id;
    std::uint64_t raw_key = 0;
    friend bool operator==(const RequiredInput&, const RequiredInput&) = default;
};

enum class ServeState : std::uint8_t { Serve = 0, Pending = 1, Refused = 2 };

struct ServeDecision {
    ServeState state = ServeState::Pending;
    OriginHash served_etag{};            // Serve, Refused: the hash this key is served with from now on
    bool first_time = false;              // Serve: recorded by this call
    std::vector<RequiredInput> missing;   // Pending: the inputs that are not final yet, in the order given
};

// The 3x3 (ring = 1) or (2 ring + 1)^2 keys around `key` at its own level, `key` first, then row by row (south to north,
// west to east); keys outside the valid index range are left out.
std::vector<TileKey> halo_keys(const TileKey& key, int ring);

class ServedGate {
public:
    // `world` must be sealed (checked on every call that records).
    ServedGate(AcquisitionStore& store, std::int64_t world) : store_(store), world_(world) {}

    // Which of `inputs` are not final yet (no ledger row at all; a tombstone is final).
    Result<std::vector<RequiredInput>> missing(std::span<const RequiredInput> inputs);

    // `sources`: the acquisition source ids whose data went into the tile (for the credits query).
    Result<ServeDecision> serve(const std::string& layer, const TileKey& key, const OriginHash& body_hash,
                                std::span<const RequiredInput> inputs, std::span<const std::string> sources, std::int64_t at);

    // Distinct source ids behind the served tiles of the given keys (`keys` empty = every served tile of that layer).
    Result<std::vector<std::string>> credits(const std::string& layer, std::span<const TileKey> keys);

    std::int64_t world() const { return world_; }

private:
    AcquisitionStore& store_;
    std::int64_t world_;
};

} // namespace g2m
