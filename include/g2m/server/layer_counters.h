// g2m/server/layer_counters.h - the per-layer resolve counters of a Server (Server::layer_counters,
// TerrainService::layer_counters).
#pragma once

#include <cstdint>
#include <string>

namespace g2m {

// Resolve counters of one layer, summed over the live releases (since the server was built): what the derived-store
// Cache step found (hit) or did not (miss), how often and how long the deriver itself ran (derive, derive_ns: the
// derive() call only, not the resolution of its inputs), and the derived-store writes that succeeded or failed.
struct LayerCounters {
    std::string layer;
    std::uint64_t hit = 0, miss = 0, derive = 0, derive_ns = 0, put_ok = 0, put_fail = 0, not_baked = 0;
    std::uint64_t cancelled = 0; // derives abandoned by Server::cancel_derives: neither a derive nor a put failure, never cached
};

} // namespace g2m
