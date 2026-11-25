#include "g2m/server/served_gate.h"

#include <set>

namespace g2m {

std::vector<TileKey> halo_keys(const TileKey& key, int ring) {
    std::vector<TileKey> out;
    if (!key.valid() || ring < 0) return out;
    out.push_back(key);
    for (int dy = -ring; dy <= ring; ++dy)
        for (int dx = -ring; dx <= ring; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const std::int64_t x = static_cast<std::int64_t>(key.x) + dx, y = static_cast<std::int64_t>(key.y) + dy;
            if (x < TileKey::kIndexMin || x > TileKey::kIndexMax || y < TileKey::kIndexMin || y > TileKey::kIndexMax) continue;
            out.push_back(TileKey{key.zone, key.level, static_cast<std::int32_t>(x), static_cast<std::int32_t>(y)});
        }
    // `key` stays first; the rest follow in south-to-north, west-to-east order (as generated)
    return out;
}

Result<std::vector<RequiredInput>> ServedGate::missing(std::span<const RequiredInput> inputs) {
    std::vector<RequiredInput> out;
    for (const auto& in : inputs) {
        auto e = store_.find_ledger(in.source_id, in.raw_key);
        if (!e) return e.error();
        if (!*e) out.push_back(in);
    }
    return out;
}

Result<ServeDecision> ServedGate::serve(const std::string& layer, const TileKey& key, const OriginHash& body_hash,
                                        std::span<const RequiredInput> inputs, std::span<const std::string> sources, std::int64_t at) {
    ServeDecision d;
    // A key already served keeps its bytes whatever happened to its inputs since.
    auto have = store_.find_served(world_, layer, key.packed());
    if (!have) return have.error();
    if (*have) {
        d.served_etag = (*have)->etag;
        d.state = (*have)->etag == body_hash ? ServeState::Serve : ServeState::Refused;
        return d;
    }
    auto miss = missing(inputs);
    if (!miss) return miss.error();
    if (!miss->empty()) {
        d.state = ServeState::Pending;
        d.missing = std::move(*miss);
        return d;
    }
    auto rec = store_.record_served(world_, layer, key.packed(), body_hash, sources, at);
    if (!rec) {
        if (rec.error().code != ErrorCode::HashMismatch) return rec.error();
        // another thread served this key with different bytes between the check and the record
        auto now = store_.find_served(world_, layer, key.packed());
        if (!now) return now.error();
        if (!*now) return rec.error();
        d.served_etag = (*now)->etag;
        d.state = ServeState::Refused;
        return d;
    }
    d.served_etag = body_hash;
    d.state = ServeState::Serve;
    d.first_time = *rec == ServedOutcome::Recorded;
    return d;
}

Result<std::vector<std::string>> ServedGate::credits(const std::string& layer, std::span<const TileKey> keys) {
    std::vector<std::uint64_t> raw;
    for (const auto& k : keys) raw.push_back(k.packed());
    return store_.served_sources(world_, layer, raw);
}

} // namespace g2m
