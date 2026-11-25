// g2m/server/acquisition_queue.h - the pending raw keys of on-demand acquisition (plan 5.8): a priority queue ordered by
// the squared distance from the key's centre to the nearest interest point, ties broken by (packed key, source id), so the
// order never depends on insertion order, thread timing or worker count. Single flight per (source, key): a key that is
// queued or being worked on is not queued twice. `max_items` is limits.json acquisition_queue_max; a push beyond it is
// refused (the request answers Unavailable and the client asks again).
//
// Thread safety: every call is safe from any thread.
#pragma once

#include "g2m/core/geo/utm.h"
#include "g2m/core/tile_key.h"

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <tuple>

namespace g2m {

struct InterestPoint {
    geo::UtmZone zone;
    double easting = 0, northing = 0;   // metres, UTM with false offsets
};

struct AcquireItem {
    std::string source_id;
    TileKey key;
    friend bool operator==(const AcquireItem&, const AcquireItem&) = default;
};

enum class PushOutcome : std::uint8_t { Queued = 0, AlreadyQueued = 1, Full = 2 };

class AcquisitionQueue {
public:
    explicit AcquisitionQueue(std::size_t max_items) : max_(max_items) {}

    PushOutcome push(const std::string& source_id, const TileKey& key, std::span<const InterestPoint> interest);
    // The next item (smallest distance first); it counts as in flight until done().
    std::optional<AcquireItem> pop();
    void done(const AcquireItem& item);
    // Recomputes every queued item's distance for a new set of interest points.
    void reprioritize(std::span<const InterestPoint> interest);

    std::size_t queued() const;
    std::size_t in_flight() const;

    // Squared distance (m^2) from the key's centre to the nearest interest point; a different UTM zone is "far".
    static double distance_squared(const TileKey& key, std::span<const InterestPoint> interest);

private:
    using Order = std::tuple<double, std::uint64_t, std::string>;   // distance^2, packed key, source id
    static Order order_of(const AcquireItem& item, double d2) { return {d2, item.key.packed(), item.source_id}; }

    mutable std::mutex mu_;
    std::size_t max_;
    std::set<Order> queue_;
    std::map<std::pair<std::string, std::uint64_t>, double> queued_;   // (source, packed) -> distance^2 it is queued with
    std::set<std::pair<std::string, std::uint64_t>> in_flight_;
};

} // namespace g2m
