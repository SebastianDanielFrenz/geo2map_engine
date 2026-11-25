#include "g2m/server/acquisition_queue.h"

#include <limits>

namespace g2m {

double AcquisitionQueue::distance_squared(const TileKey& key, std::span<const InterestPoint> interest) {
    const double half = static_cast<double>(key.size_m()) / 2.0;
    const double cx = static_cast<double>(key.min_easting()) + half, cy = static_cast<double>(key.min_northing()) + half;
    double best = std::numeric_limits<double>::max();
    for (const auto& p : interest) {
        double d2;
        if (p.zone == key.zone) {
            const double dx = p.easting - cx, dy = p.northing - cy;
            d2 = dx * dx + dy * dy;
        } else {
            d2 = 1e30;   // another zone: behind every same-zone key, still ordered by key
        }
        if (d2 < best) best = d2;
    }
    return interest.empty() ? 1e30 : best;
}

PushOutcome AcquisitionQueue::push(const std::string& source_id, const TileKey& key, std::span<const InterestPoint> interest) {
    std::lock_guard lock(mu_);
    const auto id = std::make_pair(source_id, key.packed());
    if (queued_.contains(id) || in_flight_.contains(id)) return PushOutcome::AlreadyQueued;
    if (queued_.size() + in_flight_.size() >= max_) return PushOutcome::Full;
    const double d2 = distance_squared(key, interest);
    queued_[id] = d2;
    queue_.insert(order_of({source_id, key}, d2));
    return PushOutcome::Queued;
}

std::optional<AcquireItem> AcquisitionQueue::pop() {
    std::lock_guard lock(mu_);
    if (queue_.empty()) return std::nullopt;
    const Order o = *queue_.begin();
    queue_.erase(queue_.begin());
    const auto key = TileKey::unpack(std::get<1>(o));
    const auto id = std::make_pair(std::get<2>(o), std::get<1>(o));
    queued_.erase(id);
    in_flight_.insert(id);
    return AcquireItem{std::get<2>(o), *key};
}

void AcquisitionQueue::done(const AcquireItem& item) {
    std::lock_guard lock(mu_);
    in_flight_.erase(std::make_pair(item.source_id, item.key.packed()));
}

void AcquisitionQueue::reprioritize(std::span<const InterestPoint> interest) {
    std::lock_guard lock(mu_);
    queue_.clear();
    for (auto& [id, d2] : queued_) {
        const auto key = TileKey::unpack(id.second);
        d2 = distance_squared(*key, interest);
        queue_.insert(Order{d2, id.second, id.first});
    }
}

std::size_t AcquisitionQueue::queued() const {
    std::lock_guard lock(mu_);
    return queued_.size();
}
std::size_t AcquisitionQueue::in_flight() const {
    std::lock_guard lock(mu_);
    return in_flight_.size();
}

} // namespace g2m
