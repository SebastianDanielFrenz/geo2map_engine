// src/phys/physics_streamer.cpp - see g2m/phys/physics_streamer.h.
#include "g2m/phys/physics_streamer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace g2m::phys {

namespace {
bool packed_less(const TileKey& a, const TileKey& b) { return a.packed() < b.packed(); }

bool sorted_contains(const std::vector<TileKey>& sorted, const TileKey& key) {
    return std::binary_search(sorted.begin(), sorted.end(), key, packed_less);
}

// TileManager's own square radius, in physics tiles. MUST stay the same
// expression as physics_sim's TileManager::update() (core/src/terrain/
// tile_manager.cpp, step 1, line 217 at physics_sim 5c648a5):
//     const auto radius_tiles = static_cast<std::int32_t>(std::ceil(ip.radius_m / ts));
// with ts = ITerrainSource::tile_size_m() (= PhysicsTileGrid::tile_size_m()
// in the bridge) around key_for_world_xy (= index_for_local), dx/dy in
// [-radius_tiles, radius_tiles].
std::int32_t tile_manager_radius_tiles(double radius_m, double ts) {
    return static_cast<std::int32_t>(std::ceil(radius_m / ts));
}

// v * seconds, capped at cap_m in length.
void capped_displacement(const InterestPoint& p, double seconds, double cap_m, double& dx, double& dy) {
    dx = p.vx * seconds;
    dy = p.vy * seconds;
    const double len = std::sqrt(dx * dx + dy * dy);
    if (len > cap_m) {
        const double s = cap_m / len;
        dx *= s;
        dy *= s;
    }
}

// Estimated seconds until point p needs the tile centred (ex, ey) away from it (rank_by_time_to_reach). A point
// at or below the speed floor: distance / floor - a strictly increasing function of the distance, so with every
// point slow the order is the distance order. A faster point moving straight on reaches the tile once it lies
// within its gate square (half-width half_m): the along-track gap ahead is travelled at speed; the gap beside or
// behind the square is charged at the lateral/behind weight per metre.
double time_to_reach_s(const InterestPoint& p, double ex, double ey, double half_m, const StreamerConfig& c) {
    const double speed = std::sqrt(p.vx * p.vx + p.vy * p.vy);
    if (!(speed > c.ttr_speed_floor_mps)) return std::sqrt(ex * ex + ey * ey) / c.ttr_speed_floor_mps;
    const double ux = p.vx / speed, uy = p.vy / speed;
    const double along = ex * ux + ey * uy;
    const double lateral = std::abs(ex * uy - ey * ux);
    const double travel = std::max(0.0, along - half_m) + c.ttr_lateral_weight * std::max(0.0, lateral - half_m) +
                          c.ttr_behind_weight * std::max(0.0, -along - half_m);
    return travel / speed;
}
} // namespace

PhysicsTerrainStreamer::PhysicsTerrainStreamer(const PhysicsTileGrid& grid, ResidentHeightSet& set,
                                               HeightTileLoader& loader, StreamerConfig config)
    : grid_(grid), set_(set), loader_(loader), config_(config) {
    if (config_.gate_margin_tiles < 0 || config_.prefetch_margin_tiles < 0) {
        throw std::invalid_argument("PhysicsTerrainStreamer: margins must be >= 0");
    }
    if (!(config_.lookahead_s >= 0.0) || !(config_.lookahead_cap_m >= 0.0)) {
        throw std::invalid_argument("PhysicsTerrainStreamer: look-ahead time and cap must be >= 0");
    }
    if (!(config_.gate_ahead_cap_m >= 0.0)) {
        throw std::invalid_argument("PhysicsTerrainStreamer: gate_ahead_cap_m must be >= 0");
    }
    if (!(config_.ttr_speed_floor_mps > 0.0) || !(config_.ttr_lateral_weight >= 0.0) ||
        !(config_.ttr_behind_weight >= 0.0) || !std::isfinite(config_.ttr_speed_floor_mps) ||
        !std::isfinite(config_.ttr_lateral_weight) || !std::isfinite(config_.ttr_behind_weight)) {
        throw std::invalid_argument(
            "PhysicsTerrainStreamer: ttr_speed_floor_mps must be > 0, the time-to-reach weights >= 0, all finite");
    }
}

void PhysicsTerrainStreamer::sort_unique(std::vector<TileKey>& keys) {
    std::sort(keys.begin(), keys.end(), packed_less);
    keys.erase(std::unique(keys.begin(), keys.end(),
                           [](const TileKey& a, const TileKey& b) { return a.packed() == b.packed(); }),
               keys.end());
}

void PhysicsTerrainStreamer::add_square(PhysTileIndex centre, int r, std::vector<TileKey>& into) {
    grid_.l0_keys_for_square(centre, r, square_);
    into.insert(into.end(), square_.begin(), square_.end());
}

void PhysicsTerrainStreamer::retry_failed() { failed_.clear(); }

GateStatus PhysicsTerrainStreamer::update(std::span<const InterestPoint> points) {
    // 1. Completions, in key order.
    completions_.clear();
    loader_.poll(completions_);
    for (LoadedHeightTile& done : completions_) {
        switch (done.outcome) {
        case LoadOutcome::Ready: set_.install(done.key, std::move(done.tile), std::move(done.roads), std::move(done.classes)); break;
        case LoadOutcome::Absent: set_.install(done.key, nullptr, std::move(done.roads)); break;
        case LoadOutcome::Failed:
            if (!sorted_contains(failed_, done.key)) {
                failed_.insert(std::upper_bound(failed_.begin(), failed_.end(), done.key, packed_less), done.key);
            }
            break;
        }
    }
    completions_.clear();

    // 2./3. Gate and keep sets.
    const double ts = grid_.tile_size_m();
    gate_.clear();
    keep_.clear();
    for (const InterestPoint& p : points) {
        const PhysTileIndex centre = grid_.index_for_local(p.x, p.y);
        const std::int32_t r_tm = tile_manager_radius_tiles(p.radius_m, ts);
        const int r_gate = r_tm + config_.gate_margin_tiles;
        add_square(centre, r_gate, gate_);
        add_square(centre, r_tm + config_.prefetch_margin_tiles, keep_);

        if (p.gate_ahead_s > 0.0) {
            // Swept gate: gate squares along p -> p + d, one physics tile apart (consecutive squares overlap).
            double gx = 0.0, gy = 0.0;
            capped_displacement(p, p.gate_ahead_s, config_.gate_ahead_cap_m, gx, gy);
            const double glen = std::sqrt(gx * gx + gy * gy);
            const int n = static_cast<int>(std::ceil(glen / ts));
            PhysTileIndex last = centre;
            for (int i = 1; i <= n; ++i) {
                const double f = static_cast<double>(i) / static_cast<double>(n);
                const PhysTileIndex c = grid_.index_for_local(p.x + gx * f, p.y + gy * f);
                if (c == last) continue;
                add_square(c, r_gate, gate_);
                last = c;
            }
        }

        double dx = 0.0, dy = 0.0;
        capped_displacement(p, config_.lookahead_s, config_.lookahead_cap_m, dx, dy);
        const PhysTileIndex ahead = grid_.index_for_local(p.x + dx, p.y + dy);
        if (!(ahead == centre)) add_square(ahead, r_gate, keep_);
    }
    sort_unique(gate_);
    keep_.insert(keep_.end(), gate_.begin(), gate_.end());
    sort_unique(keep_);

    // 4. Evict (never a gate key: keep_ is a superset of gate_).
    if (set_.size() > config_.max_resident_l0) set_.retain_only(keep_);
    failed_.erase(std::remove_if(failed_.begin(), failed_.end(),
                                 [this](const TileKey& k) { return !sorted_contains(keep_, k); }),
                  failed_.end());

    // 5. Request what is missing: gate first, then the rest, each by
    // distance to the nearest interest point, ties by key.
    ranked_gate_.clear();
    ranked_rest_.clear();
    const auto e0 = static_cast<double>(grid_.frame().e0_m());
    const auto n0 = static_cast<double>(grid_.frame().n0_m());
    const double half = static_cast<double>(TileKey::kLevel0SizeM) / 2.0;
    for (const TileKey& key : keep_) {
        if (set_.contains(key) || sorted_contains(failed_, key)) continue;
        // L0 tile centre in the session frame (integers: exact in double).
        const double cx = static_cast<double>(key.min_easting()) + half - e0;
        const double cy = static_cast<double>(key.min_northing()) + half - n0;
        double d2 = std::numeric_limits<double>::infinity();
        double t = config_.rank_by_time_to_reach ? std::numeric_limits<double>::infinity() : 0.0;
        for (const InterestPoint& p : points) {
            const double ex = cx - p.x;
            const double ey = cy - p.y;
            d2 = std::min(d2, ex * ex + ey * ey);
            if (config_.rank_by_time_to_reach) {
                // Half-width of the point's gate square (its centre tile plus r_gate tiles each side).
                const int r_gate = tile_manager_radius_tiles(p.radius_m, ts) + config_.gate_margin_tiles;
                const double half_m = (static_cast<double>(r_gate) + 0.5) * ts;
                t = std::min(t, time_to_reach_s(p, ex, ey, half_m, config_));
            }
        }
        const Ranked r{t, d2, key.packed(), key};
        (sorted_contains(gate_, key) ? ranked_gate_ : ranked_rest_).push_back(r);
    }
    const auto by_rank = [](const Ranked& a, const Ranked& b) {
        if (a.t != b.t) return a.t < b.t;
        if (a.d2 != b.d2) return a.d2 < b.d2;
        return a.packed < b.packed;
    };
    std::sort(ranked_gate_.begin(), ranked_gate_.end(), by_rank);
    std::sort(ranked_rest_.begin(), ranked_rest_.end(), by_rank);
    request_.clear();
    for (const Ranked& r : ranked_gate_) request_.push_back(r.key);
    for (const Ranked& r : ranked_rest_) request_.push_back(r.key);
    loader_.request(request_);

    // 6. Gate status.
    GateStatus status;
    for (const TileKey& key : gate_) {
        if (!set_.contains(key)) ++status.missing_required;
    }
    status.ready = status.missing_required == 0;
    const LoaderStats ls = loader_.stats();
    status.inflight = ls.queued + ls.inflight;
    status.resident = static_cast<std::uint32_t>(set_.size());
    status.failed = static_cast<std::uint32_t>(failed_.size());
    // All allocations/reclamation occur on the owner side, outside World::step.
    set_.publish_snapshot();
    set_.purge_retired_snapshots();
    return status;
}

} // namespace g2m::phys
