// tools/ribbon_census/lane_steps.cpp - g2m_ribbon_census --lane-steps E0 N0 E1 N1 (lane-count taper work, vault G2M-037):
// at every node of degree two where the two ways' counted lane count differs (a lane-count change along a continuing road) the
// width of the driving lanes at the node on each side, read without the entry's section-9 lane record (how the ribbons drew a
// solved entry before the ribbon builder read the record: the join ramp is stripped from the base bands) and with it (as the
// ribbons draw it now). Prints
//
//   LS node E N way_a lanes_a way_b lanes_b wA_before wB_before step_before wA_after wB_after step_after
//
// one line per such node whose two ends are both entries of one served tile (a tile edge splits a pair: the node is skipped,
// before and after alike), and LSUM lines per (lanes_a,lanes_b) pair of counts (smaller count first): nodes, steps above
// 0.5 m before / after, the largest step before / after (metres).
#include "g2m/core/tile_key.h"
#include "g2m/layer/road_cross_section.h"
#include "g2m/layer/road_geom_tile.h"
#include "g2m/world/terrain_service.h"
#include "g2m/world/ticket.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <utility>
#include <vector>

using namespace g2m;
using namespace g2m::world;

namespace {
struct End { std::size_t entry; bool at_end; std::int64_t way_id; int lanes; double before, after; };
}

int run_lane_steps(TerrainService& svc, const geo::UtmZone& zone, const double box[4]) {
    const auto k0 = tile_key_at(zone, 2, box[0], box[1]), k1 = tile_key_at(zone, 2, box[2], box[3]);
    if (!k0 || !k1) return 1;
    struct Sum { std::size_t n = 0, over_b = 0, over_a = 0; double max_b = 0, max_a = 0; };
    std::map<std::pair<int, int>, Sum> sums;
    for (std::int32_t ty = k0->y; ty <= k1->y; ++ty)
        for (std::int32_t tx = k0->x; tx <= k1->x; ++tx) {
            TileKey key = *k0; key.x = tx; key.y = ty;
            auto ticket = svc.road_geom(key, Priority::Render);
            ticket.wait_for(std::chrono::minutes(30));
            const auto geometry = ticket.value();
            if (!geometry) {
                if (ticket.state() == TileState::Failed) std::cerr << "tile " << tx << ' ' << ty << " failed: " << ticket.message() << '\n';
                continue;
            }
            const RoadGraph& G = geometry->source.graph;
            std::map<std::int64_t, int> degree;
            for (const auto& e : G.edges) { ++degree[e.from_node]; ++degree[e.to_node]; }
            std::map<std::int64_t, std::vector<End>> at_node;
            for (std::size_t i = 0; i < geometry->entries.size(); ++i) {
                const auto& en = geometry->entries[i];
                if (!en.profile || !en.cross_section) continue;
                const RoadGraphWay* w = nullptr;
                for (const auto& cand : G.ways) if (cand.osm_id == en.way_id) { w = &cand; break; }
                if (!w) continue;
                const auto& xs = *en.cross_section;
                int lanes = 0;
                for (const auto& b : xs.bands) lanes += b.counted ? 1 : 0;
                const LaneSurfaceRecord* lane = lane_record_of(*geometry, i);
                const double length = en.profile->reference.length_m;
                for (const bool at_end : {false, true}) {
                    const std::uint32_t ref = at_end ? en.stretch.end_ref : en.stretch.start_ref;
                    if (ref >= w->node_ids.size()) continue;
                    const double s = at_end ? length : 0.0;
                    const auto eb = driving_lane_edges(xs, s, nullptr), ea = driving_lane_edges(xs, s, lane);
                    at_node[w->node_ids[ref]].push_back({i, at_end, en.way_id, lanes, eb.left - eb.right, ea.left - ea.right});
                }
            }
            for (const auto& [node, ends] : at_node) {
                if (ends.size() != 2 || degree[node] != 2 || ends[0].way_id == ends[1].way_id || ends[0].lanes == ends[1].lanes) continue;
                const auto nit = std::lower_bound(G.nodes.begin(), G.nodes.end(), node, [](const RoadGraphNode& n, std::int64_t id) { return n.osm_id < id; });
                const RoadGraphNode* nd = nit != G.nodes.end() && nit->osm_id == node ? &*nit : nullptr;
                const End a = ends[0].lanes < ends[1].lanes ? ends[0] : ends[1], b = ends[0].lanes < ends[1].lanes ? ends[1] : ends[0];
                const double sb = std::abs(a.before - b.before), sa = std::abs(a.after - b.after);
                std::printf("LS %lld %.1f %.1f %lld %d %lld %d %.3f %.3f %.3f %.3f %.3f %.3f\n", static_cast<long long>(node), nd ? nd->position.x / 1000.0 : 0.0,
                            nd ? nd->position.y / 1000.0 : 0.0, static_cast<long long>(a.way_id), a.lanes, static_cast<long long>(b.way_id), b.lanes,
                            a.before, b.before, sb, a.after, b.after, sa);
                auto& s = sums[{a.lanes, b.lanes}];
                ++s.n; s.over_b += sb > 0.5; s.over_a += sa > 0.5; s.max_b = std::max(s.max_b, sb); s.max_a = std::max(s.max_a, sa);
            }
        }
    for (const auto& [k, s] : sums)
        std::printf("LSUM %d->%d nodes %zu step_over_0.5m_before %zu after %zu max_before %.3f max_after %.3f\n", k.first, k.second, s.n, s.over_b, s.over_a, s.max_b, s.max_a);
    return 0;
}
