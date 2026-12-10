#include "sim/Router.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace meso {
namespace {

constexpr double EARTH_RADIUS_M = 6371000.0;
constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

struct QueueEntry {
    double f_score;
    double g_score;
    EdgeId edge;

    bool operator>(const QueueEntry& other) const noexcept {
        if (f_score != other.f_score) return f_score > other.f_score;
        return edge > other.edge;
    }
};

}  // namespace

double ShortestPathRouter::haversine_m(double lon1, double lat1, double lon2, double lat2) noexcept {
    const double phi1 = lat1 * DEG_TO_RAD;
    const double phi2 = lat2 * DEG_TO_RAD;
    const double dphi = (lat2 - lat1) * DEG_TO_RAD;
    const double dlambda = (lon2 - lon1) * DEG_TO_RAD;

    const double sin_dphi = std::sin(0.5 * dphi);
    const double sin_dl = std::sin(0.5 * dlambda);
    const double a = sin_dphi * sin_dphi + std::cos(phi1) * std::cos(phi2) * sin_dl * sin_dl;
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
    return EARTH_RADIUS_M * c;
}

ShortestPathRouter::ShortestPathRouter(const RoadNetwork& network, bool use_astar_heuristic)
    : network_(network),
      use_astar_(use_astar_heuristic),
      dist_(network.edges.size(), std::numeric_limits<double>::infinity()),
      parent_(network.edges.size(), INVALID_EDGE_ID),
      seen_stamp_(network.edges.size(), 0),
      closed_stamp_(network.edges.size(), 0) {
    double max_v = 0.0;
    for (const auto& e : network_.edges) {
        max_v = std::max(max_v, e.free_speed_mps);
    }
    max_free_speed_mps_ = (max_v > 0.0) ? max_v : 1.0;

    for (const auto& n : network_.nodes) {
        if (n.lon != 0.0 || n.lat != 0.0) {
            has_geo_coords_ = true;
            break;
        }
    }
}

RouteResult ShortestPathRouter::compute_route(NodeId source, NodeId target) const {
    RouteResult res;
    if (source >= network_.nodes.size() || target >= network_.nodes.size() || source == target) {
        return res;
    }

    ++current_stamp_;
    if (current_stamp_ == 0) {
        std::fill(seen_stamp_.begin(), seen_stamp_.end(), 0);
        std::fill(closed_stamp_.begin(), closed_stamp_.end(), 0);
        current_stamp_ = 1;
    }

    const Node& tgt_node = network_.nodes[target];
    auto heuristic = [&](NodeId node_id) noexcept -> double {
        if (!use_astar_ || !has_geo_coords_) {
            return 0.0;
        }
        const Node& n = network_.nodes[node_id];
        return haversine_m(n.lon, n.lat, tgt_node.lon, tgt_node.lat) / max_free_speed_mps_;
    };

    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> pq;

    for (EdgeId eid : network_.nodes[source].outgoing_edges) {
        if (eid >= network_.edges.size()) continue;
        const Edge& e = network_.edges[eid];
        const double g = e.free_travel_time_sec();
        const double f = g + heuristic(e.to_node);
        seen_stamp_[eid] = current_stamp_;
        dist_[eid] = g;
        parent_[eid] = INVALID_EDGE_ID;
        pq.push(QueueEntry{f, g, eid});
    }

    while (!pq.empty()) {
        const QueueEntry top = pq.top();
        pq.pop();

        const EdgeId eid = top.edge;
        if (closed_stamp_[eid] == current_stamp_) {
            continue;
        }
        closed_stamp_[eid] = current_stamp_;

        const Edge& e = network_.edges[eid];
        const NodeId v_id = e.to_node;

        if (v_id == target) {
            res.found = true;
            res.t_theoretical = top.g_score;
            EdgeId cur = eid;
            while (cur != INVALID_EDGE_ID) {
                res.path.push_back(cur);
                cur = parent_[cur];
            }
            std::reverse(res.path.begin(), res.path.end());
            return res;
        }

        const Node& v = network_.nodes[v_id];
        // Hard rule: Centroid nodes can only be source or target, never intermediate transit.
        if (v.type == NodeType::Centroid) {
            continue;
        }

        for (const auto& mov : network_.outgoing_movements(eid)) {
            if (mov.allowed_part_b_lanes.empty()) continue;
            const EdgeId next_eid = mov.next_edge;
            if (closed_stamp_[next_eid] == current_stamp_) continue;

            const Edge& next_e = network_.edges[next_eid];
            const double next_g = top.g_score + next_e.free_travel_time_sec();

            if (seen_stamp_[next_eid] != current_stamp_ || next_g < dist_[next_eid]) {
                seen_stamp_[next_eid] = current_stamp_;
                dist_[next_eid] = next_g;
                parent_[next_eid] = eid;
                const double next_f = next_g + heuristic(next_e.to_node);
                pq.push(QueueEntry{next_f, next_g, next_eid});
            }
        }
    }

    return res;
}

std::unique_ptr<IRouter> create_router(const RoadNetwork& network, RoutingAlgorithm algorithm) {
    return std::make_unique<ShortestPathRouter>(network, algorithm == RoutingAlgorithm::AStar);
}

}  // namespace meso
