#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/Types.hpp"

#include <memory>
#include <vector>

namespace meso {

struct RouteResult {
    bool found = false;
    std::vector<EdgeId> path;
    double t_theoretical = 0.0;
};

class IRouter {
public:
    virtual ~IRouter() = default;
    virtual RouteResult compute_route(NodeId source, NodeId target) const = 0;
};

/// Edge-state shortest-path router (respects turn restrictions and forbids Centroid transit).
/// Uses reusable internal scratch buffers so repeated queries avoid per-query O(E) allocations.
class ShortestPathRouter final : public IRouter {
public:
    ShortestPathRouter(const RoadNetwork& network, bool use_astar_heuristic);

    RouteResult compute_route(NodeId source, NodeId target) const override;

    static double haversine_m(double lon1, double lat1, double lon2, double lat2) noexcept;

private:
    const RoadNetwork& network_;
    bool use_astar_ = false;
    double max_free_speed_mps_ = 1.0;
    bool has_geo_coords_ = false;

    mutable std::vector<double> dist_;
    mutable std::vector<EdgeId> parent_;
    mutable std::vector<std::uint32_t> seen_stamp_;
    mutable std::vector<std::uint32_t> closed_stamp_;
    mutable std::uint32_t current_stamp_ = 0;
};

std::unique_ptr<IRouter> create_router(const RoadNetwork& network, RoutingAlgorithm algorithm);

}  // namespace meso
