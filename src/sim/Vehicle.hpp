#pragma once

#include "core/Types.hpp"

#include <cstdint>
#include <vector>

namespace meso {

struct Vehicle {
    VehicleId id = INVALID_VEHICLE_ID;
    NodeId source = INVALID_NODE_ID;
    NodeId target = INVALID_NODE_ID;
    std::vector<EdgeId> path;
    std::uint32_t route_index = 0;
    double t_spawn = 0.0;
    double t_theoretical = 0.0;
    double t_enter_edge = 0.0;
    bool active = false;
};

}  // namespace meso
