#include "core/RoadNetwork.hpp"

namespace meso {

std::optional<NodeId> RoadNetwork::find_node(const std::string& id_or_map_id) const noexcept {
    if (auto it = node_id_by_ext.find(id_or_map_id); it != node_id_by_ext.end()) {
        return it->second;
    }
    if (auto it = node_id_by_map_id.find(id_or_map_id); it != node_id_by_map_id.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<EdgeId> RoadNetwork::find_edge(const std::string& ext_id) const noexcept {
    if (auto it = edge_id_by_ext.find(ext_id); it != edge_id_by_ext.end()) {
        return it->second;
    }
    return std::nullopt;
}

const std::vector<OutgoingMovement>& RoadNetwork::outgoing_movements(EdgeId current) const noexcept {
    static const std::vector<OutgoingMovement> empty;
    if (current >= movements.size()) {
        return empty;
    }
    return movements[current];
}

const OutgoingMovement* RoadNetwork::find_movement(EdgeId current, EdgeId next) const noexcept {
    if (current >= movements.size()) {
        return nullptr;
    }
    for (const auto& m : movements[current]) {
        if (m.next_edge == next) {
            return &m;
        }
    }
    return nullptr;
}

}  // namespace meso
