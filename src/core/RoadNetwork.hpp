#pragma once

#include "core/Types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace meso {

struct Node {
    NodeId id = INVALID_NODE_ID;
    std::string ext_id;
    std::string map_id;
    NodeType type = NodeType::Unknown;
    bool has_traffic_lights = false;
    int layer = 0;
    double lon = 0.0;
    double lat = 0.0;

    std::vector<EdgeId> incoming_edges;
    std::vector<EdgeId> outgoing_edges;
    std::vector<EdgeId> topology_clockwise;
    std::vector<std::pair<EdgeId, double>> incident_bearings;

    std::optional<double> bearing(EdgeId edge) const noexcept {
        for (const auto& [eid, b] : incident_bearings) {
            if (eid == edge) return b;
        }
        return std::nullopt;
    }
};

struct PartASpec {
    double length_m = 0.0;
    std::uint32_t lanes_count = 1;
    std::uint32_t capacity_per_lane = 1;
    double sat_flow_per_lane_sps = 0.5;
    double free_travel_time_sec = 0.0;
};

struct PartBSpec {
    double length_m = 0.0;
    std::uint32_t lanes_count = 1;
    std::uint32_t capacity_per_lane = 1;
    double sat_flow_per_lane_sps = 0.5;
    double free_travel_time_sec = 0.0;
    /// Raw parsed turn tags per lane (left-to-right, size == lanes_count).
    std::vector<std::vector<TurnDirection>> lane_turns;
};

struct Edge {
    EdgeId id = INVALID_EDGE_ID;
    std::string ext_id;
    NodeId from_node = INVALID_NODE_ID;
    NodeId to_node = INVALID_NODE_ID;
    RoadClass highway = RoadClass::Other;
    double speed_limit_kmh = 50.0;
    double free_speed_mps = 50.0 / 3.6;
    double total_length_m = 0.0;

    PartASpec part_a;
    PartBSpec part_b;

    double free_travel_time_sec() const noexcept {
        return part_a.free_travel_time_sec + part_b.free_travel_time_sec;
    }
};

struct OutgoingMovement {
    EdgeId next_edge = INVALID_EDGE_ID;
    TurnDirection turn = TurnDirection::Through;
    std::vector<LaneIndex> allowed_part_b_lanes;
};

class RoadNetwork {
public:
    std::string network_name;
    std::vector<Node> nodes;
    std::vector<Edge> edges;

    /// Lookup tables for loading, demand mapping, and output serialization only.
    std::unordered_map<std::string, NodeId> node_id_by_ext;
    std::unordered_map<std::string, NodeId> node_id_by_map_id;
    std::unordered_map<std::string, EdgeId> edge_id_by_ext;

    /// Precomputed legal movements per EdgeId: (current_edge -> list of allowed next_edge + Part B lanes).
    std::vector<std::vector<OutgoingMovement>> movements;

    /// Number of movements repaired by fallback lane assignment during load.
    std::size_t repaired_lane_turn_count = 0;

    std::optional<NodeId> find_node(const std::string& id_or_map_id) const noexcept;
    std::optional<EdgeId> find_edge(const std::string& ext_id) const noexcept;

    const std::vector<OutgoingMovement>& outgoing_movements(EdgeId current) const noexcept;
    const OutgoingMovement* find_movement(EdgeId current, EdgeId next) const noexcept;
};

}  // namespace meso
