#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/Types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace meso {

struct SignalPhase {
    double green_start_sec = 0.0;
    double green_end_sec = 0.0;
    double priority_weight = 1.0;
    /// Pairs (in_edge, out_edge) allowed during this phase.
    std::vector<std::pair<EdgeId, EdgeId>> movements;
};

struct NodeSignalPlan {
    NodeId node_id = INVALID_NODE_ID;
    double cycle_sec = 90.0;
    bool cycle_extended = false;
    std::vector<SignalPhase> phases;

    /// Fast lookup: given (in_edge, out_edge), returns phase index or -1 if unmapped.
    std::vector<std::tuple<EdgeId, EdgeId, std::uint16_t>> movement_to_phase;

    /// Returns active phase index at `t_sec`, or -1 during all-red clearance.
    int active_phase_at(double t_sec) const noexcept;

    /// Returns true if movement (in_edge -> out_edge) has green at `t_sec`.
    bool is_green(EdgeId in_edge, EdgeId out_edge, double t_sec) const noexcept;
};

struct SignalPlanSet {
    /// Indexed by NodeId; -1 if node is not signalized.
    std::vector<std::int32_t> node_plan_index;
    std::vector<NodeSignalPlan> plans;
    std::vector<std::string> warnings;

    const NodeSignalPlan* get_plan(NodeId node_id) const noexcept {
        if (node_id >= node_plan_index.size()) return nullptr;
        const std::int32_t idx = node_plan_index[node_id];
        if (idx < 0) return nullptr;
        return &plans[static_cast<std::size_t>(idx)];
    }
};

class SignalPlanner {
public:
    /// Builds static conflict-free signal plans for all nodes with has_traffic_lights == true.
    static SignalPlanSet plan_all(const RoadNetwork& network, const SignalConfig& config);

    /// Builds a signal plan for a single junction node.
    static NodeSignalPlan plan_node(const RoadNetwork& network,
                                    NodeId node_id,
                                    const SignalConfig& config,
                                    std::vector<std::string>& warnings_out);

    /// Checks whether two legal movements at `node` conflict geometrically (right-hand traffic).
    static bool movements_conflict(const RoadNetwork& network,
                                   const Node& node,
                                   EdgeId in1,
                                   EdgeId out1,
                                   EdgeId in2,
                                   EdgeId out2) noexcept;
};

}  // namespace meso
