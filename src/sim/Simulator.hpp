#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/DemandGenerator.hpp"
#include "sim/MetricsCollector.hpp"
#include "sim/Router.hpp"
#include "sim/SimulationState.hpp"

#include <cstdint>
#include <memory>
#include <random>
#include <unordered_map>
#include <vector>

namespace meso {

class Simulator {
public:
    Simulator(const RoadNetwork& network,
              const SignalPlanSet& signal_plans,
              ScenarioConfig config,
              DemandGenerator demand_gen,
              std::unique_ptr<IRouter> router);

    /// Advances the simulation by one discrete time step `delta_t_sec`.
    void step(double delta_t_sec);

    /// Runs the full simulation up to `config_.simulation.duration_sec`.
    SimulationSummary run();

    /// Injects a single vehicle directly at `state_.t_current` (useful for unit tests).
    bool inject_vehicle(NodeId source, NodeId target);

    const SimulationState& state() const noexcept { return state_; }
    const MetricsCollector& metrics() const noexcept { return metrics_; }
    const ScenarioConfig& config() const noexcept { return config_; }
    double last_cpu_time_sec() const noexcept { return last_cpu_time_sec_; }

private:
    struct DynamicTargetTable {
        double computed_at_t = -1e18;
        std::vector<EdgeId> next_edge;
        std::vector<double> dist;
    };

    void init_dynamic_routing();
    void refresh_edge_costs(double t);
    const DynamicTargetTable& get_or_update_target_table(NodeId target, double t);
    bool build_dynamic_suffix(const DynamicTargetTable& table,
                              EdgeId start_next_edge,
                              NodeId target,
                              const std::vector<EdgeId>& visited_prefix,
                              std::size_t prefix_len,
                              std::vector<EdgeId>& out_suffix) const;
    void reroute_vehicle_at_part_a(Vehicle& veh, EdgeId current_eid, double t);

    void step_demand_and_buffers(double t, double delta_t);
    void step_update_accumulators(double t, double delta_t);
    void step_node_transitions(double t);
    void step_internal_transitions(double t);

    bool try_move_part_b_to_next(double t, EdgeId in_eid, LaneIndex b_lane_idx);
    void process_signalized_node(double t, NodeId nid, const NodeSignalPlan& plan);
    void process_uncontrolled_node(double t, NodeId nid);
    void process_priority_node(double t, NodeId nid);
    void process_endpoint_node(double t, NodeId nid);

    const RoadNetwork& network_;
    const SignalPlanSet& signal_plans_;
    ScenarioConfig config_;
    DemandGenerator demand_gen_;
    std::unique_ptr<IRouter> router_;

    SimulationState state_;
    MetricsCollector metrics_;
    std::mt19937_64 rng_;
    double last_cpu_time_sec_ = 0.0;

    // Dynamic routing state (reverse Dijkstra per target, cached by reroute_interval_sec)
    std::vector<std::vector<EdgeId>> rev_adj_;
    std::vector<double> current_edge_costs_;
    double last_costs_t_ = -1e18;
    std::unordered_map<NodeId, DynamicTargetTable> dynamic_tables_;
    std::vector<double> r_dist_;
    std::vector<std::uint32_t> r_seen_;
    std::vector<std::uint32_t> r_closed_;
    std::uint32_t r_stamp_ = 0;
};

}  // namespace meso
