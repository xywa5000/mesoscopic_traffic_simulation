#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/DemandGenerator.hpp"
#include "sim/MetricsCollector.hpp"
#include "sim/Router.hpp"
#include "sim/SimulationState.hpp"

#include <memory>
#include <random>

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
};

}  // namespace meso
