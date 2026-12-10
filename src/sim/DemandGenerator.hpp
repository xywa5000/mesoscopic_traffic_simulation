#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/Types.hpp"

#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace meso {

struct DemandEndpointData {
    NodeId node_id = INVALID_NODE_ID;
    bool is_external = false;
    double input_vph = 0.0;
    double absorption_vph = 0.0;
    double target_weight = 1.0;
    double distance_from_center_km = 0.0;
};

struct ExplicitOdEntry {
    NodeId source = INVALID_NODE_ID;
    NodeId target = INVALID_NODE_ID;
    double vehicles_per_hour = 0.0;
};

struct DemandSourceState {
    NodeId source_node = INVALID_NODE_ID;
    bool is_external = false;
    double base_vph = 0.0;
    double deterministic_accumulator = 0.0;

    std::vector<NodeId> reachable_targets;
    std::vector<double> target_probabilities;
    std::discrete_distribution<std::size_t> target_dist;
};

struct SpawnRequest {
    NodeId source = INVALID_NODE_ID;
    NodeId target = INVALID_NODE_ID;
};

class DemandGenerator {
public:
    DemandGenerator(const RoadNetwork& network,
                    const ScenarioConfig& config,
                    std::vector<DemandEndpointData> endpoints,
                    std::vector<ExplicitOdEntry> explicit_od = {});

    /// Loads demand file (JSON or YAML) and initializes spatial distributions.
    static DemandGenerator from_file(const RoadNetwork& network, const ScenarioConfig& config);

    /// Evaluates the time-varying multiplier m(t) at `t_sec` for external or internal sources.
    double evaluate_multiplier(double t_sec, bool is_external) const noexcept;

    /// Generates new spawn requests for time step [t_sec, t_sec + delta_t_sec) using `rng`.
    std::vector<SpawnRequest> step_generate(double t_sec, double delta_t_sec, std::mt19937_64& rng);

    const std::vector<DemandSourceState>& sources() const noexcept { return sources_; }
    const std::vector<std::string>& warnings() const noexcept { return warnings_; }

private:
    const RoadNetwork& network_;
    ScenarioConfig config_;
    std::vector<DemandSourceState> sources_;
    std::vector<std::string> warnings_;
};

}  // namespace meso
