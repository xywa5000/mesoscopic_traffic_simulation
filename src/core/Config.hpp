#pragma once

#include "core/Types.hpp"

#include <cstdint>
#include <ctime>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace meso {

enum class DemandDistributionMode : std::uint8_t {
    Gravity = 0,
    Weighted,
    UniformReachable,
    ExplicitMatrix
};

enum class GenerationMode : std::uint8_t {
    Poisson = 0,
    Deterministic
};

enum class RoutingAlgorithm : std::uint8_t {
    Dijkstra = 0,
    AStar
};

enum class SegmentProfileType : std::uint8_t {
    Constant = 0,
    Linear,
    Sinusoidal,
    GaussianPeak,
    Points
};

struct DemandSegment {
    double t_start_sec = 0.0;
    double t_end_sec = 0.0;
    SegmentProfileType type = SegmentProfileType::Constant;

    // Constant
    double value = 1.0;

    // Linear
    double from = 1.0;
    double to = 1.0;

    // Sinusoidal
    double baseline = 1.0;
    double amplitude = 0.0;
    double period_sec = 600.0;
    double phase_rad = 0.0;

    // Gaussian peak
    double peak_boost = 0.0;
    double peak_time_sec = 0.0;
    double sigma_sec = 300.0;

    // Points: (t_sec, multiplier)
    std::vector<std::pair<double, double>> points;
};

struct OdOverride {
    std::string from;
    std::string to;
    double share = 0.0;
};

struct CategoryMultipliers {
    double external_to_internal = 1.0;
    double external_to_external = 0.25;
    double internal_to_external = 0.35;
    double internal_to_internal = 1.0;
};

struct InputsConfig {
    std::string network_path;
    std::string demand_path;
};

struct SimulationParams {
    double delta_t_sec = 1.0;
    double duration_sec = 3600.0;
    double warmup_sec = 0.0;
    std::uint64_t seed = 42;
};

struct PhysicsConfig {
    double effective_vehicle_length_m = 7.0;
    int min_lane_capacity = 1;
    double default_saturation_flow_vph = 1800.0;
    std::unordered_map<RoadClass, double> saturation_flow_by_highway;
    double accumulator_max_cap = 1.0;

    double saturation_flow_vph(RoadClass rc) const noexcept {
        auto it = saturation_flow_by_highway.find(rc);
        if (it != saturation_flow_by_highway.end()) {
            return it->second;
        }
        return default_saturation_flow_vph;
    }
};

struct DemandDistributionConfig {
    DemandDistributionMode mode = DemandDistributionMode::Gravity;
    double alpha = 1.0;
    double beta = 1.2;
    double min_distance_km = 1.5;
    CategoryMultipliers category_multipliers;
    double center_attraction_bias = 1.0;
    std::vector<OdOverride> od_overrides;
};

struct DemandProfileConfig {
    GenerationMode generation_mode = GenerationMode::Poisson;
    std::vector<DemandSegment> default_segments;
    std::optional<std::vector<DemandSegment>> external_segments;
    std::optional<std::vector<DemandSegment>> internal_segments;
};

struct RoutingConfig {
    RoutingAlgorithm algorithm = RoutingAlgorithm::Dijkstra;
    bool allow_centroid_transit = false;
    bool dynamic_rerouting = true;
    double reroute_interval_sec = 30.0;
};

struct SignalConfig {
    double cycle_sec = 90.0;
    double all_red_sec = 3.0;
    double min_green_sec = 10.0;
};

struct IntersectionsConfig {
    double priority_major_ratio = 0.75;
    int priority_history_window_n = 20;
    SignalConfig signals;
};

struct OutputConfig {
    std::string dir = "data/outputs";
    bool timestamp_dir = true;
    double aggregation_interval_sec = 60.0;
    double edge_snapshot_interval_sec = 0.0;
    bool export_summary = true;
    bool export_edge_metrics = true;
    bool export_vehicle_events = true;
    bool include_move_events = false;
};

struct ScenarioConfig {
    InputsConfig inputs;
    SimulationParams simulation;
    PhysicsConfig physics;
    DemandDistributionConfig demand_distribution;
    DemandProfileConfig demand_profile;
    RoutingConfig routing;
    IntersectionsConfig intersections;
    OutputConfig output;
};

/// Loads and validates a scenario configuration from YAML (.yaml/.yml) or JSON (.json).
/// Throws std::runtime_error on parse or validation failure.
ScenarioConfig load_scenario_config(const std::string& path);

/// Validates an already-populated ScenarioConfig (e.g., constructed in tests).
/// Throws std::runtime_error on validation failure.
void validate_scenario_config(const ScenarioConfig& cfg, bool check_input_files = true);

/// Prepends a local `YYYY-MM-DD_HH-MM-SS_` timestamp to the final directory component
/// of `base_dir` (e.g. `data/outputs/run` -> `data/outputs/2026-12-14_22-58-59_run`).
/// Uses the current local time when `timestamp` is not provided.
std::string make_timestamped_output_dir(const std::string& base_dir,
                                        std::optional<std::time_t> timestamp = std::nullopt);

}  // namespace meso
