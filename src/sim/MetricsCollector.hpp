#pragma once

#include "core/Config.hpp"
#include "core/RoadNetwork.hpp"
#include "core/Types.hpp"
#include "sim/SimulationState.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace meso {

enum class VehicleEventType : std::uint8_t {
    Spawn = 0,
    Move,
    Arrival
};

struct VehicleEvent {
    VehicleEventType type = VehicleEventType::Spawn;
    double timestamp = 0.0;
    VehicleId vehicle_id = INVALID_VEHICLE_ID;
    NodeId source = INVALID_NODE_ID;
    NodeId target = INVALID_NODE_ID;
    EdgeId edge_id = INVALID_EDGE_ID;
    LaneIndex lane_idx = 0;
    std::string from_segment;
    std::string to_segment;
    double t_spawn = 0.0;
    double t_real = 0.0;
    double t_theoretical = 0.0;
};

struct EdgeBucketStats {
    std::uint64_t bucket_index = 0;
    double bucket_start_sec = 0.0;
    double bucket_end_sec = 0.0;
    EdgeId edge_id = INVALID_EDGE_ID;
    std::uint64_t exited_vehicles = 0;
    double flow_vph = 0.0;
    double mean_part_a_occupancy = 0.0;
    double mean_part_b_occupancy = 0.0;
    double mean_travel_time_sec = 0.0;
};

struct SimulationSummary {
    std::uint64_t total_spawned = 0;
    std::uint64_t total_arrived = 0;
    std::uint64_t total_unroutable = 0;
    std::uint64_t in_network = 0;
    std::uint64_t in_source_buffers = 0;

    std::uint64_t post_warmup_arrived = 0;
    double mean_t_real_sec = 0.0;
    double mean_t_theoretical_sec = 0.0;
    double mean_delay_sec = 0.0;
    double total_network_time_sec = 0.0;
};

class MetricsCollector {
public:
    void init(std::size_t num_edges, const ScenarioConfig& config);

    void record_spawn(double t_sec,
                      VehicleId vehicle_id,
                      NodeId source,
                      NodeId target,
                      double t_theoretical);

    void record_move(double t_sec,
                     VehicleId vehicle_id,
                     const char* from_segment,
                     const char* to_segment,
                     EdgeId edge_id,
                     LaneIndex lane_idx);

    void record_edge_exit(double t_sec, EdgeId edge_id, double edge_travel_time_sec);

    void record_arrival(double t_sec,
                        VehicleId vehicle_id,
                        NodeId source,
                        NodeId target,
                        double t_spawn,
                        double t_real,
                        double t_theoretical);

    /// Samples current queue occupancies at the end of step `t_sec` and flushes completed buckets.
    void sample_step(double t_sec, const SimulationState& state);

    /// Flushes any partial trailing aggregation bucket at end of simulation.
    void finalize(const SimulationState& state);

    SimulationSummary compute_summary(const SimulationState& state) const noexcept;

    const std::vector<EdgeBucketStats>& edge_buckets() const noexcept { return completed_buckets_; }
    const std::vector<VehicleEvent>& events() const noexcept { return events_; }

    void export_outputs(const RoadNetwork& network,
                        const ScenarioConfig& config,
                        const SimulationState& state,
                        double cpu_time_sec) const;

private:
    struct ActiveEdgeAccum {
        std::uint64_t exited_count = 0;
        double sum_part_a_occ = 0.0;
        double sum_part_b_occ = 0.0;
        double sum_travel_time = 0.0;
    };

    void flush_bucket(std::uint64_t bucket_idx);

    ScenarioConfig config_;
    std::size_t num_edges_ = 0;
    std::uint64_t current_bucket_idx_ = 0;
    std::uint64_t current_bucket_samples_ = 0;
    std::vector<ActiveEdgeAccum> current_edge_accums_;
    std::vector<EdgeBucketStats> completed_buckets_;
    std::vector<VehicleEvent> events_;

    std::uint64_t total_spawned_ = 0;
    std::uint64_t total_arrived_ = 0;
    std::uint64_t total_unroutable_ = 0;

    std::uint64_t post_warmup_arrived_ = 0;
    double sum_t_real_ = 0.0;
    double sum_t_theoretical_ = 0.0;
    double sum_delay_ = 0.0;
};

}  // namespace meso
