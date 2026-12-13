#include "sim/MetricsCollector.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace meso {

void MetricsCollector::init(const RoadNetwork& network, const ScenarioConfig& config) {
    network_ = &network;
    config_ = config;
    num_edges_ = network.edges.size();
    current_bucket_idx_ = 0;
    current_bucket_samples_ = 0;
    current_edge_accums_.assign(num_edges_, ActiveEdgeAccum{});
    completed_buckets_.clear();
    snapshot_buffer_.clear();
    snapshot_file_initialized_ = false;
    next_snapshot_sec_ = config_.simulation.warmup_sec;
    events_.clear();

    total_spawned_ = 0;
    total_arrived_ = 0;
    total_unroutable_ = 0;
    post_warmup_arrived_ = 0;
    sum_t_real_ = 0.0;
    sum_t_theoretical_ = 0.0;
    sum_delay_ = 0.0;
}

void MetricsCollector::record_spawn(double t_sec,
                                    VehicleId vehicle_id,
                                    NodeId source,
                                    NodeId target,
                                    double t_theoretical) {
    ++total_spawned_;
    if (config_.output.export_vehicle_events) {
        VehicleEvent ev;
        ev.type = VehicleEventType::Spawn;
        ev.timestamp = t_sec;
        ev.vehicle_id = vehicle_id;
        ev.source = source;
        ev.target = target;
        ev.t_spawn = t_sec;
        ev.t_theoretical = t_theoretical;
        events_.push_back(std::move(ev));
    }
}

void MetricsCollector::record_move(double t_sec,
                                   VehicleId vehicle_id,
                                   const char* from_segment,
                                   const char* to_segment,
                                   EdgeId edge_id,
                                   LaneIndex lane_idx) {
    if (config_.output.export_vehicle_events && config_.output.include_move_events) {
        VehicleEvent ev;
        ev.type = VehicleEventType::Move;
        ev.timestamp = t_sec;
        ev.vehicle_id = vehicle_id;
        ev.edge_id = edge_id;
        ev.lane_idx = lane_idx;
        ev.from_segment = from_segment;
        ev.to_segment = to_segment;
        events_.push_back(std::move(ev));
    }
}

void MetricsCollector::record_edge_exit(double t_sec, EdgeId edge_id, double edge_travel_time_sec) {
    if (!config_.output.export_edge_metrics || edge_id >= num_edges_) {
        return;
    }
    const double interval = config_.output.aggregation_interval_sec;
    const auto target_bucket = static_cast<std::uint64_t>(std::floor(t_sec / interval + 1e-9));
    while (current_bucket_idx_ < target_bucket) {
        flush_bucket(current_bucket_idx_);
        ++current_bucket_idx_;
    }
    auto& acc = current_edge_accums_[edge_id];
    ++acc.exited_count;
    acc.sum_travel_time += edge_travel_time_sec;
}

void MetricsCollector::record_arrival(double t_sec,
                                      VehicleId vehicle_id,
                                      NodeId source,
                                      NodeId target,
                                      double t_spawn,
                                      double t_real,
                                      double t_theoretical) {
    ++total_arrived_;
    if (t_sec >= config_.simulation.warmup_sec - 1e-9) {
        ++post_warmup_arrived_;
        sum_t_real_ += t_real;
        sum_t_theoretical_ += t_theoretical;
        sum_delay_ += (t_real - t_theoretical);
    }

    if (config_.output.export_vehicle_events) {
        VehicleEvent ev;
        ev.type = VehicleEventType::Arrival;
        ev.timestamp = t_sec;
        ev.vehicle_id = vehicle_id;
        ev.source = source;
        ev.target = target;
        ev.t_spawn = t_spawn;
        ev.t_real = t_real;
        ev.t_theoretical = t_theoretical;
        events_.push_back(std::move(ev));
    }
}

void MetricsCollector::flush_bucket(std::uint64_t bucket_idx) {
    if (!config_.output.export_edge_metrics || current_bucket_samples_ == 0) {
        std::fill(current_edge_accums_.begin(), current_edge_accums_.end(), ActiveEdgeAccum{});
        current_bucket_samples_ = 0;
        return;
    }

    const double interval = config_.output.aggregation_interval_sec;
    const double start_sec = static_cast<double>(bucket_idx) * interval;
    const double end_sec = start_sec + interval;
    const double samples = static_cast<double>(current_bucket_samples_);

    completed_buckets_.reserve(completed_buckets_.size() + num_edges_);
    for (EdgeId eid = 0; eid < num_edges_; ++eid) {
        const auto& acc = current_edge_accums_[eid];
        EdgeBucketStats st;
        st.bucket_index = bucket_idx;
        st.bucket_start_sec = start_sec;
        st.bucket_end_sec = end_sec;
        st.edge_id = eid;
        st.exited_vehicles = acc.exited_count;
        st.flow_vph = static_cast<double>(acc.exited_count) * (3600.0 / interval);
        st.mean_part_a_occupancy = acc.sum_part_a_occ / samples;
        st.mean_part_b_occupancy = acc.sum_part_b_occ / samples;
        st.mean_travel_time_sec = (acc.exited_count > 0)
            ? (acc.sum_travel_time / static_cast<double>(acc.exited_count))
            : 0.0;
        completed_buckets_.push_back(st);
    }

    std::fill(current_edge_accums_.begin(), current_edge_accums_.end(), ActiveEdgeAccum{});
    current_bucket_samples_ = 0;
}

void MetricsCollector::record_edge_snapshots(double t_sec, const SimulationState& state) {
    if (network_ == nullptr) {
        return;
    }

    snapshot_buffer_.reserve(
        std::min(snapshot_buffer_.size() + num_edges_,
                 kEdgeSnapshotFlushThreshold + num_edges_));

    for (EdgeId eid = 0; eid < num_edges_; ++eid) {
        const Edge& edge = network_->edges[eid];
        const EdgeQueues& eq = state.edge_queues[eid];

        std::uint32_t occ_a = 0;
        std::uint32_t occ_b = 0;
        double max_dwell = 0.0;

        auto inspect_lanes = [&](const std::vector<LaneQueue>& lanes, std::uint32_t& occ_out) {
            for (const LaneQueue& lq : lanes) {
                occ_out += lq.size();
                lq.for_each([&](const QueueEntry& entry) {
                    const double dwell = t_sec - state.vehicles[entry.vehicle_slot].t_enter_edge;
                    if (dwell > max_dwell) {
                        max_dwell = dwell;
                    }
                });
            }
        };

        inspect_lanes(eq.part_a, occ_a);
        inspect_lanes(eq.part_b, occ_b);

        const double t_free = edge.free_travel_time_sec();
        const double travel_time = std::max(t_free, max_dwell);
        const double length_m = (edge.total_length_m > 0.0)
            ? edge.total_length_m
            : (edge.part_a.length_m + edge.part_b.length_m);

        double mean_speed_kmh = edge.speed_limit_kmh;
        if (travel_time > t_free + 1e-12) {
            mean_speed_kmh = (length_m > 0.0) ? ((length_m / travel_time) * 3.6) : 0.0;
        }

        EdgeSnapshot snap;
        snap.timestamp_sec = t_sec;
        snap.edge_id = eid;
        snap.travel_time_sec = travel_time;
        snap.free_travel_time_sec = t_free;
        snap.mean_speed_kmh = mean_speed_kmh;
        snap.free_speed_kmh = edge.speed_limit_kmh;
        snap.part_a_occupancy = occ_a;
        snap.part_b_occupancy = occ_b;
        snapshot_buffer_.push_back(snap);
    }

    if (snapshot_buffer_.size() >= kEdgeSnapshotFlushThreshold) {
        flush_snapshot_buffer_to_dir(*network_, config_.output.dir, true);
    }
}

void MetricsCollector::flush_snapshot_buffer_to_dir(const RoadNetwork& network,
                                                     const std::string& dir,
                                                     bool clear_buffer) const {
    const std::filesystem::path out_dir(dir);
    std::filesystem::create_directories(out_dir);

    const std::ios::openmode mode =
        snapshot_file_initialized_ ? (std::ios::out | std::ios::app) : (std::ios::out | std::ios::trunc);
    std::ofstream ofs(out_dir / "edge_snapshots.csv", mode);
    if (!ofs) {
        throw std::runtime_error("Cannot write edge_snapshots.csv to " + out_dir.string());
    }

    if (!snapshot_file_initialized_) {
        ofs << "timestamp_sec,edge_id,part_a_occupancy,part_b_occupancy,"
               "travel_time_sec,free_travel_time_sec,delay_sec,travel_time_ratio,"
               "mean_speed_kmh,free_speed_kmh,speed_ratio\n";
        if (clear_buffer) {
            snapshot_file_initialized_ = true;
        }
    }

    ofs << std::fixed << std::setprecision(4);
    for (const auto& s : snapshot_buffer_) {
        const double delay_sec = s.travel_time_sec - s.free_travel_time_sec;
        const double tt_ratio = (s.free_travel_time_sec > 0.0)
            ? (s.travel_time_sec / s.free_travel_time_sec)
            : 1.0;
        const double speed_ratio = (s.free_speed_kmh > 0.0)
            ? (s.mean_speed_kmh / s.free_speed_kmh)
            : 1.0;

        ofs << s.timestamp_sec << ','
            << network.edges[s.edge_id].ext_id << ','
            << s.part_a_occupancy << ','
            << s.part_b_occupancy << ','
            << s.travel_time_sec << ','
            << s.free_travel_time_sec << ','
            << delay_sec << ','
            << tt_ratio << ','
            << s.mean_speed_kmh << ','
            << s.free_speed_kmh << ','
            << speed_ratio << '\n';
    }

    if (clear_buffer) {
        snapshot_buffer_.clear();
    }
}

void MetricsCollector::sample_step(double t_sec, const SimulationState& state) {
    if (config_.output.export_edge_metrics) {
        const double interval = config_.output.aggregation_interval_sec;
        const auto bucket_idx = static_cast<std::uint64_t>(std::floor(t_sec / interval + 1e-9));
        while (current_bucket_idx_ < bucket_idx) {
            flush_bucket(current_bucket_idx_);
            ++current_bucket_idx_;
        }

        for (EdgeId eid = 0; eid < num_edges_; ++eid) {
            current_edge_accums_[eid].sum_part_a_occ += state.edge_queues[eid].part_a_occupancy();
            current_edge_accums_[eid].sum_part_b_occ += state.edge_queues[eid].part_b_occupancy();
        }
        ++current_bucket_samples_;
    }

    const double snap_interval = config_.output.edge_snapshot_interval_sec;
    if (snap_interval > 0.0 && t_sec + 1e-9 >= next_snapshot_sec_) {
        record_edge_snapshots(t_sec, state);
        while (next_snapshot_sec_ <= t_sec + 1e-9) {
            next_snapshot_sec_ += snap_interval;
        }
    }
}

void MetricsCollector::finalize(const SimulationState& state) {
    if (config_.output.export_edge_metrics && current_bucket_samples_ > 0) {
        flush_bucket(current_bucket_idx_);
    }

    const double snap_interval = config_.output.edge_snapshot_interval_sec;
    if (snap_interval > 0.0 &&
        state.t_current + 1e-9 >= next_snapshot_sec_ &&
        state.t_current <= config_.simulation.duration_sec + 1e-9) {
        record_edge_snapshots(state.t_current, state);
        while (next_snapshot_sec_ <= state.t_current + 1e-9) {
            next_snapshot_sec_ += snap_interval;
        }
    }
}

SimulationSummary MetricsCollector::compute_summary(const SimulationState& state) const noexcept {
    SimulationSummary s;
    s.total_spawned = total_spawned_;
    s.total_arrived = total_arrived_;
    s.total_unroutable = total_unroutable_;
    s.in_network = state.count_in_network_queues();
    s.in_source_buffers = state.count_in_source_buffers();
    s.post_warmup_arrived = post_warmup_arrived_;
    s.total_network_time_sec = sum_t_real_;
    if (post_warmup_arrived_ > 0) {
        const double denom = static_cast<double>(post_warmup_arrived_);
        s.mean_t_real_sec = sum_t_real_ / denom;
        s.mean_t_theoretical_sec = sum_t_theoretical_ / denom;
        s.mean_delay_sec = sum_delay_ / denom;
    }
    return s;
}

void MetricsCollector::export_outputs(const RoadNetwork& network,
                                      const ScenarioConfig& config,
                                      const SimulationState& state,
                                      double cpu_time_sec) const {
    const std::filesystem::path out_dir(config.output.dir);
    std::filesystem::create_directories(out_dir);

    const SimulationSummary sum = compute_summary(state);

    if (config.output.export_summary) {
        nlohmann::json j = {
            {"metadata", {
                {"seed", config.simulation.seed},
                {"delta_t_sec", config.simulation.delta_t_sec},
                {"duration_sec", config.simulation.duration_sec},
                {"warmup_sec", config.simulation.warmup_sec},
                {"routing_algorithm",
                 config.routing.algorithm == RoutingAlgorithm::AStar ? "astar" : "dijkstra"},
                {"cpu_time_sec", cpu_time_sec}
            }},
            {"counts", {
                {"spawned", sum.total_spawned},
                {"arrived", sum.total_arrived},
                {"in_network", sum.in_network},
                {"in_source_buffers", sum.in_source_buffers},
                {"post_warmup_arrived", sum.post_warmup_arrived}
            }},
            {"metrics", {
                {"mean_t_real_sec", sum.mean_t_real_sec},
                {"mean_t_theoretical_sec", sum.mean_t_theoretical_sec},
                {"mean_delay_sec", sum.mean_delay_sec},
                {"total_network_time_sec", sum.total_network_time_sec}
            }}
        };
        std::ofstream ofs(out_dir / "summary.json");
        if (!ofs) {
            throw std::runtime_error("Cannot write summary.json to " + out_dir.string());
        }
        ofs << j.dump(2) << '\n';
    }

    if (config.output.export_edge_metrics) {
        std::ofstream ofs(out_dir / "edge_metrics.csv");
        if (!ofs) {
            throw std::runtime_error("Cannot write edge_metrics.csv to " + out_dir.string());
        }
        ofs << "timestamp_bucket_start_sec,timestamp_bucket_end_sec,edge_id,exited_vehicles,"
               "flow_vph,mean_part_a_occupancy,mean_part_b_occupancy,mean_travel_time_sec\n";
        ofs << std::fixed << std::setprecision(4);
        for (const auto& b : completed_buckets_) {
            if (b.exited_vehicles == 0 && b.mean_part_a_occupancy == 0.0 &&
                b.mean_part_b_occupancy == 0.0) {
                continue;
            }
            ofs << b.bucket_start_sec << ','
                << b.bucket_end_sec << ','
                << network.edges[b.edge_id].ext_id << ','
                << b.exited_vehicles << ','
                << b.flow_vph << ','
                << b.mean_part_a_occupancy << ','
                << b.mean_part_b_occupancy << ','
                << b.mean_travel_time_sec << '\n';
        }
    }

    if (config.output.edge_snapshot_interval_sec > 0.0) {
        const bool was_streamed = snapshot_file_initialized_;
        if (!was_streamed || !snapshot_buffer_.empty()) {
            flush_snapshot_buffer_to_dir(network, config.output.dir, was_streamed);
        }
        if (was_streamed) {
            snapshot_buffer_.shrink_to_fit();
        }
    }

    if (config.output.export_vehicle_events) {
        std::ofstream ofs(out_dir / "vehicle_events.csv");
        if (!ofs) {
            throw std::runtime_error("Cannot write vehicle_events.csv to " + out_dir.string());
        }
        ofs << "event_type,timestamp,vehicle_id,source,target,edge_id,lane_idx,"
               "from_segment,to_segment,t_spawn,t_real,t_theoretical\n";
        ofs << std::fixed << std::setprecision(4);
        for (const auto& ev : events_) {
            const char* type_str = "SPAWN";
            if (ev.type == VehicleEventType::Move) type_str = "MOVE";
            else if (ev.type == VehicleEventType::Arrival) type_str = "ARRIVAL";

            const std::string src_str = (ev.source < network.nodes.size())
                ? network.nodes[ev.source].ext_id : "";
            const std::string dst_str = (ev.target < network.nodes.size())
                ? network.nodes[ev.target].ext_id : "";
            const std::string edge_str = (ev.edge_id < network.edges.size())
                ? network.edges[ev.edge_id].ext_id : "";

            ofs << type_str << ','
                << ev.timestamp << ','
                << ev.vehicle_id << ','
                << src_str << ','
                << dst_str << ','
                << edge_str << ','
                << static_cast<unsigned>(ev.lane_idx) << ','
                << ev.from_segment << ','
                << ev.to_segment << ','
                << ev.t_spawn << ','
                << ev.t_real << ','
                << ev.t_theoretical << '\n';
        }
    }
}

}  // namespace meso
