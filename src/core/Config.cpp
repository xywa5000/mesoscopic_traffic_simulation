#include "core/Config.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace meso {
namespace {

namespace fs = std::filesystem;

std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

DemandDistributionMode parse_dist_mode(const std::string& s) {
    if (s == "gravity") return DemandDistributionMode::Gravity;
    if (s == "weighted") return DemandDistributionMode::Weighted;
    if (s == "uniform_reachable") return DemandDistributionMode::UniformReachable;
    if (s == "explicit_matrix") return DemandDistributionMode::ExplicitMatrix;
    throw std::runtime_error("Invalid demand_distribution.mode: '" + s + "'");
}

GenerationMode parse_gen_mode(const std::string& s) {
    if (s == "poisson") return GenerationMode::Poisson;
    if (s == "deterministic") return GenerationMode::Deterministic;
    throw std::runtime_error("Invalid demand_profile.generation_mode: '" + s + "'");
}

RoutingAlgorithm parse_routing_alg(const std::string& s) {
    if (s == "dijkstra") return RoutingAlgorithm::Dijkstra;
    if (s == "astar") return RoutingAlgorithm::AStar;
    throw std::runtime_error("Invalid routing.algorithm: '" + s + "'");
}

SegmentProfileType parse_segment_type(const std::string& s) {
    if (s == "constant") return SegmentProfileType::Constant;
    if (s == "linear") return SegmentProfileType::Linear;
    if (s == "sinusoidal") return SegmentProfileType::Sinusoidal;
    if (s == "gaussian_peak") return SegmentProfileType::GaussianPeak;
    if (s == "points") return SegmentProfileType::Points;
    throw std::runtime_error("Invalid demand_profile segment type: '" + s + "'");
}

// Convert YAML::Node to nlohmann::json so YAML and JSON share one parsing path.
nlohmann::json yaml_to_json(const YAML::Node& node) {
    switch (node.Type()) {
        case YAML::NodeType::Null:
            return nullptr;
        case YAML::NodeType::Scalar: {
            const std::string val = node.Scalar();
            if (node.Tag() == "!") {
                return val;
            }
            if (val == "true" || val == "True" || val == "TRUE") return true;
            if (val == "false" || val == "False" || val == "FALSE") return false;
            if (val == "null" || val == "~") return nullptr;
            try {
                std::size_t idx = 0;
                long long iv = std::stoll(val, &idx, 10);
                if (idx == val.size()) return iv;
            } catch (...) {
            }
            try {
                std::size_t idx = 0;
                double dv = std::stod(val, &idx);
                if (idx == val.size() && std::isfinite(dv)) return dv;
            } catch (...) {
            }
            return val;
        }
        case YAML::NodeType::Sequence: {
            nlohmann::json arr = nlohmann::json::array();
            for (const auto& item : node) {
                arr.push_back(yaml_to_json(item));
            }
            return arr;
        }
        case YAML::NodeType::Map: {
            nlohmann::json obj = nlohmann::json::object();
            for (const auto& kv : node) {
                obj[kv.first.as<std::string>()] = yaml_to_json(kv.second);
            }
            return obj;
        }
        case YAML::NodeType::Undefined:
            return nullptr;
    }
    return nullptr;
}

template <typename T>
T get_or(const nlohmann::json& j, const char* key, const T& fallback) {
    if (!j.is_object() || !j.contains(key) || j.at(key).is_null()) {
        return fallback;
    }
    return j.at(key).get<T>();
}

DemandSegment parse_segment(const nlohmann::json& j) {
    if (!j.is_object()) {
        throw std::runtime_error("Each demand_profile segment must be an object");
    }
    if (!j.contains("t_start_sec") || !j.contains("t_end_sec") || !j.contains("type")) {
        throw std::runtime_error("Segment must contain 't_start_sec', 't_end_sec', and 'type'");
    }
    DemandSegment seg;
    seg.t_start_sec = j.at("t_start_sec").get<double>();
    seg.t_end_sec = j.at("t_end_sec").get<double>();
    seg.type = parse_segment_type(j.at("type").get<std::string>());

    switch (seg.type) {
        case SegmentProfileType::Constant:
            seg.value = j.at("value").get<double>();
            break;
        case SegmentProfileType::Linear:
            seg.from = j.at("from").get<double>();
            seg.to = j.at("to").get<double>();
            break;
        case SegmentProfileType::Sinusoidal:
            seg.baseline = j.at("baseline").get<double>();
            seg.amplitude = j.at("amplitude").get<double>();
            seg.period_sec = j.at("period_sec").get<double>();
            seg.phase_rad = get_or(j, "phase_rad", 0.0);
            break;
        case SegmentProfileType::GaussianPeak:
            seg.baseline = j.at("baseline").get<double>();
            seg.peak_boost = j.at("peak_boost").get<double>();
            seg.peak_time_sec = j.at("peak_time_sec").get<double>();
            seg.sigma_sec = j.at("sigma_sec").get<double>();
            break;
        case SegmentProfileType::Points:
            if (!j.contains("points") || !j.at("points").is_array() || j.at("points").empty()) {
                throw std::runtime_error("Points segment requires non-empty 'points' array");
            }
            for (const auto& pt : j.at("points")) {
                if (!pt.is_array() || pt.size() != 2) {
                    throw std::runtime_error("Each entry in 'points' must be [t_sec, multiplier]");
                }
                seg.points.emplace_back(pt.at(0).get<double>(), pt.at(1).get<double>());
            }
            break;
    }
    return seg;
}

void validate_segments_cover(const std::vector<DemandSegment>& segs,
                             double duration_sec,
                             const std::string& field_name) {
    if (segs.empty()) {
        throw std::runtime_error(field_name + " must not be empty");
    }
    constexpr double eps = 1e-6;
    std::vector<DemandSegment> sorted = segs;
    std::sort(sorted.begin(), sorted.end(), [](const DemandSegment& a, const DemandSegment& b) {
        return a.t_start_sec < b.t_start_sec;
    });

    if (std::abs(sorted.front().t_start_sec - 0.0) > eps) {
        throw std::runtime_error(field_name + " must start at t_start_sec = 0.0");
    }

    for (std::size_t i = 0; i < sorted.size(); ++i) {
        const auto& s = sorted[i];
        if (!(s.t_start_sec < s.t_end_sec)) {
            throw std::runtime_error(field_name + ": segment has t_start_sec >= t_end_sec");
        }
        if (i > 0) {
            const double prev_end = sorted[i - 1].t_end_sec;
            if (s.t_start_sec < prev_end - eps) {
                throw std::runtime_error(field_name + ": overlapping segments detected");
            }
            if (s.t_start_sec > prev_end + eps) {
                throw std::runtime_error(field_name + ": gap between segments detected");
            }
        }
        switch (s.type) {
            case SegmentProfileType::Constant:
                if (s.value < 0.0) throw std::runtime_error(field_name + ": constant value < 0");
                break;
            case SegmentProfileType::Linear:
                if (s.from < 0.0 || s.to < 0.0) throw std::runtime_error(field_name + ": linear value < 0");
                break;
            case SegmentProfileType::Sinusoidal:
                if (s.baseline < 0.0 || s.amplitude < 0.0 || s.period_sec <= 0.0) {
                    throw std::runtime_error(field_name + ": invalid sinusoidal parameters");
                }
                break;
            case SegmentProfileType::GaussianPeak:
                if (s.baseline < 0.0 || s.peak_boost < 0.0 || s.sigma_sec <= 0.0) {
                    throw std::runtime_error(field_name + ": invalid gaussian_peak parameters");
                }
                break;
            case SegmentProfileType::Points:
                if (s.points.empty()) {
                    throw std::runtime_error(field_name + ": points list cannot be empty");
                }
                for (std::size_t k = 0; k < s.points.size(); ++k) {
                    if (s.points[k].second < 0.0) {
                        throw std::runtime_error(field_name + ": point multiplier < 0");
                    }
                    if (k > 0 && s.points[k].first < s.points[k - 1].first) {
                        throw std::runtime_error(field_name + ": points must be sorted ascending by t_sec");
                    }
                }
                break;
        }
    }

    if (sorted.back().t_end_sec + eps < duration_sec) {
        throw std::runtime_error(field_name + " must cover full [0, duration_sec]");
    }
}

}  // namespace

void validate_scenario_config(const ScenarioConfig& cfg, bool check_input_files) {
    if (cfg.inputs.network_path.empty()) {
        throw std::runtime_error("inputs.network_path is required");
    }
    if (cfg.inputs.demand_path.empty()) {
        throw std::runtime_error("inputs.demand_path is required");
    }
    if (check_input_files) {
        if (!fs::exists(cfg.inputs.network_path)) {
            throw std::runtime_error("inputs.network_path does not exist: " + cfg.inputs.network_path);
        }
        if (!fs::exists(cfg.inputs.demand_path)) {
            throw std::runtime_error("inputs.demand_path does not exist: " + cfg.inputs.demand_path);
        }
    }

    if (!(cfg.simulation.delta_t_sec > 0.0 && cfg.simulation.delta_t_sec <= 10.0)) {
        throw std::runtime_error("simulation.delta_t_sec must be in (0, 10]");
    }
    if (!(cfg.simulation.duration_sec > 0.0)) {
        throw std::runtime_error("simulation.duration_sec must be > 0");
    }
    if (cfg.simulation.warmup_sec < 0.0 || cfg.simulation.warmup_sec >= cfg.simulation.duration_sec) {
        throw std::runtime_error("simulation.warmup_sec must satisfy 0 <= warmup_sec < duration_sec");
    }

    if (!(cfg.physics.effective_vehicle_length_m > 0.0)) {
        throw std::runtime_error("physics.effective_vehicle_length_m must be > 0");
    }
    if (cfg.physics.min_lane_capacity < 1) {
        throw std::runtime_error("physics.min_lane_capacity must be >= 1");
    }
    if (!(cfg.physics.default_saturation_flow_vph > 0.0)) {
        throw std::runtime_error("physics.default_saturation_flow_vph must be > 0");
    }
    for (const auto& [rc, vph] : cfg.physics.saturation_flow_by_highway) {
        if (!(vph > 0.0)) {
            throw std::runtime_error("physics.saturation_flow_by_highway values must be > 0");
        }
    }
    if (cfg.physics.accumulator_max_cap < 1.0) {
        throw std::runtime_error("physics.accumulator_max_cap must be >= 1.0");
    }

    if (cfg.demand_distribution.alpha < 0.0 || cfg.demand_distribution.beta < 0.0) {
        throw std::runtime_error("demand_distribution.alpha and beta must be >= 0");
    }
    if (!(cfg.demand_distribution.min_distance_km > 0.0)) {
        throw std::runtime_error("demand_distribution.min_distance_km must be > 0");
    }
    if (!(cfg.demand_distribution.center_attraction_bias > 0.0)) {
        throw std::runtime_error("demand_distribution.center_attraction_bias must be > 0");
    }
    const auto& cm = cfg.demand_distribution.category_multipliers;
    if (cm.external_to_internal < 0.0 || cm.external_to_external < 0.0 ||
        cm.internal_to_external < 0.0 || cm.internal_to_internal < 0.0) {
        throw std::runtime_error("demand_distribution.category_multipliers must be >= 0");
    }

    std::unordered_map<std::string, double> override_sums;
    for (const auto& ov : cfg.demand_distribution.od_overrides) {
        if (ov.from.empty() || ov.to.empty()) {
            throw std::runtime_error("od_overrides entries require non-empty 'from' and 'to'");
        }
        if (ov.share < 0.0 || ov.share > 1.0) {
            throw std::runtime_error("od_overrides share must be in [0, 1]");
        }
        override_sums[ov.from] += ov.share;
    }
    for (const auto& [src, sum] : override_sums) {
        if (sum > 1.0 + 1e-9) {
            throw std::runtime_error("od_overrides sum of shares > 1.0 for source '" + src + "'");
        }
    }

    validate_segments_cover(cfg.demand_profile.default_segments,
                            cfg.simulation.duration_sec,
                            "demand_profile.default_segments");
    if (cfg.demand_profile.external_segments.has_value()) {
        validate_segments_cover(*cfg.demand_profile.external_segments,
                                cfg.simulation.duration_sec,
                                "demand_profile.external_segments");
    }
    if (cfg.demand_profile.internal_segments.has_value()) {
        validate_segments_cover(*cfg.demand_profile.internal_segments,
                                cfg.simulation.duration_sec,
                                "demand_profile.internal_segments");
    }

    if (cfg.routing.allow_centroid_transit) {
        throw std::runtime_error("routing.allow_centroid_transit must be false (centroid transit is forbidden)");
    }
    if (cfg.routing.reroute_interval_sec < 0.0) {
        throw std::runtime_error("routing.reroute_interval_sec must be >= 0");
    }

    if (!(cfg.intersections.priority_major_ratio > 0.5 && cfg.intersections.priority_major_ratio <= 1.0)) {
        throw std::runtime_error("intersections.priority_major_ratio must be in (0.5, 1.0]");
    }
    if (cfg.intersections.priority_history_window_n < 1) {
        throw std::runtime_error("intersections.priority_history_window_n must be >= 1");
    }
    if (!(cfg.intersections.signals.cycle_sec > 0.0)) {
        throw std::runtime_error("intersections.signals.cycle_sec must be > 0");
    }
    if (cfg.intersections.signals.all_red_sec < 0.0) {
        throw std::runtime_error("intersections.signals.all_red_sec must be >= 0");
    }
    if (!(cfg.intersections.signals.min_green_sec > 0.0)) {
        throw std::runtime_error("intersections.signals.min_green_sec must be > 0");
    }

    if (!(cfg.output.aggregation_interval_sec > 0.0)) {
        throw std::runtime_error("output.aggregation_interval_sec must be > 0");
    }
    if (!(cfg.output.edge_snapshot_interval_sec >= 0.0)) {
        throw std::runtime_error("output.edge_snapshot_interval_sec must be >= 0");
    }
}

ScenarioConfig load_scenario_config(const std::string& path) {
    if (!fs::exists(path)) {
        throw std::runtime_error("Configuration file not found: " + path);
    }

    nlohmann::json root;
    const std::string ext = to_lower_ascii(fs::path(path).extension().string());
    if (ext == ".json") {
        std::ifstream ifs(path);
        if (!ifs) {
            throw std::runtime_error("Cannot open JSON config: " + path);
        }
        ifs >> root;
    } else {
        YAML::Node ynode = YAML::LoadFile(path);
        root = yaml_to_json(ynode);
    }

    if (!root.is_object()) {
        throw std::runtime_error("Root configuration must be an object/map: " + path);
    }

    ScenarioConfig cfg;

    // inputs
    if (!root.contains("inputs") || !root.at("inputs").is_object()) {
        throw std::runtime_error("Missing required 'inputs' section");
    }
    const auto& j_in = root.at("inputs");
    cfg.inputs.network_path = get_or<std::string>(j_in, "network_path", "");
    cfg.inputs.demand_path = get_or<std::string>(j_in, "demand_path", "");
    if (j_in.contains("closures") && !j_in.at("closures").is_null()) {
        if (!j_in.at("closures").is_array()) {
            throw std::runtime_error("inputs.closures must be a list");
        }
        if (!j_in.at("closures").empty()) {
            throw std::runtime_error("inputs.closures is not supported in v1 and must be empty");
        }
    }

    // simulation
    if (root.contains("simulation") && root.at("simulation").is_object()) {
        const auto& j_sim = root.at("simulation");
        cfg.simulation.delta_t_sec = get_or(j_sim, "delta_t_sec", cfg.simulation.delta_t_sec);
        cfg.simulation.duration_sec = get_or(j_sim, "duration_sec", cfg.simulation.duration_sec);
        cfg.simulation.warmup_sec = get_or(j_sim, "warmup_sec", cfg.simulation.warmup_sec);
        cfg.simulation.seed = get_or(j_sim, "seed", cfg.simulation.seed);
    }

    // physics
    if (root.contains("physics") && root.at("physics").is_object()) {
        const auto& j_phys = root.at("physics");
        cfg.physics.effective_vehicle_length_m =
            get_or(j_phys, "effective_vehicle_length_m", cfg.physics.effective_vehicle_length_m);
        cfg.physics.min_lane_capacity =
            get_or(j_phys, "min_lane_capacity", cfg.physics.min_lane_capacity);
        cfg.physics.default_saturation_flow_vph =
            get_or(j_phys, "default_saturation_flow_vph", cfg.physics.default_saturation_flow_vph);
        cfg.physics.accumulator_max_cap =
            get_or(j_phys, "accumulator_max_cap", cfg.physics.accumulator_max_cap);
        if (j_phys.contains("saturation_flow_by_highway") &&
            j_phys.at("saturation_flow_by_highway").is_object()) {
            for (const auto& [k, v] : j_phys.at("saturation_flow_by_highway").items()) {
                cfg.physics.saturation_flow_by_highway[parse_road_class(k)] = v.get<double>();
            }
        }
    }

    // demand_distribution
    if (root.contains("demand_distribution") && root.at("demand_distribution").is_object()) {
        const auto& j_dd = root.at("demand_distribution");
        if (j_dd.contains("mode") && !j_dd.at("mode").is_null()) {
            cfg.demand_distribution.mode = parse_dist_mode(j_dd.at("mode").get<std::string>());
        }
        cfg.demand_distribution.alpha = get_or(j_dd, "alpha", cfg.demand_distribution.alpha);
        cfg.demand_distribution.beta = get_or(j_dd, "beta", cfg.demand_distribution.beta);
        cfg.demand_distribution.min_distance_km =
            get_or(j_dd, "min_distance_km", cfg.demand_distribution.min_distance_km);
        cfg.demand_distribution.center_attraction_bias =
            get_or(j_dd, "center_attraction_bias", cfg.demand_distribution.center_attraction_bias);
        if (j_dd.contains("category_multipliers") && j_dd.at("category_multipliers").is_object()) {
            const auto& j_cm = j_dd.at("category_multipliers");
            auto& cm = cfg.demand_distribution.category_multipliers;
            cm.external_to_internal = get_or(j_cm, "external_to_internal", cm.external_to_internal);
            cm.external_to_external = get_or(j_cm, "external_to_external", cm.external_to_external);
            cm.internal_to_external = get_or(j_cm, "internal_to_external", cm.internal_to_external);
            cm.internal_to_internal = get_or(j_cm, "internal_to_internal", cm.internal_to_internal);
        }
        if (j_dd.contains("od_overrides") && j_dd.at("od_overrides").is_array()) {
            for (const auto& item : j_dd.at("od_overrides")) {
                OdOverride ov;
                ov.from = item.at("from").get<std::string>();
                ov.to = item.at("to").get<std::string>();
                ov.share = item.at("share").get<double>();
                cfg.demand_distribution.od_overrides.push_back(std::move(ov));
            }
        }
    }

    // demand_profile
    if (root.contains("demand_profile") && root.at("demand_profile").is_object()) {
        const auto& j_dp = root.at("demand_profile");
        if (j_dp.contains("generation_mode") && !j_dp.at("generation_mode").is_null()) {
            cfg.demand_profile.generation_mode =
                parse_gen_mode(j_dp.at("generation_mode").get<std::string>());
        }
        if (j_dp.contains("default_segments") && j_dp.at("default_segments").is_array()) {
            for (const auto& seg : j_dp.at("default_segments")) {
                cfg.demand_profile.default_segments.push_back(parse_segment(seg));
            }
        }
        if (j_dp.contains("external_segments") && j_dp.at("external_segments").is_array()) {
            std::vector<DemandSegment> ext_segs;
            for (const auto& seg : j_dp.at("external_segments")) {
                ext_segs.push_back(parse_segment(seg));
            }
            cfg.demand_profile.external_segments = std::move(ext_segs);
        }
        if (j_dp.contains("internal_segments") && j_dp.at("internal_segments").is_array()) {
            std::vector<DemandSegment> int_segs;
            for (const auto& seg : j_dp.at("internal_segments")) {
                int_segs.push_back(parse_segment(seg));
            }
            cfg.demand_profile.internal_segments = std::move(int_segs);
        }
    }
    if (cfg.demand_profile.default_segments.empty()) {
        DemandSegment def_seg;
        def_seg.t_start_sec = 0.0;
        def_seg.t_end_sec = cfg.simulation.duration_sec;
        def_seg.type = SegmentProfileType::Constant;
        def_seg.value = 1.0;
        cfg.demand_profile.default_segments.push_back(def_seg);
    }

    // routing
    if (root.contains("routing") && root.at("routing").is_object()) {
        const auto& j_rt = root.at("routing");
        if (j_rt.contains("algorithm") && !j_rt.at("algorithm").is_null()) {
            cfg.routing.algorithm = parse_routing_alg(j_rt.at("algorithm").get<std::string>());
        }
        cfg.routing.allow_centroid_transit =
            get_or(j_rt, "allow_centroid_transit", cfg.routing.allow_centroid_transit);
        cfg.routing.dynamic_rerouting =
            get_or(j_rt, "dynamic_rerouting", cfg.routing.dynamic_rerouting);
        cfg.routing.reroute_interval_sec =
            get_or(j_rt, "reroute_interval_sec", cfg.routing.reroute_interval_sec);
    }

    // intersections
    if (root.contains("intersections") && root.at("intersections").is_object()) {
        const auto& j_ix = root.at("intersections");
        cfg.intersections.priority_major_ratio =
            get_or(j_ix, "priority_major_ratio", cfg.intersections.priority_major_ratio);
        cfg.intersections.priority_history_window_n =
            get_or(j_ix, "priority_history_window_n", cfg.intersections.priority_history_window_n);
        if (j_ix.contains("signals") && j_ix.at("signals").is_object()) {
            const auto& j_sig = j_ix.at("signals");
            cfg.intersections.signals.cycle_sec =
                get_or(j_sig, "cycle_sec", cfg.intersections.signals.cycle_sec);
            cfg.intersections.signals.all_red_sec =
                get_or(j_sig, "all_red_sec", cfg.intersections.signals.all_red_sec);
            cfg.intersections.signals.min_green_sec =
                get_or(j_sig, "min_green_sec", cfg.intersections.signals.min_green_sec);
        }
    }

    // output
    if (root.contains("output") && root.at("output").is_object()) {
        const auto& j_out = root.at("output");
        cfg.output.dir = get_or(j_out, "dir", cfg.output.dir);
        cfg.output.timestamp_dir = get_or(j_out, "timestamp_dir", cfg.output.timestamp_dir);
        cfg.output.aggregation_interval_sec =
            get_or(j_out, "aggregation_interval_sec", cfg.output.aggregation_interval_sec);
        cfg.output.edge_snapshot_interval_sec =
            get_or(j_out, "edge_snapshot_interval_sec", cfg.output.edge_snapshot_interval_sec);
        cfg.output.export_summary = get_or(j_out, "export_summary", cfg.output.export_summary);
        cfg.output.export_edge_metrics =
            get_or(j_out, "export_edge_metrics", cfg.output.export_edge_metrics);
        cfg.output.export_vehicle_events =
            get_or(j_out, "export_vehicle_events", cfg.output.export_vehicle_events);
        cfg.output.include_move_events =
            get_or(j_out, "include_move_events", cfg.output.include_move_events);
    }

    validate_scenario_config(cfg, true);
    return cfg;
}

std::string make_timestamped_output_dir(const std::string& base_dir,
                                        std::optional<std::time_t> timestamp) {
    const std::time_t raw_time = timestamp.value_or(std::time(nullptr));
    std::tm local_tm{};
#ifdef _WIN32
    if (localtime_s(&local_tm, &raw_time) != 0) {
        throw std::runtime_error("Failed to format local timestamp for output directory");
    }
#else
    if (localtime_r(&raw_time, &local_tm) == nullptr) {
        throw std::runtime_error("Failed to format local timestamp for output directory");
    }
#endif

    char ts_buf[32];
    if (std::strftime(ts_buf, sizeof(ts_buf), "%Y-%m-%d_%H-%M-%S", &local_tm) == 0) {
        throw std::runtime_error("Failed to format local timestamp for output directory");
    }
    const std::string ts(ts_buf);

    std::string trimmed = base_dir;
    while (trimmed.size() > 1 && (trimmed.back() == '/' || trimmed.back() == '\\')) {
        trimmed.pop_back();
    }
    if (trimmed.empty()) {
        return ts;
    }

    const fs::path p(trimmed);
    const fs::path parent = p.parent_path();
    const std::string name = p.filename().string();
    if (name.empty() || name == "." || name == "..") {
        return (p / ts).lexically_normal().string();
    }

    const std::string prefixed_name = ts + "_" + name;
    return parent.empty() ? prefixed_name : (parent / prefixed_name).string();
}

}  // namespace meso
