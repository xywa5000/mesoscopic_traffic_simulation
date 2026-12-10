#include "sim/DemandGenerator.hpp"

#include "core/NetworkValidator.hpp"
#include "sim/Router.hpp"

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <unordered_map>

namespace meso {
namespace {

constexpr double PI = 3.14159265358979323846;

double eval_segment(const DemandSegment& seg, double t_sec) noexcept {
    switch (seg.type) {
        case SegmentProfileType::Constant:
            return std::max(0.0, seg.value);
        case SegmentProfileType::Linear: {
            const double span = seg.t_end_sec - seg.t_start_sec;
            const double alpha = (span > 0.0) ? std::clamp((t_sec - seg.t_start_sec) / span, 0.0, 1.0) : 0.0;
            return std::max(0.0, seg.from + (seg.to - seg.from) * alpha);
        }
        case SegmentProfileType::Sinusoidal: {
            const double arg = 2.0 * PI * (t_sec - seg.t_start_sec) / seg.period_sec + seg.phase_rad;
            return std::max(0.0, seg.baseline + seg.amplitude * std::sin(arg));
        }
        case SegmentProfileType::GaussianPeak: {
            const double z = (t_sec - seg.peak_time_sec) / seg.sigma_sec;
            return std::max(0.0, seg.baseline + seg.peak_boost * std::exp(-0.5 * z * z));
        }
        case SegmentProfileType::Points: {
            if (seg.points.empty()) return 1.0;
            if (t_sec <= seg.points.front().first) return std::max(0.0, seg.points.front().second);
            if (t_sec >= seg.points.back().first) return std::max(0.0, seg.points.back().second);
            for (std::size_t i = 1; i < seg.points.size(); ++i) {
                if (t_sec <= seg.points[i].first) {
                    const double t0 = seg.points[i - 1].first;
                    const double t1 = seg.points[i].first;
                    const double m0 = seg.points[i - 1].second;
                    const double m1 = seg.points[i].second;
                    const double alpha = (t1 > t0) ? (t_sec - t0) / (t1 - t0) : 0.0;
                    return std::max(0.0, m0 + (m1 - m0) * alpha);
                }
            }
            return std::max(0.0, seg.points.back().second);
        }
    }
    return 1.0;
}

double category_multiplier(bool src_ext, bool dst_ext, const CategoryMultipliers& cm) noexcept {
    if (src_ext && !dst_ext) return cm.external_to_internal;
    if (src_ext && dst_ext) return cm.external_to_external;
    if (!src_ext && dst_ext) return cm.internal_to_external;
    return cm.internal_to_internal;
}

std::string to_lower_ext(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

double yaml_double_or(const YAML::Node& n, const char* key, double fallback) {
    if (!n[key] || n[key].IsNull()) return fallback;
    return n[key].as<double>();
}

}  // namespace

DemandGenerator DemandGenerator::from_file(const RoadNetwork& network, const ScenarioConfig& config) {
    const std::string& path = config.inputs.demand_path;
    if (!std::filesystem::exists(path)) {
        throw std::runtime_error("Demand file not found: " + path);
    }

    std::vector<DemandEndpointData> endpoints;
    std::vector<ExplicitOdEntry> explicit_od;
    std::vector<std::string> skipped_missing;

    const std::string ext = to_lower_ext(std::filesystem::path(path).extension().string());
    if (ext == ".json") {
        std::ifstream ifs(path);
        nlohmann::json root;
        ifs >> root;

        auto parse_group = [&](const char* key, bool is_ext) {
            if (!root.contains(key) || !root.at(key).is_array()) return;
            for (const auto& item : root.at(key)) {
                std::string sim_id = item.value("sim_node_id", std::string());
                if (sim_id.empty()) sim_id = item.value("map_id", std::string());
                auto nid = network.find_node(sim_id);
                if (!nid.has_value()) {
                    skipped_missing.push_back(sim_id);
                    continue;
                }
                DemandEndpointData ep;
                ep.node_id = *nid;
                ep.is_external = is_ext;
                ep.input_vph = item.value("input_vehicles_per_hour", 0.0);
                ep.absorption_vph = item.value("absorption_vehicles_per_hour", 0.0);
                if (item.contains("target_weight") && !item.at("target_weight").is_null()) {
                    ep.target_weight = item.at("target_weight").get<double>();
                } else {
                    ep.target_weight = (ep.absorption_vph > 0.0) ? ep.absorption_vph : 1.0;
                }
                ep.distance_from_center_km = item.value("distance_from_rynek_km", 0.0);
                endpoints.push_back(ep);
            }
        };

        parse_group("external_entries", true);
        parse_group("internal_centroids", false);

        if (root.contains("explicit_od_matrix") && root.at("explicit_od_matrix").is_array()) {
            for (const auto& row : root.at("explicit_od_matrix")) {
                const auto src = network.find_node(row.at("source").get<std::string>());
                const auto dst = network.find_node(row.at("target").get<std::string>());
                if (src.has_value() && dst.has_value()) {
                    explicit_od.push_back(ExplicitOdEntry{
                        *src, *dst, row.at("vehicles_per_hour").get<double>()});
                }
            }
        }
    } else {
        YAML::Node root = YAML::LoadFile(path);

        auto parse_group = [&](const char* key, bool is_ext) {
            const YAML::Node arr = root[key];
            if (!arr || !arr.IsSequence()) return;
            for (const auto& item : arr) {
                std::string sim_id;
                if (item["sim_node_id"] && !item["sim_node_id"].IsNull()) {
                    sim_id = item["sim_node_id"].as<std::string>();
                } else if (item["map_id"] && !item["map_id"].IsNull()) {
                    sim_id = item["map_id"].as<std::string>();
                }
                auto nid = network.find_node(sim_id);
                if (!nid.has_value()) {
                    skipped_missing.push_back(sim_id);
                    continue;
                }
                DemandEndpointData ep;
                ep.node_id = *nid;
                ep.is_external = is_ext;
                ep.input_vph = yaml_double_or(item, "input_vehicles_per_hour", 0.0);
                ep.absorption_vph = yaml_double_or(item, "absorption_vehicles_per_hour", 0.0);
                if (item["target_weight"] && !item["target_weight"].IsNull()) {
                    ep.target_weight = item["target_weight"].as<double>();
                } else {
                    ep.target_weight = (ep.absorption_vph > 0.0) ? ep.absorption_vph : 1.0;
                }
                ep.distance_from_center_km = yaml_double_or(item, "distance_from_rynek_km", 0.0);
                endpoints.push_back(ep);
            }
        };

        parse_group("external_entries", true);
        parse_group("internal_centroids", false);

        const YAML::Node od_node = root["explicit_od_matrix"];
        if (od_node && od_node.IsSequence()) {
            for (const auto& row : od_node) {
                const auto src = network.find_node(row["source"].as<std::string>());
                const auto dst = network.find_node(row["target"].as<std::string>());
                if (src.has_value() && dst.has_value()) {
                    explicit_od.push_back(ExplicitOdEntry{
                        *src, *dst, row["vehicles_per_hour"].as<double>()});
                }
            }
        }
    }

    DemandGenerator gen(network, config, std::move(endpoints), std::move(explicit_od));
    for (const auto& m : skipped_missing) {
        gen.warnings_.push_back("Demand endpoint '" + m + "' not present in RoadNetwork (skipped)");
    }
    return gen;
}

DemandGenerator::DemandGenerator(const RoadNetwork& network,
                                 const ScenarioConfig& config,
                                 std::vector<DemandEndpointData> endpoints,
                                 std::vector<ExplicitOdEntry> explicit_od)
    : network_(network), config_(config) {
    // Index endpoint metadata by NodeId.
    std::unordered_map<NodeId, DemandEndpointData> ep_by_node;
    double max_center_dist = 1.0;
    for (const auto& ep : endpoints) {
        ep_by_node[ep.node_id] = ep;
        max_center_dist = std::max(max_center_dist, ep.distance_from_center_km);
    }

    // Validate and resolve od_overrides to NodeIds.
    std::unordered_map<NodeId, std::unordered_map<NodeId, double>> overrides_by_src;
    for (const auto& ov : config_.demand_distribution.od_overrides) {
        const auto src_opt = network_.find_node(ov.from);
        const auto dst_opt = network_.find_node(ov.to);
        if (!src_opt.has_value()) {
            throw std::runtime_error("od_overrides references unknown source node: " + ov.from);
        }
        if (!dst_opt.has_value()) {
            throw std::runtime_error("od_overrides references unknown target node: " + ov.to);
        }
        overrides_by_src[*src_opt][*dst_opt] += ov.share;
    }

    // Index explicit OD matrix if provided.
    std::unordered_map<NodeId, std::unordered_map<NodeId, double>> explicit_by_src;
    std::unordered_map<NodeId, double> explicit_total_vph;
    for (const auto& eod : explicit_od) {
        if (eod.vehicles_per_hour > 0.0) {
            explicit_by_src[eod.source][eod.target] += eod.vehicles_per_hour;
            explicit_total_vph[eod.source] += eod.vehicles_per_hour;
        }
    }

    // Collect candidate sources (explicit endpoints + any explicit OD source not in endpoints).
    std::vector<DemandEndpointData> candidate_sources = std::move(endpoints);
    for (const auto& [src_id, total_vph] : explicit_total_vph) {
        if (ep_by_node.find(src_id) == ep_by_node.end()) {
            DemandEndpointData ep;
            ep.node_id = src_id;
            ep.is_external = (network_.nodes[src_id].type == NodeType::ExternalEntry);
            ep.input_vph = total_vph;
            candidate_sources.push_back(ep);
        }
    }

    const auto& dd = config_.demand_distribution;
    const double d_min = dd.min_distance_km;

    for (const auto& src_ep : candidate_sources) {
        if (src_ep.node_id >= network_.nodes.size()) continue;
        const Node& src_node = network_.nodes[src_ep.node_id];
        if (src_node.outgoing_edges.empty()) {
            if (src_ep.input_vph > 0.0) {
                warnings_.push_back("Source '" + src_node.ext_id +
                                    "' has input_vph > 0 but out_degree == 0 (skipped)");
            }
            continue;
        }

        double base_vph = src_ep.input_vph;
        if (dd.mode == DemandDistributionMode::ExplicitMatrix) {
            auto ex_it = explicit_total_vph.find(src_ep.node_id);
            if (ex_it != explicit_total_vph.end()) {
                base_vph = ex_it->second;
            }
        }
        if (!(base_vph > 0.0)) {
            continue;
        }

        std::vector<NodeId> targets = NetworkValidator::reachable_targets(network_, src_ep.node_id);
        if (targets.empty()) {
            warnings_.push_back("Active source '" + src_node.ext_id +
                                "' has zero reachable targets (skipped)");
            continue;
        }

        const std::size_t m = targets.size();
        std::vector<double> raw_weights(m, 0.0);

        for (std::size_t k = 0; k < m; ++k) {
            const NodeId dst_id = targets[k];
            const Node& dst_node = network_.nodes[dst_id];
            const bool dst_ext = (dst_node.type == NodeType::ExternalEntry);

            double w_j = 1.0;
            double r_j_km = 0.0;
            if (auto it = ep_by_node.find(dst_id); it != ep_by_node.end()) {
                w_j = std::max(0.0, it->second.target_weight);
                r_j_km = it->second.distance_from_center_km;
            }

            switch (dd.mode) {
                case DemandDistributionMode::UniformReachable:
                    raw_weights[k] = 1.0;
                    break;
                case DemandDistributionMode::Weighted: {
                    const double cat = category_multiplier(src_ep.is_external, dst_ext, dd.category_multipliers);
                    const double bias = std::pow(dd.center_attraction_bias,
                                                 std::max(0.0, 1.0 - r_j_km / max_center_dist));
                    raw_weights[k] = std::pow(w_j, dd.alpha) * cat * bias;
                    break;
                }
                case DemandDistributionMode::Gravity: {
                    const double dist_km = ShortestPathRouter::haversine_m(
                        src_node.lon, src_node.lat, dst_node.lon, dst_node.lat) / 1000.0;
                    const double eff_d = std::max(d_min, dist_km);
                    const double cat = category_multiplier(src_ep.is_external, dst_ext, dd.category_multipliers);
                    const double bias = std::pow(dd.center_attraction_bias,
                                                 std::max(0.0, 1.0 - r_j_km / max_center_dist));
                    raw_weights[k] = (std::pow(w_j, dd.alpha) / std::pow(eff_d, dd.beta)) * cat * bias;
                    break;
                }
                case DemandDistributionMode::ExplicitMatrix: {
                    auto src_it = explicit_by_src.find(src_ep.node_id);
                    if (src_it != explicit_by_src.end()) {
                        auto dst_it = src_it->second.find(dst_id);
                        raw_weights[k] = (dst_it != src_it->second.end()) ? dst_it->second : 0.0;
                    } else {
                        raw_weights[k] = 0.0;
                    }
                    break;
                }
            }
        }

        // Apply od_overrides if configured for this source.
        std::vector<double> probs(m, 0.0);
        auto ov_src_it = overrides_by_src.find(src_ep.node_id);
        if (ov_src_it != overrides_by_src.end() && !ov_src_it->second.empty()) {
            double override_sum = 0.0;
            std::vector<bool> is_overridden(m, false);
            for (std::size_t k = 0; k < m; ++k) {
                auto dst_it = ov_src_it->second.find(targets[k]);
                if (dst_it != ov_src_it->second.end()) {
                    probs[k] = dst_it->second;
                    override_sum += dst_it->second;
                    is_overridden[k] = true;
                }
            }
            const double remaining_share = std::max(0.0, 1.0 - override_sum);
            double non_ov_weight_sum = 0.0;
            for (std::size_t k = 0; k < m; ++k) {
                if (!is_overridden[k]) non_ov_weight_sum += raw_weights[k];
            }
            if (remaining_share > 0.0 && non_ov_weight_sum > 0.0) {
                for (std::size_t k = 0; k < m; ++k) {
                    if (!is_overridden[k]) {
                        probs[k] = remaining_share * (raw_weights[k] / non_ov_weight_sum);
                    }
                }
            }
        } else {
            probs = raw_weights;
        }

        double total_p = 0.0;
        for (double p : probs) total_p += p;
        if (!(total_p > 0.0)) {
            if (dd.mode == DemandDistributionMode::ExplicitMatrix) {
                continue;
            }
            // Fallback to uniform over reachable targets if weights degenerated to 0.
            std::fill(probs.begin(), probs.end(), 1.0 / static_cast<double>(m));
        } else {
            for (double& p : probs) p /= total_p;
        }

        DemandSourceState state;
        state.source_node = src_ep.node_id;
        state.is_external = src_ep.is_external;
        state.base_vph = base_vph;
        state.reachable_targets = std::move(targets);
        state.target_probabilities = std::move(probs);
        state.target_dist = std::discrete_distribution<std::size_t>(
            state.target_probabilities.begin(), state.target_probabilities.end());
        sources_.push_back(std::move(state));
    }
}

double DemandGenerator::evaluate_multiplier(double t_sec, bool is_external) const noexcept {
    const auto& segs = (is_external && config_.demand_profile.external_segments.has_value())
        ? *config_.demand_profile.external_segments
        : (!is_external && config_.demand_profile.internal_segments.has_value())
            ? *config_.demand_profile.internal_segments
            : config_.demand_profile.default_segments;

    for (const auto& seg : segs) {
        if (t_sec >= seg.t_start_sec && t_sec < seg.t_end_sec) {
            return eval_segment(seg, t_sec);
        }
    }
    if (!segs.empty()) {
        return eval_segment(segs.back(), t_sec);
    }
    return 1.0;
}

std::vector<SpawnRequest> DemandGenerator::step_generate(double t_sec,
                                                         double delta_t_sec,
                                                         std::mt19937_64& rng) {
    std::vector<SpawnRequest> out;
    const bool deterministic = (config_.demand_profile.generation_mode == GenerationMode::Deterministic);

    for (auto& src : sources_) {
        const double mult = evaluate_multiplier(t_sec, src.is_external);
        const double lambda = (src.base_vph * mult / 3600.0) * delta_t_sec;
        if (!(lambda > 0.0)) {
            continue;
        }

        int count = 0;
        if (deterministic) {
            src.deterministic_accumulator += lambda;
            count = static_cast<int>(std::floor(src.deterministic_accumulator + 1e-12));
            src.deterministic_accumulator -= static_cast<double>(count);
        } else {
            std::poisson_distribution<int> pois(lambda);
            count = pois(rng);
        }

        for (int k = 0; k < count; ++k) {
            const std::size_t idx = src.target_dist(rng);
            out.push_back(SpawnRequest{src.source_node, src.reachable_targets[idx]});
        }
    }

    return out;
}

}  // namespace meso
