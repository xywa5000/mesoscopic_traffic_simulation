#include "core/NetworkLoader.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace meso {
namespace {

double wrap_signed_deg(double angle) noexcept {
    double a = std::fmod(angle + 180.0, 360.0);
    if (a <= 0.0) {
        a += 360.0;
    }
    return a - 180.0;  // (-180, 180]
}

std::vector<TurnDirection> parse_lane_turn_string(const std::string& raw) {
    std::vector<TurnDirection> dirs;
    std::stringstream ss(raw);
    std::string token;
    while (std::getline(ss, token, ';')) {
        if (token.empty()) continue;
        dirs.push_back(parse_turn_token(token));
    }
    if (dirs.empty()) {
        dirs.push_back(TurnDirection::None);
    }
    return dirs;
}

bool lane_matches_exact(const std::vector<TurnDirection>& lane_dirs, TurnDirection needed) noexcept {
    for (TurnDirection d : lane_dirs) {
        if (d == TurnDirection::None || d == needed) {
            return true;
        }
    }
    return false;
}

bool lane_matches_relaxed(const std::vector<TurnDirection>& lane_dirs,
                          TurnDirection needed,
                          double signed_delta_deg) noexcept {
    for (TurnDirection d : lane_dirs) {
        if (d == TurnDirection::None || d == needed) {
            return true;
        }
        if (needed == TurnDirection::SlightLeft) {
            if (d == TurnDirection::Left || d == TurnDirection::MergeToLeft) return true;
            if (d == TurnDirection::Through && std::abs(signed_delta_deg) < 45.0) return true;
        } else if (needed == TurnDirection::SlightRight) {
            if (d == TurnDirection::Right || d == TurnDirection::MergeToRight) return true;
            if (d == TurnDirection::Through && std::abs(signed_delta_deg) < 45.0) return true;
        } else if (needed == TurnDirection::Left) {
            if (d == TurnDirection::SlightLeft || d == TurnDirection::MergeToLeft) return true;
        } else if (needed == TurnDirection::Right) {
            if (d == TurnDirection::SlightRight || d == TurnDirection::MergeToRight) return true;
        } else if (needed == TurnDirection::Through) {
            if (d == TurnDirection::SlightLeft || d == TurnDirection::SlightRight ||
                d == TurnDirection::MergeToLeft || d == TurnDirection::MergeToRight) {
                return true;
            }
        }
    }
    return false;
}

bool has_explicit_reverse_tag(const PartBSpec& part_b) noexcept {
    for (const auto& lane_dirs : part_b.lane_turns) {
        for (TurnDirection d : lane_dirs) {
            if (d == TurnDirection::Reverse) {
                return true;
            }
        }
    }
    return false;
}

LaneIndex fallback_lane_for_turn(TurnDirection dir, std::uint32_t lanes_count) noexcept {
    if (lanes_count <= 1) {
        return 0;
    }
    switch (dir) {
        case TurnDirection::Left:
        case TurnDirection::SlightLeft:
        case TurnDirection::Reverse:
        case TurnDirection::MergeToLeft:
            return 0;
        case TurnDirection::Right:
        case TurnDirection::SlightRight:
        case TurnDirection::MergeToRight:
            return static_cast<LaneIndex>(lanes_count - 1);
        case TurnDirection::Through:
        case TurnDirection::None:
            return static_cast<LaneIndex>(lanes_count / 2);
    }
    return 0;
}

std::uint32_t compute_lane_capacity(double length_m, const PhysicsConfig& physics) noexcept {
    const double raw = std::floor(length_m / physics.effective_vehicle_length_m);
    const long long cap = static_cast<long long>(raw);
    return static_cast<std::uint32_t>(std::max<long long>(physics.min_lane_capacity, cap));
}

}  // namespace

TurnDirection NetworkLoader::classify_turn(double in_edge_radial_bearing_deg,
                                           double out_edge_radial_bearing_deg) noexcept {
    // _incident_bearings stores outward radial bearing from the junction center.
    // An approaching vehicle travels in the opposite direction (+180 deg).
    const double arrival_heading = std::fmod(in_edge_radial_bearing_deg + 180.0, 360.0);
    const double delta = wrap_signed_deg(out_edge_radial_bearing_deg - arrival_heading);
    const double abs_d = std::abs(delta);

    if (abs_d <= 30.0) {
        return TurnDirection::Through;
    }
    if (abs_d > 145.0) {
        return TurnDirection::Reverse;
    }
    if (delta > 0.0) {
        return (delta <= 55.0) ? TurnDirection::SlightRight : TurnDirection::Right;
    }
    return (delta >= -55.0) ? TurnDirection::SlightLeft : TurnDirection::Left;
}

LoadedNetwork NetworkLoader::load_from_file(const std::string& path, const PhysicsConfig& physics) {
    if (!std::filesystem::exists(path)) {
        throw std::runtime_error("Network JSON file not found: " + path);
    }
    std::ifstream ifs(path);
    if (!ifs) {
        throw std::runtime_error("Cannot open network JSON file: " + path);
    }
    nlohmann::json root;
    ifs >> root;
    return load_from_json(root, physics);
}

LoadedNetwork NetworkLoader::load_from_json(const nlohmann::json& root, const PhysicsConfig& physics) {
    if (!root.is_object() || !root.contains("nodes") || !root.contains("edges")) {
        throw std::runtime_error("Network JSON must be an object containing 'nodes' and 'edges'");
    }

    RoadNetwork net;
    if (root.contains("metadata") && root.at("metadata").is_object() &&
        root.at("metadata").contains("network_name") &&
        root.at("metadata").at("network_name").is_string()) {
        net.network_name = root.at("metadata").at("network_name").get<std::string>();
    }

    const auto& j_nodes = root.at("nodes");
    const auto& j_edges = root.at("edges");
    if (!j_nodes.is_array() || !j_edges.is_array()) {
        throw std::runtime_error("'nodes' and 'edges' must be arrays");
    }

    net.nodes.resize(j_nodes.size());
    net.node_id_by_ext.reserve(j_nodes.size());

    // Pass 1: Assign dense NodeIds and basic scalar node attributes.
    for (std::size_t i = 0; i < j_nodes.size(); ++i) {
        const auto& jn = j_nodes[i];
        Node& node = net.nodes[i];
        node.id = static_cast<NodeId>(i);
        node.ext_id = jn.at("id").get<std::string>();
        if (jn.contains("map_id") && jn.at("map_id").is_string()) {
            node.map_id = jn.at("map_id").get<std::string>();
        }
        node.type = parse_node_type(jn.at("type").get<std::string>());
        node.has_traffic_lights = jn.value("has_traffic_lights", false);
        node.layer = jn.value("layer", 0);
        if (jn.contains("coords") && jn.at("coords").is_array() && jn.at("coords").size() >= 2) {
            node.lon = jn.at("coords").at(0).get<double>();
            node.lat = jn.at("coords").at(1).get<double>();
        }

        if (!net.node_id_by_ext.emplace(node.ext_id, node.id).second) {
            throw std::runtime_error("Duplicate node id in network JSON: " + node.ext_id);
        }
        if (!node.map_id.empty()) {
            net.node_id_by_map_id.emplace(node.map_id, node.id);
        }
    }

    // Pass 2: Assign dense EdgeIds and edge physical properties.
    net.edges.resize(j_edges.size());
    net.edge_id_by_ext.reserve(j_edges.size());

    for (std::size_t i = 0; i < j_edges.size(); ++i) {
        const auto& je = j_edges[i];
        Edge& edge = net.edges[i];
        edge.id = static_cast<EdgeId>(i);
        edge.ext_id = je.at("id").get<std::string>();

        const std::string from_str = je.at("from_node").get<std::string>();
        const std::string to_str = je.at("to_node").get<std::string>();
        auto from_it = net.node_id_by_ext.find(from_str);
        auto to_it = net.node_id_by_ext.find(to_str);
        if (from_it == net.node_id_by_ext.end()) {
            throw std::runtime_error("Edge '" + edge.ext_id + "' references missing from_node: " + from_str);
        }
        if (to_it == net.node_id_by_ext.end()) {
            throw std::runtime_error("Edge '" + edge.ext_id + "' references missing to_node: " + to_str);
        }
        edge.from_node = from_it->second;
        edge.to_node = to_it->second;

        edge.highway = parse_road_class(je.value("highway", std::string("other")));
        edge.speed_limit_kmh = je.at("speed_limit_kmh").get<double>();
        if (!(edge.speed_limit_kmh > 0.0)) {
            throw std::runtime_error("Edge '" + edge.ext_id + "' has non-positive speed_limit_kmh");
        }
        edge.free_speed_mps = edge.speed_limit_kmh / 3.6;
        edge.total_length_m = je.value("total_length_m", 0.0);

        const double sat_vph = physics.saturation_flow_vph(edge.highway);
        const double sat_sps = sat_vph / 3600.0;

        const auto& jpa = je.at("part_a");
        edge.part_a.length_m = jpa.at("length_m").get<double>();
        edge.part_a.lanes_count = jpa.at("lanes_count").get<std::uint32_t>();
        edge.part_a.capacity_per_lane = compute_lane_capacity(edge.part_a.length_m, physics);
        edge.part_a.sat_flow_per_lane_sps = sat_sps;
        edge.part_a.free_travel_time_sec = edge.part_a.length_m / edge.free_speed_mps;

        const auto& jpb = je.at("part_b");
        edge.part_b.length_m = jpb.at("length_m").get<double>();
        edge.part_b.lanes_count = jpb.at("lanes_count").get<std::uint32_t>();
        edge.part_b.capacity_per_lane = compute_lane_capacity(edge.part_b.length_m, physics);
        edge.part_b.sat_flow_per_lane_sps = sat_sps;
        edge.part_b.free_travel_time_sec = edge.part_b.length_m / edge.free_speed_mps;

        if (jpb.contains("lane_turns") && jpb.at("lane_turns").is_array()) {
            for (const auto& lt : jpb.at("lane_turns")) {
                edge.part_b.lane_turns.push_back(parse_lane_turn_string(lt.get<std::string>()));
            }
        }
        if (edge.part_b.lane_turns.empty()) {
            edge.part_b.lane_turns.assign(edge.part_b.lanes_count, {TurnDirection::None});
        }

        if (!net.edge_id_by_ext.emplace(edge.ext_id, edge.id).second) {
            throw std::runtime_error("Duplicate edge id in network JSON: " + edge.ext_id);
        }
    }

    // Pass 3: Resolve node edge lists, topology_clockwise, and _incident_bearings.
    for (std::size_t i = 0; i < j_nodes.size(); ++i) {
        const auto& jn = j_nodes[i];
        Node& node = net.nodes[i];

        auto map_edge_list = [&](const char* key, std::vector<EdgeId>& out) {
            if (!jn.contains(key) || !jn.at(key).is_array()) {
                throw std::runtime_error("Node '" + node.ext_id + "' missing array '" + key + "'");
            }
            out.reserve(jn.at(key).size());
            for (const auto& eid_val : jn.at(key)) {
                const std::string eid_str = eid_val.get<std::string>();
                auto it = net.edge_id_by_ext.find(eid_str);
                if (it == net.edge_id_by_ext.end()) {
                    throw std::runtime_error("Node '" + node.ext_id + "' references missing edge '" +
                                             eid_str + "' in '" + key + "'");
                }
                out.push_back(it->second);
            }
        };

        map_edge_list("incoming_edge_ids", node.incoming_edges);
        map_edge_list("outgoing_edge_ids", node.outgoing_edges);
        map_edge_list("topology_clockwise", node.topology_clockwise);

        if (jn.contains("_incident_bearings") && jn.at("_incident_bearings").is_object()) {
            const auto& jb = jn.at("_incident_bearings");
            node.incident_bearings.reserve(jb.size());
            for (const auto& [eid_str, bearing_val] : jb.items()) {
                auto it = net.edge_id_by_ext.find(eid_str);
                if (it != net.edge_id_by_ext.end()) {
                    node.incident_bearings.emplace_back(it->second, bearing_val.get<double>());
                }
            }
        }
    }

    // Pass 4: Precompute turning movements (EdgeId current -> OutgoingMovement) and repair lane_turns.
    net.movements.resize(net.edges.size());

    for (EdgeId eid = 0; eid < net.edges.size(); ++eid) {
        const Edge& e = net.edges[eid];
        const Node& v = net.nodes[e.to_node];

        // Centroids never allow transit through them.
        if (v.type == NodeType::Centroid) {
            continue;
        }

        const auto b_in_opt = v.bearing(eid);
        const bool explicit_rev = has_explicit_reverse_tag(e.part_b);
        const std::size_t out_count = v.outgoing_edges.size();

        for (EdgeId next_eid : v.outgoing_edges) {
            const Edge& e_next = net.edges[next_eid];
            const auto b_out_opt = v.bearing(next_eid);

            TurnDirection dir = TurnDirection::Through;
            double signed_delta = 0.0;
            if (b_in_opt.has_value() && b_out_opt.has_value()) {
                const double arrival_heading = std::fmod(*b_in_opt + 180.0, 360.0);
                signed_delta = wrap_signed_deg(*b_out_opt - arrival_heading);
                dir = classify_turn(*b_in_opt, *b_out_opt);
            }

            // Disallow implicit U-turns unless node is a dead-end / cul_de_sac / single-exit
            // or Part B explicitly carries a 'reverse' lane tag.
            const bool is_immediate_backtrack = (e_next.to_node == e.from_node);
            const bool allow_reverse =
                (v.type == NodeType::CulDeSac) ||
                explicit_rev ||
                (v.type != NodeType::ExternalEntry && out_count == 1);
            if ((dir == TurnDirection::Reverse || is_immediate_backtrack) && !allow_reverse) {
                continue;
            }

            std::vector<LaneIndex> allowed_lanes;
            const std::uint32_t lanes_n = e.part_b.lanes_count;
            for (std::uint32_t l = 0; l < lanes_n; ++l) {
                if (lane_matches_exact(e.part_b.lane_turns[l], dir)) {
                    allowed_lanes.push_back(static_cast<LaneIndex>(l));
                }
            }
            if (allowed_lanes.empty()) {
                for (std::uint32_t l = 0; l < lanes_n; ++l) {
                    if (lane_matches_relaxed(e.part_b.lane_turns[l], dir, signed_delta)) {
                        allowed_lanes.push_back(static_cast<LaneIndex>(l));
                    }
                }
            }
            if (allowed_lanes.empty()) {
                allowed_lanes.push_back(fallback_lane_for_turn(dir, lanes_n));
                ++net.repaired_lane_turn_count;
            }

            net.movements[eid].push_back(OutgoingMovement{
                next_eid,
                dir,
                std::move(allowed_lanes),
            });
        }
    }

    ValidationReport report = NetworkValidator::validate(net);
    if (!report.ok()) {
        std::string msg = "Network validation failed with " + std::to_string(report.errors.size()) + " error(s): ";
        msg += report.errors.front();
        throw std::runtime_error(msg);
    }

    return LoadedNetwork{std::move(net), std::move(report)};
}

}  // namespace meso
