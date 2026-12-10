#include "core/NetworkValidator.hpp"

#include <queue>
#include <unordered_set>

namespace meso {

std::vector<NodeId> NetworkValidator::reachable_targets(const RoadNetwork& network, NodeId source) {
    std::vector<NodeId> targets;
    if (source >= network.nodes.size()) {
        return targets;
    }

    const std::size_t n = network.nodes.size();
    std::vector<bool> visited(n, false);
    std::queue<EdgeId> q;

    // Seed queue with outgoing edges from source.
    for (EdgeId eid : network.nodes[source].outgoing_edges) {
        if (eid < network.edges.size()) {
            q.push(eid);
        }
    }

    // Track visited edges so turn restrictions (movements) are respected during reachability.
    std::vector<bool> visited_edge(network.edges.size(), false);
    for (EdgeId eid : network.nodes[source].outgoing_edges) {
        if (eid < network.edges.size()) {
            visited_edge[eid] = true;
        }
    }

    while (!q.empty()) {
        const EdgeId eid = q.front();
        q.pop();

        const Edge& e = network.edges[eid];
        const NodeId v_id = e.to_node;
        if (v_id >= n) {
            continue;
        }
        const Node& v = network.nodes[v_id];

        if (v_id != source && is_demand_endpoint(v.type) && !v.incoming_edges.empty() && !visited[v_id]) {
            visited[v_id] = true;
            targets.push_back(v_id);
        }

        // Centroids cannot be transited through.
        if (v.type == NodeType::Centroid) {
            continue;
        }

        for (const auto& mov : network.outgoing_movements(eid)) {
            if (mov.allowed_part_b_lanes.empty()) {
                continue;
            }
            if (mov.next_edge < network.edges.size() && !visited_edge[mov.next_edge]) {
                visited_edge[mov.next_edge] = true;
                q.push(mov.next_edge);
            }
        }
    }

    return targets;
}

ValidationReport NetworkValidator::validate(const RoadNetwork& network) {
    ValidationReport report;
    report.repaired_lane_turns = network.repaired_lane_turn_count;

    const std::size_t num_nodes = network.nodes.size();
    const std::size_t num_edges = network.edges.size();

    if (num_nodes == 0) {
        report.errors.push_back("Network contains zero nodes");
        return report;
    }
    if (num_edges == 0) {
        report.errors.push_back("Network contains zero edges");
        return report;
    }

    // 1. Check edge physical invariants and endpoint references.
    for (EdgeId eid = 0; eid < num_edges; ++eid) {
        const Edge& e = network.edges[eid];
        if (e.from_node >= num_nodes || e.to_node >= num_nodes) {
            report.errors.push_back("Edge '" + e.ext_id + "' has out-of-range node reference");
            continue;
        }
        if (!(e.speed_limit_kmh > 0.0) || !(e.free_speed_mps > 0.0)) {
            report.errors.push_back("Edge '" + e.ext_id + "' must have speed_limit_kmh > 0");
        }
        if (e.part_a.lanes_count < 1 || e.part_a.length_m < 0.0 || e.part_a.capacity_per_lane < 1) {
            report.errors.push_back("Edge '" + e.ext_id + "' has invalid Part A parameters");
        }
        if (e.part_b.lanes_count < 1 || !(e.part_b.length_m > 0.0) || e.part_b.capacity_per_lane < 1) {
            report.errors.push_back("Edge '" + e.ext_id + "' has invalid Part B parameters");
        }
        if (e.part_b.lane_turns.size() != e.part_b.lanes_count) {
            report.errors.push_back("Edge '" + e.ext_id + "' part_b.lane_turns size mismatch");
        }
        for (const auto& mov : network.outgoing_movements(eid)) {
            if (mov.next_edge >= num_edges) {
                report.errors.push_back("Edge '" + e.ext_id + "' movement points to invalid edge");
            } else if (mov.allowed_part_b_lanes.empty()) {
                report.errors.push_back("Edge '" + e.ext_id + "' movement to '" +
                                        network.edges[mov.next_edge].ext_id +
                                        "' has empty allowed_part_b_lanes");
            }
        }
    }

    // 2. Check node adjacency references & demand endpoint degrees.
    for (NodeId nid = 0; nid < num_nodes; ++nid) {
        const Node& node = network.nodes[nid];
        for (EdgeId eid : node.incoming_edges) {
            if (eid >= num_edges || network.edges[eid].to_node != nid) {
                report.errors.push_back("Node '" + node.ext_id + "' incoming_edges mismatch");
                break;
            }
        }
        for (EdgeId eid : node.outgoing_edges) {
            if (eid >= num_edges || network.edges[eid].from_node != nid) {
                report.errors.push_back("Node '" + node.ext_id + "' outgoing_edges mismatch");
                break;
            }
        }
        for (EdgeId eid : node.topology_clockwise) {
            if (eid >= num_edges) {
                report.errors.push_back("Node '" + node.ext_id + "' topology_clockwise invalid edge");
                break;
            }
        }

        if (is_demand_endpoint(node.type)) {
            const std::size_t in_deg = node.incoming_edges.size();
            const std::size_t out_deg = node.outgoing_edges.size();
            const std::string tag = node.map_id.empty() ? node.ext_id : (node.ext_id + " (" + node.map_id + ")");

            if (in_deg == 0) {
                report.zero_in_degree_endpoints.push_back(nid);
                report.warnings.push_back("Endpoint " + tag + " has in_degree == 0 (excluded as target)");
            }
            if (out_deg == 0) {
                report.zero_out_degree_endpoints.push_back(nid);
                report.warnings.push_back("Endpoint " + tag + " has out_degree == 0 (excluded as source)");
            }
            if (node.type == NodeType::ExternalEntry && (in_deg > 1 || out_deg > 1)) {
                report.multi_degree_external_entries.push_back(nid);
                report.warnings.push_back("External entry " + tag + " has degree > 1 (in=" +
                                          std::to_string(in_deg) + ", out=" + std::to_string(out_deg) + ")");
            }
        }
    }

    if (!report.ok()) {
        return report;
    }

    // 3. Reachability without centroid transit for active sources.
    for (NodeId nid = 0; nid < num_nodes; ++nid) {
        const Node& node = network.nodes[nid];
        if (!is_demand_endpoint(node.type) || node.outgoing_edges.empty()) {
            continue;
        }
        auto targets = reachable_targets(network, nid);
        if (targets.empty()) {
            report.sources_without_reachable_targets.push_back(nid);
            const std::string tag = node.map_id.empty() ? node.ext_id : (node.ext_id + " (" + node.map_id + ")");
            report.warnings.push_back("Source " + tag + " has no reachable demand targets without centroid transit");
        }
    }

    return report;
}

}  // namespace meso
