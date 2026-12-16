#include "core/SignalPlanner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>
#include <unordered_map>

namespace meso {
namespace {

double norm_360(double deg) noexcept {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

double angular_diff_abs(double a, double b) noexcept {
    const double d = std::abs(norm_360(a) - norm_360(b));
    return std::min(d, 360.0 - d);
}

/// Computes right-hand-traffic radial port angles on [0, 360) for a movement (in -> out).
/// Incoming vehicle rides on the counter-clockwise side when viewed outward from center;
/// outgoing vehicle rides on the clockwise side when viewed outward from center.
std::pair<double, double> movement_ports(const RoadNetwork& network,
                                         const Node& node,
                                         EdgeId in_edge,
                                         EdgeId out_edge) noexcept {
    const double b_in = node.bearing(in_edge).value_or(0.0);
    const double b_out = node.bearing(out_edge).value_or(0.0);

    // If incoming and outgoing edges belong to the same street arm (within 15 deg),
    // keep incoming slightly counter-clockwise of outgoing around their midpoint.
    const Edge& ei = network.edges[in_edge];
    const Edge& eo = network.edges[out_edge];
    const bool same_arm = (ei.from_node == eo.to_node) || (angular_diff_abs(b_in, b_out) < 15.0);

    constexpr double eps = 0.05;
    if (same_arm && angular_diff_abs(b_in, b_out) < 15.0) {
        // Compute circular midpoint
        double diff = std::fmod(b_out - b_in + 540.0, 360.0) - 180.0;
        double mid = norm_360(b_in + 0.5 * diff);
        return {norm_360(mid - eps), norm_360(mid + eps)};
    }
    return {norm_360(b_in - eps), norm_360(b_out + eps)};
}

/// Returns true iff chords (u1, v1) and (u2, v2) strictly alternate around the circle.
bool chords_cross(double u1, double v1, double u2, double v2) noexcept {
    // Check if u2 and v2 lie on opposite sides of the directed arc u1 -> v1.
    auto in_arc = [](double a, double b, double x) noexcept -> bool {
        // Strictly inside clockwise arc from a to b.
        const double ab = norm_360(b - a);
        const double ax = norm_360(x - a);
        return ax > 1e-7 && ax < ab - 1e-7;
    };
    const bool u2_in = in_arc(u1, v1, u2);
    const bool v2_in = in_arc(u1, v1, v2);
    // Crosses iff exactly one endpoint of chord 2 lies strictly inside arc (u1, v1)
    // and neither endpoint coincides with u1 or v1.
    auto same_pt = [](double p, double q) noexcept {
        return angular_diff_abs(p, q) <= 1e-7;
    };
    if (same_pt(u1, u2) || same_pt(u1, v2) || same_pt(v1, u2) || same_pt(v1, v2)) {
        return false;
    }
    return u2_in != v2_in;
}

/// DSATUR greedy graph coloring; returns color per vertex and total colors used.
std::pair<std::vector<int>, int> dsatur_coloring(const std::vector<std::vector<int>>& adj,
                                                 const std::vector<double>& weights) {
    const std::size_t n = adj.size();
    std::vector<int> color(n, -1);
    if (n == 0) return {color, 0};

    std::vector<int> sat_deg(n, 0);
    std::vector<std::vector<bool>> used_colors_adj(n, std::vector<bool>(n, false));
    int max_color = -1;

    for (std::size_t step = 0; step < n; ++step) {
        // Pick uncolored vertex with highest saturation degree, breaking ties by graph degree then weight.
        std::size_t best_v = 0;
        bool found = false;
        for (std::size_t v = 0; v < n; ++v) {
            if (color[v] != -1) continue;
            if (!found ||
                sat_deg[v] > sat_deg[best_v] ||
                (sat_deg[v] == sat_deg[best_v] && adj[v].size() > adj[best_v].size()) ||
                (sat_deg[v] == sat_deg[best_v] && adj[v].size() == adj[best_v].size() &&
                 weights[v] > weights[best_v])) {
                best_v = v;
                found = true;
            }
        }

        int c = 0;
        while (used_colors_adj[best_v][static_cast<std::size_t>(c)]) {
            ++c;
        }
        color[best_v] = c;
        if (c > max_color) max_color = c;

        for (int u_int : adj[best_v]) {
            const auto u = static_cast<std::size_t>(u_int);
            if (!used_colors_adj[u][static_cast<std::size_t>(c)]) {
                used_colors_adj[u][static_cast<std::size_t>(c)] = true;
                ++sat_deg[u];
            }
        }
    }

    return {color, max_color + 1};
}

/// Exact branch-and-bound k-coloring check (bounded by node budget for large intersections).
bool try_exact_k_coloring(const std::vector<std::vector<int>>& adj,
                          const std::vector<int>& order,
                          std::size_t pos,
                          int k,
                          int used_colors,
                          std::vector<int>& color,
                          std::size_t& budget) {
    if (pos == order.size()) {
        return true;
    }
    if (budget == 0) {
        return false;
    }
    --budget;

    const int v = order[pos];
    std::vector<bool> forbidden(static_cast<std::size_t>(k), false);
    for (int u : adj[static_cast<std::size_t>(v)]) {
        if (color[static_cast<std::size_t>(u)] != -1) {
            forbidden[static_cast<std::size_t>(color[static_cast<std::size_t>(u)])] = true;
        }
    }

    // Symmetry breaking: only try already-used colors plus at most one fresh color.
    const int limit = std::min(k, used_colors + 1);
    for (int c = 0; c < limit; ++c) {
        if (forbidden[static_cast<std::size_t>(c)]) continue;
        color[static_cast<std::size_t>(v)] = c;
        const int next_used = std::max(used_colors, c + 1);
        if (try_exact_k_coloring(adj, order, pos + 1, k, next_used, color, budget)) {
            return true;
        }
        color[static_cast<std::size_t>(v)] = -1;
    }
    return false;
}

std::pair<std::vector<int>, int> optimal_coloring(const std::vector<std::vector<int>>& adj,
                                                  const std::vector<double>& weights) {
    auto [best_color, best_k] = dsatur_coloring(adj, weights);
    if (best_k <= 2 || adj.size() <= 2) {
        return {best_color, best_k};
    }

    // Order vertices by descending degree for fast pruning.
    std::vector<int> order(adj.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        return adj[static_cast<std::size_t>(a)].size() > adj[static_cast<std::size_t>(b)].size();
    });

    // Try reducing k down from best_k - 1 until impossible or budget exhausted.
    for (int target_k = best_k - 1; target_k >= 2; --target_k) {
        std::vector<int> trial(adj.size(), -1);
        std::size_t budget = 100000;
        if (try_exact_k_coloring(adj, order, 0, target_k, 0, trial, budget)) {
            best_color = std::move(trial);
            best_k = target_k;
        } else {
            break;
        }
    }
    return {best_color, best_k};
}

/// Allocates phase green durations proportionally to priority weights, enforcing min_green_sec.
std::vector<double> allocate_greens(const std::vector<double>& weights,
                                    double total_green_sec,
                                    double min_green_sec) {
    const std::size_t k = weights.size();
    std::vector<double> greens(k, min_green_sec);
    if (k == 0) return greens;
    if (k == 1) {
        greens[0] = total_green_sec;
        return greens;
    }

    // Iterative water-filling / clamping so non-clamped phases receive exact proportional share.
    std::vector<bool> fixed(k, false);
    double remaining_budget = total_green_sec;
    while (true) {
        double active_weight = 0.0;
        for (std::size_t i = 0; i < k; ++i) {
            if (!fixed[i]) active_weight += weights[i];
        }
        if (active_weight <= 0.0) {
            const std::size_t free_count = static_cast<std::size_t>(
                std::count(fixed.begin(), fixed.end(), false));
            if (free_count > 0) {
                const double eq = remaining_budget / static_cast<double>(free_count);
                for (std::size_t i = 0; i < k; ++i) {
                    if (!fixed[i]) greens[i] = eq;
                }
            }
            break;
        }

        bool clamped_any = false;
        for (std::size_t i = 0; i < k; ++i) {
            if (fixed[i]) continue;
            const double share = remaining_budget * (weights[i] / active_weight);
            if (share < min_green_sec - 1e-9) {
                greens[i] = min_green_sec;
                remaining_budget -= min_green_sec;
                fixed[i] = true;
                clamped_any = true;
            }
        }
        if (!clamped_any) {
            for (std::size_t i = 0; i < k; ++i) {
                if (!fixed[i]) {
                    greens[i] = remaining_budget * (weights[i] / active_weight);
                }
            }
            break;
        }
    }
    return greens;
}

}  // namespace

int NodeSignalPlan::active_phase_at(double t_sec) const noexcept {
    if (phases.empty() || !(cycle_sec > 0.0)) {
        return -1;
    }
    if (phases.size() == 1) {
        return 0;
    }
    double t = std::fmod(t_sec, cycle_sec);
    if (t < 0.0) t += cycle_sec;

    for (std::size_t i = 0; i < phases.size(); ++i) {
        if (t >= phases[i].green_start_sec && t < phases[i].green_end_sec) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

bool NodeSignalPlan::is_green(EdgeId in_edge, EdgeId out_edge, double t_sec) const noexcept {
    const int active = active_phase_at(t_sec);
    if (active < 0) {
        return false;
    }
    for (const auto& [ie, oe, ph] : movement_to_phase) {
        if (ie == in_edge && oe == out_edge) {
            return static_cast<int>(ph) == active;
        }
    }
    return false;
}

bool SignalPlanner::movements_conflict(const RoadNetwork& network,
                                       const Node& node,
                                       EdgeId in1,
                                       EdgeId out1,
                                       EdgeId in2,
                                       EdgeId out2) noexcept {
    // Identical movement trivially does not conflict with itself.
    if (in1 == in2 && out1 == out2) {
        return false;
    }
    // Diverging movements from the same approach edge do not conflict with each other.
    if (in1 == in2) {
        return false;
    }
    // Merging movements from different approaches into the same outgoing edge conflict.
    if (out1 == out2) {
        return true;
    }

    const auto [u1, v1] = movement_ports(network, node, in1, out1);
    const auto [u2, v2] = movement_ports(network, node, in2, out2);

    // If two distinct approaches share nearly identical entry or exit port angle, treat as conflicting.
    if (angular_diff_abs(u1, u2) < 1.0 || angular_diff_abs(v1, v2) < 1.0) {
        return true;
    }

    return chords_cross(u1, v1, u2, v2);
}

NodeSignalPlan SignalPlanner::plan_node(const RoadNetwork& network,
                                        NodeId node_id,
                                        const SignalConfig& config,
                                        std::vector<std::string>& warnings_out) {
    NodeSignalPlan plan;
    plan.node_id = node_id;
    plan.cycle_sec = config.cycle_sec;

    const Node& node = network.nodes[node_id];

    struct MovItem {
        EdgeId in_edge;
        EdgeId out_edge;
        double weight;
    };
    auto compute_mov_weight = [](const Edge& in_e, const OutgoingMovement& mov) noexcept {
        const int prio = road_class_priority(in_e.highway);
        const double road_w = std::pow(1.0 + static_cast<double>(prio), 2.0) / 3.0;
        const double lanes_w = static_cast<double>(std::max<std::uint32_t>(1, in_e.part_b.lanes_count));
        const bool is_main_dir = (mov.turn == TurnDirection::Through ||
                                  mov.turn == TurnDirection::SlightLeft ||
                                  mov.turn == TurnDirection::SlightRight);
        const double dir_w = is_main_dir ? 1.5 : 0.85;
        return road_w * lanes_w * dir_w;
    };

    std::vector<MovItem> items;
    for (EdgeId in_eid : node.incoming_edges) {
        const Edge& in_e = network.edges[in_eid];
        for (const auto& mov : network.outgoing_movements(in_eid)) {
            items.push_back(MovItem{in_eid, mov.next_edge, compute_mov_weight(in_e, mov)});
        }
    }

    if (items.empty()) {
        warnings_out.push_back("Signalized node '" + node.ext_id + "' has 0 legal movements");
        return plan;
    }

    const std::size_t m = items.size();
    std::vector<std::vector<int>> adj(m);
    std::vector<double> weights(m);
    for (std::size_t i = 0; i < m; ++i) {
        weights[i] = items[i].weight;
        for (std::size_t j = i + 1; j < m; ++j) {
            if (movements_conflict(network, node,
                                   items[i].in_edge, items[i].out_edge,
                                   items[j].in_edge, items[j].out_edge)) {
                adj[i].push_back(static_cast<int>(j));
                adj[j].push_back(static_cast<int>(i));
            }
        }
    }

    auto [color, num_phases] = optimal_coloring(adj, weights);

    plan.phases.resize(static_cast<std::size_t>(num_phases));
    std::vector<double> phase_weights(static_cast<std::size_t>(num_phases), 0.0);

    for (std::size_t i = 0; i < m; ++i) {
        const auto ph = static_cast<std::size_t>(color[i]);
        plan.phases[ph].movements.emplace_back(items[i].in_edge, items[i].out_edge);
        // Phase priority is the max road hierarchy weight among movements served in that phase.
        phase_weights[ph] = std::max(phase_weights[ph], items[i].weight);
        plan.movement_to_phase.emplace_back(items[i].in_edge, items[i].out_edge,
                                            static_cast<std::uint16_t>(ph));
    }

    if (num_phases == 1) {
        // All movements are mutually compatible; 100% continuous green without all-red gaps.
        plan.phases[0].green_start_sec = 0.0;
        plan.phases[0].green_end_sec = config.cycle_sec;
        plan.phases[0].priority_weight = phase_weights[0];
        return plan;
    }

    const double total_all_red = static_cast<double>(num_phases) * config.all_red_sec;
    const double min_required_cycle =
        static_cast<double>(num_phases) * (config.min_green_sec + config.all_red_sec);

    if (min_required_cycle > config.cycle_sec + 1e-9) {
        plan.cycle_sec = min_required_cycle;
        plan.cycle_extended = true;
        warnings_out.push_back(
            "Signalized node '" + node.ext_id + "' requires " + std::to_string(num_phases) +
            " phases; extending cycle_sec from " + std::to_string(config.cycle_sec) +
            " to " + std::to_string(plan.cycle_sec));
    }

    const double total_green = plan.cycle_sec - total_all_red;
    const auto greens = allocate_greens(phase_weights, total_green, config.min_green_sec);

    double cursor = 0.0;
    for (int ph = 0; ph < num_phases; ++ph) {
        const auto idx = static_cast<std::size_t>(ph);
        plan.phases[idx].priority_weight = phase_weights[idx];
        plan.phases[idx].green_start_sec = cursor;
        plan.phases[idx].green_end_sec = cursor + greens[idx];
        cursor = plan.phases[idx].green_end_sec + config.all_red_sec;
    }

    return plan;
}

SignalPlanSet SignalPlanner::plan_all(const RoadNetwork& network, const SignalConfig& config) {
    SignalPlanSet set;
    set.node_plan_index.assign(network.nodes.size(), -1);

    for (NodeId nid = 0; nid < network.nodes.size(); ++nid) {
        if (!network.nodes[nid].has_traffic_lights) {
            continue;
        }
        NodeSignalPlan plan = plan_node(network, nid, config, set.warnings);
        set.node_plan_index[nid] = static_cast<std::int32_t>(set.plans.size());
        set.plans.push_back(std::move(plan));
    }
    return set;
}

}  // namespace meso
