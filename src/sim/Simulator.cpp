#include "sim/Simulator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <utility>

namespace meso {
namespace {

std::optional<LaneIndex> pick_least_loaded_lane(const std::vector<LaneQueue>& lanes) noexcept {
    std::optional<LaneIndex> best;
    std::uint32_t best_size = std::numeric_limits<std::uint32_t>::max();
    double best_ratio = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < lanes.size(); ++i) {
        const LaneQueue& lq = lanes[i];
        if (!lq.can_accept()) continue;
        const std::uint32_t sz = lq.size();
        const double ratio = lq.load_ratio();
        if (!best.has_value() || sz < best_size ||
            (sz == best_size && ratio < best_ratio - 1e-12)) {
            best = static_cast<LaneIndex>(i);
            best_size = sz;
            best_ratio = ratio;
        }
    }
    return best;
}

std::optional<LaneIndex> pick_least_loaded_allowed_lane(
    const std::vector<LaneQueue>& lanes,
    const std::vector<LaneIndex>& allowed) noexcept {
    std::optional<LaneIndex> best;
    std::uint32_t best_size = std::numeric_limits<std::uint32_t>::max();
    double best_ratio = std::numeric_limits<double>::infinity();

    for (LaneIndex idx : allowed) {
        if (idx >= lanes.size()) continue;
        const LaneQueue& lq = lanes[idx];
        if (!lq.can_accept()) continue;
        const std::uint32_t sz = lq.size();
        const double ratio = lq.load_ratio();
        if (!best.has_value() || sz < best_size ||
            (sz == best_size && ratio < best_ratio - 1e-12)) {
            best = idx;
            best_size = sz;
            best_ratio = ratio;
        }
    }
    return best;
}

bool lane_has_any_green(const RoadNetwork& network,
                        const NodeSignalPlan& plan,
                        EdgeId in_eid,
                        LaneIndex lane_idx,
                        double t) noexcept {
    for (const auto& mov : network.outgoing_movements(in_eid)) {
        const auto& allowed = mov.allowed_part_b_lanes;
        if (std::find(allowed.begin(), allowed.end(), lane_idx) != allowed.end()) {
            if (plan.is_green(in_eid, mov.next_edge, t)) {
                return true;
            }
        }
    }
    return false;
}

struct RevQueueItem {
    double dist;
    EdgeId edge;

    bool operator>(const RevQueueItem& other) const noexcept {
        if (dist != other.dist) return dist > other.dist;
        return edge > other.edge;
    }
};

}  // namespace

Simulator::Simulator(const RoadNetwork& network,
                     const SignalPlanSet& signal_plans,
                     ScenarioConfig config,
                     DemandGenerator demand_gen,
                     std::unique_ptr<IRouter> router)
    : network_(network),
      signal_plans_(signal_plans),
      config_(std::move(config)),
      demand_gen_(std::move(demand_gen)),
      router_(std::move(router)),
      rng_(config_.simulation.seed) {
    state_.init(network_, static_cast<std::size_t>(config_.intersections.priority_history_window_n));
    metrics_.init(network_, config_);
    init_dynamic_routing();
}

void Simulator::init_dynamic_routing() {
    const std::size_t num_edges = network_.edges.size();
    rev_adj_.assign(num_edges, {});
    current_edge_costs_.assign(num_edges, 1e-6);
    for (EdgeId eid = 0; eid < num_edges; ++eid) {
        current_edge_costs_[eid] = std::max(1e-6, network_.edges[eid].free_travel_time_sec());
        for (const auto& mov : network_.outgoing_movements(eid)) {
            if (mov.allowed_part_b_lanes.empty()) continue;
            if (mov.next_edge < num_edges) {
                rev_adj_[mov.next_edge].push_back(eid);
            }
        }
    }
    r_dist_.assign(num_edges, std::numeric_limits<double>::infinity());
    r_seen_.assign(num_edges, 0);
    r_closed_.assign(num_edges, 0);
    r_stamp_ = 0;
    last_costs_t_ = -1e18;
    dynamic_tables_.clear();
}

void Simulator::refresh_edge_costs(double t) {
    const double interval = config_.routing.reroute_interval_sec;
    const bool fresh = (last_costs_t_ >= 0.0) &&
                       ((interval > 0.0) ? (t < last_costs_t_ + interval - 1e-9)
                                         : (std::abs(t - last_costs_t_) < 1e-12));
    if (fresh) {
        return;
    }

    last_costs_t_ = t;
    const std::size_t num_edges = network_.edges.size();
    for (std::size_t eid = 0; eid < num_edges; ++eid) {
        const Edge& e = network_.edges[eid];
        const EdgeQueues& eq = state_.edge_queues[eid];
        const std::uint32_t occ_a = eq.part_a_occupancy();
        const std::uint32_t occ_b = eq.part_b_occupancy();
        const std::uint32_t occ = occ_a + occ_b;
        const double t_free = e.free_travel_time_sec();

        if (occ == 0) {
            current_edge_costs_[eid] = std::max(1e-6, t_free);
            continue;
        }

        const std::uint32_t cap_a = e.part_a.lanes_count * e.part_a.capacity_per_lane;
        const std::uint32_t cap_b = e.part_b.lanes_count * e.part_b.capacity_per_lane;
        const double total_cap = static_cast<double>(std::max<std::uint32_t>(1, cap_a + cap_b));
        const double load = static_cast<double>(occ) / total_cap;

        const double sig_factor =
            (signal_plans_.get_plan(e.to_node) != nullptr && e.highway != RoadClass::Connector)
                ? 0.35
                : 1.0;
        const double eff_sps = std::max(
            0.05,
            static_cast<double>(std::max<std::uint32_t>(1, e.part_b.lanes_count)) *
                e.part_b.sat_flow_per_lane_sps * sig_factor);
        const double queue_delay = static_cast<double>(occ) / eff_sps;

        double head_dwell = 0.0;
        for (const auto& lq : eq.part_a) {
            if (!lq.empty()) {
                head_dwell = std::max(head_dwell, t - state_.vehicles[lq.front().vehicle_slot].t_enter_edge);
            }
        }
        for (const auto& lq : eq.part_b) {
            if (!lq.empty()) {
                head_dwell = std::max(head_dwell, t - state_.vehicles[lq.front().vehicle_slot].t_enter_edge);
            }
        }

        double spill_penalty = 0.0;
        if (load > 0.70) {
            const double excess = (load - 0.70) / 0.30;
            spill_penalty = 120.0 * excess * excess;
        }
        if (cap_a > 0 && occ_a >= cap_a) {
            spill_penalty += 240.0;
        }

        current_edge_costs_[eid] = std::max(1e-6, std::max(t_free, head_dwell) + queue_delay + spill_penalty);
    }
}

const Simulator::DynamicTargetTable& Simulator::get_or_update_target_table(NodeId target, double t) {
    refresh_edge_costs(t);

    DynamicTargetTable& table = dynamic_tables_[target];
    const double interval = config_.routing.reroute_interval_sec;
    const bool fresh = (table.computed_at_t >= 0.0) &&
                       ((interval > 0.0) ? (t < table.computed_at_t + interval - 1e-9)
                                         : (std::abs(t - table.computed_at_t) < 1e-12));
    if (fresh) {
        return table;
    }

    const std::size_t num_edges = network_.edges.size();
    table.next_edge.assign(num_edges, INVALID_EDGE_ID);
    table.dist.assign(num_edges, std::numeric_limits<double>::infinity());

    ++r_stamp_;
    if (r_stamp_ == 0) {
        std::fill(r_seen_.begin(), r_seen_.end(), 0);
        std::fill(r_closed_.begin(), r_closed_.end(), 0);
        r_stamp_ = 1;
    }

    std::priority_queue<RevQueueItem, std::vector<RevQueueItem>, std::greater<RevQueueItem>> pq;
    if (target < network_.nodes.size()) {
        for (EdgeId eid : network_.nodes[target].incoming_edges) {
            if (eid >= num_edges) continue;
            const double c = current_edge_costs_[eid];
            r_seen_[eid] = r_stamp_;
            r_dist_[eid] = c;
            table.dist[eid] = c;
            table.next_edge[eid] = INVALID_EDGE_ID;
            pq.push(RevQueueItem{c, eid});
        }
    }

    while (!pq.empty()) {
        const RevQueueItem top = pq.top();
        pq.pop();

        const EdgeId eid = top.edge;
        if (r_closed_[eid] == r_stamp_) {
            continue;
        }
        r_closed_[eid] = r_stamp_;

        for (EdgeId prev_eid : rev_adj_[eid]) {
            if (r_closed_[prev_eid] == r_stamp_) {
                continue;
            }
            const Edge& prev_e = network_.edges[prev_eid];
            // Hard rule: never transit through intermediate Centroid nodes.
            if (network_.nodes[prev_e.to_node].type == NodeType::Centroid) {
                continue;
            }

            const double cand = top.dist + current_edge_costs_[prev_eid];
            if (r_seen_[prev_eid] != r_stamp_ || cand < r_dist_[prev_eid]) {
                r_seen_[prev_eid] = r_stamp_;
                r_dist_[prev_eid] = cand;
                table.dist[prev_eid] = cand;
                table.next_edge[prev_eid] = eid;
                pq.push(RevQueueItem{cand, prev_eid});
            }
        }
    }

    table.computed_at_t = t;
    return table;
}

bool Simulator::build_dynamic_suffix(const DynamicTargetTable& table,
                                     EdgeId start_next_edge,
                                     NodeId target,
                                     const std::vector<EdgeId>& visited_prefix,
                                     std::size_t prefix_len,
                                     std::vector<EdgeId>& out_suffix) const {
    out_suffix.clear();
    const std::size_t num_edges = network_.edges.size();
    EdgeId cur = start_next_edge;

    while (cur != INVALID_EDGE_ID) {
        if (cur >= num_edges || out_suffix.size() >= num_edges) {
            return false;
        }
        for (std::size_t i = 0; i < prefix_len; ++i) {
            if (visited_prefix[i] == cur) {
                return false;
            }
        }
        for (EdgeId seen_e : out_suffix) {
            if (seen_e == cur) {
                return false;
            }
        }

        out_suffix.push_back(cur);
        const NodeId to_nid = network_.edges[cur].to_node;
        if (to_nid == target) {
            return true;
        }
        if (network_.nodes[to_nid].type == NodeType::Centroid) {
            return false;
        }
        cur = table.next_edge[cur];
    }
    return false;
}

void Simulator::reroute_vehicle_at_part_a(Vehicle& veh, EdgeId current_eid, double t) {
    if (veh.route_index + 1 >= veh.path.size()) {
        return;
    }

    const DynamicTargetTable& table = get_or_update_target_table(veh.target, t);
    const EdgeId cur_next = veh.path[veh.route_index + 1];
    const EdgeId best_next = (current_eid < table.next_edge.size()) ? table.next_edge[current_eid] : INVALID_EDGE_ID;

    if (best_next == INVALID_EDGE_ID || best_next == cur_next) {
        return;
    }
    if (network_.find_movement(current_eid, best_next) == nullptr) {
        return;
    }

    double cur_rem_cost = 0.0;
    for (std::size_t i = static_cast<std::size_t>(veh.route_index) + 1; i < veh.path.size(); ++i) {
        const EdgeId eid = veh.path[i];
        cur_rem_cost += (eid < current_edge_costs_.size()) ? current_edge_costs_[eid] : 0.0;
    }

    const double new_rem_cost = (best_next < table.dist.size())
        ? table.dist[best_next]
        : std::numeric_limits<double>::infinity();

    // Hysteresis prevents route oscillation on nearly tied paths.
    if (!(new_rem_cost + std::max(2.0, 0.05 * cur_rem_cost) < cur_rem_cost)) {
        return;
    }

    std::vector<EdgeId> suffix;
    if (!build_dynamic_suffix(table, best_next, veh.target, veh.path,
                              static_cast<std::size_t>(veh.route_index) + 1, suffix)) {
        return;
    }

    veh.path.resize(static_cast<std::size_t>(veh.route_index) + 1);
    veh.path.insert(veh.path.end(), suffix.begin(), suffix.end());
}

bool Simulator::inject_vehicle(NodeId source, NodeId target) {
    RouteResult route = router_->compute_route(source, target);
    if (!route.found || route.path.empty()) {
        return false;
    }

    const double t = state_.t_current;
    if (config_.routing.dynamic_rerouting && source < network_.nodes.size()) {
        const DynamicTargetTable& table = get_or_update_target_table(target, t);
        double cur_cost = 0.0;
        for (EdgeId eid : route.path) {
            cur_cost += (eid < current_edge_costs_.size()) ? current_edge_costs_[eid] : 0.0;
        }
        EdgeId best_e0 = INVALID_EDGE_ID;
        double best_cost = std::numeric_limits<double>::infinity();
        for (EdgeId e0 : network_.nodes[source].outgoing_edges) {
            if (e0 < table.dist.size() && table.dist[e0] < best_cost) {
                best_cost = table.dist[e0];
                best_e0 = e0;
            }
        }
        if (best_e0 != INVALID_EDGE_ID && best_e0 != route.path[0] &&
            best_cost + std::max(2.0, 0.05 * cur_cost) < cur_cost) {
            const std::vector<EdgeId> empty_prefix;
            std::vector<EdgeId> dyn_path;
            if (build_dynamic_suffix(table, best_e0, target, empty_prefix, 0, dyn_path) && !dyn_path.empty()) {
                route.path = std::move(dyn_path);
            }
        }
    }

    Vehicle v;
    v.source = source;
    v.target = target;
    v.path = std::move(route.path);
    v.route_index = 0;
    v.t_spawn = t;
    v.t_theoretical = route.t_theoretical;

    const std::uint32_t slot = state_.allocate_vehicle_slot(std::move(v));
    const Vehicle& stored = state_.vehicles[slot];
    metrics_.record_spawn(t, stored.id, source, target, stored.t_theoretical);
    state_.source_buffers[source].push_back(slot);
    return true;
}

void Simulator::step_demand_and_buffers(double t, double delta_t) {
    auto spawns = demand_gen_.step_generate(t, delta_t, rng_);
    for (const auto& req : spawns) {
        inject_vehicle(req.source, req.target);
    }

    for (NodeId nid = 0; nid < state_.source_buffers.size(); ++nid) {
        auto& buf = state_.source_buffers[nid];
        while (!buf.empty()) {
            const std::uint32_t slot = buf.front();
            Vehicle& veh = state_.vehicles[slot];
            const EdgeId e0 = veh.path[0];
            auto& eq = state_.edge_queues[e0];

            const auto dest_lane = pick_least_loaded_lane(eq.part_a);
            if (!dest_lane.has_value()) {
                break;
            }

            buf.pop_front();
            veh.t_enter_edge = t;
            const double t_ready = t + network_.edges[e0].part_a.free_travel_time_sec;
            eq.part_a[*dest_lane].push(slot, t_ready);
            metrics_.record_move(t, veh.id, "SOURCE", "PART_A", e0, *dest_lane);
        }
    }
}

void Simulator::step_update_accumulators(double t, double delta_t) {
    const double base_cap = config_.physics.accumulator_max_cap;

    for (EdgeId eid = 0; eid < network_.edges.size(); ++eid) {
        const Edge& e = network_.edges[eid];
        auto& eq = state_.edge_queues[eid];

        // Part A: always unrestricted saturation charging.
        const double q_a = e.part_a.sat_flow_per_lane_sps;
        const double max_a = std::max(base_cap, q_a * delta_t);
        for (auto& lq : eq.part_a) {
            lq.accumulator = std::min(max_a, lq.accumulator + q_a * delta_t);
        }

        // Part B: depends on whether downstream node is signalized.
        const double q_b = e.part_b.sat_flow_per_lane_sps;
        const double max_b = std::max(base_cap, q_b * delta_t);
        const NodeSignalPlan* plan = signal_plans_.get_plan(e.to_node);

        if (plan == nullptr) {
            for (auto& lq : eq.part_b) {
                lq.accumulator = std::min(max_b, lq.accumulator + q_b * delta_t);
            }
        } else {
            for (std::size_t l = 0; l < eq.part_b.size(); ++l) {
                auto& lq = eq.part_b[l];
                bool green = false;
                if (!lq.empty()) {
                    const Vehicle& fv = state_.vehicles[lq.front().vehicle_slot];
                    if (e.to_node == fv.target || fv.route_index + 1 >= fv.path.size()) {
                        green = true;
                    } else {
                        const EdgeId next_e = fv.path[fv.route_index + 1];
                        green = plan->is_green(eid, next_e, t);
                    }
                } else {
                    green = lane_has_any_green(
                        network_, *plan, eid, static_cast<LaneIndex>(l), t);
                }

                if (green) {
                    lq.accumulator = std::min(max_b, lq.accumulator + q_b * delta_t);
                } else {
                    lq.accumulator = 0.0;
                }
            }
        }
    }
}

bool Simulator::try_move_part_b_to_next(double t, EdgeId in_eid, LaneIndex b_lane_idx) {
    LaneQueue& lq = state_.edge_queues[in_eid].part_b[b_lane_idx];
    if (lq.accumulator < 1.0 - 1e-9 || !lq.front_ready(t)) {
        return false;
    }

    const std::uint32_t slot = lq.front().vehicle_slot;
    Vehicle& veh = state_.vehicles[slot];
    const Edge& in_edge = network_.edges[in_eid];

    // Check if vehicle reaches its target node.
    if (in_edge.to_node == veh.target || veh.route_index + 1 >= veh.path.size()) {
        lq.pop();
        lq.accumulator -= 1.0;
        if (lq.accumulator < 0.0) lq.accumulator = 0.0;

        metrics_.record_edge_exit(t, in_eid, t - veh.t_enter_edge);
        metrics_.record_arrival(t, veh.id, veh.source, veh.target,
                                veh.t_spawn, t - veh.t_spawn, veh.t_theoretical);
        state_.release_vehicle_slot(slot);
        return true;
    }

    const EdgeId next_eid = veh.path[veh.route_index + 1];
    auto& next_eq = state_.edge_queues[next_eid];
    const auto dest_lane = pick_least_loaded_lane(next_eq.part_a);
    if (!dest_lane.has_value()) {
        return false;
    }

    lq.pop();
    lq.accumulator -= 1.0;
    if (lq.accumulator < 0.0) lq.accumulator = 0.0;

    metrics_.record_edge_exit(t, in_eid, t - veh.t_enter_edge);
    veh.route_index += 1;
    veh.t_enter_edge = t;
    const double t_ready = t + network_.edges[next_eid].part_a.free_travel_time_sec;
    next_eq.part_a[*dest_lane].push(slot, t_ready);
    metrics_.record_move(t, veh.id, "PART_B", "PART_A", next_eid, *dest_lane);
    return true;
}

void Simulator::process_endpoint_node(double t, NodeId nid) {
    const Node& node = network_.nodes[nid];
    for (EdgeId in_eid : node.incoming_edges) {
        auto& part_b = state_.edge_queues[in_eid].part_b;
        for (std::size_t l = 0; l < part_b.size(); ++l) {
            while (try_move_part_b_to_next(t, in_eid, static_cast<LaneIndex>(l))) {
            }
        }
    }
}

void Simulator::process_signalized_node(double t, NodeId nid, const NodeSignalPlan& plan) {
    const Node& node = network_.nodes[nid];
    for (EdgeId in_eid : node.incoming_edges) {
        auto& part_b = state_.edge_queues[in_eid].part_b;
        for (std::size_t l = 0; l < part_b.size(); ++l) {
            auto& lq = part_b[l];
            while (lq.accumulator >= 1.0 - 1e-9 && lq.front_ready(t)) {
                const Vehicle& fv = state_.vehicles[lq.front().vehicle_slot];
                if (nid != fv.target && fv.route_index + 1 < fv.path.size()) {
                    const EdgeId next_eid = fv.path[fv.route_index + 1];
                    if (!plan.is_green(in_eid, next_eid, t)) {
                        lq.accumulator = 0.0;
                        break;
                    }
                }
                if (!try_move_part_b_to_next(t, in_eid, static_cast<LaneIndex>(l))) {
                    break;
                }
            }
        }
    }
}

void Simulator::process_uncontrolled_node(double t, NodeId nid) {
    const Node& node = network_.nodes[nid];
    const std::size_t m = node.incoming_edges.size();
    if (m == 0) return;

    const std::size_t offset = static_cast<std::size_t>(state_.step_count % m);
    bool progressed = true;
    while (progressed) {
        progressed = false;
        for (std::size_t i = 0; i < m; ++i) {
            const EdgeId in_eid = node.incoming_edges[(offset + i) % m];
            const std::size_t lanes = state_.edge_queues[in_eid].part_b.size();
            for (std::size_t l = 0; l < lanes; ++l) {
                if (try_move_part_b_to_next(t, in_eid, static_cast<LaneIndex>(l))) {
                    progressed = true;
                }
            }
        }
    }
}

void Simulator::process_priority_node(double t, NodeId nid) {
    const Node& node = network_.nodes[nid];
    const std::size_t m = node.incoming_edges.size();
    if (m == 0) return;

    struct Candidate {
        EdgeId in_edge;
        LaneIndex lane_idx;
        EdgeId out_edge;
        int priority;
    };

    const double major_ratio = config_.intersections.priority_major_ratio;
    PriorityHistory& hist = state_.priority_histories[nid];
    const std::size_t offset = static_cast<std::size_t>(state_.step_count % m);

    std::vector<Candidate> candidates;
    std::vector<std::pair<EdgeId, LaneIndex>> yielded_lanes;
    auto is_yielded = [&](EdgeId eid, LaneIndex l) noexcept {
        for (const auto& yl : yielded_lanes) {
            if (yl.first == eid && yl.second == l) return true;
        }
        return false;
    };
    auto conflicts = [&](const Candidate& a, const Candidate& b) noexcept {
        if (a.in_edge == b.in_edge) return false;
        if (a.out_edge != INVALID_EDGE_ID && b.out_edge != INVALID_EDGE_ID) {
            return SignalPlanner::movements_conflict(
                network_, node, a.in_edge, a.out_edge, b.in_edge, b.out_edge);
        }
        return false;
    };

    while (true) {
        candidates.clear();
        for (std::size_t i = 0; i < m; ++i) {
            const EdgeId in_eid = node.incoming_edges[(offset + i) % m];
            const Edge& in_e = network_.edges[in_eid];
            const int prio = road_class_priority(in_e.highway);
            const auto& part_b = state_.edge_queues[in_eid].part_b;

            for (std::size_t l = 0; l < part_b.size(); ++l) {
                const auto lane_idx = static_cast<LaneIndex>(l);
                if (is_yielded(in_eid, lane_idx)) continue;

                const LaneQueue& lq = part_b[l];
                if (lq.accumulator < 1.0 - 1e-9 || !lq.front_ready(t)) continue;

                const Vehicle& fv = state_.vehicles[lq.front().vehicle_slot];
                EdgeId out_eid = INVALID_EDGE_ID;
                bool can_enter = true;
                if (nid != fv.target && fv.route_index + 1 < fv.path.size()) {
                    out_eid = fv.path[fv.route_index + 1];
                    can_enter = pick_least_loaded_lane(state_.edge_queues[out_eid].part_a).has_value();
                }
                if (can_enter) {
                    candidates.push_back(Candidate{in_eid, lane_idx, out_eid, prio});
                }
            }
        }

        if (candidates.empty()) {
            break;
        }
        if (candidates.size() == 1) {
            if (!try_move_part_b_to_next(t, candidates[0].in_edge, candidates[0].lane_idx)) {
                break;
            }
            continue;
        }

        int max_prio = candidates[0].priority;
        for (const auto& c : candidates) {
            max_prio = std::max(max_prio, c.priority);
        }

        // Check if any lower-priority ready movement conflicts with any max-priority ready movement.
        std::size_t major_idx = std::numeric_limits<std::size_t>::max();
        std::size_t minor_idx = std::numeric_limits<std::size_t>::max();
        for (std::size_t i = 0; i < candidates.size(); ++i) {
            if (candidates[i].priority == max_prio && major_idx == std::numeric_limits<std::size_t>::max()) {
                major_idx = i;
            }
        }

        bool has_priority_conflict = false;
        for (std::size_t i = 0; i < candidates.size(); ++i) {
            if (candidates[i].priority >= max_prio) continue;
            for (std::size_t j = 0; j < candidates.size(); ++j) {
                if (candidates[j].priority != max_prio) continue;
                if (conflicts(candidates[i], candidates[j])) {
                    has_priority_conflict = true;
                    major_idx = j;
                    if (minor_idx == std::numeric_limits<std::size_t>::max() ||
                        candidates[i].priority > candidates[minor_idx].priority) {
                        minor_idx = i;
                    }
                }
            }
        }

        if (!has_priority_conflict) {
            const Candidate chosen = candidates[major_idx];
            if (!try_move_part_b_to_next(t, chosen.in_edge, chosen.lane_idx)) {
                break;
            }
            for (const auto& other : candidates) {
                if (other.in_edge != chosen.in_edge && conflicts(chosen, other)) {
                    yielded_lanes.emplace_back(other.in_edge, other.lane_idx);
                }
            }
            continue;
        }

        const bool serve_major =
            (hist.size() == 0) || (hist.share_at_least(max_prio) < major_ratio - 1e-9);
        const Candidate chosen = serve_major ? candidates[major_idx] : candidates[minor_idx];
        if (try_move_part_b_to_next(t, chosen.in_edge, chosen.lane_idx)) {
            hist.record(chosen.priority);
            for (const auto& other : candidates) {
                if (other.in_edge != chosen.in_edge && conflicts(chosen, other)) {
                    yielded_lanes.emplace_back(other.in_edge, other.lane_idx);
                }
            }
        } else {
            break;
        }
    }
}

void Simulator::step_node_transitions(double t) {
    for (NodeId nid = 0; nid < network_.nodes.size(); ++nid) {
        const Node& node = network_.nodes[nid];
        switch (node.type) {
            case NodeType::Centroid:
            case NodeType::ExternalEntry:
                process_endpoint_node(t, nid);
                break;
            case NodeType::SignalizedIntersection: {
                const NodeSignalPlan* plan = signal_plans_.get_plan(nid);
                if (plan != nullptr) {
                    process_signalized_node(t, nid, *plan);
                } else {
                    process_uncontrolled_node(t, nid);
                }
                break;
            }
            case NodeType::PriorityIntersection:
                process_priority_node(t, nid);
                break;
            case NodeType::MergeDiverge:
            case NodeType::TransitNode:
            case NodeType::CulDeSac:
            case NodeType::Unknown:
                process_uncontrolled_node(t, nid);
                break;
        }
    }
}

void Simulator::step_internal_transitions(double t) {
    for (EdgeId eid = 0; eid < network_.edges.size(); ++eid) {
        const Edge& e = network_.edges[eid];
        auto& eq = state_.edge_queues[eid];
        const std::size_t n_a = eq.part_a.size();
        if (n_a == 0) continue;

        const std::size_t offset = static_cast<std::size_t>(state_.step_count % n_a);
        bool moved_any = true;
        while (moved_any) {
            moved_any = false;
            for (std::size_t i = 0; i < n_a; ++i) {
                const std::size_t a_idx = (offset + i) % n_a;
                auto& lq_a = eq.part_a[a_idx];
                if (lq_a.accumulator < 1.0 - 1e-9 || !lq_a.front_ready(t)) {
                    continue;
                }

                const std::uint32_t slot = lq_a.front().vehicle_slot;
                Vehicle& veh = state_.vehicles[slot];
                std::optional<LaneIndex> dest_b;

                if (e.to_node == veh.target || veh.route_index + 1 >= veh.path.size()) {
                    dest_b = pick_least_loaded_lane(eq.part_b);
                } else {
                    if (config_.routing.dynamic_rerouting) {
                        reroute_vehicle_at_part_a(veh, eid, t);
                    }
                    const EdgeId next_eid = veh.path[veh.route_index + 1];
                    const OutgoingMovement* mov = network_.find_movement(eid, next_eid);
                    if (mov != nullptr) {
                        dest_b = pick_least_loaded_allowed_lane(eq.part_b, mov->allowed_part_b_lanes);
                    }
                }

                if (!dest_b.has_value()) {
                    continue;
                }

                lq_a.pop();
                lq_a.accumulator -= 1.0;
                if (lq_a.accumulator < 0.0) lq_a.accumulator = 0.0;

                const double t_ready = t + e.part_b.free_travel_time_sec;
                eq.part_b[*dest_b].push(slot, t_ready);
                metrics_.record_move(t, veh.id, "PART_A", "PART_B", eid, *dest_b);
                moved_any = true;
            }
        }
    }
}

void Simulator::step(double delta_t_sec) {
    const double t = state_.t_current;
    step_demand_and_buffers(t, delta_t_sec);
    step_update_accumulators(t, delta_t_sec);
    step_node_transitions(t);
    step_internal_transitions(t);
    metrics_.sample_step(t, state_);

    state_.t_current += delta_t_sec;
    ++state_.step_count;
}

SimulationSummary Simulator::run() {
    const auto t0 = std::chrono::steady_clock::now();

    const double dt = config_.simulation.delta_t_sec;
    const double duration = config_.simulation.duration_sec;
    while (state_.t_current < duration - 1e-9) {
        step(dt);
    }
    metrics_.finalize(state_);

    const auto t1 = std::chrono::steady_clock::now();
    last_cpu_time_sec_ = std::chrono::duration<double>(t1 - t0).count();
    return metrics_.compute_summary(state_);
}

}  // namespace meso
