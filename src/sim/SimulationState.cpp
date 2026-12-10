#include "sim/SimulationState.hpp"

namespace meso {

void SimulationState::init(const RoadNetwork& network, std::size_t priority_window_n) {
    t_current = 0.0;
    step_count = 0;
    next_vehicle_id = 0;
    vehicles.clear();
    free_slots.clear();
    active_vehicle_count = 0;

    edge_queues.resize(network.edges.size());
    for (EdgeId eid = 0; eid < network.edges.size(); ++eid) {
        const Edge& e = network.edges[eid];
        auto& eq = edge_queues[eid];
        eq.part_a.resize(e.part_a.lanes_count);
        for (auto& lq : eq.part_a) {
            lq.reset(e.part_a.capacity_per_lane);
        }
        eq.part_b.resize(e.part_b.lanes_count);
        for (auto& lq : eq.part_b) {
            lq.reset(e.part_b.capacity_per_lane);
        }
    }

    source_buffers.assign(network.nodes.size(), {});
    priority_histories.resize(network.nodes.size());
    for (NodeId nid = 0; nid < network.nodes.size(); ++nid) {
        if (network.nodes[nid].type == NodeType::PriorityIntersection) {
            priority_histories[nid].reset(priority_window_n);
        }
    }
}

std::uint32_t SimulationState::allocate_vehicle_slot(Vehicle&& v) {
    v.id = next_vehicle_id++;
    v.active = true;
    ++active_vehicle_count;

    if (!free_slots.empty()) {
        const std::uint32_t slot = free_slots.back();
        free_slots.pop_back();
        vehicles[slot] = std::move(v);
        return slot;
    }
    const std::uint32_t slot = static_cast<std::uint32_t>(vehicles.size());
    vehicles.push_back(std::move(v));
    return slot;
}

void SimulationState::release_vehicle_slot(std::uint32_t slot) {
    Vehicle& v = vehicles[slot];
    if (v.active) {
        v.active = false;
        v.path.clear();
        free_slots.push_back(slot);
        --active_vehicle_count;
    }
}

std::uint64_t SimulationState::count_in_source_buffers() const noexcept {
    std::uint64_t total = 0;
    for (const auto& buf : source_buffers) {
        total += buf.size();
    }
    return total;
}

std::uint64_t SimulationState::count_in_network_queues() const noexcept {
    std::uint64_t total = 0;
    for (const auto& eq : edge_queues) {
        total += eq.part_a_occupancy() + eq.part_b_occupancy();
    }
    return total;
}

}  // namespace meso
