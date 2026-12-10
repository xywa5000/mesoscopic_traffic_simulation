#pragma once

#include "core/RoadNetwork.hpp"
#include "core/Types.hpp"
#include "sim/LaneQueue.hpp"
#include "sim/Vehicle.hpp"

#include <cstdint>
#include <deque>
#include <vector>

namespace meso {

struct EdgeQueues {
    std::vector<LaneQueue> part_a;
    std::vector<LaneQueue> part_b;

    std::uint32_t part_a_occupancy() const noexcept {
        std::uint32_t total = 0;
        for (const auto& q : part_a) total += q.size();
        return total;
    }

    std::uint32_t part_b_occupancy() const noexcept {
        std::uint32_t total = 0;
        for (const auto& q : part_b) total += q.size();
        return total;
    }
};

/// Fixed-window ring buffer storing road hierarchy priorities of recent contested passages.
class PriorityHistory {
public:
    PriorityHistory() = default;
    explicit PriorityHistory(std::size_t window_n) { reset(window_n); }

    void reset(std::size_t window_n) {
        window_n_ = window_n > 0 ? window_n : 1;
        buf_.assign(window_n_, 0);
        head_ = 0;
        count_ = 0;
    }

    void record(int road_priority) {
        if (count_ < window_n_) {
            const std::size_t tail = (head_ + count_) % window_n_;
            buf_[tail] = road_priority;
            ++count_;
        } else {
            buf_[head_] = road_priority;
            head_ = (head_ + 1) % window_n_;
        }
    }

    std::size_t size() const noexcept { return count_; }

    /// Fraction of recent contested passages with priority >= `min_priority`.
    double share_at_least(int min_priority) const noexcept {
        if (count_ == 0) return 0.0;
        std::size_t hits = 0;
        for (std::size_t i = 0; i < count_; ++i) {
            const std::size_t idx = (head_ + i) % window_n_;
            if (buf_[idx] >= min_priority) {
                ++hits;
            }
        }
        return static_cast<double>(hits) / static_cast<double>(count_);
    }

private:
    std::size_t window_n_ = 20;
    std::vector<int> buf_;
    std::size_t head_ = 0;
    std::size_t count_ = 0;
};

struct SimulationState {
    double t_current = 0.0;
    std::uint64_t step_count = 0;
    VehicleId next_vehicle_id = 0;

    /// Vehicle pool with slot recycling.
    std::vector<Vehicle> vehicles;
    std::vector<std::uint32_t> free_slots;
    std::uint64_t active_vehicle_count = 0;

    /// Per-edge Part A and Part B lane queues.
    std::vector<EdgeQueues> edge_queues;

    /// Per-node FIFO buffer for vehicles waiting to enter path[0] when Part A is full.
    std::vector<std::deque<std::uint32_t>> source_buffers;

    /// Per-node priority history (only sized for priority_intersection nodes).
    std::vector<PriorityHistory> priority_histories;

    void init(const RoadNetwork& network, std::size_t priority_window_n);

    std::uint32_t allocate_vehicle_slot(Vehicle&& v);
    void release_vehicle_slot(std::uint32_t slot);

    std::uint64_t count_in_source_buffers() const noexcept;
    std::uint64_t count_in_network_queues() const noexcept;
};

}  // namespace meso
