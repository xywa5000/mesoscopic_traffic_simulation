#pragma once

#include <cstdint>
#include <stdexcept>
#include <vector>

namespace meso {

struct QueueEntry {
    std::uint32_t vehicle_slot = 0;
    double t_ready = 0.0;
};

/// Fixed-capacity O(1) FIFO ring-buffer queue with capacity accumulator.
class LaneQueue {
public:
    LaneQueue() = default;

    explicit LaneQueue(std::uint32_t capacity)
        : capacity_(capacity > 0 ? capacity : 1), buf_(capacity_) {}

    void reset(std::uint32_t capacity) {
        capacity_ = capacity > 0 ? capacity : 1;
        buf_.assign(capacity_, QueueEntry{});
        head_ = 0;
        count_ = 0;
        accumulator = 0.0;
    }

    bool empty() const noexcept { return count_ == 0; }
    bool full() const noexcept { return count_ >= capacity_; }
    bool can_accept() const noexcept { return count_ < capacity_; }

    std::uint32_t size() const noexcept { return count_; }
    std::uint32_t cap() const noexcept { return capacity_; }

    double load_ratio() const noexcept {
        return static_cast<double>(count_) / static_cast<double>(capacity_);
    }

    const QueueEntry& front() const noexcept { return buf_[head_]; }

    template <typename Fn>
    void for_each(Fn&& fn) const {
        for (std::uint32_t i = 0; i < count_; ++i) {
            const std::uint32_t idx = (head_ + i) % capacity_;
            fn(buf_[idx]);
        }
    }

    bool front_ready(double t_current) const noexcept {
        return count_ > 0 && buf_[head_].t_ready <= t_current + 1e-9;
    }

    void push(std::uint32_t vehicle_slot, double t_ready) {
        if (count_ >= capacity_) {
            throw std::runtime_error("LaneQueue overflow");
        }
        const std::uint32_t tail = (head_ + count_) % capacity_;
        buf_[tail] = QueueEntry{vehicle_slot, t_ready};
        ++count_;
    }

    QueueEntry pop() {
        if (count_ == 0) {
            throw std::runtime_error("LaneQueue underflow");
        }
        const QueueEntry entry = buf_[head_];
        head_ = (head_ + 1) % capacity_;
        --count_;
        return entry;
    }

    double accumulator = 0.0;

private:
    std::uint32_t capacity_ = 1;
    std::vector<QueueEntry> buf_;
    std::uint32_t head_ = 0;
    std::uint32_t count_ = 0;
};

}  // namespace meso
