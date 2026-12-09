#pragma once

#include "asterix/ccsds.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace asterix {

/// Fixed-capacity static ring buffer storing blackout telemetry frames (zero heap allocation).
template <std::size_t Capacity = 512>
class FlightRecorder {
public:
    static constexpr std::size_t kCapacity = Capacity;

    void clear() noexcept {
        head_ = 0;
        tail_ = 0;
        count_ = 0;
        total_pushed_ = 0;
    }

    void push(const ccsds::TmRecorderDumpPayload& frame) noexcept {
        ccsds::TmRecorderDumpPayload item = frame;
        item.seq = static_cast<uint16_t>(total_pushed_ & 0xFFFFu);
        ++total_pushed_;

        buffer_[head_] = item;
        head_ = (head_ + 1) % Capacity;
        if (count_ == Capacity) {
            tail_ = (tail_ + 1) % Capacity;
        } else {
            ++count_;
        }
    }

    bool pop(ccsds::TmRecorderDumpPayload& out) noexcept {
        if (count_ == 0) {
            return false;
        }
        out = buffer_[tail_];
        tail_ = (tail_ + 1) % Capacity;
        --count_;
        return true;
    }

    std::size_t size() const noexcept { return count_; }
    bool empty() const noexcept { return count_ == 0; }
    uint32_t total_pushed() const noexcept { return total_pushed_; }

private:
    std::array<ccsds::TmRecorderDumpPayload, Capacity> buffer_{};
    std::size_t head_{0};
    std::size_t tail_{0};
    std::size_t count_{0};
    uint32_t total_pushed_{0};
};

}  // namespace asterix
