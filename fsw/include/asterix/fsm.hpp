#pragma once

#include <cstdint>

namespace asterix {

enum class FlightMode : uint8_t {
    BOOT = 0,
    DETUMBLING = 1,
    SAFE = 2,
    NOMINAL = 3,
    PAYLOAD = 4,
};

enum class PointingTarget : uint8_t {
    NADIR = 0,
    SUN = 1,
    THERMAL_SAFE = 2,
};

enum class TransitionResult : uint8_t {
    kOk = 0,
    kIllegalTransition = 1,
    kFdirLockout = 2,
    kLowBattery = 3,
    kInvalidMode = 4,
};

class ModeManager {
public:
    void reset() noexcept;
    void tick_boot_auto_transition() noexcept;

    TransitionResult request_mode(FlightMode target, bool fdir_lockout, float battery_soc) noexcept;
    void force_safe(PointingTarget safe_target) noexcept;
    void set_pointing_target(PointingTarget target) noexcept;

    FlightMode mode() const noexcept { return mode_; }
    PointingTarget pointing_target() const noexcept { return target_; }
    bool payload_enabled() const noexcept { return mode_ == FlightMode::PAYLOAD && payload_cmd_on_; }
    void set_payload_cmd(bool on) noexcept { payload_cmd_on_ = on; }
    uint32_t ticks_in_mode() const noexcept { return ticks_in_mode_; }
    void increment_tick() noexcept { ++ticks_in_mode_; }

private:
    FlightMode mode_{FlightMode::BOOT};
    PointingTarget target_{PointingTarget::NADIR};
    bool payload_cmd_on_{true};
    uint32_t ticks_in_mode_{0};
};

}  // namespace asterix
