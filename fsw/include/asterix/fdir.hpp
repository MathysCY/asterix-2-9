#pragma once

#include "asterix/ccsds.hpp"
#include "asterix/fsm.hpp"
#include "asterix/math_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace asterix {

namespace fault_id {
inline constexpr uint8_t kEpsUndervoltage = 1;
inline constexpr uint8_t kRwStallOrSat = 2;
inline constexpr uint8_t kGyroDriftOrStuck = 3;
inline constexpr uint8_t kThermalOverheat = 4;
inline constexpr uint8_t kGroundWatchdog = 5;
}  // namespace fault_id

namespace fdir_action {
inline constexpr uint8_t kNone = 0;
inline constexpr uint8_t kSafeSunPointing = 1;
inline constexpr uint8_t kIsolateRwAndDesat = 2;
inline constexpr uint8_t kIsolateGyroDegraded = 3;
inline constexpr uint8_t kSafeThermalDerate = 4;
inline constexpr uint8_t kWatchdogSafeFallback = 5;
inline constexpr uint8_t kOperatorReset = 6;
}  // namespace fdir_action

struct FdirInput {
    float mission_time_s{0.0f};
    float dt_s{0.1f};
    FlightMode current_mode{FlightMode::BOOT};
    float battery_soc{1.0f};
    float battery_voltage_v{12.4f};
    float temp_obc_c{20.0f};
    float temp_bat_c{20.0f};
    float pointing_error_deg{0.0f};
    float mekf_innovation{0.0f};
    math::Vec3 gyro_meas{};
    math::Vec3 omega_est{};
    math::Vec3 rw_omega{};
    math::Vec3 rw_torque_cmd{};
    float time_since_last_tc_s{0.0f};
};

class FdirEngine {
public:
    static constexpr std::size_t kMaxPendingEvents = 16;

    void reset() noexcept;
    void evaluate(const FdirInput& in, ModeManager& fsm) noexcept;
    void reset_faults(uint32_t mask, float mission_time_s) noexcept;
    void set_watchdog_timeout(float timeout_s) noexcept;

    uint8_t active_fault_mask() const noexcept { return active_mask_; }
    uint8_t isolated_mask() const noexcept;
    bool has_critical_lockout() const noexcept;
    bool gyro_isolated() const noexcept { return gyro_isolated_; }
    const std::array<bool, 3>& rw_isolated() const noexcept { return rw_isolated_; }
    bool thermal_derate() const noexcept { return (active_mask_ & (1u << 3)) != 0u; }
    bool enhanced_desat() const noexcept { return (active_mask_ & (1u << 1)) != 0u; }
    float watchdog_timeout_s() const noexcept { return watchdog_timeout_s_; }

    bool pop_event(ccsds::TmFdirEventPayload& out) noexcept;

private:
    void push_event(uint8_t id, uint8_t severity, uint8_t state, uint8_t action,
                    float measured, float threshold, float mission_time_s) noexcept;

    uint8_t active_mask_{0};
    std::array<uint8_t, 5> persistence_{};
    std::array<bool, 3> rw_isolated_{false, false, false};
    bool gyro_isolated_{false};
    bool has_prev_samples_{false};
    math::Vec3 prev_gyro_{};
    math::Vec3 prev_rw_omega_{};
    float watchdog_timeout_s_{1800.0f};

    uint32_t event_seq_{0};
    std::array<ccsds::TmFdirEventPayload, kMaxPendingEvents> event_queue_{};
    std::size_t q_head_{0};
    std::size_t q_tail_{0};
    std::size_t q_count_{0};
};

}  // namespace asterix
