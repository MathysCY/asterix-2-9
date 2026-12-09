#include "asterix/fdir.hpp"

#include <algorithm>
#include <cmath>

namespace asterix {

void FdirEngine::reset() noexcept {
    active_mask_ = 0;
    persistence_.fill(0);
    rw_isolated_ = {false, false, false};
    gyro_isolated_ = false;
    has_prev_samples_ = false;
    prev_gyro_ = {};
    prev_rw_omega_ = {};
    watchdog_timeout_s_ = 1800.0f;
    event_seq_ = 0;
    q_head_ = 0;
    q_tail_ = 0;
    q_count_ = 0;
}

void FdirEngine::set_watchdog_timeout(float timeout_s) noexcept {
    watchdog_timeout_s_ = std::max(5.0f, timeout_s);
}

uint8_t FdirEngine::isolated_mask() const noexcept {
    uint8_t m = 0;
    for (std::size_t i = 0; i < 3; ++i) {
        if (rw_isolated_[i]) {
            m |= static_cast<uint8_t>(1u << i);
        }
    }
    if (gyro_isolated_) {
        m |= static_cast<uint8_t>(1u << 3);
    }
    if ((active_mask_ & ((1u << 0) | (1u << 3))) != 0u) {
        m |= static_cast<uint8_t>(1u << 4);
    }
    return m;
}

bool FdirEngine::has_critical_lockout() const noexcept {
    // EPS undervoltage, thermal overheat, or watchdog fault locks out NOMINAL/PAYLOAD
    return (active_mask_ & ((1u << 0) | (1u << 3) | (1u << 4))) != 0u;
}

void FdirEngine::push_event(uint8_t id, uint8_t severity, uint8_t state, uint8_t action,
                            float measured, float threshold, float mission_time_s) noexcept {
    ccsds::TmFdirEventPayload ev{};
    ev.fault_id = id;
    ev.severity = severity;
    ev.state = state;
    ev.action_code = action;
    ev.event_seq = ++event_seq_;
    ev.measured_value = measured;
    ev.threshold_value = threshold;
    ev.mission_time_s = mission_time_s;

    if (q_count_ < kMaxPendingEvents) {
        event_queue_[q_head_] = ev;
        q_head_ = (q_head_ + 1) % kMaxPendingEvents;
        ++q_count_;
    }
}

bool FdirEngine::pop_event(ccsds::TmFdirEventPayload& out) noexcept {
    if (q_count_ == 0) {
        return false;
    }
    out = event_queue_[q_tail_];
    q_tail_ = (q_tail_ + 1) % kMaxPendingEvents;
    --q_count_;
    return true;
}

void FdirEngine::reset_faults(uint32_t mask, float mission_time_s) noexcept {
    const uint8_t m = static_cast<uint8_t>(mask & 0x1Fu);
    for (uint8_t i = 0; i < 5; ++i) {
        const uint8_t bit = static_cast<uint8_t>(1u << i);
        if ((m & bit) != 0u) {
            if ((active_mask_ & bit) != 0u) {
                push_event(static_cast<uint8_t>(i + 1), 1, 0, fdir_action::kOperatorReset,
                           0.0f, 0.0f, mission_time_s);
            }
            active_mask_ &= static_cast<uint8_t>(~bit);
            persistence_[i] = 0;
            if (i == 1) {
                rw_isolated_ = {false, false, false};
            } else if (i == 2) {
                gyro_isolated_ = false;
            }
        }
    }
}

void FdirEngine::evaluate(const FdirInput& in, ModeManager& fsm) noexcept {
    // FDIR-01: EPS Under-Voltage (V_bat < 10.8 V or SoC < 20%, persistence = 5 ticks)
    const bool eps_cond = (in.battery_voltage_v < 10.8f) || (in.battery_soc < 0.20f);
    if ((active_mask_ & (1u << 0)) == 0u) {
        persistence_[0] = eps_cond ? static_cast<uint8_t>(persistence_[0] + 1) : 0;
        if (persistence_[0] >= 5) {
            active_mask_ |= (1u << 0);
            fsm.force_safe(PointingTarget::SUN);
            push_event(fault_id::kEpsUndervoltage, 4, 3, fdir_action::kSafeSunPointing,
                       in.battery_voltage_v, 10.8f, in.mission_time_s);
        }
    } else if (in.battery_soc > 0.35f && in.battery_voltage_v > 11.4f) {
        // Autonomous EPS recovery cleared once margin is restored
        active_mask_ &= static_cast<uint8_t>(~(1u << 0));
        persistence_[0] = 0;
        push_event(fault_id::kEpsUndervoltage, 1, 0, fdir_action::kSafeSunPointing,
                   in.battery_soc, 0.35f, in.mission_time_s);
    } else {
        fsm.force_safe(PointingTarget::SUN);
    }

    // FDIR-02: Reaction Wheel Stall or Saturation (persistence = 4 ticks)
    constexpr float kRwMaxMomentum = 0.015f;
    constexpr float kRwInertia = 1.5e-5f;
    int faulty_rw_idx = -1;
    float rw_meas_val = 0.0f;
    bool rw_cond = false;
    if (has_prev_samples_) {
        for (int i = 0; i < 3; ++i) {
            if (rw_isolated_[i]) {
                continue;
            }
            const float h_i = std::fabs(in.rw_omega[i] * kRwInertia);
            const float d_omega = std::fabs(in.rw_omega[i] - prev_rw_omega_[i]);
            const float cmd = std::fabs(in.rw_torque_cmd[i]);
            const bool stalled = (cmd > 1.5e-4f) && (d_omega < 0.25f);
            const bool saturated = h_i > (0.90f * kRwMaxMomentum);
            if (stalled || saturated) {
                rw_cond = true;
                faulty_rw_idx = i;
                rw_meas_val = stalled ? d_omega : (h_i / kRwMaxMomentum);
                break;
            }
        }
    }
    if ((active_mask_ & (1u << 1)) == 0u) {
        persistence_[1] = rw_cond ? static_cast<uint8_t>(persistence_[1] + 1) : 0;
        if (persistence_[1] >= 4 && faulty_rw_idx >= 0) {
            active_mask_ |= (1u << 1);
            rw_isolated_[faulty_rw_idx] = true;
            if (in.pointing_error_deg > 15.0f) {
                fsm.force_safe(PointingTarget::SUN);
            }
            push_event(fault_id::kRwStallOrSat, 3, 2, fdir_action::kIsolateRwAndDesat,
                       rw_meas_val, 0.90f, in.mission_time_s);
        }
    }

    // FDIR-03: Gyro Drift or Stuck Sensor (persistence = 5 ticks)
    bool gyro_cond = false;
    float gyro_metric = in.mekf_innovation;
    if (!gyro_isolated_ && has_prev_samples_) {
        const float gyro_delta = math::norm(in.gyro_meas - prev_gyro_);
        const bool stuck = gyro_delta < 1e-7f;
        const bool drift = in.mekf_innovation > 0.25f;
        gyro_cond = stuck || drift;
        if (stuck && !drift) {
            gyro_metric = gyro_delta;
        }
    }
    if ((active_mask_ & (1u << 2)) == 0u) {
        persistence_[2] = gyro_cond ? static_cast<uint8_t>(persistence_[2] + 1) : 0;
        if (persistence_[2] >= 5) {
            active_mask_ |= (1u << 2);
            gyro_isolated_ = true;
            push_event(fault_id::kGyroDriftOrStuck, 3, 2, fdir_action::kIsolateGyroDegraded,
                       gyro_metric, 0.25f, in.mission_time_s);
        }
    }

    // FDIR-04: Thermal Overheat (T_obc > 65 C or T_bat > 50 C, persistence = 6 ticks)
    const bool thermal_cond = (in.temp_obc_c > 65.0f) || (in.temp_bat_c > 50.0f);
    const float thermal_val = std::max(in.temp_obc_c, in.temp_bat_c);
    if ((active_mask_ & (1u << 3)) == 0u) {
        persistence_[3] = thermal_cond ? static_cast<uint8_t>(persistence_[3] + 1) : 0;
        if (persistence_[3] >= 6) {
            active_mask_ |= (1u << 3);
            fsm.force_safe(PointingTarget::THERMAL_SAFE);
            push_event(fault_id::kThermalOverheat, 4, 3, fdir_action::kSafeThermalDerate,
                       thermal_val, 65.0f, in.mission_time_s);
        }
    } else if (in.temp_obc_c < 52.0f && in.temp_bat_c < 40.0f) {
        active_mask_ &= static_cast<uint8_t>(~(1u << 3));
        persistence_[3] = 0;
        push_event(fault_id::kThermalOverheat, 1, 0, fdir_action::kSafeThermalDerate,
                   thermal_val, 52.0f, in.mission_time_s);
    } else {
        fsm.force_safe(PointingTarget::THERMAL_SAFE);
    }

    // FDIR-05: Ground Contact Loss / Watchdog
    const bool wd_cond = in.time_since_last_tc_s > watchdog_timeout_s_;
    if ((active_mask_ & (1u << 4)) == 0u) {
        if (wd_cond) {
            active_mask_ |= (1u << 4);
            fsm.force_safe(PointingTarget::SUN);
            push_event(fault_id::kGroundWatchdog, 3, 3, fdir_action::kWatchdogSafeFallback,
                       in.time_since_last_tc_s, watchdog_timeout_s_, in.mission_time_s);
        }
    } else if (!wd_cond) {
        active_mask_ &= static_cast<uint8_t>(~(1u << 4));
        push_event(fault_id::kGroundWatchdog, 1, 0, fdir_action::kWatchdogSafeFallback,
                   in.time_since_last_tc_s, watchdog_timeout_s_, in.mission_time_s);
    }

    prev_gyro_ = in.gyro_meas;
    prev_rw_omega_ = in.rw_omega;
    has_prev_samples_ = true;
}

}  // namespace asterix
