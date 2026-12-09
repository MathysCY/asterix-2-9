#include "asterix/fsm.hpp"

namespace asterix {

namespace {
bool is_valid_mode(FlightMode m) noexcept {
    const uint8_t v = static_cast<uint8_t>(m);
    return v <= static_cast<uint8_t>(FlightMode::PAYLOAD);
}

bool is_legal_transition(FlightMode from, FlightMode to) noexcept {
    if (from == to) {
        return true;
    }
    switch (from) {
        case FlightMode::BOOT:
            return to == FlightMode::DETUMBLING || to == FlightMode::SAFE;
        case FlightMode::DETUMBLING:
            return to == FlightMode::SAFE || to == FlightMode::NOMINAL;
        case FlightMode::SAFE:
            return to == FlightMode::DETUMBLING || to == FlightMode::NOMINAL;
        case FlightMode::NOMINAL:
            return to == FlightMode::DETUMBLING || to == FlightMode::SAFE || to == FlightMode::PAYLOAD;
        case FlightMode::PAYLOAD:
            return to == FlightMode::NOMINAL || to == FlightMode::SAFE || to == FlightMode::DETUMBLING;
        default:
            return false;
    }
}
}  // namespace

void ModeManager::reset() noexcept {
    mode_ = FlightMode::BOOT;
    target_ = PointingTarget::NADIR;
    payload_cmd_on_ = true;
    ticks_in_mode_ = 0;
}

void ModeManager::tick_boot_auto_transition() noexcept {
    if (mode_ == FlightMode::BOOT && ticks_in_mode_ >= 3) {
        mode_ = FlightMode::DETUMBLING;
        ticks_in_mode_ = 0;
    }
}

TransitionResult ModeManager::request_mode(FlightMode target, bool fdir_lockout, float battery_soc) noexcept {
    if (!is_valid_mode(target) || target == FlightMode::BOOT) {
        return TransitionResult::kInvalidMode;
    }
    if (!is_legal_transition(mode_, target)) {
        return TransitionResult::kIllegalTransition;
    }
    if ((target == FlightMode::NOMINAL || target == FlightMode::PAYLOAD) && fdir_lockout) {
        return TransitionResult::kFdirLockout;
    }
    if ((target == FlightMode::NOMINAL || target == FlightMode::PAYLOAD) && battery_soc < 0.25f) {
        return TransitionResult::kLowBattery;
    }
    if (mode_ != target) {
        mode_ = target;
        ticks_in_mode_ = 0;
        if (target == FlightMode::SAFE) {
            target_ = PointingTarget::SUN;
        } else if (target == FlightMode::NOMINAL || target == FlightMode::PAYLOAD) {
            target_ = PointingTarget::NADIR;
        }
    }
    return TransitionResult::kOk;
}

void ModeManager::force_safe(PointingTarget safe_target) noexcept {
    if (mode_ != FlightMode::SAFE) {
        mode_ = FlightMode::SAFE;
        ticks_in_mode_ = 0;
    }
    target_ = safe_target;
}

void ModeManager::set_pointing_target(PointingTarget target) noexcept {
    target_ = target;
}

}  // namespace asterix
