#include "asterix/obc.hpp"

#include <algorithm>
#include <cmath>

namespace asterix {

void OnboardComputer::reset() noexcept {
    fsm_.reset();
    adcs_.reset();
    fdir_.reset();
    recorder_.clear();
    tm_seq_ = 0;
    uptime_ticks_ = 0;
    mission_time_s_ = 0.0;
    last_tc_time_s_ = 0.0;
    tc_rx_count_ = 0;
    last_in_eclipse_ = false;
    last_aos_visible_ = true;
    last_adcs_ = AdcsOutput{};
}

uint16_t OnboardComputer::next_seq() noexcept {
    const uint16_t seq = tm_seq_;
    tm_seq_ = static_cast<uint16_t>((tm_seq_ + 1u) & 0x3FFFu);
    return seq;
}

ccsds::SecondaryHeader OnboardComputer::make_sec_hdr(uint8_t svc, uint8_t sub,
                                                     bool in_eclipse, bool aos_visible) const noexcept {
    ccsds::SecondaryHeader sec{};
    sec.pus_service = svc;
    sec.pus_subtype = sub;
    sec.mission_time_ms = static_cast<uint32_t>(mission_time_s_ * 1000.0);
    uint16_t fl = 0;
    if (in_eclipse) fl |= ccsds::flags::kInEclipse;
    if (aos_visible) fl |= ccsds::flags::kAosVisible;
    if (fdir_.active_fault_mask() != 0) fl |= ccsds::flags::kFdirActive;
    if (!recorder_.empty()) fl |= ccsds::flags::kRecorderHasData;
    if (fdir_.gyro_isolated()) fl |= ccsds::flags::kGyroIsolated;
    const auto& rw_iso = fdir_.rw_isolated();
    if (rw_iso[0] || rw_iso[1] || rw_iso[2]) fl |= ccsds::flags::kRwIsolated;
    if (fsm_.payload_enabled()) fl |= ccsds::flags::kPayloadOn;
    sec.flags = fl;
    return sec;
}

void OnboardComputer::emit_packet(std::size_t len, PacketSink sink, void* ctx) noexcept {
    if (len > 0 && sink != nullptr) {
        sink(tx_buf_.data(), len, ctx);
    }
}

void OnboardComputer::process_packet(const uint8_t* data, std::size_t len,
                                     PacketSink sink, void* ctx) noexcept {
    ccsds::DecodedHeader hdr{};
    const auto err = ccsds::decode_headers_and_verify(data, len, hdr);
    if (err != ccsds::DecodeError::kOk) {
        if (err == ccsds::DecodeError::kCrcMismatch) {
            ccsds::TmTcAckPayload ack{};
            ack.tc_seq_count = hdr.primary.seq_count;
            ack.cmd_id = 0;
            ack.status_code = ccsds::ack_status::kCrcErr;
            ack.detail_code = 1;
            ccsds::PrimaryHeader ph{};
            ph.seq_count = next_seq();
            const std::size_t n = ccsds::encode_tm_tc_ack(
                ph, make_sec_hdr(1, 2, last_in_eclipse_, last_aos_visible_), ack, tx_buf_);
            emit_packet(n, sink, ctx);
        }
        return;
    }

    const uint8_t* user_ptr = data + hdr.user_data_offset;
    if (hdr.primary.apid == ccsds::apid::kTcCommand) {
        ccsds::TcCommandPayload tc{};
        if (ccsds::decode_tc_command(user_ptr, hdr.user_data_len, tc)) {
            handle_tc_command(hdr.primary, tc, sink, ctx);
        }
    } else if (hdr.primary.apid == ccsds::apid::kTcSilStep) {
        ccsds::TcSilStepPayload sil{};
        if (ccsds::decode_tc_sil_step(user_ptr, hdr.user_data_len, sil)) {
            step_sil(sil, sink, ctx);
        }
    }
}

void OnboardComputer::handle_tc_command(const ccsds::PrimaryHeader& pri,
                                        const ccsds::TcCommandPayload& tc,
                                        PacketSink sink, void* ctx) noexcept {
    last_tc_time_s_ = mission_time_s_;
    ++tc_rx_count_;

    uint8_t status = ccsds::ack_status::kOk;
    uint32_t detail = 0;
    bool do_reset_after_ack = false;
    uint32_t dump_limit = 0;
    bool do_dump = false;

    switch (tc.cmd_id) {
        case ccsds::cmd::kPing:
            break;

        case ccsds::cmd::kSetMode: {
            const auto target = static_cast<FlightMode>(tc.param_u32);
            const auto tr = fsm_.request_mode(target, fdir_.has_critical_lockout(), 1.0f);
            if (tr == TransitionResult::kIllegalTransition) {
                status = ccsds::ack_status::kIllegalTransition;
                detail = static_cast<uint32_t>(fsm_.mode());
            } else if (tr == TransitionResult::kFdirLockout) {
                status = ccsds::ack_status::kFdirLockout;
                detail = fdir_.active_fault_mask();
            } else if (tr != TransitionResult::kOk) {
                status = ccsds::ack_status::kInvalidParam;
                detail = tc.param_u32;
            }
            break;
        }

        case ccsds::cmd::kSetPointingTarget: {
            if (tc.param_u32 <= 2u) {
                fsm_.set_pointing_target(static_cast<PointingTarget>(tc.param_u32));
            } else {
                status = ccsds::ack_status::kInvalidParam;
            }
            break;
        }

        case ccsds::cmd::kFdirReset: {
            const uint32_t mask = (tc.param_u32 == 0u) ? 0x1Fu : tc.param_u32;
            fdir_.reset_faults(mask, static_cast<float>(mission_time_s_));
            break;
        }

        case ccsds::cmd::kDumpRecorder: {
            do_dump = true;
            dump_limit = (tc.param_u32 == 0u) ? 512u : tc.param_u32;
            break;
        }

        case ccsds::cmd::kSetPayload: {
            fsm_.set_payload_cmd(tc.param_u32 != 0u);
            break;
        }

        case ccsds::cmd::kSetWatchdog: {
            if (tc.param_f1 >= 5.0f) {
                fdir_.set_watchdog_timeout(tc.param_f1);
            } else {
                status = ccsds::ack_status::kInvalidParam;
            }
            break;
        }

        case ccsds::cmd::kObcReset:
            do_reset_after_ack = true;
            break;

        default:
            status = ccsds::ack_status::kInvalidParam;
            detail = tc.cmd_id;
            break;
    }

    ccsds::TmTcAckPayload ack{};
    ack.tc_seq_count = pri.seq_count;
    ack.cmd_id = tc.cmd_id;
    ack.status_code = status;
    ack.detail_code = detail;
    ccsds::PrimaryHeader ph{};
    ph.seq_count = next_seq();
    const uint8_t sub = (status == ccsds::ack_status::kOk) ? 7 : 8;
    emit_packet(ccsds::encode_tm_tc_ack(
                    ph, make_sec_hdr(1, sub, last_in_eclipse_, last_aos_visible_), ack, tx_buf_),
                sink, ctx);

    if (do_dump) {
        ccsds::TmRecorderDumpPayload rec{};
        uint32_t dumped = 0;
        while (dumped < dump_limit && recorder_.pop(rec)) {
            ccsds::PrimaryHeader dph{};
            dph.seq_count = next_seq();
            emit_packet(ccsds::encode_tm_recorder_dump(
                            dph, make_sec_hdr(15, 2, last_in_eclipse_, last_aos_visible_), rec, tx_buf_),
                        sink, ctx);
            ++dumped;
        }
    }

    if (do_reset_after_ack) {
        reset();
    }
}

void OnboardComputer::step_sil(const ccsds::TcSilStepPayload& in, PacketSink sink, void* ctx) noexcept {
    const float dt = std::clamp(in.dt_s, 0.005f, 1.0f);
    mission_time_s_ += static_cast<double>(dt);
    ++uptime_ticks_;
    last_in_eclipse_ = (in.in_eclipse != 0);
    last_aos_visible_ = (in.aos_visible != 0);

    fsm_.increment_tick();
    fsm_.tick_boot_auto_transition();

    AdcsInput adcs_in{};
    adcs_in.dt_s = dt;
    adcs_in.gyro_meas = {in.gyro_meas[0], in.gyro_meas[1], in.gyro_meas[2]};
    adcs_in.mag_meas_body = {in.mag_meas_body[0], in.mag_meas_body[1], in.mag_meas_body[2]};
    adcs_in.mag_ref_eci = {in.mag_ref_eci[0], in.mag_ref_eci[1], in.mag_ref_eci[2]};
    adcs_in.sun_meas_body = {in.sun_meas_body[0], in.sun_meas_body[1], in.sun_meas_body[2]};
    adcs_in.sun_ref_eci = {in.sun_ref_eci[0], in.sun_ref_eci[1], in.sun_ref_eci[2]};
    adcs_in.nadir_ref_eci = {in.nadir_ref_eci[0], in.nadir_ref_eci[1], in.nadir_ref_eci[2]};
    adcs_in.rw_omega_meas = {in.rw_omega_meas[0], in.rw_omega_meas[1], in.rw_omega_meas[2]};
    adcs_in.in_eclipse = last_in_eclipse_;
    adcs_in.sun_valid = (in.sun_valid != 0);
    adcs_in.mode = fsm_.mode();
    adcs_in.target = fsm_.pointing_target();
    adcs_in.rw_isolated = fdir_.rw_isolated();
    adcs_in.gyro_isolated = fdir_.gyro_isolated();
    adcs_in.thermal_derate = fdir_.thermal_derate();
    adcs_in.enhanced_desat = fdir_.enhanced_desat();

    last_adcs_ = adcs_.update(adcs_in);

    // Autonomous DETUMBLING -> NOMINAL transition once body rates settle < 2.0 deg/s
    const float omega_dps = math::norm(last_adcs_.omega_est) * math::kRadToDeg;
    if (fsm_.mode() == FlightMode::DETUMBLING && fsm_.ticks_in_mode() >= 20 &&
        omega_dps < 2.0f && !fdir_.has_critical_lockout() && in.battery_soc >= 0.25f) {
        fsm_.request_mode(FlightMode::NOMINAL, false, in.battery_soc);
    }

    FdirInput fdir_in{};
    fdir_in.mission_time_s = static_cast<float>(mission_time_s_);
    fdir_in.dt_s = dt;
    fdir_in.current_mode = fsm_.mode();
    fdir_in.battery_soc = in.battery_soc;
    fdir_in.battery_voltage_v = in.battery_voltage_v;
    fdir_in.temp_obc_c = in.temp_obc_c;
    fdir_in.temp_bat_c = in.temp_bat_c;
    fdir_in.pointing_error_deg = last_adcs_.pointing_error_deg;
    fdir_in.mekf_innovation = last_adcs_.mekf_innovation;
    fdir_in.gyro_meas = adcs_in.gyro_meas;
    fdir_in.omega_est = last_adcs_.omega_est;
    fdir_in.rw_omega = adcs_in.rw_omega_meas;
    fdir_in.rw_torque_cmd = last_adcs_.rw_torque_cmd;
    fdir_in.time_since_last_tc_s = static_cast<float>(mission_time_s_ - last_tc_time_s_);

    fdir_.evaluate(fdir_in, fsm_);

    // 1. Emit SIL Actuator Command (Lockstep reply)
    {
        ccsds::TmSilActuatorPayload act{};
        act.rw_torque_cmd = {last_adcs_.rw_torque_cmd.x, last_adcs_.rw_torque_cmd.y, last_adcs_.rw_torque_cmd.z};
        act.mtq_dipole_cmd = {last_adcs_.mtq_dipole_cmd.x, last_adcs_.mtq_dipole_cmd.y, last_adcs_.mtq_dipole_cmd.z};
        act.mode = static_cast<uint8_t>(fsm_.mode());
        act.payload_enabled = fsm_.payload_enabled() ? 1u : 0u;
        act.fdir_fault_mask = fdir_.active_fault_mask();
        act.isolated_mask = fdir_.isolated_mask();
        act.tick_seq = uptime_ticks_;
        ccsds::PrimaryHeader ph{};
        ph.seq_count = next_seq();
        emit_packet(ccsds::encode_tm_sil_actuator(
                        ph, make_sec_hdr(200, 2, last_in_eclipse_, last_aos_visible_), act, tx_buf_),
                    sink, ctx);
    }

    // 2. Emit any queued FDIR events
    bool had_fdir_event = false;
    ccsds::TmFdirEventPayload ev{};
    while (fdir_.pop_event(ev)) {
        had_fdir_event = true;
        ccsds::PrimaryHeader ph{};
        ph.seq_count = next_seq();
        emit_packet(ccsds::encode_tm_fdir_event(
                        ph, make_sec_hdr(5, 4, last_in_eclipse_, last_aos_visible_), ev, tx_buf_),
                    sink, ctx);
    }

    // 3. Record blackout frame if out of ground contact (every 10 ticks or on FDIR event)
    if (!last_aos_visible_ && ((uptime_ticks_ % 10u) == 0u || had_fdir_event)) {
        ccsds::TmRecorderDumpPayload rec{};
        rec.recorded_time_ms = static_cast<uint32_t>(mission_time_s_ * 1000.0);
        rec.mode = static_cast<uint8_t>(fsm_.mode());
        rec.fdir_fault_mask = fdir_.active_fault_mask();
        rec.battery_soc = in.battery_soc;
        rec.battery_voltage_v = in.battery_voltage_v;
        rec.temp_obc_c = in.temp_obc_c;
        rec.temp_bat_c = in.temp_bat_c;
        rec.pointing_error_deg = last_adcs_.pointing_error_deg;
        rec.omega_norm_dps = omega_dps;
        rec.solar_power_w = in.solar_power_w;
        rec.mekf_innovation = last_adcs_.mekf_innovation;
        recorder_.push(rec);
    }

    // 4. Emit Housekeeping & ADCS Telemetry
    {
        ccsds::TmHkPayload hk{};
        hk.mode = static_cast<uint8_t>(fsm_.mode());
        hk.fdir_fault_mask = fdir_.active_fault_mask();
        hk.isolated_mask = fdir_.isolated_mask();
        hk.stored_frames = static_cast<uint16_t>(std::min<std::size_t>(recorder_.size(), 65535u));
        hk.tc_rx_count = tc_rx_count_;
        hk.battery_soc = in.battery_soc;
        hk.battery_voltage_v = in.battery_voltage_v;
        hk.solar_power_w = in.solar_power_w;
        hk.load_power_w = in.load_power_w;
        hk.temp_obc_c = in.temp_obc_c;
        hk.temp_bat_c = in.temp_bat_c;
        hk.pointing_error_deg = last_adcs_.pointing_error_deg;
        hk.mekf_innovation = last_adcs_.mekf_innovation;
        hk.omega_est = {last_adcs_.omega_est.x, last_adcs_.omega_est.y, last_adcs_.omega_est.z};
        hk.rw_omega = in.rw_omega_meas;
        hk.uptime_ticks = uptime_ticks_;
        ccsds::PrimaryHeader ph{};
        ph.seq_count = next_seq();
        emit_packet(ccsds::encode_tm_hk(
                        ph, make_sec_hdr(3, 25, last_in_eclipse_, last_aos_visible_), hk, tx_buf_),
                    sink, ctx);
    }

    {
        ccsds::TmAdcsPayload adcs_tm{};
        adcs_tm.q_est = {last_adcs_.q_est.w, last_adcs_.q_est.x, last_adcs_.q_est.y, last_adcs_.q_est.z};
        adcs_tm.gyro_bias_est = {last_adcs_.gyro_bias_est.x, last_adcs_.gyro_bias_est.y, last_adcs_.gyro_bias_est.z};
        adcs_tm.rw_torque_cmd = {last_adcs_.rw_torque_cmd.x, last_adcs_.rw_torque_cmd.y, last_adcs_.rw_torque_cmd.z};
        adcs_tm.mtq_dipole_cmd = {last_adcs_.mtq_dipole_cmd.x, last_adcs_.mtq_dipole_cmd.y, last_adcs_.mtq_dipole_cmd.z};
        adcs_tm.pointing_error_deg = last_adcs_.pointing_error_deg;
        ccsds::PrimaryHeader ph{};
        ph.seq_count = next_seq();
        emit_packet(ccsds::encode_tm_adcs(
                        ph, make_sec_hdr(3, 26, last_in_eclipse_, last_aos_visible_), adcs_tm, tx_buf_),
                    sink, ctx);
    }

    // 5. Gradual autonomous recorder downlink when ground station AOS is active
    if (last_aos_visible_ && !recorder_.empty()) {
        ccsds::TmRecorderDumpPayload rec{};
        for (int i = 0; i < 2 && recorder_.pop(rec); ++i) {
            ccsds::PrimaryHeader dph{};
            dph.seq_count = next_seq();
            emit_packet(ccsds::encode_tm_recorder_dump(
                            dph, make_sec_hdr(15, 2, last_in_eclipse_, last_aos_visible_), rec, tx_buf_),
                        sink, ctx);
        }
    }
}

}  // namespace asterix
