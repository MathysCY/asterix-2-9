#include "asterix/adcs.hpp"
#include "asterix/ccsds.hpp"
#include "asterix/fdir.hpp"
#include "asterix/flight_recorder.hpp"
#include "asterix/fsm.hpp"
#include "asterix/math_types.hpp"
#include "asterix/obc.hpp"

#include <cmath>
#include <iostream>
#include <vector>

namespace {
int g_failures = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "] " #cond << "\n"; \
            ++g_failures;                                                                \
        }                                                                                \
    } while (false)

void test_ccsds_codec_and_crc() {
    asterix::ccsds::PrimaryHeader pri{};
    pri.seq_count = 123;
    asterix::ccsds::SecondaryHeader sec{};
    sec.pus_service = 8;
    sec.pus_subtype = 1;
    sec.mission_time_ms = 42000;
    sec.flags = asterix::ccsds::flags::kAosVisible;

    asterix::ccsds::TcCommandPayload cmd{};
    cmd.cmd_id = asterix::ccsds::cmd::kSetMode;
    cmd.param_u32 = 3;
    cmd.param_f1 = 12.5f;
    cmd.param_f2 = -3.25f;

    asterix::ccsds::PacketBuffer buf{};
    const std::size_t n = asterix::ccsds::encode_tc_command(pri, sec, cmd, buf);
    CHECK(n == 32);

    asterix::ccsds::DecodedHeader dec{};
    CHECK(asterix::ccsds::decode_headers_and_verify(buf.data(), n, dec) ==
          asterix::ccsds::DecodeError::kOk);
    CHECK(dec.primary.apid == asterix::ccsds::apid::kTcCommand);
    CHECK(dec.primary.seq_count == 123);
    CHECK(dec.secondary.mission_time_ms == 42000);

    asterix::ccsds::TcCommandPayload out{};
    CHECK(asterix::ccsds::decode_tc_command(buf.data() + dec.user_data_offset, dec.user_data_len, out));
    CHECK(out.cmd_id == cmd.cmd_id);
    CHECK(out.param_u32 == 3u);
    CHECK(std::fabs(out.param_f1 - 12.5f) < 1e-6f);

    // Corrupt a payload byte -> CRC mismatch must trigger
    buf[16] ^= 0x55u;
    CHECK(asterix::ccsds::decode_headers_and_verify(buf.data(), n, dec) ==
          asterix::ccsds::DecodeError::kCrcMismatch);
    // Truncated buffer
    CHECK(asterix::ccsds::decode_headers_and_verify(buf.data(), 10, dec) ==
          asterix::ccsds::DecodeError::kTooShort);
}

void test_fsm_transitions() {
    asterix::ModeManager fsm;
    fsm.reset();
    CHECK(fsm.mode() == asterix::FlightMode::BOOT);
    for (int i = 0; i < 3; ++i) {
        fsm.increment_tick();
        fsm.tick_boot_auto_transition();
    }
    CHECK(fsm.mode() == asterix::FlightMode::DETUMBLING);

    // Illegal: DETUMBLING -> PAYLOAD directly
    CHECK(fsm.request_mode(asterix::FlightMode::PAYLOAD, false, 0.9f) ==
          asterix::TransitionResult::kIllegalTransition);

    // Legal: DETUMBLING -> NOMINAL -> PAYLOAD
    CHECK(fsm.request_mode(asterix::FlightMode::NOMINAL, false, 0.9f) ==
          asterix::TransitionResult::kOk);
    CHECK(fsm.request_mode(asterix::FlightMode::PAYLOAD, false, 0.9f) ==
          asterix::TransitionResult::kOk);
    CHECK(fsm.payload_enabled());

    // FDIR lockout prevents entering NOMINAL from SAFE
    fsm.force_safe(asterix::PointingTarget::SUN);
    CHECK(fsm.mode() == asterix::FlightMode::SAFE);
    CHECK(!fsm.payload_enabled());
    CHECK(fsm.request_mode(asterix::FlightMode::NOMINAL, true, 0.9f) ==
          asterix::TransitionResult::kFdirLockout);

    // Low battery blocks NOMINAL
    CHECK(fsm.request_mode(asterix::FlightMode::NOMINAL, false, 0.18f) ==
          asterix::TransitionResult::kLowBattery);
}

void test_adcs_bdot_and_mekf() {
    asterix::AdcsController adcs;
    adcs.reset();

    // True attitude rotated by 25 deg around Z
    const asterix::math::Quat q_true = asterix::math::quat_from_small_angle({0.0f, 0.0f, 0.436f});
    const asterix::math::Vec3 mag_eci{1.5e-5f, 2.2e-5f, 1.0e-5f};
    const asterix::math::Vec3 sun_eci{0.8f, -0.4f, 0.45f};
    const asterix::math::Vec3 nadir_eci{0.0f, 0.0f, -1.0f};

    asterix::AdcsInput in{};
    in.dt_s = 0.1f;
    in.mode = asterix::FlightMode::DETUMBLING;
    in.gyro_meas = {0.15f, -0.10f, 0.08f};
    in.mag_ref_eci = mag_eci;
    in.sun_ref_eci = sun_eci;
    in.nadir_ref_eci = nadir_eci;
    in.mag_meas_body = asterix::math::rotate_eci_to_body(q_true, mag_eci);
    in.sun_meas_body = asterix::math::rotate_eci_to_body(q_true, sun_eci);
    in.sun_valid = true;

    const auto out_bdot = adcs.update(in);
    // B-dot torque = m x B must oppose omega: dot(tau, omega) < 0
    const asterix::math::Vec3 tau_mtq = asterix::math::cross(out_bdot.mtq_dipole_cmd, in.mag_meas_body);
    CHECK(asterix::math::dot(tau_mtq, in.gyro_meas) < 0.0f);

    // Verify MEKF converges accurately (< 1.5 deg) with gyro bias
    asterix::AdcsController mekf;
    mekf.reset();
    asterix::math::Quat q_sim{1.0f, 0.0f, 0.0f, 0.0f};
    const asterix::math::Vec3 omega_true{0.01f, -0.015f, 0.008f};
    const asterix::math::Vec3 true_bias{0.002f, -0.0015f, 0.001f};
    asterix::AdcsOutput out_mekf{};
    for (int k = 0; k < 250; ++k) {
        q_sim = asterix::math::quat_mul(q_sim, asterix::math::quat_from_small_angle(omega_true * 0.1f)).normalized();
        asterix::AdcsInput mi{};
        mi.dt_s = 0.1f;
        mi.mode = asterix::FlightMode::NOMINAL;
        mi.gyro_meas = omega_true + true_bias;
        mi.mag_ref_eci = mag_eci;
        mi.sun_ref_eci = sun_eci;
        mi.nadir_ref_eci = nadir_eci;
        mi.mag_meas_body = asterix::math::rotate_eci_to_body(q_sim, mag_eci);
        mi.sun_meas_body = asterix::math::rotate_eci_to_body(q_sim, sun_eci);
        mi.sun_valid = true;
        out_mekf = mekf.update(mi);
    }
    const float att_err = asterix::math::quat_angle_deg(q_sim, out_mekf.q_est);
    CHECK(att_err < 1.5f);
}

void test_flight_recorder_ring_buffer() {
    asterix::FlightRecorder<8> rec;
    CHECK(rec.empty());
    for (uint32_t i = 0; i < 12; ++i) {
        asterix::ccsds::TmRecorderDumpPayload f{};
        f.recorded_time_ms = i * 1000u;
        rec.push(f);
    }
    CHECK(rec.size() == 8);
    asterix::ccsds::TmRecorderDumpPayload pop_item{};
    CHECK(rec.pop(pop_item));
    // Oldest retained frame after 12 pushes into cap=8 must be index 4
    CHECK(pop_item.recorded_time_ms == 4000u);
    CHECK(rec.size() == 7);
}

void test_fdir_all_five_scenarios() {
    asterix::ModeManager fsm;
    asterix::FdirEngine fdir;
    auto reset_nominal = [&]() {
        fsm.reset();
        fdir.reset();
        for (int i = 0; i < 3; ++i) {
            fsm.increment_tick();
            fsm.tick_boot_auto_transition();
        }
        fsm.request_mode(asterix::FlightMode::NOMINAL, false, 0.9f);
        fsm.request_mode(asterix::FlightMode::PAYLOAD, false, 0.9f);
    };

    // FDIR-01: Debounce check (3 ticks must NOT trigger; 5 ticks MUST trigger & force SAFE)
    reset_nominal();
    asterix::FdirInput in{};
    in.battery_soc = 0.8f;
    in.battery_voltage_v = 12.2f;
    in.temp_obc_c = 25.0f;
    in.temp_bat_c = 22.0f;
    in.gyro_meas = {0.01f, 0.0f, 0.0f};
    fdir.evaluate(in, fsm);  // prime previous samples

    for (int i = 0; i < 3; ++i) {
        in.battery_voltage_v = 10.4f;
        in.battery_soc = 0.15f;
        in.gyro_meas.x += 0.0001f;
        fdir.evaluate(in, fsm);
    }
    CHECK((fdir.active_fault_mask() & 0x01u) == 0u);
    in.battery_voltage_v = 12.2f;
    in.battery_soc = 0.8f;
    in.gyro_meas.x += 0.0001f;
    fdir.evaluate(in, fsm);  // transient cleared

    for (int i = 0; i < 5; ++i) {
        in.battery_voltage_v = 10.3f;
        in.battery_soc = 0.14f;
        in.gyro_meas.x += 0.0001f;
        fdir.evaluate(in, fsm);
    }
    CHECK((fdir.active_fault_mask() & 0x01u) != 0u);
    CHECK(fsm.mode() == asterix::FlightMode::SAFE);
    CHECK(!fsm.payload_enabled());

    // FDIR-02: RW Stall isolates axis 0
    reset_nominal();
    in = asterix::FdirInput{};
    in.gyro_meas = {0.01f, 0.0f, 0.0f};
    in.rw_omega = {50.0f, 10.0f, -10.0f};
    fdir.evaluate(in, fsm);
    for (int i = 0; i < 4; ++i) {
        in.rw_torque_cmd = {0.0015f, 0.0001f, 0.0f};
        in.rw_omega = {50.0f, 10.0f + i * 0.5f, -10.0f};  // RW-X stalled
        in.gyro_meas.x += 0.0001f;
        fdir.evaluate(in, fsm);
    }
    CHECK((fdir.active_fault_mask() & 0x02u) != 0u);
    CHECK(fdir.rw_isolated()[0]);
    CHECK(!fdir.rw_isolated()[1]);

    // FDIR-03: Gyro Drift / Stuck isolates gyro
    reset_nominal();
    in = asterix::FdirInput{};
    in.gyro_meas = {0.05f, 0.05f, 0.05f};
    fdir.evaluate(in, fsm);
    for (int i = 0; i < 5; ++i) {
        in.mekf_innovation = 0.5f;
        in.gyro_meas.x += 0.0001f;
        fdir.evaluate(in, fsm);
    }
    CHECK((fdir.active_fault_mask() & 0x04u) != 0u);
    CHECK(fdir.gyro_isolated());

    // FDIR-04: Thermal Overheat forces SAFE + thermal derate
    reset_nominal();
    in = asterix::FdirInput{};
    in.gyro_meas = {0.01f, 0.0f, 0.0f};
    fdir.evaluate(in, fsm);
    for (int i = 0; i < 6; ++i) {
        in.temp_obc_c = 72.0f;
        in.gyro_meas.x += 0.0001f;
        fdir.evaluate(in, fsm);
    }
    CHECK((fdir.active_fault_mask() & 0x08u) != 0u);
    CHECK(fdir.thermal_derate());
    CHECK(fsm.mode() == asterix::FlightMode::SAFE);

    // FDIR-05: Ground Watchdog forces SAFE & TC_FDIR_RESET clears
    reset_nominal();
    fdir.set_watchdog_timeout(15.0f);
    in = asterix::FdirInput{};
    in.time_since_last_tc_s = 16.0f;
    fdir.evaluate(in, fsm);
    CHECK((fdir.active_fault_mask() & 0x10u) != 0u);
    CHECK(fsm.mode() == asterix::FlightMode::SAFE);

    fdir.reset_faults(0x1Fu, 20.0f);
    CHECK(fdir.active_fault_mask() == 0u);
}

void test_obc_blackout_and_tc_ack() {
    asterix::OnboardComputer obc;
    obc.reset();

    std::vector<std::vector<uint8_t>> pkts;
    auto collect = [](const uint8_t* d, std::size_t len, void* ctx) {
        auto* vec = static_cast<std::vector<std::vector<uint8_t>>*>(ctx);
        vec->emplace_back(d, d + len);
    };

    asterix::ccsds::TcSilStepPayload step{};
    step.dt_s = 0.1f;
    step.mag_ref_eci = {0.0f, 3e-5f, 0.0f};
    step.mag_meas_body = {0.0f, 3e-5f, 0.0f};
    step.sun_ref_eci = {1.0f, 0.0f, 0.0f};
    step.sun_meas_body = {1.0f, 0.0f, 0.0f};
    step.nadir_ref_eci = {0.0f, 0.0f, -1.0f};
    step.aos_visible = 0;  // blackout

    asterix::math::Quat q_sim{1.0f, 0.0f, 0.0f, 0.0f};
    const asterix::math::Vec3 w_sim{0.06f, -0.02f, 0.01f};
    const asterix::math::Vec3 mag_eci{0.0f, 3e-5f, 0.0f};
    const asterix::math::Vec3 sun_eci{1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 30; ++i) {
        q_sim = asterix::math::quat_mul(q_sim, asterix::math::quat_from_small_angle(w_sim * 0.1f)).normalized();
        const auto m_b = asterix::math::rotate_eci_to_body(q_sim, mag_eci);
        const auto s_b = asterix::math::rotate_eci_to_body(q_sim, sun_eci);
        step.mag_meas_body = {m_b.x, m_b.y, m_b.z};
        step.sun_meas_body = {s_b.x, s_b.y, s_b.z};
        step.gyro_meas = {w_sim.x + 0.0002f * static_cast<float>((i % 2) ? 1 : -1), w_sim.y, w_sim.z};
        step.rw_omega_meas = {static_cast<float>(i) * 2.0f, -static_cast<float>(i), static_cast<float>(i) * 0.5f};
        obc.step_sil(step, collect, &pkts);
    }
    CHECK(obc.recorder().size() == 3);

    // Send TC_PING
    asterix::ccsds::PrimaryHeader pri{};
    pri.seq_count = 77;
    asterix::ccsds::SecondaryHeader sec{};
    sec.pus_service = 8;
    sec.pus_subtype = 1;
    asterix::ccsds::TcCommandPayload ping{};
    ping.cmd_id = asterix::ccsds::cmd::kPing;
    asterix::ccsds::PacketBuffer buf{};
    const std::size_t n = asterix::ccsds::encode_tc_command(pri, sec, ping, buf);

    pkts.clear();
    obc.process_packet(buf.data(), n, collect, &pkts);
    CHECK(pkts.size() == 1);
    asterix::ccsds::DecodedHeader dh{};
    CHECK(asterix::ccsds::decode_headers_and_verify(pkts[0].data(), pkts[0].size(), dh) ==
          asterix::ccsds::DecodeError::kOk);
    CHECK(dh.primary.apid == asterix::ccsds::apid::kTmTcAck);
}

}  // namespace

int main() {
    test_ccsds_codec_and_crc();
    test_fsm_transitions();
    test_adcs_bdot_and_mekf();
    test_flight_recorder_ring_buffer();
    test_fdir_all_five_scenarios();
    test_obc_blackout_and_tc_ack();

    if (g_failures == 0) {
        std::cout << "ALL ASTERIX 2-9 FSW TESTS PASSED\n";
        return 0;
    }
    std::cerr << g_failures << " TEST(S) FAILED\n";
    return 1;
}
