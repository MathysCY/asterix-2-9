#include "asterix/ccsds.hpp"
#include "asterix/hal.hpp"
#include "asterix/obc.hpp"

#include <array>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>

namespace {
volatile std::sig_atomic_t g_running = 1;

void signal_handler(int) { g_running = 0; }

void udp_sink(const uint8_t* data, std::size_t len, void* ctx) {
    auto* link = static_cast<asterix::hal::UdpSilLink*>(ctx);
    link->send(data, len);
}

int print_sample_hk() {
    asterix::ccsds::PrimaryHeader pri{};
    pri.seq_count = 42;
    asterix::ccsds::SecondaryHeader sec{};
    sec.pus_service = 3;
    sec.pus_subtype = 25;
    sec.mission_time_ms = 123456;
    sec.flags = asterix::ccsds::flags::kAosVisible | asterix::ccsds::flags::kPayloadOn;

    asterix::ccsds::TmHkPayload hk{};
    hk.mode = 3;
    hk.fdir_fault_mask = 0;
    hk.isolated_mask = 0;
    hk.stored_frames = 12;
    hk.tc_rx_count = 7;
    hk.battery_soc = 0.875f;
    hk.battery_voltage_v = 12.15f;
    hk.solar_power_w = 9.4f;
    hk.load_power_w = 4.5f;
    hk.temp_obc_c = 28.5f;
    hk.temp_bat_c = 21.25f;
    hk.pointing_error_deg = 0.75f;
    hk.mekf_innovation = 0.012f;
    hk.omega_est = {0.001f, -0.002f, 0.0005f};
    hk.rw_omega = {120.0f, -45.0f, 30.0f};
    hk.uptime_ticks = 999;

    asterix::ccsds::PacketBuffer buf{};
    const std::size_t n = asterix::ccsds::encode_tm_hk(pri, sec, hk, buf);
    for (std::size_t i = 0; i < n; ++i) {
        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(buf[i]);
    }
    std::cout << "\n";
    return 0;
}

int run_selftest() {
    asterix::OnboardComputer obc;
    obc.reset();

    asterix::ccsds::TcSilStepPayload step{};
    step.dt_s = 0.1f;
    step.mag_meas_body = {0.0f, 3e-5f, 0.0f};
    step.mag_ref_eci = {0.0f, 3e-5f, 0.0f};
    step.sun_meas_body = {1.0f, 0.0f, 0.0f};
    step.sun_ref_eci = {1.0f, 0.0f, 0.0f};
    step.nadir_ref_eci = {0.0f, 0.0f, -1.0f};

    std::size_t emitted = 0;
    auto count_sink = [](const uint8_t*, std::size_t, void* ctx) {
        auto* c = static_cast<std::size_t*>(ctx);
        ++(*c);
    };

    for (int i = 0; i < 10; ++i) {
        obc.step_sil(step, count_sink, &emitted);
    }
    if (obc.fsm().mode() != asterix::FlightMode::DETUMBLING || emitted == 0) {
        std::cerr << "SELFTEST_FAILED\n";
        return 1;
    }
    std::cout << "ASTERIX_FSW_SELFTEST_OK ticks=" << obc.uptime_ticks() << " pkts=" << emitted << "\n";
    return 0;
}
}  // namespace

int main(int argc, char* argv[]) {
    uint16_t port = 9001;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--selftest") {
            return run_selftest();
        }
        if (arg == "--encode-sample-hk") {
            return print_sample_hk();
        }
        if (arg == "--port" && (i + 1) < argc) {
            port = static_cast<uint16_t>(std::atoi(argv[++i]));
        }
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    asterix::hal::UdpSilLink link;
    if (!link.bind_port(port)) {
        std::cerr << "Failed to bind UDP port " << port << "\n";
        return 1;
    }

    asterix::OnboardComputer obc;
    obc.reset();

    std::cout << "ASTERIX_FSW_READY port=" << port << std::endl;

    std::array<uint8_t, asterix::ccsds::kMaxPacketSize> rx_buf{};
    while (g_running) {
        const int n = link.recv(rx_buf.data(), rx_buf.size(), 250);
        if (n > 0) {
            obc.process_packet(rx_buf.data(), static_cast<std::size_t>(n), udp_sink, &link);
        }
    }
    return 0;
}
