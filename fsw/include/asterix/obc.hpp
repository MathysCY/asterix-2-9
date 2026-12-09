#pragma once

#include "asterix/adcs.hpp"
#include "asterix/ccsds.hpp"
#include "asterix/fdir.hpp"
#include "asterix/flight_recorder.hpp"
#include "asterix/fsm.hpp"

#include <cstddef>
#include <cstdint>

namespace asterix {

using PacketSink = void (*)(const uint8_t* data, std::size_t len, void* user_ctx);

class OnboardComputer {
public:
    void reset() noexcept;

    void process_packet(const uint8_t* data, std::size_t len, PacketSink sink, void* ctx) noexcept;
    void step_sil(const ccsds::TcSilStepPayload& in, PacketSink sink, void* ctx) noexcept;

    const ModeManager& fsm() const noexcept { return fsm_; }
    const FdirEngine& fdir() const noexcept { return fdir_; }
    const AdcsController& adcs() const noexcept { return adcs_; }
    const FlightRecorder<512>& recorder() const noexcept { return recorder_; }
    uint32_t uptime_ticks() const noexcept { return uptime_ticks_; }
    uint16_t tc_rx_count() const noexcept { return tc_rx_count_; }

private:
    void handle_tc_command(const ccsds::PrimaryHeader& pri, const ccsds::TcCommandPayload& tc,
                           PacketSink sink, void* ctx) noexcept;
    void emit_packet(std::size_t len, PacketSink sink, void* ctx) noexcept;
    ccsds::SecondaryHeader make_sec_hdr(uint8_t svc, uint8_t sub,
                                        bool in_eclipse, bool aos_visible) const noexcept;
    uint16_t next_seq() noexcept;

    ModeManager fsm_{};
    AdcsController adcs_{};
    FdirEngine fdir_{};
    FlightRecorder<512> recorder_{};

    ccsds::PacketBuffer tx_buf_{};
    uint16_t tm_seq_{0};
    uint32_t uptime_ticks_{0};
    double mission_time_s_{0.0};
    double last_tc_time_s_{0.0};
    uint16_t tc_rx_count_{0};
    bool last_in_eclipse_{false};
    bool last_aos_visible_{true};
    AdcsOutput last_adcs_{};
};

}  // namespace asterix
