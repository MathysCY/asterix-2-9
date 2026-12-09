#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace asterix::ccsds {

inline constexpr std::size_t kPrimaryHeaderSize = 6;
inline constexpr std::size_t kSecondaryHeaderSize = 8;
inline constexpr std::size_t kCrcSize = 2;
inline constexpr std::size_t kHeaderTotalSize = kPrimaryHeaderSize + kSecondaryHeaderSize;
inline constexpr std::size_t kMaxPacketSize = 256;

enum class PacketType : uint8_t {
    TM = 0,
    TC = 1,
};

namespace apid {
inline constexpr uint16_t kTmHk = 0x010;
inline constexpr uint16_t kTmAdcs = 0x020;
inline constexpr uint16_t kTmFdirEvent = 0x030;
inline constexpr uint16_t kTmRecorderDump = 0x040;
inline constexpr uint16_t kTcCommand = 0x100;
inline constexpr uint16_t kTmTcAck = 0x101;
inline constexpr uint16_t kTcSilStep = 0x200;
inline constexpr uint16_t kTmSilActuator = 0x201;
}  // namespace apid

namespace flags {
inline constexpr uint16_t kInEclipse = 1u << 0;
inline constexpr uint16_t kAosVisible = 1u << 1;
inline constexpr uint16_t kFdirActive = 1u << 2;
inline constexpr uint16_t kRecorderHasData = 1u << 3;
inline constexpr uint16_t kGyroIsolated = 1u << 4;
inline constexpr uint16_t kRwIsolated = 1u << 5;
inline constexpr uint16_t kPayloadOn = 1u << 6;
}  // namespace flags

namespace cmd {
inline constexpr uint8_t kPing = 1;
inline constexpr uint8_t kSetMode = 2;
inline constexpr uint8_t kSetPointingTarget = 3;
inline constexpr uint8_t kFdirReset = 4;
inline constexpr uint8_t kDumpRecorder = 5;
inline constexpr uint8_t kSetPayload = 6;
inline constexpr uint8_t kSetWatchdog = 7;
inline constexpr uint8_t kObcReset = 8;
}  // namespace cmd

namespace ack_status {
inline constexpr uint8_t kOk = 0;
inline constexpr uint8_t kCrcErr = 1;
inline constexpr uint8_t kIllegalTransition = 2;
inline constexpr uint8_t kFdirLockout = 3;
inline constexpr uint8_t kInvalidParam = 4;
}  // namespace ack_status

struct PrimaryHeader {
    uint8_t version{0};
    PacketType type{PacketType::TM};
    bool sec_hdr_flag{true};
    uint16_t apid{0};
    uint8_t seq_flags{0b11};
    uint16_t seq_count{0};
    uint16_t packet_data_len{0};
};

struct SecondaryHeader {
    uint8_t pus_service{0};
    uint8_t pus_subtype{0};
    uint32_t mission_time_ms{0};
    uint16_t flags{0};
};

struct TmHkPayload {
    static constexpr std::size_t kWireSize = 68;
    uint8_t mode{0};
    uint8_t fdir_fault_mask{0};
    uint8_t isolated_mask{0};
    uint8_t reserved{0};
    uint16_t stored_frames{0};
    uint16_t tc_rx_count{0};
    float battery_soc{0.0f};
    float battery_voltage_v{0.0f};
    float solar_power_w{0.0f};
    float load_power_w{0.0f};
    float temp_obc_c{0.0f};
    float temp_bat_c{0.0f};
    float pointing_error_deg{0.0f};
    float mekf_innovation{0.0f};
    std::array<float, 3> omega_est{};
    std::array<float, 3> rw_omega{};
    uint32_t uptime_ticks{0};
};

struct TmAdcsPayload {
    static constexpr std::size_t kWireSize = 56;
    std::array<float, 4> q_est{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> gyro_bias_est{};
    std::array<float, 3> rw_torque_cmd{};
    std::array<float, 3> mtq_dipole_cmd{};
    float pointing_error_deg{0.0f};
};

struct TmFdirEventPayload {
    static constexpr std::size_t kWireSize = 20;
    uint8_t fault_id{0};
    uint8_t severity{0};
    uint8_t state{0};
    uint8_t action_code{0};
    uint32_t event_seq{0};
    float measured_value{0.0f};
    float threshold_value{0.0f};
    float mission_time_s{0.0f};
};

struct TmRecorderDumpPayload {
    static constexpr std::size_t kWireSize = 40;
    uint32_t recorded_time_ms{0};
    uint8_t mode{0};
    uint8_t fdir_fault_mask{0};
    uint16_t seq{0};
    float battery_soc{0.0f};
    float battery_voltage_v{0.0f};
    float temp_obc_c{0.0f};
    float temp_bat_c{0.0f};
    float pointing_error_deg{0.0f};
    float omega_norm_dps{0.0f};
    float solar_power_w{0.0f};
    float mekf_innovation{0.0f};
};

struct TcCommandPayload {
    static constexpr std::size_t kWireSize = 16;
    uint8_t cmd_id{0};
    std::array<uint8_t, 3> reserved{};
    uint32_t param_u32{0};
    float param_f1{0.0f};
    float param_f2{0.0f};
};

struct TmTcAckPayload {
    static constexpr std::size_t kWireSize = 8;
    uint16_t tc_seq_count{0};
    uint8_t cmd_id{0};
    uint8_t status_code{0};
    uint32_t detail_code{0};
};

struct TcSilStepPayload {
    static constexpr std::size_t kWireSize = 116;
    float dt_s{0.1f};
    std::array<float, 3> gyro_meas{};
    std::array<float, 3> mag_meas_body{};
    std::array<float, 3> mag_ref_eci{};
    std::array<float, 3> sun_meas_body{};
    std::array<float, 3> sun_ref_eci{};
    std::array<float, 3> nadir_ref_eci{};
    std::array<float, 3> rw_omega_meas{};
    float battery_soc{1.0f};
    float battery_voltage_v{12.4f};
    float solar_power_w{0.0f};
    float load_power_w{0.0f};
    float temp_obc_c{20.0f};
    float temp_bat_c{20.0f};
    uint8_t in_eclipse{0};
    uint8_t sun_valid{1};
    uint8_t aos_visible{1};
    uint8_t reserved{0};
};

struct TmSilActuatorPayload {
    static constexpr std::size_t kWireSize = 32;
    std::array<float, 3> rw_torque_cmd{};
    std::array<float, 3> mtq_dipole_cmd{};
    uint8_t mode{0};
    uint8_t payload_enabled{0};
    uint8_t fdir_fault_mask{0};
    uint8_t isolated_mask{0};
    uint32_t tick_seq{0};
};

using PacketBuffer = std::array<uint8_t, kMaxPacketSize>;

uint16_t crc16_ccitt_false(const uint8_t* data, std::size_t length) noexcept;

enum class DecodeError : uint8_t {
    kOk = 0,
    kTooShort,
    kInvalidLength,
    kCrcMismatch,
    kUnsupportedApid,
    kInvalidVersion,
};

struct DecodedHeader {
    PrimaryHeader primary{};
    SecondaryHeader secondary{};
    std::size_t user_data_offset{0};
    std::size_t user_data_len{0};
    std::size_t total_len{0};
};

DecodeError decode_headers_and_verify(const uint8_t* buf, std::size_t len, DecodedHeader& out) noexcept;

std::size_t encode_tm_hk(const PrimaryHeader& pri, const SecondaryHeader& sec, const TmHkPayload& p,
                         PacketBuffer& out) noexcept;
std::size_t encode_tm_adcs(const PrimaryHeader& pri, const SecondaryHeader& sec, const TmAdcsPayload& p,
                           PacketBuffer& out) noexcept;
std::size_t encode_tm_fdir_event(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                 const TmFdirEventPayload& p, PacketBuffer& out) noexcept;
std::size_t encode_tm_recorder_dump(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                    const TmRecorderDumpPayload& p, PacketBuffer& out) noexcept;
std::size_t encode_tc_command(const PrimaryHeader& pri, const SecondaryHeader& sec,
                              const TcCommandPayload& p, PacketBuffer& out) noexcept;
std::size_t encode_tm_tc_ack(const PrimaryHeader& pri, const SecondaryHeader& sec,
                             const TmTcAckPayload& p, PacketBuffer& out) noexcept;
std::size_t encode_tc_sil_step(const PrimaryHeader& pri, const SecondaryHeader& sec,
                               const TcSilStepPayload& p, PacketBuffer& out) noexcept;
std::size_t encode_tm_sil_actuator(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                   const TmSilActuatorPayload& p, PacketBuffer& out) noexcept;

bool decode_tc_command(const uint8_t* user_data, std::size_t len, TcCommandPayload& out) noexcept;
bool decode_tc_sil_step(const uint8_t* user_data, std::size_t len, TcSilStepPayload& out) noexcept;
bool decode_tm_hk(const uint8_t* user_data, std::size_t len, TmHkPayload& out) noexcept;

}  // namespace asterix::ccsds
