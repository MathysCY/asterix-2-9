#include "asterix/ccsds.hpp"

#include <bit>
#include <cstring>

namespace asterix::ccsds {
namespace {

inline void write_u16_be(uint8_t* dst, uint16_t val) noexcept {
    dst[0] = static_cast<uint8_t>((val >> 8) & 0xFFu);
    dst[1] = static_cast<uint8_t>(val & 0xFFu);
}

inline void write_u32_be(uint8_t* dst, uint32_t val) noexcept {
    dst[0] = static_cast<uint8_t>((val >> 24) & 0xFFu);
    dst[1] = static_cast<uint8_t>((val >> 16) & 0xFFu);
    dst[2] = static_cast<uint8_t>((val >> 8) & 0xFFu);
    dst[3] = static_cast<uint8_t>(val & 0xFFu);
}

inline void write_f32_be(uint8_t* dst, float val) noexcept {
    uint32_t bits = std::bit_cast<uint32_t>(val);
    write_u32_be(dst, bits);
}

inline uint16_t read_u16_be(const uint8_t* src) noexcept {
    return static_cast<uint16_t>((static_cast<uint16_t>(src[0]) << 8) |
                                 static_cast<uint16_t>(src[1]));
}

inline uint32_t read_u32_be(const uint8_t* src) noexcept {
    return (static_cast<uint32_t>(src[0]) << 24) |
           (static_cast<uint32_t>(src[1]) << 16) |
           (static_cast<uint32_t>(src[2]) << 8) |
           static_cast<uint32_t>(src[3]);
}

inline float read_f32_be(const uint8_t* src) noexcept {
    uint32_t bits = read_u32_be(src);
    return std::bit_cast<float>(bits);
}

std::size_t finalize_packet(const PrimaryHeader& pri, const SecondaryHeader& sec,
                            std::size_t user_data_len, PacketBuffer& out) noexcept {
    const std::size_t total_len = kHeaderTotalSize + user_data_len + kCrcSize;
    if (total_len > kMaxPacketSize) {
        return 0;
    }

    const uint16_t word0 = static_cast<uint16_t>(
        ((static_cast<uint16_t>(pri.version) & 0x07u) << 13) |
        ((static_cast<uint16_t>(pri.type) & 0x01u) << 12) |
        ((pri.sec_hdr_flag ? 1u : 0u) << 11) |
        (pri.apid & 0x07FFu));

    const uint16_t word1 = static_cast<uint16_t>(
        ((static_cast<uint16_t>(pri.seq_flags) & 0x03u) << 14) |
        (pri.seq_count & 0x3FFFu));

    const uint16_t data_len_field = static_cast<uint16_t>(kSecondaryHeaderSize + user_data_len + kCrcSize - 1);

    write_u16_be(&out[0], word0);
    write_u16_be(&out[2], word1);
    write_u16_be(&out[4], data_len_field);

    out[6] = sec.pus_service;
    out[7] = sec.pus_subtype;
    write_u32_be(&out[8], sec.mission_time_ms);
    write_u16_be(&out[12], sec.flags);

    const uint16_t crc = crc16_ccitt_false(out.data(), kHeaderTotalSize + user_data_len);
    write_u16_be(&out[kHeaderTotalSize + user_data_len], crc);
    return total_len;
}

}  // namespace

uint16_t crc16_ccitt_false(const uint8_t* data, std::size_t length) noexcept {
    uint16_t crc = 0xFFFFu;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

DecodeError decode_headers_and_verify(const uint8_t* buf, std::size_t len, DecodedHeader& out) noexcept {
    if (buf == nullptr || len < kHeaderTotalSize + kCrcSize) {
        return DecodeError::kTooShort;
    }

    const uint16_t word0 = read_u16_be(&buf[0]);
    const uint16_t word1 = read_u16_be(&buf[2]);
    const uint16_t data_len_field = read_u16_be(&buf[4]);

    out.primary.version = static_cast<uint8_t>((word0 >> 13) & 0x07u);
    out.primary.type = ((word0 >> 12) & 0x01u) ? PacketType::TC : PacketType::TM;
    out.primary.sec_hdr_flag = ((word0 >> 11) & 0x01u) != 0u;
    out.primary.apid = static_cast<uint16_t>(word0 & 0x07FFu);
    out.primary.seq_flags = static_cast<uint8_t>((word1 >> 14) & 0x03u);
    out.primary.seq_count = static_cast<uint16_t>(word1 & 0x3FFFu);
    out.primary.packet_data_len = data_len_field;

    if (out.primary.version != 0 || !out.primary.sec_hdr_flag) {
        return DecodeError::kInvalidVersion;
    }

    const std::size_t expected_total = kPrimaryHeaderSize + static_cast<std::size_t>(data_len_field) + 1;
    if (expected_total < kHeaderTotalSize + kCrcSize || expected_total > kMaxPacketSize || len < expected_total) {
        return DecodeError::kInvalidLength;
    }

    const uint16_t expected_crc = crc16_ccitt_false(buf, expected_total - kCrcSize);
    const uint16_t actual_crc = read_u16_be(&buf[expected_total - kCrcSize]);
    if (expected_crc != actual_crc) {
        return DecodeError::kCrcMismatch;
    }

    out.secondary.pus_service = buf[6];
    out.secondary.pus_subtype = buf[7];
    out.secondary.mission_time_ms = read_u32_be(&buf[8]);
    out.secondary.flags = read_u16_be(&buf[12]);

    out.user_data_offset = kHeaderTotalSize;
    out.user_data_len = expected_total - kHeaderTotalSize - kCrcSize;
    out.total_len = expected_total;
    return DecodeError::kOk;
}

std::size_t encode_tm_hk(const PrimaryHeader& pri, const SecondaryHeader& sec, const TmHkPayload& p,
                         PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    d[0] = p.mode;
    d[1] = p.fdir_fault_mask;
    d[2] = p.isolated_mask;
    d[3] = p.reserved;
    write_u16_be(&d[4], p.stored_frames);
    write_u16_be(&d[6], p.tc_rx_count);
    write_f32_be(&d[8], p.battery_soc);
    write_f32_be(&d[12], p.battery_voltage_v);
    write_f32_be(&d[16], p.solar_power_w);
    write_f32_be(&d[20], p.load_power_w);
    write_f32_be(&d[24], p.temp_obc_c);
    write_f32_be(&d[28], p.temp_bat_c);
    write_f32_be(&d[32], p.pointing_error_deg);
    write_f32_be(&d[36], p.mekf_innovation);
    for (std::size_t i = 0; i < 3; ++i) {
        write_f32_be(&d[40 + i * 4], p.omega_est[i]);
        write_f32_be(&d[52 + i * 4], p.rw_omega[i]);
    }
    write_u32_be(&d[64], p.uptime_ticks);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmHk;
    return finalize_packet(ph, sec, TmHkPayload::kWireSize, out);
}

std::size_t encode_tm_adcs(const PrimaryHeader& pri, const SecondaryHeader& sec, const TmAdcsPayload& p,
                           PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    std::size_t off = 0;
    for (float v : p.q_est) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    for (float v : p.gyro_bias_est) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    for (float v : p.rw_torque_cmd) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    for (float v : p.mtq_dipole_cmd) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    write_f32_be(&d[off], p.pointing_error_deg);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmAdcs;
    return finalize_packet(ph, sec, TmAdcsPayload::kWireSize, out);
}

std::size_t encode_tm_fdir_event(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                 const TmFdirEventPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    d[0] = p.fault_id;
    d[1] = p.severity;
    d[2] = p.state;
    d[3] = p.action_code;
    write_u32_be(&d[4], p.event_seq);
    write_f32_be(&d[8], p.measured_value);
    write_f32_be(&d[12], p.threshold_value);
    write_f32_be(&d[16], p.mission_time_s);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmFdirEvent;
    return finalize_packet(ph, sec, TmFdirEventPayload::kWireSize, out);
}

std::size_t encode_tm_recorder_dump(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                    const TmRecorderDumpPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    write_u32_be(&d[0], p.recorded_time_ms);
    d[4] = p.mode;
    d[5] = p.fdir_fault_mask;
    write_u16_be(&d[6], p.seq);
    write_f32_be(&d[8], p.battery_soc);
    write_f32_be(&d[12], p.battery_voltage_v);
    write_f32_be(&d[16], p.temp_obc_c);
    write_f32_be(&d[20], p.temp_bat_c);
    write_f32_be(&d[24], p.pointing_error_deg);
    write_f32_be(&d[28], p.omega_norm_dps);
    write_f32_be(&d[32], p.solar_power_w);
    write_f32_be(&d[36], p.mekf_innovation);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmRecorderDump;
    return finalize_packet(ph, sec, TmRecorderDumpPayload::kWireSize, out);
}

std::size_t encode_tc_command(const PrimaryHeader& pri, const SecondaryHeader& sec,
                              const TcCommandPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    d[0] = p.cmd_id;
    d[1] = p.reserved[0];
    d[2] = p.reserved[1];
    d[3] = p.reserved[2];
    write_u32_be(&d[4], p.param_u32);
    write_f32_be(&d[8], p.param_f1);
    write_f32_be(&d[12], p.param_f2);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TC;
    ph.apid = apid::kTcCommand;
    return finalize_packet(ph, sec, TcCommandPayload::kWireSize, out);
}

std::size_t encode_tm_tc_ack(const PrimaryHeader& pri, const SecondaryHeader& sec,
                             const TmTcAckPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    write_u16_be(&d[0], p.tc_seq_count);
    d[2] = p.cmd_id;
    d[3] = p.status_code;
    write_u32_be(&d[4], p.detail_code);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmTcAck;
    return finalize_packet(ph, sec, TmTcAckPayload::kWireSize, out);
}

std::size_t encode_tc_sil_step(const PrimaryHeader& pri, const SecondaryHeader& sec,
                               const TcSilStepPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    std::size_t off = 0;
    auto push_f = [&](float v) {
        write_f32_be(&d[off], v);
        off += 4;
    };
    auto push_v3 = [&](const std::array<float, 3>& arr) {
        for (float v : arr) {
            push_f(v);
        }
    };
    push_f(p.dt_s);
    push_v3(p.gyro_meas);
    push_v3(p.mag_meas_body);
    push_v3(p.mag_ref_eci);
    push_v3(p.sun_meas_body);
    push_v3(p.sun_ref_eci);
    push_v3(p.nadir_ref_eci);
    push_v3(p.rw_omega_meas);
    push_f(p.battery_soc);
    push_f(p.battery_voltage_v);
    push_f(p.solar_power_w);
    push_f(p.load_power_w);
    push_f(p.temp_obc_c);
    push_f(p.temp_bat_c);
    d[off++] = p.in_eclipse;
    d[off++] = p.sun_valid;
    d[off++] = p.aos_visible;
    d[off++] = p.reserved;

    PrimaryHeader ph = pri;
    ph.type = PacketType::TC;
    ph.apid = apid::kTcSilStep;
    return finalize_packet(ph, sec, TcSilStepPayload::kWireSize, out);
}

std::size_t encode_tm_sil_actuator(const PrimaryHeader& pri, const SecondaryHeader& sec,
                                   const TmSilActuatorPayload& p, PacketBuffer& out) noexcept {
    uint8_t* d = &out[kHeaderTotalSize];
    std::size_t off = 0;
    for (float v : p.rw_torque_cmd) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    for (float v : p.mtq_dipole_cmd) {
        write_f32_be(&d[off], v);
        off += 4;
    }
    d[off++] = p.mode;
    d[off++] = p.payload_enabled;
    d[off++] = p.fdir_fault_mask;
    d[off++] = p.isolated_mask;
    write_u32_be(&d[off], p.tick_seq);

    PrimaryHeader ph = pri;
    ph.type = PacketType::TM;
    ph.apid = apid::kTmSilActuator;
    return finalize_packet(ph, sec, TmSilActuatorPayload::kWireSize, out);
}

bool decode_tc_command(const uint8_t* user_data, std::size_t len, TcCommandPayload& out) noexcept {
    if (user_data == nullptr || len != TcCommandPayload::kWireSize) {
        return false;
    }
    out.cmd_id = user_data[0];
    out.reserved = {user_data[1], user_data[2], user_data[3]};
    out.param_u32 = read_u32_be(&user_data[4]);
    out.param_f1 = read_f32_be(&user_data[8]);
    out.param_f2 = read_f32_be(&user_data[12]);
    return true;
}

bool decode_tc_sil_step(const uint8_t* user_data, std::size_t len, TcSilStepPayload& out) noexcept {
    if (user_data == nullptr || len != TcSilStepPayload::kWireSize) {
        return false;
    }
    std::size_t off = 0;
    auto pop_f = [&]() -> float {
        float v = read_f32_be(&user_data[off]);
        off += 4;
        return v;
    };
    auto pop_v3 = [&](std::array<float, 3>& arr) {
        for (float& v : arr) {
            v = pop_f();
        }
    };
    out.dt_s = pop_f();
    pop_v3(out.gyro_meas);
    pop_v3(out.mag_meas_body);
    pop_v3(out.mag_ref_eci);
    pop_v3(out.sun_meas_body);
    pop_v3(out.sun_ref_eci);
    pop_v3(out.nadir_ref_eci);
    pop_v3(out.rw_omega_meas);
    out.battery_soc = pop_f();
    out.battery_voltage_v = pop_f();
    out.solar_power_w = pop_f();
    out.load_power_w = pop_f();
    out.temp_obc_c = pop_f();
    out.temp_bat_c = pop_f();
    out.in_eclipse = user_data[off++];
    out.sun_valid = user_data[off++];
    out.aos_visible = user_data[off++];
    out.reserved = user_data[off++];
    return true;
}

bool decode_tm_hk(const uint8_t* user_data, std::size_t len, TmHkPayload& out) noexcept {
    if (user_data == nullptr || len != TmHkPayload::kWireSize) {
        return false;
    }
    out.mode = user_data[0];
    out.fdir_fault_mask = user_data[1];
    out.isolated_mask = user_data[2];
    out.reserved = user_data[3];
    out.stored_frames = read_u16_be(&user_data[4]);
    out.tc_rx_count = read_u16_be(&user_data[6]);
    out.battery_soc = read_f32_be(&user_data[8]);
    out.battery_voltage_v = read_f32_be(&user_data[12]);
    out.solar_power_w = read_f32_be(&user_data[16]);
    out.load_power_w = read_f32_be(&user_data[20]);
    out.temp_obc_c = read_f32_be(&user_data[24]);
    out.temp_bat_c = read_f32_be(&user_data[28]);
    out.pointing_error_deg = read_f32_be(&user_data[32]);
    out.mekf_innovation = read_f32_be(&user_data[36]);
    for (std::size_t i = 0; i < 3; ++i) {
        out.omega_est[i] = read_f32_be(&user_data[40 + i * 4]);
        out.rw_omega[i] = read_f32_be(&user_data[52 + i * 4]);
    }
    out.uptime_ticks = read_u32_be(&user_data[64]);
    return true;
}

}  // namespace asterix::ccsds
