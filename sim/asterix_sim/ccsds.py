"""CCSDS 133.0-B-2 Space Packet & ECSS PUS codec matching fsw/src/ccsds.cpp bit-for-bit."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any


PRIMARY_HDR_SIZE = 6
SECONDARY_HDR_SIZE = 8
CRC_SIZE = 2
HEADER_TOTAL_SIZE = PRIMARY_HDR_SIZE + SECONDARY_HDR_SIZE


class PacketType(IntEnum):
    TM = 0
    TC = 1


class Apid(IntEnum):
    TM_HK = 0x010
    TM_ADCS = 0x020
    TM_FDIR_EVENT = 0x030
    TM_RECORDER_DUMP = 0x040
    TC_COMMAND = 0x100
    TM_TC_ACK = 0x101
    TC_SIL_STEP = 0x200
    TM_SIL_ACTUATOR = 0x201


class CmdId(IntEnum):
    PING = 1
    SET_MODE = 2
    SET_POINTING_TARGET = 3
    FDIR_RESET = 4
    DUMP_RECORDER = 5
    SET_PAYLOAD = 6
    SET_WATCHDOG = 7
    OBC_RESET = 8


class ModeId(IntEnum):
    BOOT = 0
    DETUMBLING = 1
    SAFE = 2
    NOMINAL = 3
    PAYLOAD = 4


APID_NAMES: dict[int, str] = {
    Apid.TM_HK: "TM_HK",
    Apid.TM_ADCS: "TM_ADCS",
    Apid.TM_FDIR_EVENT: "TM_FDIR_EVENT",
    Apid.TM_RECORDER_DUMP: "TM_RECORDER_DUMP",
    Apid.TC_COMMAND: "TC_COMMAND",
    Apid.TM_TC_ACK: "TM_TC_ACK",
    Apid.TC_SIL_STEP: "TC_SIL_STEP",
    Apid.TM_SIL_ACTUATOR: "TM_SIL_ACTUATOR",
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class PrimaryHeader:
    version: int = 0
    pkt_type: int = PacketType.TM
    sec_hdr_flag: bool = True
    apid: int = Apid.TM_HK
    seq_flags: int = 0b11
    seq_count: int = 0
    packet_data_len: int = 0


@dataclass
class SecondaryHeader:
    pus_service: int = 0
    pus_subtype: int = 0
    mission_time_ms: int = 0
    flags: int = 0


@dataclass
class TmHkPayload:
    mode: int = 0
    fdir_fault_mask: int = 0
    isolated_mask: int = 0
    reserved: int = 0
    stored_frames: int = 0
    tc_rx_count: int = 0
    battery_soc: float = 0.0
    battery_voltage_v: float = 0.0
    solar_power_w: float = 0.0
    load_power_w: float = 0.0
    temp_obc_c: float = 0.0
    temp_bat_c: float = 0.0
    pointing_error_deg: float = 0.0
    mekf_innovation: float = 0.0
    omega_est: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rw_omega: tuple[float, float, float] = (0.0, 0.0, 0.0)
    uptime_ticks: int = 0


@dataclass
class TmAdcsPayload:
    q_est: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    gyro_bias_est: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rw_torque_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mtq_dipole_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
    pointing_error_deg: float = 0.0


@dataclass
class TmFdirEventPayload:
    fault_id: int = 0
    severity: int = 0
    state: int = 0
    action_code: int = 0
    event_seq: int = 0
    measured_value: float = 0.0
    threshold_value: float = 0.0
    mission_time_s: float = 0.0


@dataclass
class TmRecorderDumpPayload:
    recorded_time_ms: int = 0
    mode: int = 0
    fdir_fault_mask: int = 0
    seq: int = 0
    battery_soc: float = 0.0
    battery_voltage_v: float = 0.0
    temp_obc_c: float = 0.0
    temp_bat_c: float = 0.0
    pointing_error_deg: float = 0.0
    omega_norm_dps: float = 0.0
    solar_power_w: float = 0.0
    mekf_innovation: float = 0.0


@dataclass
class TcCommandPayload:
    cmd_id: int = 1
    reserved: tuple[int, int, int] = (0, 0, 0)
    param_u32: int = 0
    param_f1: float = 0.0
    param_f2: float = 0.0


@dataclass
class TmTcAckPayload:
    tc_seq_count: int = 0
    cmd_id: int = 0
    status_code: int = 0
    detail_code: int = 0


@dataclass
class TcSilStepPayload:
    dt_s: float = 0.1
    gyro_meas: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mag_meas_body: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mag_ref_eci: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sun_meas_body: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sun_ref_eci: tuple[float, float, float] = (0.0, 0.0, 0.0)
    nadir_ref_eci: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rw_omega_meas: tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_soc: float = 1.0
    battery_voltage_v: float = 12.4
    solar_power_w: float = 0.0
    load_power_w: float = 0.0
    temp_obc_c: float = 20.0
    temp_bat_c: float = 20.0
    in_eclipse: int = 0
    sun_valid: int = 1
    aos_visible: int = 1
    reserved: int = 0


@dataclass
class TmSilActuatorPayload:
    rw_torque_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mtq_dipole_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mode: int = 0
    payload_enabled: int = 0
    fdir_fault_mask: int = 0
    isolated_mask: int = 0
    tick_seq: int = 0


_STRUCT_TM_HK = struct.Struct(">BBBBHH14fI")
_STRUCT_TM_ADCS = struct.Struct(">14f")
_STRUCT_TM_FDIR = struct.Struct(">BBBBIfff")
_STRUCT_TM_DUMP = struct.Struct(">IBBH8f")
_STRUCT_TC_CMD = struct.Struct(">BBBBIff")
_STRUCT_TM_ACK = struct.Struct(">HBBI")
_STRUCT_TC_SIL = struct.Struct(">28fBBBB")
_STRUCT_TM_SIL = struct.Struct(">6fBBBBI")


def _pack_frame(pkt_type: int, apid: int, seq_count: int, sec: SecondaryHeader, user_data: bytes) -> bytes:
    word0 = ((0 & 0x07) << 13) | ((pkt_type & 0x01) << 12) | (1 << 11) | (apid & 0x07FF)
    word1 = ((0b11 & 0x03) << 14) | (seq_count & 0x3FFF)
    data_len_field = SECONDARY_HDR_SIZE + len(user_data) + CRC_SIZE - 1
    pri_bytes = struct.pack(">HHH", word0, word1, data_len_field)
    sec_bytes = struct.pack(">BBIH", sec.pus_service, sec.pus_subtype, sec.mission_time_ms, sec.flags)
    body = pri_bytes + sec_bytes + user_data
    crc = crc16_ccitt_false(body)
    return body + struct.pack(">H", crc)


def encode_tm_hk(seq_count: int, sec: SecondaryHeader, p: TmHkPayload) -> bytes:
    user = _STRUCT_TM_HK.pack(
        p.mode, p.fdir_fault_mask, p.isolated_mask, p.reserved, p.stored_frames, p.tc_rx_count,
        p.battery_soc, p.battery_voltage_v, p.solar_power_w, p.load_power_w,
        p.temp_obc_c, p.temp_bat_c, p.pointing_error_deg, p.mekf_innovation,
        *p.omega_est, *p.rw_omega, p.uptime_ticks,
    )
    return _pack_frame(PacketType.TM, Apid.TM_HK, seq_count, sec, user)


def encode_tc_command(seq_count: int, sec: SecondaryHeader, p: TcCommandPayload) -> bytes:
    user = _STRUCT_TC_CMD.pack(p.cmd_id, *p.reserved, p.param_u32, p.param_f1, p.param_f2)
    return _pack_frame(PacketType.TC, Apid.TC_COMMAND, seq_count, sec, user)


def encode_tc_sil_step(seq_count: int, sec: SecondaryHeader, p: TcSilStepPayload) -> bytes:
    user = _STRUCT_TC_SIL.pack(
        p.dt_s,
        *p.gyro_meas, *p.mag_meas_body, *p.mag_ref_eci,
        *p.sun_meas_body, *p.sun_ref_eci, *p.nadir_ref_eci, *p.rw_omega_meas,
        p.battery_soc, p.battery_voltage_v, p.solar_power_w, p.load_power_w,
        p.temp_obc_c, p.temp_bat_c,
        p.in_eclipse, p.sun_valid, p.aos_visible, p.reserved,
    )
    return _pack_frame(PacketType.TC, Apid.TC_SIL_STEP, seq_count, sec, user)


@dataclass
class DecodedPacket:
    primary: PrimaryHeader
    secondary: SecondaryHeader
    payload: Any
    raw_hex: str
    primary_hex: str
    secondary_hex: str
    payload_hex: str
    crc_hex: str
    crc_ok: bool
    apid_name: str
    decoded_summary: dict[str, Any] = field(default_factory=dict)


def decode_packet(raw: bytes) -> DecodedPacket:
    if len(raw) < HEADER_TOTAL_SIZE + CRC_SIZE:
        raise ValueError(f"Packet too short: {len(raw)} bytes")

    word0, word1, data_len_field = struct.unpack(">HHH", raw[:6])
    version = (word0 >> 13) & 0x07
    pkt_type = (word0 >> 12) & 0x01
    sec_flag = bool((word0 >> 11) & 0x01)
    apid = word0 & 0x07FF
    seq_flags = (word1 >> 14) & 0x03
    seq_count = word1 & 0x3FFF

    if version != 0 or not sec_flag:
        raise ValueError("Invalid CCSDS primary header version or sec_hdr_flag")

    expected_total = PRIMARY_HDR_SIZE + data_len_field + 1
    if len(raw) < expected_total or expected_total < HEADER_TOTAL_SIZE + CRC_SIZE:
        raise ValueError(f"Invalid packet length: got {len(raw)}, expected {expected_total}")

    frame = raw[:expected_total]
    expected_crc = crc16_ccitt_false(frame[:-2])
    (actual_crc,) = struct.unpack(">H", frame[-2:])
    crc_ok = expected_crc == actual_crc
    if not crc_ok:
        raise ValueError(f"CRC-16 mismatch: expected 0x{expected_crc:04X}, got 0x{actual_crc:04X}")

    pus_service, pus_subtype, mission_time_ms, flags = struct.unpack(">BBIH", frame[6:14])
    user_data = frame[14:-2]

    pri = PrimaryHeader(version, pkt_type, sec_flag, apid, seq_flags, seq_count, data_len_field)
    sec = SecondaryHeader(pus_service, pus_subtype, mission_time_ms, flags)
    payload: Any
    summary: dict[str, Any]

    if apid == Apid.TM_HK:
        vals = _STRUCT_TM_HK.unpack(user_data)
        payload = TmHkPayload(
            mode=vals[0], fdir_fault_mask=vals[1], isolated_mask=vals[2], reserved=vals[3],
            stored_frames=vals[4], tc_rx_count=vals[5],
            battery_soc=vals[6], battery_voltage_v=vals[7], solar_power_w=vals[8],
            load_power_w=vals[9], temp_obc_c=vals[10], temp_bat_c=vals[11],
            pointing_error_deg=vals[12], mekf_innovation=vals[13],
            omega_est=(vals[14], vals[15], vals[16]),
            rw_omega=(vals[17], vals[18], vals[19]),
            uptime_ticks=vals[20],
        )
        summary = {"mode": payload.mode, "soc": round(payload.battery_soc, 3), "fault_mask": payload.fdir_fault_mask}
    elif apid == Apid.TM_ADCS:
        vals = _STRUCT_TM_ADCS.unpack(user_data)
        payload = TmAdcsPayload(
            q_est=vals[0:4], gyro_bias_est=vals[4:7], rw_torque_cmd=vals[7:10],
            mtq_dipole_cmd=vals[10:13], pointing_error_deg=vals[13],
        )
        summary = {"pointing_error_deg": round(payload.pointing_error_deg, 2)}
    elif apid == Apid.TM_FDIR_EVENT:
        vals = _STRUCT_TM_FDIR.unpack(user_data)
        payload = TmFdirEventPayload(*vals)
        summary = {"fault_id": payload.fault_id, "state": payload.state, "action": payload.action_code}
    elif apid == Apid.TM_RECORDER_DUMP:
        vals = _STRUCT_TM_DUMP.unpack(user_data)
        payload = TmRecorderDumpPayload(*vals)
        summary = {"recorded_time_ms": payload.recorded_time_ms, "mode": payload.mode}
    elif apid == Apid.TC_COMMAND:
        vals = _STRUCT_TC_CMD.unpack(user_data)
        payload = TcCommandPayload(vals[0], (vals[1], vals[2], vals[3]), vals[4], vals[5], vals[6])
        summary = {"cmd_id": payload.cmd_id, "param_u32": payload.param_u32}
    elif apid == Apid.TM_TC_ACK:
        vals = _STRUCT_TM_ACK.unpack(user_data)
        payload = TmTcAckPayload(*vals)
        summary = {"tc_seq": payload.tc_seq_count, "cmd_id": payload.cmd_id, "status": payload.status_code}
    elif apid == Apid.TC_SIL_STEP:
        vals = _STRUCT_TC_SIL.unpack(user_data)
        payload = TcSilStepPayload(
            dt_s=vals[0], gyro_meas=vals[1:4], mag_meas_body=vals[4:7], mag_ref_eci=vals[7:10],
            sun_meas_body=vals[10:13], sun_ref_eci=vals[13:16], nadir_ref_eci=vals[16:19],
            rw_omega_meas=vals[19:22], battery_soc=vals[22], battery_voltage_v=vals[23],
            solar_power_w=vals[24], load_power_w=vals[25], temp_obc_c=vals[26], temp_bat_c=vals[27],
            in_eclipse=vals[28], sun_valid=vals[29], aos_visible=vals[30], reserved=vals[31],
        )
        summary = {"dt_s": round(payload.dt_s, 3)}
    elif apid == Apid.TM_SIL_ACTUATOR:
        vals = _STRUCT_TM_SIL.unpack(user_data)
        payload = TmSilActuatorPayload(
            rw_torque_cmd=vals[0:3], mtq_dipole_cmd=vals[3:6],
            mode=vals[6], payload_enabled=vals[7], fdir_fault_mask=vals[8],
            isolated_mask=vals[9], tick_seq=vals[10],
        )
        summary = {"mode": payload.mode, "tick": payload.tick_seq}
    else:
        raise ValueError(f"Unsupported APID: 0x{apid:03X}")

    return DecodedPacket(
        primary=pri,
        secondary=sec,
        payload=payload,
        raw_hex=frame.hex(" ").upper(),
        primary_hex=frame[:6].hex(" ").upper(),
        secondary_hex=frame[6:14].hex(" ").upper(),
        payload_hex=user_data.hex(" ").upper(),
        crc_hex=frame[-2:].hex(" ").upper(),
        crc_ok=crc_ok,
        apid_name=APID_NAMES.get(apid, f"0x{apid:03X}"),
        decoded_summary=summary,
    )


def inspect_packet_hex(raw: bytes) -> dict[str, Any]:
    """Safe packet inspector for ground station UI even if CRC fails."""
    try:
        pkt = decode_packet(raw)
        return {
            "apid": f"0x{pkt.primary.apid:03X}",
            "apid_name": pkt.apid_name,
            "type": "TC" if pkt.primary.pkt_type == PacketType.TC else "TM",
            "seq_count": pkt.primary.seq_count,
            "pus": f"{pkt.secondary.pus_service}/{pkt.secondary.pus_subtype}",
            "mission_time_ms": pkt.secondary.mission_time_ms,
            "size_bytes": len(raw),
            "primary_hex": pkt.primary_hex,
            "secondary_hex": pkt.secondary_hex,
            "payload_hex": pkt.payload_hex,
            "crc_hex": pkt.crc_hex,
            "crc_ok": True,
            "summary": pkt.decoded_summary,
        }
    except Exception as exc:
        return {
            "apid": "ERR",
            "apid_name": "INVALID",
            "type": "ERR",
            "seq_count": 0,
            "pus": "-/-",
            "mission_time_ms": 0,
            "size_bytes": len(raw),
            "primary_hex": raw[:6].hex(" ").upper(),
            "secondary_hex": raw[6:14].hex(" ").upper(),
            "payload_hex": raw[14:-2].hex(" ").upper() if len(raw) > 16 else "",
            "crc_hex": raw[-2:].hex(" ").upper() if len(raw) >= 2 else "",
            "crc_ok": False,
            "summary": {"error": str(exc)},
        }
