"""Cross-language CCSDS binary verification between C++20 FSW and Python."""

from __future__ import annotations

import subprocess
from pathlib import Path

from asterix_sim.ccsds import (
    Apid,
    CmdId,
    SecondaryHeader,
    TcCommandPayload,
    TcSilStepPayload,
    TmHkPayload,
    decode_packet,
    encode_tc_command,
    encode_tc_sil_step,
    encode_tm_hk,
    inspect_packet_hex,
)

FSW_BIN = Path(__file__).resolve().parents[2] / "fsw" / "build" / "asterix_fsw.exe"


def test_cpp_to_python_sample_hk() -> None:
    if not FSW_BIN.exists():
        alt = FSW_BIN.with_suffix("")
        assert alt.exists(), f"Missing FSW binary at {FSW_BIN} or {alt}"
        bin_path = alt
    else:
        bin_path = FSW_BIN

    res = subprocess.run([str(bin_path), "--encode-sample-hk"], capture_output=True, text=True, check=True)
    raw = bytes.fromhex(res.stdout.strip())
    pkt = decode_packet(raw)
    assert pkt.crc_ok
    assert pkt.primary.apid == Apid.TM_HK
    assert pkt.primary.seq_count == 42
    assert pkt.secondary.mission_time_ms == 123456
    assert isinstance(pkt.payload, TmHkPayload)
    assert pkt.payload.mode == 3
    assert pkt.payload.stored_frames == 12
    assert pkt.payload.tc_rx_count == 7
    assert abs(pkt.payload.battery_soc - 0.875) < 1e-5
    assert abs(pkt.payload.pointing_error_deg - 0.75) < 1e-5
    assert pkt.payload.uptime_ticks == 999


def test_python_round_trip_and_crc_detection() -> None:
    sec = SecondaryHeader(pus_service=8, pus_subtype=1, mission_time_ms=9876, flags=0x02)
    raw_tc = encode_tc_command(11, sec, TcCommandPayload(cmd_id=CmdId.SET_MODE, param_u32=3, param_f1=1.5))
    pkt = decode_packet(raw_tc)
    assert pkt.primary.apid == Apid.TC_COMMAND
    assert pkt.payload.cmd_id == CmdId.SET_MODE
    assert pkt.payload.param_u32 == 3

    sil = encode_tc_sil_step(5, sec, TcSilStepPayload(dt_s=0.1, battery_soc=0.77))
    dec_sil = decode_packet(sil)
    assert dec_sil.primary.apid == Apid.TC_SIL_STEP
    assert abs(dec_sil.payload.battery_soc - 0.77) < 1e-5

    corrupted = bytearray(raw_tc)
    corrupted[15] ^= 0xFF
    insp = inspect_packet_hex(bytes(corrupted))
    assert insp["crc_ok"] is False
