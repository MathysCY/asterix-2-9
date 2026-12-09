"""Software-in-the-Loop (SIL) bridge orchestrating the C++20 FSW binary over UDP CCSDS."""

from __future__ import annotations

import os
import select
import socket
import subprocess
import time
from collections import deque
from pathlib import Path
from typing import Any

import numpy as np

from asterix_sim.ccsds import (
    Apid,
    CmdId,
    ModeId,
    SecondaryHeader,
    TcCommandPayload,
    TcSilStepPayload,
    TmAdcsPayload,
    TmFdirEventPayload,
    TmHkPayload,
    TmRecorderDumpPayload,
    TmSilActuatorPayload,
    TmTcAckPayload,
    decode_packet,
    encode_tc_command,
    encode_tc_sil_step,
    inspect_packet_hex,
)
from asterix_sim.dynamics import AttitudeDynamics, quat_angle_deg, quat_normalize
from asterix_sim.orbit import GROUND_STATIONS, OrbitPropagator
from asterix_sim.subsystems import SubsystemsModel

MODE_NAMES: dict[int, str] = {
    ModeId.BOOT: "BOOT",
    ModeId.DETUMBLING: "DETUMBLING",
    ModeId.SAFE: "SAFE",
    ModeId.NOMINAL: "NOMINAL",
    ModeId.PAYLOAD: "PAYLOAD",
}

FAULT_NAMES: dict[int, str] = {
    1: "FDIR-01 EPS Under-Voltage",
    2: "FDIR-02 RW Stall / Saturation",
    3: "FDIR-03 Gyro Drift / Stuck",
    4: "FDIR-04 Thermal Overheat",
    5: "FDIR-05 Ground Watchdog",
}

ACTION_NAMES: dict[int, str] = {
    0: "NONE",
    1: "SAFE + SUN POINTING",
    2: "ISOLATE RW + ENHANCED DESAT",
    3: "ISOLATE GYRO + TRIAD DEGRADED",
    4: "SAFE + THERMAL DERATE",
    5: "WATCHDOG SAFE FALLBACK",
    6: "OPERATOR FDIR RESET",
}


def find_fsw_binary() -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    candidates = [
        repo_root / "fsw" / "build" / "asterix_fsw.exe",
        repo_root / "fsw" / "build" / "asterix_fsw",
    ]
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(f"Could not locate compiled C++ FSW binary in {repo_root / 'fsw' / 'build'}")


def _pick_free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class SilSimulationEngine:
    """Manages the C++20 FSW subprocess and synchronized 6-DoF orbital simulation."""

    def __init__(
        self,
        udp_port: int = 0,
        seed: int = 42,
        inertia_diag: tuple[float, float, float] = (0.035, 0.035, 0.009),
        dt_s: float = 0.1,
    ) -> None:
        self.udp_port = udp_port if udp_port > 0 else _pick_free_udp_port()
        self.dt_s = dt_s
        self.seed = seed
        self.orbit = OrbitPropagator()
        self.dynamics = AttitudeDynamics(inertia_diag=inertia_diag)
        self.subsystems = SubsystemsModel(seed=seed)

        self.fsw_proc: subprocess.Popen[str] | None = None
        self.sock: socket.socket | None = None

        self.tc_seq = 0
        self.time_warp = 1
        self.paused = False
        self.umbilical_override = True  # Allows live visualization even during GS blackout

        self.latest_hk = TmHkPayload()
        self.latest_adcs = TmAdcsPayload()
        self.latest_act = TmSilActuatorPayload()
        self.last_ack: dict[str, Any] | None = None
        self.recent_packets: deque[dict[str, Any]] = deque(maxlen=40)
        self.fdir_events: deque[dict[str, Any]] = deque(maxlen=50)
        self.dump_frames: deque[dict[str, Any]] = deque(maxlen=50)
        self.history: deque[dict[str, Any]] = deque(maxlen=300)
        self.orbit_track_eci: list[list[float]] = []

    def start(self) -> None:
        if self.fsw_proc is not None:
            return
        bin_path = find_fsw_binary()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(1.5)

        self.fsw_proc = subprocess.Popen(
            [str(bin_path), "--port", str(self.udp_port)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        assert self.fsw_proc.stdout is not None
        deadline = time.monotonic() + 5.0
        ready = False
        while time.monotonic() < deadline:
            line = self.fsw_proc.stdout.readline()
            if "ASTERIX_FSW_READY" in line:
                ready = True
                break
            if self.fsw_proc.poll() is not None:
                raise RuntimeError(f"FSW exited early with code {self.fsw_proc.returncode}: {line}")
        if not ready:
            self.stop()
            raise RuntimeError("Timed out waiting for ASTERIX_FSW_READY")

        self.orbit_track_eci = self.orbit.predict_orbit_track_eci()

    def stop(self) -> None:
        if self.fsw_proc is not None:
            self.fsw_proc.terminate()
            try:
                self.fsw_proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.fsw_proc.kill()
            self.fsw_proc = None
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def reset_simulation(
        self,
        initial_tumble_dps: tuple[float, float, float] | None = None,
        q_init: np.ndarray | None = None,
        phase_deg: float = 42.0,
        seed: int | None = None,
    ) -> None:
        if seed is not None:
            self.seed = seed
        self.orbit.reset(phase_deg=phase_deg)
        if initial_tumble_dps is not None:
            omega = np.radians(np.array(initial_tumble_dps, dtype=np.float64))
        else:
            omega = np.radians(np.array([4.0, -3.2, 2.4], dtype=np.float64))
        self.dynamics.reset(q_init=q_init, omega_init_rad_s=omega)
        self.subsystems.reset(seed=self.seed)
        self.latest_hk = TmHkPayload()
        self.latest_adcs = TmAdcsPayload()
        self.latest_act = TmSilActuatorPayload()
        self.last_ack = None
        self.recent_packets.clear()
        self.fdir_events.clear()
        self.dump_frames.clear()
        self.history.clear()
        self.orbit_track_eci = self.orbit.predict_orbit_track_eci()
        self.send_tc(CmdId.OBC_RESET)

    def _next_seq(self) -> int:
        s = self.tc_seq
        self.tc_seq = (self.tc_seq + 1) & 0x3FFF
        return s

    def _record_packet(self, raw: bytes, force_inspect: bool = False, skip_inspect: bool = False) -> Any:
        pkt = decode_packet(raw)
        if not skip_inspect and (force_inspect or pkt.primary.apid in (
            Apid.TM_HK, Apid.TM_ADCS, Apid.TM_FDIR_EVENT, Apid.TM_RECORDER_DUMP, Apid.TC_COMMAND, Apid.TM_TC_ACK
        )):
            self.recent_packets.appendleft(inspect_packet_hex(raw))
        return pkt

    def send_tc(
        self,
        cmd_id: int,
        param_u32: int = 0,
        param_f1: float = 0.0,
        param_f2: float = 0.0,
        bypass_uplink_block: bool = False,
    ) -> dict[str, Any] | None:
        if self.sock is None:
            return None
        if self.subsystems.faults.ground_watchdog and not bypass_uplink_block:
            return {
                "cmd_id": cmd_id,
                "status_code": 99,
                "status": "UPLINK_BLOCKED_WATCHDOG_TEST",
            }
        sec = SecondaryHeader(
            pus_service=8,
            pus_subtype=1,
            mission_time_ms=int(self.orbit.sim_time_s * 1000.0),
            flags=0,
        )
        raw = encode_tc_command(
            self._next_seq(),
            sec,
            TcCommandPayload(cmd_id=cmd_id, param_u32=param_u32, param_f1=param_f1, param_f2=param_f2),
        )
        self._record_packet(raw, force_inspect=True)
        self.sock.sendto(raw, ("127.0.0.1", self.udp_port))

        ack_info: dict[str, Any] | None = None
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            rlist, _, _ = select.select([self.sock], [], [], 0.05)
            if not rlist:
                break
            data, _ = self.sock.recvfrom(512)
            pkt = self._record_packet(data, force_inspect=True)
            if pkt.primary.apid == Apid.TM_TC_ACK:
                p: TmTcAckPayload = pkt.payload
                ack_info = {
                    "tc_seq_count": p.tc_seq_count,
                    "cmd_id": p.cmd_id,
                    "status_code": p.status_code,
                    "status": "ACK_OK" if p.status_code == 0 else f"NACK_{p.status_code}",
                    "detail_code": p.detail_code,
                    "timestamp": round(self.orbit.sim_time_s, 1),
                }
                self.last_ack = ack_info
                if cmd_id != CmdId.DUMP_RECORDER:
                    break
            elif pkt.primary.apid == Apid.TM_RECORDER_DUMP:
                d: TmRecorderDumpPayload = pkt.payload
                self.dump_frames.appendleft({
                    "recorded_time_s": round(d.recorded_time_ms / 1000.0, 1),
                    "mode": MODE_NAMES.get(d.mode, str(d.mode)),
                    "battery_soc": round(d.battery_soc * 100.0, 1),
                    "pointing_error_deg": round(d.pointing_error_deg, 2),
                    "omega_norm_dps": round(d.omega_norm_dps, 2),
                })
        return ack_info

    def set_fault(self, name: str, active: bool) -> None:
        if not hasattr(self.subsystems.faults, name):
            raise ValueError(f"Unknown fault name: {name}")
        setattr(self.subsystems.faults, name, active)
        if name == "ground_watchdog":
            if active:
                self.send_tc(CmdId.SET_WATCHDOG, param_f1=12.0, bypass_uplink_block=True)
            else:
                self.send_tc(CmdId.SET_WATCHDOG, param_f1=1800.0, bypass_uplink_block=True)
                self.send_tc(CmdId.PING, bypass_uplink_block=True)

    def step_once(self, fast_mode: bool = False) -> None:
        if self.sock is None:
            raise RuntimeError("SilSimulationEngine must be started before stepping")

        env = self.orbit.step(self.dt_s)
        sub = self.subsystems.step_eps_and_thermal(
            self.dt_s,
            self.dynamics.state.q_true,
            env.sun_dir_eci,
            env.in_eclipse,
            self.latest_act.mode,
            bool(self.latest_act.payload_enabled),
        )
        sensors = self.subsystems.sample_sensors(
            self.dynamics.state.q_true,
            self.dynamics.state.omega_true,
            env.mag_eci_t,
            env.sun_dir_eci,
            self.dynamics.state.rw_omega,
            env.in_eclipse,
        )

        sec = SecondaryHeader(
            pus_service=200,
            pus_subtype=1,
            mission_time_ms=int(self.orbit.sim_time_s * 1000.0),
            flags=0,
        )
        sil_pkt = encode_tc_sil_step(
            self._next_seq(),
            sec,
            TcSilStepPayload(
                dt_s=self.dt_s,
                gyro_meas=tuple(float(v) for v in sensors["gyro_meas"]),
                mag_meas_body=tuple(float(v) for v in sensors["mag_meas_body"]),
                mag_ref_eci=tuple(float(v) for v in env.mag_eci_t),
                sun_meas_body=tuple(float(v) for v in sensors["sun_meas_body"]),
                sun_ref_eci=tuple(float(v) for v in env.sun_dir_eci),
                nadir_ref_eci=tuple(float(v) for v in env.nadir_dir_eci),
                rw_omega_meas=tuple(float(v) for v in sensors["rw_omega_meas"]),
                battery_soc=float(sub.battery_soc),
                battery_voltage_v=float(sub.battery_voltage_v),
                solar_power_w=float(sub.solar_power_w),
                load_power_w=float(sub.load_power_w),
                temp_obc_c=float(sub.temp_obc_c),
                temp_bat_c=float(sub.temp_bat_c),
                in_eclipse=1 if env.in_eclipse else 0,
                sun_valid=0 if env.in_eclipse else 1,
                aos_visible=1 if env.aos_visible else 0,
            ),
        )
        self.sock.sendto(sil_pkt, ("127.0.0.1", self.udp_port))

        got_adcs = False
        deadline = time.monotonic() + 1.0
        while not got_adcs and time.monotonic() < deadline:
            data, _ = self.sock.recvfrom(512)
            pkt = self._record_packet(data, force_inspect=False, skip_inspect=fast_mode)
            self._handle_rx_packet(pkt)
            if pkt.primary.apid == Apid.TM_ADCS:
                got_adcs = True

        # Non-blocking drain for any trailing TM_RECORDER_DUMP frames
        while True:
            rlist, _, _ = select.select([self.sock], [], [], 0.0)
            if not rlist:
                break
            data, _ = self.sock.recvfrom(512)
            pkt = self._record_packet(data, force_inspect=False, skip_inspect=fast_mode)
            self._handle_rx_packet(pkt)

        # Advance 6-DoF rigid body with FSW actuator commands
        self.dynamics.step(
            self.dt_s,
            np.array(self.latest_act.rw_torque_cmd, dtype=np.float64),
            np.array(self.latest_act.mtq_dipole_cmd, dtype=np.float64),
            env.r_eci_m,
            env.mag_eci_t,
            rw_stall_mask=(self.subsystems.faults.rw_x_stall, False, False),
        )

        if not fast_mode and (self.latest_hk.uptime_ticks % 5) == 0:
            self.history.append({
                "t": round(self.orbit.sim_time_s, 1),
                "omega_dps": round(float(np.linalg.norm(self.dynamics.state.omega_true) * 180.0 / np.pi), 3),
                "pointing_err_deg": round(self.latest_hk.pointing_error_deg, 3),
                "soc_pct": round(self.subsystems.state.battery_soc * 100.0, 2),
                "v_bat": round(self.subsystems.state.battery_voltage_v, 2),
                "solar_w": round(self.subsystems.state.solar_power_w, 2),
                "load_w": round(self.subsystems.state.load_power_w, 2),
                "temp_obc": round(self.subsystems.state.temp_obc_c, 2),
                "temp_bat": round(self.subsystems.state.temp_bat_c, 2),
            })

    def _handle_rx_packet(self, pkt: Any) -> None:
        apid = pkt.primary.apid
        if apid == Apid.TM_SIL_ACTUATOR:
            self.latest_act = pkt.payload
        elif apid == Apid.TM_HK:
            self.latest_hk = pkt.payload
        elif apid == Apid.TM_ADCS:
            self.latest_adcs = pkt.payload
        elif apid == Apid.TM_FDIR_EVENT:
            ev: TmFdirEventPayload = pkt.payload
            state_str = {0: "CLEARED", 1: "DETECTED", 2: "ISOLATED", 3: "RECOVERED"}.get(ev.state, str(ev.state))
            self.fdir_events.appendleft({
                "seq": ev.event_seq,
                "fault_id": ev.fault_id,
                "fault_name": FAULT_NAMES.get(ev.fault_id, f"FAULT-{ev.fault_id}"),
                "severity": ev.severity,
                "state": state_str,
                "action": ACTION_NAMES.get(ev.action_code, str(ev.action_code)),
                "measured": round(ev.measured_value, 3),
                "threshold": round(ev.threshold_value, 3),
                "mission_time_s": round(ev.mission_time_s, 1),
            })
        elif apid == Apid.TM_RECORDER_DUMP:
            d: TmRecorderDumpPayload = pkt.payload
            self.dump_frames.appendleft({
                "recorded_time_s": round(d.recorded_time_ms / 1000.0, 1),
                "mode": MODE_NAMES.get(d.mode, str(d.mode)),
                "battery_soc": round(d.battery_soc * 100.0, 1),
                "pointing_error_deg": round(d.pointing_error_deg, 2),
                "omega_norm_dps": round(d.omega_norm_dps, 2),
            })

    def snapshot(self) -> dict[str, Any]:
        env = self.orbit.observe()
        q_est = np.array(self.latest_adcs.q_est, dtype=np.float64)
        est_err = quat_angle_deg(self.dynamics.state.q_true, quat_normalize(q_est))
        hk = self.latest_hk
        return {
            "mission": "Astérix 2-9",
            "sim_time_s": round(self.orbit.sim_time_s, 2),
            "time_warp": self.time_warp,
            "paused": self.paused,
            "umbilical_override": self.umbilical_override,
            "mode": MODE_NAMES.get(hk.mode, "BOOT"),
            "mode_id": hk.mode,
            "payload_enabled": bool(self.latest_act.payload_enabled),
            "orbit": {
                "r_eci_km": [round(float(v / 1000.0), 2) for v in env.r_eci_m],
                "lat_deg": round(env.lat_deg, 3),
                "lon_deg": round(env.lon_deg, 3),
                "alt_km": round(env.alt_km, 2),
                "in_eclipse": env.in_eclipse,
                "aos_visible": env.aos_visible,
                "active_station": env.active_station,
                "station_elevation_deg": round(env.station_elevation_deg, 1),
                "sun_dir_eci": [round(float(v), 4) for v in env.sun_dir_eci],
                "nadir_dir_eci": [round(float(v), 4) for v in env.nadir_dir_eci],
                "mag_dir_eci": [round(float(v), 4) for v in (env.mag_eci_t / max(float(np.linalg.norm(env.mag_eci_t)), 1e-12))],
                "track_eci_km": self.orbit_track_eci,
                "stations": [
                    {"name": gs.name, "code": gs.code, "lat": gs.lat_deg, "lon": gs.lon_deg}
                    for gs in GROUND_STATIONS
                ],
            },
            "adcs": {
                "q_true": [round(float(v), 5) for v in self.dynamics.state.q_true],
                "q_est": [round(float(v), 5) for v in self.latest_adcs.q_est],
                "omega_true_dps": [round(float(v * 180.0 / np.pi), 3) for v in self.dynamics.state.omega_true],
                "omega_est_dps": [round(float(v * 180.0 / np.pi), 3) for v in hk.omega_est],
                "omega_norm_dps": round(float(np.linalg.norm(self.dynamics.state.omega_true) * 180.0 / np.pi), 3),
                "rw_omega_rpm": [round(float(v * 60.0 / (2.0 * np.pi)), 1) for v in self.dynamics.state.rw_omega],
                "rw_sat_pct": [round(float(abs(v) / self.dynamics.rw_max_speed * 100.0), 1) for v in self.dynamics.state.rw_omega],
                "rw_torque_mnm": [round(float(v * 1000.0), 3) for v in self.latest_adcs.rw_torque_cmd],
                "mtq_dipole_am2": [round(float(v), 3) for v in self.latest_adcs.mtq_dipole_cmd],
                "pointing_error_deg": round(hk.pointing_error_deg, 2),
                "mekf_est_error_deg": round(est_err, 2),
                "mekf_innovation": round(hk.mekf_innovation, 4),
            },
            "eps": {
                "soc_pct": round(self.subsystems.state.battery_soc * 100.0, 2),
                "voltage_v": round(self.subsystems.state.battery_voltage_v, 2),
                "solar_power_w": round(self.subsystems.state.solar_power_w, 2),
                "load_power_w": round(self.subsystems.state.load_power_w, 2),
            },
            "thermal": {
                "temp_obc_c": round(self.subsystems.state.temp_obc_c, 2),
                "temp_bat_c": round(self.subsystems.state.temp_bat_c, 2),
            },
            "fdir": {
                "fault_mask": hk.fdir_fault_mask,
                "isolated_mask": hk.isolated_mask,
                "stored_frames": hk.stored_frames,
                "tc_rx_count": hk.tc_rx_count,
                "injected": {
                    "eps_undervoltage": self.subsystems.faults.eps_undervoltage,
                    "rw_x_stall": self.subsystems.faults.rw_x_stall,
                    "gyro_drift": self.subsystems.faults.gyro_drift,
                    "thermal_runaway": self.subsystems.faults.thermal_runaway,
                    "ground_watchdog": self.subsystems.faults.ground_watchdog,
                },
                "events": list(self.fdir_events),
            },
            "last_ack": self.last_ack,
            "recent_packets": list(self.recent_packets) if (env.aos_visible or self.umbilical_override) else [],
            "dump_frames": list(self.dump_frames)[:15],
            "history": list(self.history),
        }
