"""EPS, 2-node thermal model, noisy ADCS sensors, and live fault injector."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from asterix_sim.ccsds import ModeId
from asterix_sim.dynamics import rotate_eci_to_body


MODE_POWER_LOAD_W: dict[int, float] = {
    ModeId.BOOT: 2.5,
    ModeId.DETUMBLING: 3.8,
    ModeId.SAFE: 2.2,
    ModeId.NOMINAL: 4.5,
    ModeId.PAYLOAD: 8.5,
}


@dataclass
class FaultInjectionState:
    eps_undervoltage: bool = False
    rw_x_stall: bool = False
    gyro_drift: bool = False
    thermal_runaway: bool = False
    ground_watchdog: bool = False


@dataclass
class SubsystemsState:
    battery_soc: float = 0.85
    battery_voltage_v: float = 12.15
    solar_power_w: float = 8.0
    load_power_w: float = 3.8
    temp_obc_c: float = 24.0
    temp_bat_c: float = 21.0


class SubsystemsModel:
    """Power (EPS), thermal, and noisy sensor model with fault injection."""

    BATTERY_CAPACITY_WH = 40.0
    SOLAR_PEAK_W = 12.0

    def __init__(self, seed: int = 42) -> None:
        self.rng = np.random.default_rng(seed)
        self.state = SubsystemsState()
        self.faults = FaultInjectionState()
        self.true_gyro_bias = np.array([0.0008, -0.0006, 0.0005], dtype=np.float64)

    def reset(self, seed: int | None = None, soc_init: float = 0.85) -> None:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.state = SubsystemsState(battery_soc=soc_init, battery_voltage_v=10.6 + 2.0 * soc_init)
        self.faults = FaultInjectionState()
        self.true_gyro_bias = self.rng.normal(0.0, 0.0008, size=3)

    def step_eps_and_thermal(
        self,
        dt_s: float,
        q_true: np.ndarray,
        sun_dir_eci: np.ndarray,
        in_eclipse: bool,
        mode: int,
        payload_enabled: bool,
    ) -> SubsystemsState:
        sun_body = rotate_eci_to_body(q_true, sun_dir_eci)
        # Solar panels normal along +X body axis (plus slight side-panel illumination)
        cos_inc = max(0.0, float(sun_body[0]))
        side_inc = 0.25 * (max(0.0, abs(float(sun_body[1]))) + max(0.0, abs(float(sun_body[2]))))
        eff_inc = min(1.0, cos_inc + side_inc)

        if in_eclipse:
            solar_w = 0.0
        elif self.faults.eps_undervoltage:
            solar_w = 0.4
        else:
            solar_w = self.SOLAR_PEAK_W * eff_inc

        base_load = MODE_POWER_LOAD_W.get(mode, 4.5)
        if mode == ModeId.PAYLOAD and not payload_enabled:
            base_load = MODE_POWER_LOAD_W[ModeId.NOMINAL]
        if self.faults.eps_undervoltage:
            base_load += 26.0  # simulated bus short / heavy drain

        net_w = solar_w - base_load
        delta_wh = net_w * (dt_s / 3600.0)
        soc = max(0.02, min(1.0, self.state.battery_soc + delta_wh / self.BATTERY_CAPACITY_WH))
        # Realistic 3S Li-Ion voltage curve with internal resistance sag under load
        v_oc = 10.3 + 2.25 * soc
        v_bat = max(9.6, v_oc - 0.025 * base_load)
        if self.faults.eps_undervoltage:
            v_bat = min(v_bat, 10.45)

        # 2-node thermal model (OBC & Battery)
        heat_obc_w = 0.45 * base_load + (2.5 if not in_eclipse else 0.0) * (0.4 + 0.6 * eff_inc)
        if self.faults.thermal_runaway:
            heat_obc_w += 22.0
        t_amb_space = -25.0 if in_eclipse else 12.0
        k_rad_obc = 0.35
        c_obc = 120.0  # J/K effective thermal capacitance
        d_obc = (heat_obc_w - k_rad_obc * (self.state.temp_obc_c - t_amb_space)) / c_obc
        temp_obc = self.state.temp_obc_c + d_obc * dt_s
        if self.faults.thermal_runaway:
            temp_obc = max(temp_obc, self.state.temp_obc_c + 2.2 * dt_s)

        heat_bat_w = 0.15 * base_load + (1.2 if not in_eclipse else 0.0)
        k_rad_bat = 0.25
        c_bat = 240.0
        d_bat = (heat_bat_w - k_rad_bat * (self.state.temp_bat_c - t_amb_space) + 0.05 * (temp_obc - self.state.temp_bat_c)) / c_bat
        temp_bat = self.state.temp_bat_c + d_bat * dt_s

        self.state = SubsystemsState(
            battery_soc=soc,
            battery_voltage_v=v_bat,
            solar_power_w=solar_w,
            load_power_w=base_load,
            temp_obc_c=temp_obc,
            temp_bat_c=temp_bat,
        )
        return self.state

    def sample_sensors(
        self,
        q_true: np.ndarray,
        omega_true: np.ndarray,
        mag_eci_t: np.ndarray,
        sun_dir_eci: np.ndarray,
        rw_omega: np.ndarray,
        in_eclipse: bool,
    ) -> dict[str, np.ndarray]:
        gyro = omega_true + self.true_gyro_bias + self.rng.normal(0.0, 4e-4, size=3)
        if self.faults.gyro_drift:
            gyro = gyro + np.array([0.45, -0.35, 0.25], dtype=np.float64)

        mag_body_true = rotate_eci_to_body(q_true, mag_eci_t)
        mag_meas = mag_body_true + self.rng.normal(0.0, 2.5e-7, size=3)

        if in_eclipse:
            sun_meas = np.zeros(3, dtype=np.float64)
        else:
            sun_body_true = rotate_eci_to_body(q_true, sun_dir_eci)
            sun_meas = sun_body_true + self.rng.normal(0.0, 0.008, size=3)
            n = float(np.linalg.norm(sun_meas))
            if n > 1e-6:
                sun_meas = sun_meas / n

        rw_meas = rw_omega + self.rng.normal(0.0, 0.05, size=3)
        return {
            "gyro_meas": gyro,
            "mag_meas_body": mag_meas,
            "sun_meas_body": sun_meas,
            "rw_omega_meas": rw_meas,
        }
