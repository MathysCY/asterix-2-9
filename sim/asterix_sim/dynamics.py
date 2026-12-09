"""Rigid-body 6-DoF attitude dynamics, reaction wheels, magnetorquers, and environmental torques."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from asterix_sim.orbit import MU_EARTH


def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / n


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=np.float64)


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """DCM R(q) mapping ECI -> Body matching fsw/include/asterix/math_types.hpp."""
    w, x, y, z = quat_normalize(q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)],
        [2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)],
        [2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


def rotate_eci_to_body(q: np.ndarray, v_eci: np.ndarray) -> np.ndarray:
    return quat_to_rotmat(q) @ v_eci


def quat_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    d = abs(float(np.dot(quat_normalize(a), quat_normalize(b))))
    d = max(0.0, min(1.0, d))
    return math.degrees(2.0 * math.acos(d))


@dataclass
class RigidBodyState:
    q_true: np.ndarray
    omega_true: np.ndarray
    rw_omega: np.ndarray


class AttitudeDynamics:
    """3U CubeSat rigid-body + 3 orthogonal reaction wheels dynamics."""

    def __init__(
        self,
        inertia_diag: tuple[float, float, float] = (0.035, 0.035, 0.009),
        rw_inertia: float = 1.5e-5,
        rw_max_speed_rad_s: float = 1000.0,
        rw_max_torque_nm: float = 0.0020,
        mtq_max_dipole_am2: float = 0.40,
    ) -> None:
        self.inertia = np.diag(np.array(inertia_diag, dtype=np.float64))
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.rw_inertia = rw_inertia
        self.rw_max_speed = rw_max_speed_rad_s
        self.rw_max_torque = rw_max_torque_nm
        self.mtq_max_dipole = mtq_max_dipole_am2
        self.state = RigidBodyState(
            q_true=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
            omega_true=np.zeros(3, dtype=np.float64),
            rw_omega=np.zeros(3, dtype=np.float64),
        )

    def reset(
        self,
        q_init: np.ndarray | None = None,
        omega_init_rad_s: np.ndarray | None = None,
        rw_omega_init: np.ndarray | None = None,
    ) -> None:
        self.state = RigidBodyState(
            q_true=quat_normalize(q_init if q_init is not None else np.array([1.0, 0.0, 0.0, 0.0])),
            omega_true=np.array(omega_init_rad_s if omega_init_rad_s is not None else [0.06, -0.05, 0.04], dtype=np.float64),
            rw_omega=np.array(rw_omega_init if rw_omega_init is not None else [0.0, 0.0, 0.0], dtype=np.float64),
        )

    def total_angular_momentum_eci(self) -> np.ndarray:
        h_body = self.inertia @ self.state.omega_true + self.rw_inertia * self.state.rw_omega
        r_bi = quat_to_rotmat(self.state.q_true)
        return r_bi.T @ h_body

    def step(
        self,
        dt_s: float,
        rw_torque_cmd: np.ndarray,
        mtq_dipole_cmd: np.ndarray,
        r_eci_m: np.ndarray,
        mag_eci_t: np.ndarray,
        rw_stall_mask: tuple[bool, bool, bool] = (False, False, False),
        include_disturbances: bool = True,
    ) -> RigidBodyState:
        substeps = max(1, int(math.ceil(dt_s / 0.1)))
        h_sub = dt_s / substeps

        tau_rw_cmd = np.clip(rw_torque_cmd, -self.rw_max_torque, self.rw_max_torque).astype(np.float64)
        m_cmd = np.clip(mtq_dipole_cmd, -self.mtq_max_dipole, self.mtq_max_dipole).astype(np.float64)

        for _ in range(substeps):
            tau_rw_eff = tau_rw_cmd.copy()
            for i in range(3):
                if rw_stall_mask[i]:
                    tau_rw_eff[i] = 0.0
                elif self.state.rw_omega[i] >= self.rw_max_speed and tau_rw_eff[i] < 0.0:
                    # Wheel saturated positive (h_rw = +max, d(rw_omega)/dt = -tau_cmd / I_rw)
                    tau_rw_eff[i] = 0.0
                elif self.state.rw_omega[i] <= -self.rw_max_speed and tau_rw_eff[i] > 0.0:
                    tau_rw_eff[i] = 0.0

            def rhs(q: np.ndarray, w: np.ndarray, rw_w: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
                r_bi = quat_to_rotmat(q)
                b_body = r_bi @ mag_eci_t
                tau_mtq = np.cross(m_cmd, b_body)

                tau_ext = tau_mtq
                if include_disturbances:
                    r_norm = float(np.linalg.norm(r_eci_m))
                    nadir_b = r_bi @ (-r_eci_m / r_norm)
                    tau_gg = (3.0 * MU_EARTH / (r_norm ** 3)) * np.cross(nadir_b, self.inertia @ nadir_b)
                    tau_ext = tau_ext + tau_gg

                h_tot = self.inertia @ w + self.rw_inertia * rw_w
                w_dot = self.inertia_inv @ (-np.cross(w, h_tot) + tau_rw_eff + tau_ext)
                rw_dot = -tau_rw_eff / self.rw_inertia
                q_dot = 0.5 * quat_mul(q, np.array([0.0, w[0], w[1], w[2]], dtype=np.float64))
                return q_dot, w_dot, rw_dot

            q0, w0, r0 = self.state.q_true, self.state.omega_true, self.state.rw_omega
            dq1, dw1, dr1 = rhs(q0, w0, r0)
            dq2, dw2, dr2 = rhs(quat_normalize(q0 + 0.5 * h_sub * dq1), w0 + 0.5 * h_sub * dw1, r0 + 0.5 * h_sub * dr1)
            dq3, dw3, dr3 = rhs(quat_normalize(q0 + 0.5 * h_sub * dq2), w0 + 0.5 * h_sub * dw2, r0 + 0.5 * h_sub * dr2)
            dq4, dw4, dr4 = rhs(quat_normalize(q0 + h_sub * dq3), w0 + h_sub * dw3, r0 + h_sub * dr3)

            self.state.q_true = quat_normalize(q0 + (h_sub / 6.0) * (dq1 + 2.0 * dq2 + 2.0 * dq3 + dq4))
            self.state.omega_true = w0 + (h_sub / 6.0) * (dw1 + 2.0 * dw2 + 2.0 * dw3 + dw4)
            self.state.rw_omega = np.clip(
                r0 + (h_sub / 6.0) * (dr1 + 2.0 * dr2 + 2.0 * dr3 + dr4),
                -self.rw_max_speed,
                self.rw_max_speed,
            )

        return self.state
