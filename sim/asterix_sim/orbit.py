"""Orbital propagator (RK4 + J2), eclipse model, geomagnetic dipole, and ground station visibility."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

R_EARTH = 6_378_137.0
MU_EARTH = 3.986004418e14
J2_EARTH = 1.08262668e-3
OMEGA_EARTH = 7.2921150e-5
B0_DIPOLE = 7.94e15  # (mu0 / 4pi) * M_earth [T*m^3]


@dataclass(frozen=True)
class GroundStation:
    name: str
    code: str
    lat_deg: float
    lon_deg: float
    alt_m: float = 100.0
    min_elev_deg: float = 10.0


GROUND_STATIONS: tuple[GroundStation, ...] = (
    GroundStation("Toulouse (CNES/IRAP)", "TLS", 43.5600, 1.4810, 150.0, 10.0),
    GroundStation("Toronto (TMU Ground)", "YYZ", 43.6577, -79.3788, 100.0, 10.0),
    GroundStation("Svalbard (KSAT Arctic)", "SVB", 78.2298, 15.4078, 450.0, 10.0),
)


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> np.ndarray:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    r = R_EARTH + alt_m
    return np.array([
        r * math.cos(lat) * math.cos(lon),
        r * math.cos(lat) * math.sin(lon),
        r * math.sin(lat),
    ], dtype=np.float64)


def eci_to_ecef(vec_eci: np.ndarray, sim_time_s: float) -> np.ndarray:
    theta = OMEGA_EARTH * sim_time_s
    c = math.cos(theta)
    s = math.sin(theta)
    return np.array([
        c * vec_eci[0] + s * vec_eci[1],
        -s * vec_eci[0] + c * vec_eci[1],
        vec_eci[2],
    ], dtype=np.float64)


def ecef_to_geodetic(r_ecef: np.ndarray) -> tuple[float, float, float]:
    r = float(np.linalg.norm(r_ecef))
    lat = math.degrees(math.asin(max(-1.0, min(1.0, r_ecef[2] / max(r, 1.0)))))
    lon = math.degrees(math.atan2(r_ecef[1], r_ecef[0]))
    alt_km = (r - R_EARTH) / 1000.0
    return lat, lon, alt_km


def _accel_j2(r: np.ndarray) -> np.ndarray:
    r_norm = float(np.linalg.norm(r))
    r2 = r_norm * r_norm
    r3 = r2 * r_norm
    a_grav = -(MU_EARTH / r3) * r

    z2_r2 = (r[2] * r[2]) / r2
    factor = 1.5 * J2_EARTH * MU_EARTH * (R_EARTH ** 2) / (r2 * r2 * r_norm)
    a_j2 = factor * np.array([
        r[0] * (5.0 * z2_r2 - 1.0),
        r[1] * (5.0 * z2_r2 - 1.0),
        r[2] * (5.0 * z2_r2 - 3.0),
    ], dtype=np.float64)
    return a_grav + a_j2


@dataclass
class OrbitEnvironment:
    r_eci_m: np.ndarray
    v_eci_mps: np.ndarray
    lat_deg: float
    lon_deg: float
    alt_km: float
    sun_dir_eci: np.ndarray
    mag_eci_t: np.ndarray
    nadir_dir_eci: np.ndarray
    in_eclipse: bool
    aos_visible: bool
    active_station: str
    station_elevation_deg: float


class OrbitPropagator:
    """550 km Sun-Synchronous LEO propagator with J2 perturbation."""

    def __init__(self, altitude_km: float = 550.0, inc_deg: float = 97.6, raan_deg: float = 28.0) -> None:
        self.altitude_km = altitude_km
        self.inc_rad = math.radians(inc_deg)
        self.raan_rad = math.radians(raan_deg)
        self.sim_time_s = 0.0
        self.r_eci = np.zeros(3, dtype=np.float64)
        self.v_eci = np.zeros(3, dtype=np.float64)
        self._station_ecef = [geodetic_to_ecef(gs.lat_deg, gs.lon_deg, gs.alt_m) for gs in GROUND_STATIONS]
        self.reset()

    def reset(self, phase_deg: float = 42.0) -> None:
        self.sim_time_s = 0.0
        a = R_EARTH + self.altitude_km * 1000.0
        v_circ = math.sqrt(MU_EARTH / a)
        u = math.radians(phase_deg)
        c_o, s_o = math.cos(self.raan_rad), math.sin(self.raan_rad)
        c_i, s_i = math.cos(self.inc_rad), math.sin(self.inc_rad)
        c_u, s_u = math.cos(u), math.sin(u)

        # PQW/perifocal circular orbit rotated by (RAAN, i)
        r_orb = np.array([a * c_u, a * s_u, 0.0], dtype=np.float64)
        v_orb = np.array([-v_circ * s_u, v_circ * c_u, 0.0], dtype=np.float64)

        rot = np.array([
            [c_o, -s_o * c_i, s_o * s_i],
            [s_o, c_o * c_i, -c_o * s_i],
            [0.0, s_i, c_i],
        ], dtype=np.float64)
        self.r_eci = rot @ r_orb
        self.v_eci = rot @ v_orb

    def step(self, dt_s: float) -> OrbitEnvironment:
        def deriv(state: np.ndarray) -> np.ndarray:
            r = state[:3]
            v = state[3:]
            return np.concatenate([v, _accel_j2(r)])

        y = np.concatenate([self.r_eci, self.v_eci])
        k1 = deriv(y)
        k2 = deriv(y + 0.5 * dt_s * k1)
        k3 = deriv(y + 0.5 * dt_s * k2)
        k4 = deriv(y + dt_s * k3)
        y_next = y + (dt_s / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        self.r_eci = y_next[:3]
        self.v_eci = y_next[3:]
        self.sim_time_s += dt_s
        return self.observe()

    def sun_direction_eci(self) -> np.ndarray:
        # Realistic solar vector progressing slowly along ecliptic (~1 deg/day)
        lam = 0.65 + (2.0 * math.pi / (365.25 * 86400.0)) * self.sim_time_s
        eps = math.radians(23.44)
        v = np.array([math.cos(lam), math.sin(lam) * math.cos(eps), math.sin(lam) * math.sin(eps)], dtype=np.float64)
        return v / np.linalg.norm(v)

    def geomagnetic_field_eci(self, r_eci: np.ndarray) -> np.ndarray:
        tilt = math.radians(11.5)
        alpha = OMEGA_EARTH * self.sim_time_s + 1.2
        m_hat = np.array([
            math.sin(tilt) * math.cos(alpha),
            math.sin(tilt) * math.sin(alpha),
            -math.cos(tilt),
        ], dtype=np.float64)
        r_norm = float(np.linalg.norm(r_eci))
        r_hat = r_eci / r_norm
        return (B0_DIPOLE / (r_norm ** 3)) * (3.0 * float(np.dot(m_hat, r_hat)) * r_hat - m_hat)

    def observe(self) -> OrbitEnvironment:
        sun_dir = self.sun_direction_eci()
        proj = float(np.dot(self.r_eci, sun_dir))
        perp = float(np.linalg.norm(self.r_eci - proj * sun_dir))
        in_eclipse = (proj < 0.0) and (perp < R_EARTH)

        r_ecef = eci_to_ecef(self.r_eci, self.sim_time_s)
        lat_deg, lon_deg, alt_km = ecef_to_geodetic(r_ecef)

        best_elev = -90.0
        active_name = "NONE"
        aos = False
        for gs, gs_ecef in zip(GROUND_STATIONS, self._station_ecef):
            los = r_ecef - gs_ecef
            los_norm = float(np.linalg.norm(los))
            up = gs_ecef / float(np.linalg.norm(gs_ecef))
            elev_deg = math.degrees(math.asin(max(-1.0, min(1.0, float(np.dot(los, up)) / max(los_norm, 1.0)))))
            if elev_deg > best_elev:
                best_elev = elev_deg
            if elev_deg >= gs.min_elev_deg:
                aos = True
                active_name = gs.code

        nadir = -self.r_eci / float(np.linalg.norm(self.r_eci))
        mag_eci = self.geomagnetic_field_eci(self.r_eci)

        return OrbitEnvironment(
            r_eci_m=self.r_eci.copy(),
            v_eci_mps=self.v_eci.copy(),
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_km=alt_km,
            sun_dir_eci=sun_dir,
            mag_eci_t=mag_eci,
            nadir_dir_eci=nadir,
            in_eclipse=in_eclipse,
            aos_visible=aos,
            active_station=active_name,
            station_elevation_deg=best_elev,
        )

    def predict_orbit_track_eci(self, steps: int = 96, dt_step: float = 60.0) -> list[list[float]]:
        """Predict full orbit ring coordinates in km for 3D visualization."""
        r = self.r_eci.copy()
        v = self.v_eci.copy()
        pts: list[list[float]] = []
        for _ in range(steps):
            pts.append([float(r[0] / 1000.0), float(r[1] / 1000.0), float(r[2] / 1000.0)])
            y = np.concatenate([r, v])
            def deriv(s: np.ndarray) -> np.ndarray:
                return np.concatenate([s[3:], _accel_j2(s[:3])])
            k1 = deriv(y)
            k2 = deriv(y + 0.5 * dt_step * k1)
            k3 = deriv(y + 0.5 * dt_step * k2)
            k4 = deriv(y + dt_step * k3)
            yn = y + (dt_step / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            r, v = yn[:3], yn[3:]
        return pts
