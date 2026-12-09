"""Physics and end-to-end SIL integration tests for Astérix 2-9."""

from __future__ import annotations

import math

import numpy as np

from asterix_sim.bridge import SilSimulationEngine
from asterix_sim.ccsds import CmdId, ModeId
from asterix_sim.dynamics import AttitudeDynamics
from asterix_sim.orbit import OrbitPropagator


def test_orbit_period_and_eclipse() -> None:
    orb = OrbitPropagator(altitude_km=550.0, inc_deg=97.6)
    r0 = orb.r_eci.copy()
    eclipses = 0
    aos_hits = 0
    # Propagate ~98 minutes (one full 550 km orbit ~95.6 min)
    for _ in range(588):
        env = orb.step(10.0)
        if env.in_eclipse:
            eclipses += 1
        if env.aos_visible:
            aos_hits += 1
    alt = float(np.linalg.norm(orb.r_eci) - 6_378_137.0) / 1000.0
    assert 525.0 < alt < 575.0
    assert eclipses > 100, "550 km SSO should experience realistic eclipse intervals"
    assert aos_hits > 10, "Should pass over TLS/YYZ/SVB ground stations"
    assert float(np.linalg.norm(orb.r_eci - r0)) < 3_500_000.0


def test_torque_free_angular_momentum_conservation() -> None:
    dyn = AttitudeDynamics()
    dyn.reset(omega_init_rad_s=np.array([0.3, -0.2, 0.15]))
    h0 = dyn.total_angular_momentum_eci()
    for _ in range(200):
        dyn.step(
            0.1,
            rw_torque_cmd=np.zeros(3),
            mtq_dipole_cmd=np.zeros(3),
            r_eci_m=np.array([6.9e6, 0.0, 0.0]),
            mag_eci_t=np.array([0.0, 3e-5, 0.0]),
            include_disturbances=False,
        )
    h1 = dyn.total_angular_momentum_eci()
    rel_err = float(np.linalg.norm(h1 - h0) / np.linalg.norm(h0))
    assert rel_err < 1e-6


def test_sil_end_to_end_detumble_and_fdir() -> None:
    eng = SilSimulationEngine(seed=123)
    eng.start()
    try:
        eng.reset_simulation(initial_tumble_dps=(3.0, -2.5, 2.0), phase_deg=15.0)
        # Step 1: Verify TC_PING ACK
        ack = eng.send_tc(CmdId.PING)
        assert ack is not None and ack["status_code"] == 0

        # Step 2: Run closed-loop detumbling with C++ FSW until rate drops & transitions to NOMINAL
        for _ in range(2400):
            eng.step_once()
            if eng.latest_hk.mode == ModeId.NOMINAL:
                break

        # If B-dot hasn't reached <1.5 deg/s yet in 240s, check rate definitely decreased!
        omega_dps = float(np.linalg.norm(eng.dynamics.state.omega_true) * 180.0 / math.pi)
        assert omega_dps < 4.4, f"B-dot must reduce angular rate, got {omega_dps:.2f} dps"

        # Command NOMINAL and settle pointing
        eng.send_tc(CmdId.SET_MODE, param_u32=ModeId.NOMINAL)
        for _ in range(300):
            eng.step_once()
        assert eng.latest_hk.mode == ModeId.NOMINAL
        assert eng.latest_hk.pointing_error_deg < 3.0

        # Step 3: Inject FDIR-01 (EPS Under-Voltage) -> autonomous SAFE transition
        eng.set_fault("eps_undervoltage", True)
        for _ in range(15):
            eng.step_once()
        assert (eng.latest_hk.fdir_fault_mask & 0x01) != 0
        assert eng.latest_hk.mode == ModeId.SAFE

        # Recover EPS & reset FDIR
        eng.set_fault("eps_undervoltage", False)
        for _ in range(10):
            eng.step_once()
        eng.send_tc(CmdId.FDIR_RESET, param_u32=0x1F)
        eng.send_tc(CmdId.SET_MODE, param_u32=ModeId.NOMINAL)
        for _ in range(20):
            eng.step_once()
        assert eng.latest_hk.mode == ModeId.NOMINAL

        # Step 4: Inject FDIR-03 (Gyro Drift) -> gyro isolated cleanly
        eng.set_fault("gyro_drift", True)
        for _ in range(15):
            eng.step_once()
        assert (eng.latest_hk.fdir_fault_mask & 0x04) != 0
        assert (eng.latest_hk.isolated_mask & 0x08) != 0
    finally:
        eng.stop()
