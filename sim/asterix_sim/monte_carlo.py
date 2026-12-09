"""100-run parallel closed-loop Monte-Carlo V&V campaign against the C++20 Astérix 2-9 FSW."""

from __future__ import annotations

import json
import math
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from asterix_sim.bridge import SilSimulationEngine
from asterix_sim.ccsds import CmdId, ModeId
from asterix_sim.dynamics import AttitudeDynamics, quat_normalize


REPORTS_DIR = Path(__file__).resolve().parents[1] / "reports"


def _random_unit_quat(seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    u1, u2, u3 = rng.random(3)
    return quat_normalize(np.array([
        math.sqrt(u1) * math.cos(2.0 * math.pi * u3),
        math.sqrt(1.0 - u1) * math.sin(2.0 * math.pi * u2),
        math.sqrt(1.0 - u1) * math.cos(2.0 * math.pi * u2),
        math.sqrt(u1) * math.sin(2.0 * math.pi * u3),
    ]))


def _run_detumble_chunk(args: tuple[int, int, int]) -> list[dict[str, Any]]:
    start_idx, count, base_seed = args
    eng = SilSimulationEngine(seed=base_seed + start_idx)
    eng.start()
    results: list[dict[str, Any]] = []
    max_detumble_ticks = 4500

    try:
        for offset in range(count):
            i = start_idx + offset
            rng = np.random.default_rng(base_seed + 1000 + i)
            inertia_scale = rng.uniform(0.95, 1.05, size=3)
            inertia_diag = (
                float(0.035 * inertia_scale[0]),
                float(0.035 * inertia_scale[1]),
                float(0.009 * inertia_scale[2]),
            )
            eng.dynamics = AttitudeDynamics(inertia_diag=inertia_diag)

            speed_dps = float(rng.uniform(5.0, 12.0))
            axis = rng.normal(size=3)
            axis /= max(float(np.linalg.norm(axis)), 1e-8)
            tumble_dps = tuple(float(v) for v in (axis * speed_dps))

            phase = float(rng.uniform(0.0, 360.0))
            q_init = _random_unit_quat(base_seed + 2000 + i)
            eng.reset_simulation(
                initial_tumble_dps=tumble_dps,
                q_init=q_init,
                phase_deg=phase,
                seed=base_seed + i + 1,
            )

            trace: list[float] = []
            stabilized_time: float | None = None
            for tick in range(max_detumble_ticks):
                eng.step_once(fast_mode=True)
                if (tick % 20) == 0:
                    w_dps = float(np.linalg.norm(eng.dynamics.state.omega_true) * 180.0 / math.pi)
                    trace.append(w_dps)
                if eng.latest_hk.mode == ModeId.NOMINAL:
                    stabilized_time = round((tick + 1) * eng.dt_s, 1)
                    break

            if stabilized_time is None:
                eng.send_tc(CmdId.SET_MODE, param_u32=ModeId.NOMINAL)

            sunlit_nominal_ticks = 0
            for _ in range(700):
                eng.step_once(fast_mode=True)
                if not eng.orbit.observe().in_eclipse:
                    sunlit_nominal_ticks += 1
                else:
                    sunlit_nominal_ticks = 0
            snap = eng.snapshot()

            results.append({
                "idx": i,
                "trace": trace,
                "stabilized_time": stabilized_time,
                "in_eclipse": bool(snap["orbit"]["in_eclipse"]),
                "sunlit_settled": (not snap["orbit"]["in_eclipse"]) and (sunlit_nominal_ticks >= 350),
                "pointing_err": float(snap["adcs"]["pointing_error_deg"]),
                "mekf_err": float(snap["adcs"]["mekf_est_error_deg"]),
            })
    finally:
        eng.stop()
    return results


def _run_fdir_fault_group(args: tuple[str, str, int, str, int, int]) -> tuple[str, dict[str, Any]]:
    label, fault_key, bit_mask, recovery_type, runs, base_seed = args
    eng = SilSimulationEngine(seed=base_seed + bit_mask * 100)
    eng.start()

    detected_cnt = 0
    recovered_cnt = 0
    detect_times: list[float] = []

    try:
        for j in range(runs):
            rng = np.random.default_rng(base_seed + bit_mask * 1000 + j)
            eng.dynamics = AttitudeDynamics()
            phase = float(rng.uniform(0.0, 60.0))
            q_init = _random_unit_quat(base_seed + bit_mask * 2000 + j)
            eng.reset_simulation(
                initial_tumble_dps=(0.4, -0.3, 0.25),
                q_init=q_init,
                phase_deg=phase,
                seed=base_seed + 500 + j,
            )
            for _ in range(25):
                eng.step_once(fast_mode=True)
            eng.send_tc(CmdId.SET_MODE, param_u32=ModeId.NOMINAL)
            for _ in range(120):
                eng.step_once(fast_mode=True)

            t_inj = eng.orbit.sim_time_s
            eng.set_fault(fault_key, True)
            if fault_key == "rw_x_stall":
                # Excite roll axis and slew target to guarantee RW-X torque command > 0.15 mN*m
                eng.dynamics.state.omega_true[0] += 0.08
                eng.send_tc(CmdId.SET_POINTING_TARGET, param_u32=2)

            max_ticks = 250 if fault_key != "ground_watchdog" else 200
            det_t: float | None = None
            for _ in range(max_ticks):
                eng.step_once(fast_mode=True)
                if (eng.latest_hk.fdir_fault_mask & bit_mask) != 0 and det_t is None:
                    det_t = round(eng.orbit.sim_time_s - t_inj, 2)
                    break

            if det_t is not None:
                detected_cnt += 1
                detect_times.append(det_t)

            hk = eng.latest_hk
            if recovery_type == "SAFE" and hk.mode == ModeId.SAFE:
                recovered_cnt += 1
            elif recovery_type == "ISO_RW0" and (hk.isolated_mask & 0x01) != 0:
                recovered_cnt += 1
            elif recovery_type == "ISO_GYRO" and (hk.isolated_mask & 0x08) != 0:
                recovered_cnt += 1
    finally:
        eng.stop()

    return label, {
        "runs": runs,
        "detection_rate_pct": round(100.0 * detected_cnt / runs, 1),
        "recovery_rate_pct": round(100.0 * recovered_cnt / runs, 1),
        "mean_detect_time_s": round(float(np.mean(detect_times)), 2) if detect_times else None,
    }


def run_monte_carlo(seed: int = 42, workers: int = 4) -> dict[str, Any]:
    REPORTS_DIR.mkdir(parents=True, exist_ok=True)
    detumble_runs = 60
    fdir_runs_per_fault = 8
    t_start = time.monotonic()

    chunk_size = math.ceil(detumble_runs / workers)
    detumble_chunks: list[tuple[int, int, int]] = []
    for s in range(0, detumble_runs, chunk_size):
        detumble_chunks.append((s, min(chunk_size, detumble_runs - s), seed))

    fault_specs = [
        ("FDIR-01 EPS", "eps_undervoltage", 1 << 0, "SAFE"),
        ("FDIR-02 RW Stall", "rw_x_stall", 1 << 1, "ISO_RW0"),
        ("FDIR-03 Gyro Drift", "gyro_drift", 1 << 2, "ISO_GYRO"),
        ("FDIR-04 Thermal", "thermal_runaway", 1 << 3, "SAFE"),
        ("FDIR-05 Watchdog", "ground_watchdog", 1 << 4, "SAFE"),
    ]

    detumble_records: list[dict[str, Any]] = []
    fdir_stats: dict[str, dict[str, Any]] = {}

    with ProcessPoolExecutor(max_workers=workers) as pool:
        det_futs = [pool.submit(_run_detumble_chunk, c) for c in detumble_chunks]
        fdir_futs = [
            pool.submit(_run_fdir_fault_group, (*spec, fdir_runs_per_fault, seed))
            for spec in fault_specs
        ]

        for fut in as_completed(det_futs):
            detumble_records.extend(fut.result())
            print(f"[MC] Detumble progress: {len(detumble_records)}/{detumble_runs} ({time.monotonic() - t_start:.1f}s)", flush=True)

        for fut in as_completed(fdir_futs):
            lbl, stat = fut.result()
            fdir_stats[lbl] = stat
            print(f"[MC] FDIR group done: {lbl} -> {stat}", flush=True)

    detumble_records.sort(key=lambda r: r["idx"])
    ordered_fdir = {lbl: fdir_stats[lbl] for lbl, *_ in fault_specs}

    detumble_times_s = [r["stabilized_time"] for r in detumble_records if r["stabilized_time"] is not None]
    detumble_success = len(detumble_times_s)
    omega_traces = [r["trace"] for r in detumble_records]
    sunlit_records = [r for r in detumble_records if r["sunlit_settled"]]
    pointing_errors_deg = [r["pointing_err"] for r in sunlit_records]
    mekf_errors_deg = [r["mekf_err"] for r in sunlit_records]

    elapsed_s = round(time.monotonic() - t_start, 2)
    summary = {
        "total_runs": detumble_runs + len(ordered_fdir) * fdir_runs_per_fault,
        "seed": seed,
        "wall_time_s": elapsed_s,
        "detumbling": {
            "runs": detumble_runs,
            "success_count": detumble_success,
            "success_rate_pct": round(100.0 * detumble_success / detumble_runs, 1),
            "mean_time_s": round(float(np.mean(detumble_times_s)), 1) if detumble_times_s else None,
            "p95_time_s": round(float(np.percentile(detumble_times_s, 95)), 1) if detumble_times_s else None,
            "max_time_s": round(float(np.max(detumble_times_s)), 1) if detumble_times_s else None,
        },
        "pointing": {
            "sunlit_runs": len(sunlit_records),
            "mean_error_deg": round(float(np.mean(pointing_errors_deg)), 2),
            "p95_error_deg": round(float(np.percentile(pointing_errors_deg, 95)), 2),
            "mean_mekf_est_deg": round(float(np.mean(mekf_errors_deg)), 2),
            "p95_mekf_est_deg": round(float(np.percentile(mekf_errors_deg, 95)), 2),
        },
        "fdir": ordered_fdir,
    }

    (REPORTS_DIR / "monte_carlo_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    _generate_plots(omega_traces, detumble_times_s, pointing_errors_deg, mekf_errors_deg, ordered_fdir)
    return summary


def _generate_plots(
    omega_traces: list[list[float]],
    detumble_times_s: list[float],
    pointing_errors_deg: list[float],
    mekf_errors_deg: list[float],
    fdir_stats: dict[str, dict[str, Any]],
) -> None:
    plt.rcParams.update({
        "figure.facecolor": "#090f1c",
        "axes.facecolor": "#0d1526",
        "axes.edgecolor": "#334155",
        "axes.labelcolor": "#cbd5e1",
        "text.color": "#e2e8f0",
        "xtick.color": "#94a3b8",
        "ytick.color": "#94a3b8",
        "grid.color": "#1e293b",
    })

    # 1. Detumbling Convergence + Histogram
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))
    for tr in omega_traces:
        t_ax = np.arange(len(tr)) * 2.0
        ax1.plot(t_ax, tr, color="#38bdf8", alpha=0.28, linewidth=1.0)
    ax1.axhline(2.0, color="#10b981", linestyle="--", linewidth=1.3, label="NOMINAL Gate (2.0 deg/s)")
    ax1.set_title("B-Dot Detumbling Convergence (60 Monte-Carlo Runs)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Mission Time (s)")
    ax1.set_ylabel("Angular Rate ||ω|| (deg/s)")
    ax1.grid(True, alpha=0.5)
    ax1.legend(facecolor="#090f1c", edgecolor="#334155")

    ax2.hist(detumble_times_s, bins=12, color="#10b981", edgecolor="#064e3b", alpha=0.85)
    if detumble_times_s:
        ax2.axvline(np.mean(detumble_times_s), color="#fbbf24", linestyle="--", linewidth=1.5,
                    label=f"Mean: {np.mean(detumble_times_s):.1f}s")
    ax2.set_title("Stabilization Time Distribution (5–12 deg/s Init)", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Time to Stabilize (s)")
    ax2.set_ylabel("Run Count")
    ax2.grid(True, alpha=0.5)
    ax2.legend(facecolor="#090f1c", edgecolor="#334155")
    fig.tight_layout()
    fig.savefig(REPORTS_DIR / "detumbling_convergence.png", dpi=160)
    plt.close(fig)

    # 2. Pointing & MEKF Accuracy Envelope
    fig, ax = plt.subplots(figsize=(9.5, 4.4))
    runs_x = np.arange(1, len(pointing_errors_deg) + 1)
    ax.scatter(runs_x, pointing_errors_deg, color="#38bdf8", s=26, label="3-Axis Pointing Error (deg)")
    ax.scatter(runs_x, mekf_errors_deg, color="#a855f7", s=22, marker="^", label="MEKF Attitude Est Error (deg)")
    ax.axhline(np.percentile(pointing_errors_deg, 95), color="#fbbf24", linestyle="--", linewidth=1.3,
               label=f"95th Percentile Pointing: {np.percentile(pointing_errors_deg, 95):.2f}°")
    ax.set_title("Steady-State Pointing & MEKF Accuracy Across ±5% Inertia Dispersion", fontsize=11, fontweight="bold")
    ax.set_xlabel("Monte-Carlo Run #")
    ax.set_ylabel("Angle Error (deg)")
    ax.grid(True, alpha=0.5)
    ax.legend(facecolor="#090f1c", edgecolor="#334155")
    fig.tight_layout()
    fig.savefig(REPORTS_DIR / "pointing_accuracy_envelope.png", dpi=160)
    plt.close(fig)

    # 3. FDIR Verification Matrix
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))
    labels = list(fdir_stats.keys())
    det_rates = [fdir_stats[k]["detection_rate_pct"] for k in labels]
    rec_rates = [fdir_stats[k]["recovery_rate_pct"] for k in labels]
    det_times = [fdir_stats[k]["mean_detect_time_s"] or 0.0 for k in labels]
    y_pos = np.arange(len(labels))

    ax1.barh(y_pos - 0.18, det_rates, height=0.35, color="#38bdf8", label="Detection Rate (%)")
    ax1.barh(y_pos + 0.18, rec_rates, height=0.35, color="#10b981", label="Autonomous Recovery (%)")
    ax1.set_yticks(y_pos)
    ax1.set_yticklabels(labels)
    ax1.set_xlim(0, 112)
    ax1.set_xlabel("Success Rate (%)")
    ax1.set_title("FDIR Verification Matrix (40 Fault-Injection Runs)", fontsize=11, fontweight="bold")
    ax1.grid(True, axis="x", alpha=0.5)
    ax1.legend(facecolor="#090f1c", edgecolor="#334155", loc="lower right")

    ax2.barh(y_pos, det_times, height=0.45, color="#f59e0b")
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels(labels)
    ax2.set_xlabel("Mean Detection Time (s)")
    ax2.set_title("FDIR Mean Time-to-Detect", fontsize=11, fontweight="bold")
    ax2.grid(True, axis="x", alpha=0.5)
    fig.tight_layout()
    fig.savefig(REPORTS_DIR / "fdir_verification_matrix.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    res = run_monte_carlo()
    print(json.dumps(res, indent=2))
