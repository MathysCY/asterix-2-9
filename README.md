# Astérix 2-9 — 3U CubeSat Flight Software, Orbital Digital Twin & Mission Control OS

> **Embedded Flight Software (C++20) · Systems Engineering · CCSDS 133.0-B-2 / PUS · 6-DoF Orbital SIL Digital Twin · Installable 3D Flight OS (PWA)**

[![CI](https://img.shields.io/badge/CI-CMake%20%7C%20CTest%20%7C%20Pytest%20%7C%20Vite-3b82f6?style=flat-square)](.github/workflows/ci.yml)
[![Flight Software](https://img.shields.io/badge/FSW-C%2B%2B20%20Zero--Heap-10b981?style=flat-square)](fsw/)
[![Protocol](https://img.shields.io/badge/Protocol-CCSDS%20133.0--B--2%20%2B%20PUS-f59e0b?style=flat-square)](docs/ICD_CCSDS.md)
[![Three.js](https://img.shields.io/badge/3D%20Globe-NASA%20Blue%20Marble%202K%20GLSL-3b82f6?style=flat-square)](ground-station/src/components/OrbitalScene.tsx)
[![PWA](https://img.shields.io/badge/App-Installable%20PWA-ededef?style=flat-square)](ground-station/public/manifest.webmanifest)
[![License: MIT](https://img.shields.io/badge/License-MIT-9ca3af?style=flat-square)](LICENSE)

**Astérix 2-9** (a tribute to *Astérix A-1*, France's first satellite launched in 1965) is a full-stack **Software-in-the-Loop (SIL)** aerospace engineering platform built to model real flight/ground boundaries: deterministic **C++20 onboard flight software**, a **6-DoF Sun-Synchronous LEO physics engine**, **CCSDS binary TM/TC framing**, autonomous **FDIR** fault isolation, and a dark-first **3D Flight OS Mission Control** installable as a desktop/mobile **Progressive Web App**.

![Astérix 2-9 Flight OS — 3D Orbital Digital Twin & Mission Control](docs/assets/flight_os_preview.png)

---

## Highlights

- **Deterministic Embedded C++20 Flight Software (`fsw/`)**: Runs a fixed 10 Hz control loop with **zero heap allocation** (`std::array` static buffers), an STM32/FreeRTOS HIL-ready Hardware Abstraction Layer (`IRadioLink`, `IClock`), a strictly guarded 5-mode FSM (`BOOT` → `DETUMBLING` → `SAFE` / `NOMINAL` / `PAYLOAD`), and a 512-frame blackout ring buffer.
- **Bit-Exact CCSDS 133.0-B-2 & ECSS PUS Protocol (`docs/ICD_CCSDS.md`)**: Big-Endian Space Packet framing with PUS secondary headers, `CRC-16/CCITT-FALSE` integrity verification, and cross-language round-trip validation between C++20 and Python (`TM_HK`, `TM_ADCS`, `TM_FDIR_EVENT`, `TM_RECORDER_DUMP`, `TC_COMMAND`, `TM_TC_ACK`).
- **6-State MEKF & Hybrid ADCS (`fsw/src/adcs.cpp`)**: Multiplicative Extended Kalman Filter estimating attitude quaternion and 3-axis gyro bias (**0.20° mean / 0.34° P95** sunlit estimation error), hybrid B-dot + bounded wheel damping (**100% detumbling across 60 Monte-Carlo runs**), and **gyro-free TRIAD + vector-rate fallback** under FDIR isolation.
- **Autonomous FDIR / FMECA Engine (`fsw/src/fdir.cpp`, `docs/FDIR_FMECA.md`)**: Persistence-debounced monitors detecting and isolating EPS under-voltage, reaction wheel stall/saturation, gyro drift/stuck sensor, OBC/battery thermal runaway, and ground contact watchdog timeouts (**100% detection & recovery across 40 fault-injection runs**).
- **Installable 3D Flight OS PWA (`ground-station/`)**: Dense dark-first operator workspace with `Ctrl+K` Command Palette, custom **GLSL NASA Blue Marble 2K** globe (relief normal mapping, ocean specular reflections, night-side city lights, animated 3D cloud layer, Rayleigh Fresnel atmosphere), real-time quaternion 3U CubeSat view, live CCSDS hex bus inspector, and offline-capable Service Worker.

---

## System Architecture (Board / SIL / Ground)

```mermaid
flowchart LR
    subgraph FSW["Flight Segment — C++20 (10 Hz Deterministic Loop)"]
        HAL["HAL (HIL-Ready UDP / STM32 Abstraction)"]
        CCSDS["CCSDS 133.0-B-2 Codec & CRC-16"]
        ADCS["ADCS (6-State MEKF + Hybrid B-Dot + PD + Desat)"]
        FSM["Mode Manager (BOOT / DETUMBLING / SAFE / NOMINAL / PAYLOAD)"]
        FDIR["FDIR Engine (5 Fault Monitors + Latching)"]
        REC["Static Blackout Ring Buffer (512 Frames)"]
        HAL --> CCSDS --> FSM
        ADCS --> FSM
        FDIR --> FSM
        FSM --> REC
    end

    subgraph SIM["Orbital Digital Twin & SIL Plant — Python 3.12"]
        ORB["RK4 + J2 Orbit Propagator & Eclipse Model"]
        DYN["Rigid Body 6-DoF + 3 RW + 3 MTQ"]
        ENV["EPS, 2-Node Thermal & Noisy Sensors"]
        GS_VIS["Ground Visibility (Toulouse / Toronto / Svalbard)"]
        FAULT["Live Fault Injector"]
        BRIDGE["UDP <-> WebSocket & REST Bridge"]
        ORB --> ENV --> DYN
        ORB --> GS_VIS
        FAULT --> ENV
        FAULT --> DYN
        DYN <--> BRIDGE
        ENV <--> BRIDGE
        GS_VIS --> BRIDGE
    end

    subgraph GS["Ground Segment — Astérix Flight OS (PWA / React + Three.js)"]
        O3D["3D Blue Marble 2K Globe, Terminator & Ground Passes"]
        A3D["3D 3U CubeSat Live Quaternion View"]
        PLOTS["Real-Time ADCS / EPS / Thermal Telemetry"]
        TC_FDIR["TC Console, Ctrl+K Palette & 1-Click Fault Injection"]
        HEX["CCSDS Hex Frame Inspector & Event Log"]
    end

    FSW <-- "Binary CCSDS TM/TC over UDP" --> BRIDGE
    BRIDGE <-- "15 Hz JSON Stream (WS / REST)" --> GS
```

---

## CubeSat Reference Specifications

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Form Factor & Mass** | 3U CubeSat ($10 \times 10 \times 30\text{ cm}$), $4.0\text{ kg}$ | $\mathbf{I} = \mathrm{diag}(0.035, 0.035, 0.009)\text{ kg}\cdot\text{m}^2$ |
| **Reference Orbit** | $550\text{ km}$ Sun-Synchronous LEO, $97.6^\circ$ inclination | RK4 + $J_2$ perturbation, cylindrical Earth eclipse |
| **Ground Network** | Toulouse (`TLS`), Toronto (`YYZ`), Svalbard (`SVB`) | $10^\circ$ elevation mask; onboard ring buffer during LOS |
| **Power (EPS)** | $40\text{ Wh}$ 3S Li-Ion ($10.3\text{–}12.6\text{ V}$), $12\text{ W}$ solar wing | Dynamic solar incidence + mode-dependent bus load |
| **ADCS Actuators** | 3× Reaction Wheels ($\pm 2.0\text{ mN}\cdot\text{m}$, $15\text{ mN}\cdot\text{m}\cdot\text{s}$) + 3× MTQ ($\pm 0.40\text{ A}\cdot\text{m}^2$) | 3-axis PD + gyroscopic feedforward + magnetic momentum dumping |

---

## Autonomous FDIR / FMECA Matrix

| ID | Injectable Fault | Detection Rule & Persistence | Autonomous Isolation & Recovery |
| :--- | :--- | :--- | :--- |
| **FDIR-01** | **EPS Under-Voltage** | $V_{\text{bat}} < 10.8\text{ V}$ or $\text{SoC} < 20\%$ (5 ticks) | Shed payload, force `SAFE`, command `SUN` pointing until $\text{SoC} > 35\%$ |
| **FDIR-02** | **RW Stall / Saturation** | $\|\tau_{\text{cmd},i}\| > 0.15\text{ mN}\cdot\text{m}$ & $\|\Delta\omega_{\text{rw},i}\| < 0.25\text{ rad/s}$ or $\|H_{\text{rw},i}\| > 90\% H_{\max}$ (4 ticks) | Isolate faulty wheel axis, boost MTQ desaturation + assist, `SAFE` if err $> 15^\circ$ |
| **FDIR-03** | **Gyro Drift / Stuck** | MEKF innovation $> 0.25$ or frozen gyro output (5 ticks) | Isolate gyro, switch ADCS to degraded TRIAD + vector-rate mode |
| **FDIR-04** | **Thermal Overheat** | $T_{\text{OBC}} > 65^\circ\text{C}$ or $T_{\text{bat}} > 50^\circ\text{C}$ (6 ticks) | Shed payload, derate RW torque by 50%, force `SAFE` (`THERMAL_SAFE`) |
| **FDIR-05** | **Ground Watchdog** | Elapsed time since last valid TC $> T_{\text{watchdog}}$ | Autonomous `SAFE` fallback + blackout ring-buffer recording |

---

## Monte-Carlo Verification & Validation (100 Closed-Loop Runs)

Executed via `uv run python -m asterix_sim.monte_carlo` (`seed=42`, completed in **21.23 s** against the compiled `asterix_fsw` binary across randomized initial tumble rates $5\text{–}12^\circ/\text{s}$, random attitudes, $\pm 5\%$ inertia dispersion, and 40 fault-injection stress runs):

| Verification Metric | Result | Target |
| :--- | :---: | :---: |
| **Detumbling Success Rate (60 runs)** | **100.0% (60/60)** | $\ge 95\%$ |
| **Detumbling Time (Mean / 95th % / Max)** | **5.5 s / 7.8 s / 9.0 s** | $< 450\text{ s}$ |
| **MEKF Attitude Estimation Error (37 Sunlit Settled Runs)** | **0.20° mean / 0.34° P95** | $< 1.5^\circ$ |
| **3-Axis Pointing Error (95th Percentile, Sunlit)** | **2.26° P95** | $< 3.0^\circ$ |
| **FDIR-01..05 Detection & Autonomous Recovery (40 runs)** | **100.0% / 100.0% (all 5 scenarios)** | $100\%$ |

![Detumbling Convergence](sim/reports/detumbling_convergence.png)
![Pointing & MEKF Accuracy](sim/reports/pointing_accuracy_envelope.png)
![FDIR Verification Matrix](sim/reports/fdir_verification_matrix.png)

---

## Repository Structure

```text
asterix-2-9/
├── fsw/                  # C++20 Flight Software (HAL, CCSDS, MEKF/ADCS, FSM, FDIR, CTest)
├── sim/                  # Python 3.12 6-DoF Orbital Twin, UDP SIL Bridge, FastAPI & Monte-Carlo
│   └── reports/          # Monte-Carlo verification summary & plots
├── ground-station/       # Astérix Flight OS (React 19, TypeScript, Tailwind v4, Three.js 2K, PWA)
├── docs/                 # Systems Architecture, CCSDS ICD, FDIR FMECA, Roadmap & preview assets
├── scripts/              # One-command SIL stack launcher (run_sil.ps1)
└── .github/workflows/    # GitHub Actions CI (CTest + Pytest + Vite build)
```

---

## Quickstart & PWA Installation

### Prerequisites
- C++20 compiler (`g++` / MinGW-w64 or Clang/GCC), `CMake >= 3.20`, `Ninja`
- Python 3.12 with [`uv`](https://docs.astral.sh/uv/)
- Node.js 22+ & `npm`

### 1. Launch Full SIL Stack (1 Command on Windows)
```powershell
.\scripts\run_sil.ps1
```
Open **`http://localhost:5173`** in Chrome or Edge. Click **Install App** in the top bar (or the browser's install icon) to install **Astérix 2-9 Flight OS** as a standalone desktop/mobile application.

### 2. Run Automated Test Suites
```powershell
# C++20 Flight Software unit tests (CTest)
cmake -S fsw -B fsw/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build fsw/build
ctest --test-dir fsw/build --output-on-failure

# Cross-language CCSDS, 6-DoF physics & SIL integration tests
cd sim
uv sync --python 3.12
uv run pytest -v

# Flight OS TypeScript check & production PWA build
cd ..\ground-station
npm install
npm run typecheck
npm run build
```

---

## Documentation & License

- [Systems Architecture & Budgets](docs/ARCHITECTURE.md)
- [CCSDS 133.0-B-2 & PUS Interface Control Document](docs/ICD_CCSDS.md)
- [FDIR / FMECA Safety Analysis](docs/FDIR_FMECA.md)
- [Project Roadmap](docs/ROADMAP.md)

Licensed under the [MIT License](LICENSE).
