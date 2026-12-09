# Systems Engineering & Software Architecture — Astérix 2-9

## 1. System-Level Separation (Flight / Plant / Ground)

Astérix 2-9 enforces strict separation of concerns across three decoupled processes, mirroring industrial flight software Software-in-the-Loop (SIL) verification benches:

```mermaid
flowchart LR
    subgraph FSW["Flight Segment - C++20 (10 Hz Deterministic Loop)"]
        HAL["HAL (IRadioLink / IClock)"]
        CCSDS["CCSDS 133.0-B-2 + CRC-16"]
        ADCS["ADCS (MEKF + B-dot + PD + Desat)"]
        FSM["Mode Manager (5 Modes)"]
        FDIR["FDIR Engine (5 Monitors)"]
        REC["Blackout Ring Buffer (512 frames)"]
        HAL --> CCSDS --> FSM
        ADCS --> FSM
        FDIR --> FSM
        FSM --> REC
    end

    subgraph SIM["Orbital Digital Twin - Python 3.12"]
        ORB["RK4 + J2 Orbit & Eclipse"]
        DYN["6-DoF Rigid Body + RW + MTQ"]
        ENV["EPS, 2-Node Thermal & Noisy Sensors"]
        FLT["Live Fault Injector"]
        BR["UDP <-> FastAPI / WS Bridge"]
        ORB --> ENV --> DYN
        FLT --> ENV
        FLT --> DYN
        DYN <--> BR
        ENV <--> BR
    end

    subgraph GS["Mission Control 3D - React / Three.js"]
        O3D["Orbital 3D View"]
        A3D["3U Attitude Quaternion View"]
        CHARTS["Live Telemetry Plots"]
        PANEL["TC Console & Fault Injection"]
        INSP["CCSDS Hex Frame Inspector"]
    end

    FSW <-- "Binary CCSDS Space Packets (UDP)" --> BR
    BR <-- "JSON State & Commands (WS / REST)" --> GS
```

---

## 2. Flight Segment Design (`fsw/`)

- **Zero Heap Allocation in Control Loop**: Fixed-size `std::array` buffers (`PacketBuffer` = 256 B, `FlightRecorder<512>`, `FdirEngine::event_queue_<16>`) ensure deterministic memory footprint suitable for DO-178C / ECSS-E-ST-40C style embedded targets.
- **HIL-Ready HAL (`hal.hpp`)**: `IRadioLink` and `IClock` isolate UDP simulation transport (`UdpSilLink`, cross-platform WinSock2 / POSIX) from flight logic, allowing direct drop-in replacement with STM32 UART/SPI/CAN + FreeRTOS drivers.
- **Attitude Determination & Control (`adcs.cpp`)**:
  - **6-State MEKF**: Multiplicative Extended Kalman Filter tracking attitude error $\delta\boldsymbol{\theta}$ and 3-axis gyroscope bias $\hat{\mathbf{b}}_g$, with sequential magnetometer and sun-sensor vector updates (automatically skipped in eclipse).
  - **Degraded Gyro-Free Recovery**: Upon `FDIR-03` isolation, switches to TRIAD + vector-rate estimation so pointing survives a failed gyroscope.
  - **B-Dot & 3-Axis PD + Feedforward**: $\mathbf{m} = +\frac{k}{\|\mathbf{B}\|^2}(\boldsymbol{\omega}\times\mathbf{B})$ for `DETUMBLING`, transitioning autonomously below $1.5^\circ/\text{s}$ into reaction-wheel PD + $\boldsymbol{\omega}\times(\mathbf{I}\boldsymbol{\omega}+\mathbf{H}_{rw})$ feedforward + continuous magnetic momentum dumping.

---

## 3. Space Segment Budgets

| Subsystem | Design Parameter | Allocation / Limit |
| :--- | :--- | :--- |
| **Structure** | 3U CubeSat ($10\times10\times30\text{ cm}$), $4.0\text{ kg}$ | $\mathbf{I} = \mathrm{diag}(0.035, 0.035, 0.009)\text{ kg}\cdot\text{m}^2$ |
| **Orbit** | Sun-Synchronous LEO, $550\text{ km}$, $97.6^\circ$ inc | Period $\approx 95.6\text{ min}$, Eclipse $\approx 35\text{ min}$ |
| **EPS** | $40\text{ Wh}$ 3S Li-Ion ($10.3\text{–}12.6\text{ V}$), $12\text{ W}$ solar wing | `SAFE`: $2.2\text{ W}$, `NOMINAL`: $4.5\text{ W}$, `PAYLOAD`: $8.5\text{ W}$ |
| **Actuators** | 3× Reaction Wheels + 3× Magnetorquers | $\pm 2.0\text{ mN}\cdot\text{m}$ / $15\text{ mN}\cdot\text{m}\cdot\text{s}$, $\pm 0.40\text{ A}\cdot\text{m}^2$ |
| **Ground Network** | Toulouse (`TLS`), Toronto (`YYZ`), Svalbard (`SVB`) | $10^\circ$ elevation mask; blackout frames buffered onboard |
