# FDIR & FMECA Specification — Astérix 2-9

This document defines the Failure Modes, Effects, and Criticality Analysis (FMECA) and the autonomous Fault Detection, Isolation, and Recovery (FDIR) rules implemented in `fsw/src/fdir.cpp`.

| Fault ID | Failure Mode | Observable Indicator & Threshold | Persistence (10 Hz) | Isolation & Autonomous Recovery | Criticality |
| :--- | :--- | :--- | :---: | :--- | :---: |
| **FDIR-01** | EPS Under-Voltage / Power Deficit | $V_{\text{bat}} < 10.8\text{ V}$ or $\text{SoC} < 20\%$ | 5 cycles ($0.5\text{ s}$) | Shed payload, force `SAFE`, command `SUN` pointing until $\text{SoC} > 35\%$ & $V_{\text{bat}} > 11.4\text{ V}$ | Critical |
| **FDIR-02** | Reaction Wheel Stall / Saturation | $\|\tau_{\text{cmd},i}\| > 0.15\text{ mN}\cdot\text{m}$ & $\|\Delta\omega_{\text{rw},i}\| < 0.25\text{ rad/s}$, or $\|H_{\text{rw},i}\| > 90\% H_{\max}$ | 4 cycles ($0.4\text{ s}$) | Isolate faulty RW axis, enable enhanced MTQ momentum dumping + MTQ assist, force `SAFE` if error $> 15^\circ$ | Major |
| **FDIR-03** | Gyroscope Drift / Stuck Sensor | MEKF innovation $> 0.25$ or $\|\Delta\omega_{\text{gyro}}\| < 10^{-7}\text{ rad/s}$ | 5 cycles ($0.5\text{ s}$) | Isolate gyro (`gyro_isolated = true`), switch MEKF to degraded TRIAD + vector-rate estimation | Major |
| **FDIR-04** | OBC / Battery Thermal Overheat | $T_{\text{OBC}} > 65^\circ\text{C}$ or $T_{\text{bat}} > 50^\circ\text{C}$ | 6 cycles ($0.6\text{ s}$) | Shed payload, derate RW torque limit to 50%, force `SAFE`, command `THERMAL_SAFE` attitude until cooled | Critical |
| **FDIR-05** | Ground Contact Loss / Watchdog | Time since last valid TC $> T_{\text{watchdog}}$ | Immediate | Force `SAFE` (`SUN` pointing) and preserve blackout frames in Flight Recorder ring buffer | Major |
