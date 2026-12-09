# Interface Control Document (ICD) — Astérix 2-9 CCSDS Space Packet Protocol

**Mission:** Astérix 2-9 (3U CubeSat LEO Flight Software & SIL Digital Twin)  
**Standards:** CCSDS 133.0-B-2 (Space Packet Protocol) · ECSS-E-ST-70-41C (PUS)  
**Byte Order:** Big-Endian (Network Byte Order)  
**Maximum Frame Size:** 256 bytes (fixed-size static buffers, zero heap allocation on flight segment)

---

## 1. Frame Structure

Every Telemetry (`TM`) and Telecommand (`TC`) packet follows the exact binary layout below:

```
+-----------------------------------+-----------------------------------+-------------------------+------------------+
| Primary Header (6 B)              | PUS Secondary Header (8 B)        | User Data (N B)         | CRC-16 (2 B)     |
+-----------------------------------+-----------------------------------+-------------------------+------------------+
| Ver|Type|Sec|APID | Seq | Len     | Svc | Sub | MissionTimeMs | Flags | APID-specific payload   | CCITT-FALSE      |
+-----------------------------------+-----------------------------------+-------------------------+------------------+
```

### 1.1 Primary Header (6 bytes)

| Field | Bits | Offset | Description |
| :--- | :---: | :---: | :--- |
| `Version` | 3 | 0..2 | Always `0b000` (CCSDS Version 1) |
| `Type` | 1 | 3 | `0` = Telemetry (TM), `1` = Telecommand (TC) |
| `SecHdrFlag` | 1 | 4 | Always `1` (PUS secondary header present) |
| `APID` | 11 | 5..15 | Application Process Identifier (`0x010`–`0x201`) |
| `SeqFlags` | 2 | 16..17 | Always `0b11` (standalone unsegmented packet) |
| `SeqCount` | 14 | 18..31 | Rolling 14-bit packet sequence counter (`0..16383`) |
| `PacketDataLength` | 16 | 32..47 | `(8 + N + 2) - 1 = N + 9` per CCSDS 133.0-B-2 |

### 1.2 PUS Secondary Header (8 bytes)

| Field | Type | Offset | Description |
| :--- | :---: | :---: | :--- |
| `pus_service` | `uint8` | +0 | ECSS PUS Service ID (1=TC Ack, 3=HK, 5=Events, 8=Func, 15=Storage, 200=SIL) |
| `pus_subtype` | `uint8` | +1 | PUS Service Subtype |
| `mission_time_ms` | `uint32` | +2 | Mission Elapsed Time in milliseconds |
| `flags` | `uint16` | +6 | Status bitfield (`bit0`: Eclipse, `bit1`: AOS, `bit2`: FDIR Active, `bit3`: Recorder Has Data, `bit4`: Gyro Isolated, `bit5`: RW Isolated, `bit6`: Payload On) |

### 1.3 Trailer — CRC-16/CCITT-FALSE (2 bytes)

- **Polynomial:** `0x1021` · **Initial Value:** `0xFFFF` · **Reflect In/Out:** `false` · **XorOut:** `0x0000`
- Computed over all bytes from byte `0` through byte `13 + N` (Primary Header + PUS Secondary Header + User Data).

---

## 2. APID Allocation & Payloads

| APID | Name | Dir | PUS (S/T) | User Data | Total | Purpose |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `0x010` | `TM_HK` | FSW → GS | 3 / 25 | 68 B | 84 B | Periodic Housekeeping (Mode, EPS, Thermal, Rates, FDIR masks) |
| `0x020` | `TM_ADCS` | FSW → GS | 3 / 26 | 56 B | 72 B | ADCS state (MEKF quaternion, gyro bias, RW & MTQ commands) |
| `0x030` | `TM_FDIR_EVENT` | FSW → GS | 5 / 4 | 20 B | 36 B | Asynchronous FDIR fault detection, isolation & recovery event |
| `0x040` | `TM_RECORDER_DUMP` | FSW → GS | 15 / 2 | 40 B | 56 B | Stored blackout telemetry frame dumped during AOS pass |
| `0x100` | `TC_COMMAND` | GS → FSW | 8 / 1 | 16 B | 32 B | Ground Telecommand (`PING`, `SET_MODE`, `FDIR_RESET`, etc.) |
| `0x101` | `TM_TC_ACK` | FSW → GS | 1 / 1..8 | 8 B | 24 B | PUS Service 1 Acceptance/Execution ACK or NACK |
| `0x200` | `TC_SIL_STEP` | SIM → FSW | 200 / 1 | 116 B | 132 B | SIL lockstep sensor & environment injection |
| `0x201` | `TM_SIL_ACTUATOR` | FSW → SIM | 200 / 2 | 32 B | 48 B | SIL lockstep actuator torque/dipole & subsystem state |

---

## 3. Binary Field Layouts

### 3.1 `0x010` — `TM_HK` (68 bytes)
| Offset | Type | Field | Unit / Notes |
| :---: | :---: | :--- | :--- |
| 0 | `uint8` | `mode` | `0=BOOT, 1=DETUMBLING, 2=SAFE, 3=NOMINAL, 4=PAYLOAD` |
| 1 | `uint8` | `fdir_fault_mask` | Bit `i-1` set for active `FDIR-0i` (`bit0..bit4`) |
| 2 | `uint8` | `isolated_mask` | `bit0`: RW-X, `bit1`: RW-Y, `bit2`: RW-Z, `bit3`: Gyro, `bit4`: Payload Shed |
| 3 | `uint8` | `reserved` | `0` |
| 4 | `uint16` | `stored_frames` | Number of frames waiting in Blackout Ring Buffer |
| 6 | `uint16` | `tc_rx_count` | Total valid TC packets processed |
| 8..39 | `float32[8]` | `battery_soc, battery_voltage_v, solar_power_w, load_power_w, temp_obc_c, temp_bat_c, pointing_error_deg, mekf_innovation` | Scaled telemetry |
| 40..51 | `float32[3]` | `omega_est[3]` | rad/s |
| 52..63 | `float32[3]` | `rw_omega[3]` | rad/s |
| 64 | `uint32` | `uptime_ticks` | 10 Hz ticks |

### 3.2 `0x020` — `TM_ADCS` (56 bytes)
`float32 q_est[4]` (`w,x,y,z`), `float32 gyro_bias_est[3]` (rad/s), `float32 rw_torque_cmd[3]` (N·m), `float32 mtq_dipole_cmd[3]` (A·m²), `float32 pointing_error_deg` (deg).

### 3.3 `0x030` — `TM_FDIR_EVENT` (20 bytes)
`uint8 fault_id` (1..5), `uint8 severity` (1=INFO, 2=WARN, 3=ERROR, 4=CRITICAL), `uint8 state` (0=CLEARED, 1=DETECTED, 2=ISOLATED, 3=RECOVERED), `uint8 action_code`, `uint32 event_seq`, `float32 measured_value`, `float32 threshold_value`, `float32 mission_time_s`.

### 3.4 `0x040` — `TM_RECORDER_DUMP` (40 bytes)
`uint32 recorded_time_ms`, `uint8 mode`, `uint8 fdir_fault_mask`, `uint16 seq`, `float32 battery_soc`, `float32 battery_voltage_v`, `float32 temp_obc_c`, `float32 temp_bat_c`, `float32 pointing_error_deg`, `float32 omega_norm_dps`, `float32 solar_power_w`, `float32 mekf_innovation`.

### 3.5 `0x100` — `TC_COMMAND` (16 bytes)
`uint8 cmd_id`, `uint8 reserved[3]`, `uint32 param_u32`, `float32 param_f1`, `float32 param_f2`.

| `cmd_id` | Name | Parameters |
| :---: | :--- | :--- |
| `1` | `TC_PING` | None |
| `2` | `TC_SET_MODE` | `param_u32`: Target mode (`1=DETUMBLING, 2=SAFE, 3=NOMINAL, 4=PAYLOAD`) |
| `3` | `TC_SET_POINTING_TARGET` | `param_u32`: `0=NADIR, 1=SUN, 2=THERMAL_SAFE` |
| `4` | `TC_FDIR_RESET` | `param_u32`: Bitmask of faults to reset (`0x1F` = all) |
| `5` | `TC_DUMP_RECORDER` | `param_u32`: Max frames to dump (`0` = all) |
| `6` | `TC_SET_PAYLOAD` | `param_u32`: `1=ON, 0=OFF` |
| `7` | `TC_SET_WATCHDOG` | `param_f1`: Watchdog timeout in seconds (`>= 5.0`) |
| `8` | `TC_OBC_RESET` | Warm software reset |

### 3.6 `0x101` — `TM_TC_ACK` (8 bytes)
`uint16 tc_seq_count`, `uint8 cmd_id`, `uint8 status_code` (`0=OK`, `1=CRC_ERR`, `2=ILLEGAL_TRANSITION`, `3=FDIR_LOCKOUT`, `4=INVALID_PARAM`), `uint32 detail_code`.
- PUS Subtype: `1` (Accepted) or `7` (Execution Complete) when `status_code == 0`; `2` (Acceptance Rejected) or `8` (Execution Failed) otherwise.

### 3.7 `0x200` — `TC_SIL_STEP` (116 bytes)
`float32 dt_s`, `float32 gyro_meas[3]`, `float32 mag_meas_body[3]`, `float32 mag_ref_eci[3]`, `float32 sun_meas_body[3]`, `float32 sun_ref_eci[3]`, `float32 nadir_ref_eci[3]`, `float32 rw_omega_meas[3]`, `float32 battery_soc`, `float32 battery_voltage_v`, `float32 solar_power_w`, `float32 load_power_w`, `float32 temp_obc_c`, `float32 temp_bat_c`, `uint8 in_eclipse`, `uint8 sun_valid`, `uint8 aos_visible`, `uint8 reserved`.

### 3.8 `0x201` — `TM_SIL_ACTUATOR` (32 bytes)
`float32 rw_torque_cmd[3]`, `float32 mtq_dipole_cmd[3]`, `uint8 mode`, `uint8 payload_enabled`, `uint8 fdir_fault_mask`, `uint8 isolated_mask`, `uint32 tick_seq`.
