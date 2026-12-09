export interface GroundStationInfo {
  name: string;
  code: string;
  lat: number;
  lon: number;
}

export interface OrbitState {
  r_eci_km: [number, number, number];
  lat_deg: number;
  lon_deg: number;
  alt_km: number;
  in_eclipse: boolean;
  aos_visible: boolean;
  active_station: string;
  station_elevation_deg: number;
  sun_dir_eci: [number, number, number];
  nadir_dir_eci: [number, number, number];
  mag_dir_eci: [number, number, number];
  track_eci_km: [number, number, number][];
  stations: GroundStationInfo[];
}

export interface AdcsState {
  q_true: [number, number, number, number];
  q_est: [number, number, number, number];
  omega_true_dps: [number, number, number];
  omega_est_dps: [number, number, number];
  omega_norm_dps: number;
  rw_omega_rpm: [number, number, number];
  rw_sat_pct: [number, number, number];
  rw_torque_mnm: [number, number, number];
  mtq_dipole_am2: [number, number, number];
  pointing_error_deg: number;
  mekf_est_error_deg: number;
  mekf_innovation: number;
}

export interface EpsState {
  soc_pct: number;
  voltage_v: number;
  solar_power_w: number;
  load_power_w: number;
}

export interface ThermalState {
  temp_obc_c: number;
  temp_bat_c: number;
}

export interface FdirEvent {
  seq: number;
  fault_id: number;
  fault_name: string;
  severity: number;
  state: string;
  action: string;
  measured: number;
  threshold: number;
  mission_time_s: number;
}

export interface InjectedFaults {
  eps_undervoltage: boolean;
  rw_x_stall: boolean;
  gyro_drift: boolean;
  thermal_runaway: boolean;
  ground_watchdog: boolean;
}

export interface FdirState {
  fault_mask: number;
  isolated_mask: number;
  stored_frames: number;
  tc_rx_count: number;
  injected: InjectedFaults;
  events: FdirEvent[];
}

export interface CcsdsPacketView {
  apid: string;
  apid_name: string;
  type: string;
  seq_count: number;
  pus: string;
  mission_time_ms: number;
  size_bytes: number;
  primary_hex: string;
  secondary_hex: string;
  payload_hex: string;
  crc_hex: string;
  crc_ok: boolean;
  summary: Record<string, unknown>;
}

export interface HistoryPoint {
  t: number;
  omega_dps: number;
  pointing_err_deg: number;
  soc_pct: number;
  v_bat: number;
  solar_w: number;
  load_w: number;
  temp_obc: number;
  temp_bat: number;
}

export interface DumpFrame {
  recorded_time_s: number;
  mode: string;
  battery_soc: number;
  pointing_error_deg: number;
  omega_norm_dps: number;
}

export interface TelemetrySnapshot {
  mission: string;
  sim_time_s: number;
  time_warp: number;
  paused: boolean;
  umbilical_override: boolean;
  mode: string;
  mode_id: number;
  payload_enabled: boolean;
  orbit: OrbitState;
  adcs: AdcsState;
  eps: EpsState;
  thermal: ThermalState;
  fdir: FdirState;
  last_ack: {
    tc_seq_count?: number;
    cmd_id: number;
    status_code: number;
    status: string;
    timestamp?: number;
  } | null;
  recent_packets: CcsdsPacketView[];
  dump_frames: DumpFrame[];
  history: HistoryPoint[];
}
