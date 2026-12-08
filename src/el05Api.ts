import { invoke } from "@tauri-apps/api/core";

export type El05Mode = "Mit" | "PositionPp" | "Velocity" | "Current" | "PositionCsp";
export type El05Protocol = "Native" | "StandardMit" | "Rs05CanFd" | "HexMeow";
export type El05Target =
  | { kind: "Mit"; position_rad: number; velocity_rad_s: number; torque_nm: number; kp: number; kd: number }
  | { kind: "PositionPp"; position_rad: number; velocity_rad_s: number; acceleration_rad_s2: number; deceleration_rad_s2?: number; current_limit_a: number }
  | { kind: "Velocity"; velocity_rad_s: number; acceleration_rad_s2: number; current_limit_a: number }
  | { kind: "Current"; current_a: number }
  | { kind: "PositionCsp"; position_rad: number; velocity_rad_s: number; current_limit_a: number };

export interface El05Device {
  motor_id: number;
  uid: string | null;
  online: boolean;
  selected: boolean;
  feedback_age_ms: number | null;
  rx_count: number;
}

export interface El05Identity {
  motor_id: number;
  uid: string;
}

export interface El05Version {
  motor_id: number;
  value: number;
  bytes: number[];
  raw: number[];
}

export interface El05State {
  torque_limit_nm?: number | null;
  protocol: El05Protocol;
  manual_extensions?: boolean;
  reply_id: number | null;
  status_reliable: boolean;
  connected: boolean;
  attached: boolean;
  host_id: number;
  motor_id: number | null;
  identity: El05Identity | null;
  version: El05Version | null;
  mode: El05Mode;
  online: boolean;
  enabled: boolean;
  streaming: boolean;
  reporting: boolean;
  status_code: number;
  position_rad: number | null;
  mechanical_position_rad: number | null;
  velocity_rad_s: number | null;
  dictionary_velocity_rad_s: number | null;
  dictionary_velocity_age_ms: number | null;
  position_velocity_rad_s: number | null;
  unwrapped_position_rad: number | null;
  feedback_sequence: number;
  feedback_time_s: number | null;
  torque_nm: number | null;
  current_a: number | null;
  current_age_ms: number | null;
  voltage_v: number | null;
  temperature_c: number | null;
  fault_bits: number;
  fault_code: number;
  warning_code: number;
  faults: string[];
  feedback_age_ms: number | null;
  feedback_rate_hz: number | null;
  rx_count: number;
  tx_count: number;
  last_error: string | null;
  devices: El05Device[];
  experiment: El05ExperimentStatus;
  gravity_compensation: El05GravityCompensationStatus;
}

export interface El05GravityReference {
  axis3?: Axis3Calibration | null;
  id: string;
  motor_id: number;
  position_rad: number;
  captured_at_s: number;
}

export interface El05GravityCompensationConfig {
  axis3?: Axis3GravityConfig | null;
  reference_id: string;
  mass_kg: number;
  length_m: number;
  arm_mass_kg: number;
  compensation_scale: number;
  damping_nm_s_rad: number;
  torque_limit_nm: number;
  max_velocity_rad_s: number;
  max_temperature_c: number;
  ramp_s: number;
}

// The pendulum requires a speed limit. J3 starts without one.
type GravityStartConfig = El05GravityCompensationConfig
  | (Omit<El05GravityCompensationConfig, "max_velocity_rad_s"> & { axis3: Axis3GravityConfig });

export interface El05GravityCompensationStatus {
  active: boolean;
  elapsed_s: number;
  reference: El05GravityReference | null;
  config: El05GravityCompensationConfig | null;
  angle_rad: number | null;
  gravity_torque_nm: number;
  damping_torque_nm: number;
  command_torque_nm: number;
  limited: boolean;
  reason: string | null;
}

export type El05ExperimentKind = "Record" | "VelocitySteps" | "TorqueRamp" | "StaticTorque" | "TorqueAccuracy" | "SinglePointHold" | "PositionSteps" | "SineSweep" | "Impedance" | "Backdrive" | "ThermalHold" | "SlowTriangle" | "StaticFriction";
export interface El05TorqueAccuracyConfig {
  reference_id: string;
  start_nm: number;
  end_nm: number;
  step_nm: number;
  hold_s: number;
  move_speed_rad_s: number;
  direction: 1 | -1;
}
export interface El05TorqueAccuracyHold {
  index: number;
  target_torque_nm: number;
  target_angle_rad: number;
  increasing: boolean;
  started_s: number;
  ended_s: number | null;
  completed: boolean;
}
export interface El05TorqueAccuracyStatus {
  phase: "Moving" | "Holding" | "Returning" | "Complete";
  index: number;
  point_count: number;
  holds: El05TorqueAccuracyHold[];
  return_started_s: number | null;
  return_reason: string | null;
  returned_to_zero: boolean;
}
export interface El05PendulumConfig {
  mass_kg: number;
  length_m: number;
  arm_mass_kg: number;
  downward_zero_rad: number;
  zero_measured: boolean;
  extra_inertia_kg_m2?: number;
}
export interface El05ExperimentConfig {
  kind: El05ExperimentKind;
  duration_s: number;
  velocity_rad_s: number;
  torque_nm: number;
  kd: number;
  max_temperature_c: number;
  pendulum?: El05PendulumConfig | null;
  reference_id?: string;
  kp?: number;
  center_angle_rad?: number;
  position_amplitude_rad?: number;
  frequency_start_hz?: number;
  frequency_end_hz?: number;
  gravity_compensation?: boolean;
  disturbance_torque_nm?: number;
  origin_position_rad?: number;
  torque_ramp_rate_nm_s?: number;
  max_excursion_rad?: number;
  motion_threshold_rad?: number;
  motion_confirm_s?: number;
  settle_time_s?: number;
  friction_direction?: "Both" | "Positive" | "Negative";
  torque_accuracy?: El05TorqueAccuracyConfig | null;
}
export interface El05StaticFrictionPass {
  /** Absent in legacy single-direction recordings; infer from signed torque. */
  direction?: 1 | -1;
  started_s?: number;
  phase: "Settling" | "Ramping" | "Returning" | "Complete";
  outcome: "BreakawayDetected" | "AngleLimit" | "TorqueLimit" | "Timeout" | "NotSettled" | "Interrupted" | null;
  reference_position_rad: number | null;
  ramp_started_s: number | null;
  last_stationary_sample: El05TelemetrySample | null;
  onset_sample: El05TelemetrySample | null;
  confirmation_sample: El05TelemetrySample | null;
  peak_excursion_rad: number;
  return_started_s: number | null;
  return_settled?: boolean | null;
}
export interface El05StaticFrictionStatus extends El05StaticFrictionPass {
  completed_directions?: El05StaticFrictionPass[];
}
export interface El05ExperimentStatus {
  run_id?: number;
  recording_interval_s?: number;
  static_friction?: El05StaticFrictionStatus | null;
  torque_accuracy?: El05TorqueAccuracyStatus | null;
  active: boolean;
  config: El05ExperimentConfig | null;
  samples: number;
  elapsed_s: number;
  reason: string | null;
  dropped_frames: number;
}
export interface El05TelemetrySample {
  t_s: number;
  sequence: number;
  can_id: number;
  payload: number[];
  position_rad: number;
  unwrapped_position_rad: number;
  velocity_rad_s: number;
  position_velocity_rad_s: number | null;
  torque_nm: number;
  current_a: number | null;
  current_age_ms: number | null;
  dictionary_velocity_rad_s: number | null;
  dictionary_velocity_age_ms: number | null;
  temperature_c: number;
  fault_bits: number;
  status_code: number;
  target: El05Target | null;
  target_sequence: number;
  target_age_ms: number | null;
}
export interface El05ExperimentData {
  torque_limit_nm?: number | null;
  /** Absent in historical recordings, which used the native protocol. */
  protocol?: El05Protocol;
  feedback_velocity_bits?: 12 | 16 | null;
  /** Multiplier applied to packed CAN feedback velocity; current recordings use +1. */
  feedback_velocity_sign?: -1 | 1;
  status: El05ExperimentStatus;
  motor_id: number | null;
  uid: string | null;
  samples: El05TelemetrySample[];
  commands: { t_s: number; completed_t_s: number; sequence: number; target: El05Target; can_id: number; payload: number[] }[];
  parameters: El05ParameterValue[];
  version: El05Version | null;
}

export interface El05ParameterValue {
  index: number;
  value: number;
  kind: "Float" | "U8" | "U16" | "U32";
}

// Common UI components receive an API explicitly; each app keeps its own IPC
// namespace, connection, operator heartbeat and shutdown path.
function benchApi(prefix: "el05" | "mit" | "meow_test") {
  return {
    disconnect: () => invoke<void>(`${prefix}_disconnect`),
    getState: () => invoke<El05State | null>(`${prefix}_get_state`),
    scan: () => invoke<El05Device[]>(`${prefix}_scan`),
    selectMotor: (motorId: number) => invoke<El05State>(`${prefix}_select_motor`, { motorId }),
    enable: () => invoke<void>(`${prefix}_enable`),
    stop: () => invoke<void>(`${prefix}_stop`),
    sendTarget: (target: El05Target, repeat: boolean) => invoke<void>(`${prefix}_send_target`, { target, repeat }),
    startExperiment: (config: El05ExperimentConfig) => invoke<void>(`${prefix}_start_experiment`, { config }),
    experimentData: (afterSequence?: number) => invoke<El05ExperimentData>(`${prefix}_experiment_data`, { afterSequence }),
    captureGravityReference: () => invoke<El05GravityReference>(`${prefix}_capture_gravity_reference`),
    startGravityCompensation: (config: GravityStartConfig) => invoke<void>(`${prefix}_start_gravity_compensation`, { config }),
    stopGravityCompensation: () => invoke<void>(`${prefix}_stop_gravity_compensation`),
  };
}
export type MotorBenchApi = ReturnType<typeof benchApi>;
export const meowTestApi = {
  ...benchApi("meow_test"),
  readPosition: (motorId: number) => invoke<number>("meow_test_read_position", { motorId }),
  setPosition: (motorId: number, positionRev: number) => invoke<void>("meow_test_set_position", { motorId, positionRev }),
  readNodeId: (motorId: number) => invoke<number>("meow_test_read_node_id", { motorId }),
  saveNodeId: (motorId: number, newId: number) => invoke<void>("meow_test_save_node_id", { motorId, newId }),
  clearFault: () => invoke<void>("meow_test_clear_fault"),
  connect: (iface: string, hostId: number, dataBitrate: number) =>
    invoke<El05State>("meow_test_connect", { iface, hostId, dataBitrate }),
};
function motorApi(prefix: "el05" | "mit") {
  return {
    ...benchApi(prefix),
    connect: (iface: string, hostId: number, manualExtensions = false, protocol?: Exclude<El05Protocol, "Native">, dataBitrate?: number) =>
      invoke<El05State>(`${prefix}_connect`, { iface, hostId, manualExtensions, protocol, dataBitrate }),
    setMode: (mode: El05Mode) => invoke<El05State>(`${prefix}_set_mode`, { mode }),
    clearFault: () => invoke<void>(`${prefix}_clear_fault`),
    setZero: () => invoke<void>(`${prefix}_set_zero`),
    changeId: (newId: number) => invoke<El05Identity>(`${prefix}_change_id`, { newId }),
    readParameter: (index: number) => invoke<El05ParameterValue>(`${prefix}_read_parameter`, { index }),
    writeParameter: (index: number, value: number) => invoke<void>(`${prefix}_write_parameter`, { index, value }),
  };
}
export const el05Api = {
  ...motorApi("el05"),
  readIdentity: () => invoke<El05Identity>("el05_read_identity"),
  readVersion: () => invoke<El05Version>("el05_read_version"),
};
export type MotorWorkspaceApi = ReturnType<typeof motorApi>;
export const standardMitApi = {
  ...motorApi("mit"),
  axis3Model: (config: Axis3GravityConfig) => invoke<Axis3ModelInfo>("mit_axis3_model", { config }),
  captureAxis3Reference: (calibration: Axis3Calibration) => invoke<El05GravityReference>("mit_capture_axis3_reference", { calibration }),
  saveParameters: () => invoke<El05Identity>("mit_save_parameters"),
  setReporting: (enabled: boolean) => invoke<void>("mit_set_reporting", { enabled }),
};

export interface Axis3Calibration {
  joint_angle_rad: number;
  encoder_direction: 1 | -1;
}
export interface Axis3GravityConfig {
  gravity_base_m_s2: [number, number, number];
  payload_mass_kg: number;
  hang_length_m: number;
  hook_offset_m: number;
}
export interface Axis3ModelInfo {
  robot_name: string;
  joint_name: string;
  moving_links: string[];
  mass_kg: number;
  com_joint_m: [number, number, number];
  gripper_tip_joint_m: [number, number, number];
  hook_joint_m: [number, number, number];
  axis_joint: [number, number, number];
  lower_rad: number;
  upper_rad: number;
  sin_nm: number;
  cos_nm: number;
  peak_nm: number;
}
