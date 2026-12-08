//! IPC for the Standard MIT and Arm Axis 3 workspaces.
use std::sync::{atomic::Ordering, Arc};
use tauri::State;

use crate::can_lease::CanTransportGate;
use crate::el05::{
    experiment::{ExperimentConfig, ExperimentData},
    gravity::{GravityCompensationConfig, GravityReference},
    El05Device, El05Identity, El05Mode, El05ParameterValue, El05Protocol, El05Session, El05State,
    El05Target,
};
use crate::el05_commands::{connect_workspace, disconnect_workspace, MotorProfile};
use crate::state::AppState;

type CmdResult<T> = Result<T, String>;
fn error(error: impl std::fmt::Display) -> String {
    error.to_string()
}

async fn session(state: &AppState) -> CmdResult<Arc<El05Session>> {
    if state.shutdown_requested.load(Ordering::Acquire) {
        return Err("Application is shutting down".into());
    }
    state
        .standard_mit
        .lock()
        .await
        .clone()
        .ok_or_else(|| "Standard MIT is not connected".into())
}

#[tauri::command]
pub async fn mit_connect(
    state: State<'_, AppState>,
    can_gate: State<'_, CanTransportGate>,
    iface: String,
    host_id: u8,
    manual_extensions: bool,
    protocol: Option<El05Protocol>,
    data_bitrate: Option<u32>,
) -> CmdResult<El05State> {
    let profile = match protocol.unwrap_or(El05Protocol::StandardMit) {
        El05Protocol::StandardMit => MotorProfile::StandardMit,
        El05Protocol::Rs05CanFd => MotorProfile::Axis3Rs05,
        El05Protocol::HexMeow => MotorProfile::Axis3HexMeow,
        El05Protocol::Native => {
            return Err("Select Standard MIT, RS05 CAN FD or Hex-Meow for this workspace".into())
        }
    };
    connect_workspace(
        &state,
        &can_gate,
        iface,
        host_id,
        profile,
        manual_extensions,
        data_bitrate,
    )
    .await
}

#[tauri::command]
pub async fn mit_disconnect(state: State<'_, AppState>) -> CmdResult<()> {
    disconnect_workspace(&state, &state.standard_mit).await
}

#[tauri::command]
pub async fn mit_get_state(state: State<'_, AppState>) -> CmdResult<Option<El05State>> {
    Ok(state.standard_mit.lock().await.as_ref().map(|app| {
        app.touch_client();
        app.snapshot()
    }))
}

#[tauri::command]
pub async fn mit_scan(state: State<'_, AppState>) -> CmdResult<Vec<El05Device>> {
    let app = session(&state).await?;
    app.discover().await.map_err(error)?;
    Ok(app.devices())
}

#[tauri::command]
pub async fn mit_select_motor(state: State<'_, AppState>, motor_id: u8) -> CmdResult<El05State> {
    session(&state).await?.attach(motor_id).await.map_err(error)
}

#[tauri::command]
pub async fn mit_set_mode(state: State<'_, AppState>, mode: El05Mode) -> CmdResult<El05State> {
    session(&state).await?.set_mode(mode).await.map_err(error)
}

#[tauri::command]
pub async fn mit_enable(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.enable().await.map_err(error)
}
#[tauri::command]
pub async fn mit_stop(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.stop().await.map_err(error)
}
#[tauri::command]
pub async fn mit_clear_fault(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.clear_fault().await.map_err(error)
}
#[tauri::command]
pub async fn mit_set_zero(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.set_zero().await.map_err(error)
}
#[tauri::command]
pub async fn mit_change_id(state: State<'_, AppState>, new_id: u8) -> CmdResult<El05Identity> {
    session(&state)
        .await?
        .change_id(new_id)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_send_target(
    state: State<'_, AppState>,
    target: El05Target,
    repeat: bool,
) -> CmdResult<()> {
    session(&state)
        .await?
        .send_target(target, repeat)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_read_parameter(
    state: State<'_, AppState>,
    index: u16,
) -> CmdResult<El05ParameterValue> {
    session(&state)
        .await?
        .read_parameter(index)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_write_parameter(
    state: State<'_, AppState>,
    index: u16,
    value: f64,
) -> CmdResult<()> {
    session(&state)
        .await?
        .write_parameter(index, value)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_save_parameters(state: State<'_, AppState>) -> CmdResult<El05Identity> {
    session(&state)
        .await?
        .save_parameters()
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_set_reporting(state: State<'_, AppState>, enabled: bool) -> CmdResult<()> {
    session(&state)
        .await?
        .set_reporting(enabled)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_start_experiment(
    state: State<'_, AppState>,
    config: ExperimentConfig,
) -> CmdResult<()> {
    session(&state)
        .await?
        .start_experiment(config)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_experiment_data(
    state: State<'_, AppState>,
    after_sequence: Option<u64>,
) -> CmdResult<ExperimentData> {
    Ok(session(&state).await?.experiment_data_since(after_sequence))
}

#[tauri::command]
pub async fn mit_capture_gravity_reference(
    state: State<'_, AppState>,
) -> CmdResult<GravityReference> {
    session(&state)
        .await?
        .capture_gravity_reference()
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_start_gravity_compensation(
    state: State<'_, AppState>,
    config: GravityCompensationConfig,
) -> CmdResult<()> {
    session(&state)
        .await?
        .start_gravity_compensation(config)
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn mit_stop_gravity_compensation(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state)
        .await?
        .stop_gravity_compensation()
        .await
        .map_err(error)
}

#[tauri::command]
pub fn mit_axis3_model(
    config: crate::arm_axis3::Axis3GravityConfig,
) -> CmdResult<crate::arm_axis3::Axis3ModelInfo> {
    crate::arm_axis3::model_info(&config).map_err(error)
}

#[tauri::command]
pub async fn mit_capture_axis3_reference(
    state: State<'_, AppState>,
    calibration: crate::arm_axis3::Axis3Calibration,
) -> CmdResult<GravityReference> {
    session(&state)
        .await?
        .capture_axis3_reference(calibration)
        .await
        .map_err(error)
}
