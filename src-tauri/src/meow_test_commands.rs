//! IPC for the independent Hex-Meow motor test bench.
use std::sync::{atomic::Ordering, Arc};

use tauri::State;

use crate::can_lease::CanTransportGate;
use crate::el05::{
    experiment::{ExperimentConfig, ExperimentData},
    gravity::{GravityCompensationConfig, GravityReference},
    El05Device, El05Session, El05State, El05Target,
};
use crate::el05_commands::{connect_workspace, disconnect_workspace, MotorProfile};
use crate::state::AppState;

type CmdResult<T> = Result<T, String>;

fn error(e: impl std::fmt::Display) -> String {
    e.to_string()
}

async fn session(state: &AppState) -> CmdResult<Arc<El05Session>> {
    if state.shutdown_requested.load(Ordering::Acquire) {
        return Err("Application is shutting down".into());
    }
    state
        .meow_test
        .lock()
        .await
        .clone()
        .ok_or_else(|| "Hex-Meow Motor Test is not connected".into())
}

#[tauri::command]
pub async fn meow_test_connect(
    state: State<'_, AppState>,
    can_gate: State<'_, CanTransportGate>,
    iface: String,
    host_id: u8,
    data_bitrate: Option<u32>,
) -> CmdResult<El05State> {
    connect_workspace(
        &state,
        &can_gate,
        iface,
        host_id,
        MotorProfile::MeowTest,
        false,
        data_bitrate,
    )
    .await
}

#[tauri::command]
pub async fn meow_test_disconnect(state: State<'_, AppState>) -> CmdResult<()> {
    disconnect_workspace(&state, &state.meow_test).await
}

#[tauri::command]
pub async fn meow_test_get_state(state: State<'_, AppState>) -> CmdResult<Option<El05State>> {
    Ok(state.meow_test.lock().await.as_ref().map(|app| {
        app.touch_client();
        app.snapshot()
    }))
}

#[tauri::command]
pub async fn meow_test_scan(state: State<'_, AppState>) -> CmdResult<Vec<El05Device>> {
    let app = session(&state).await?;
    app.discover().await.map_err(error)?;
    Ok(app.devices())
}

#[tauri::command]
pub async fn meow_test_select_motor(
    state: State<'_, AppState>,
    motor_id: u8,
) -> CmdResult<El05State> {
    session(&state).await?.attach(motor_id).await.map_err(error)
}

#[tauri::command]
pub async fn meow_test_read_position(state: State<'_, AppState>, motor_id: u8) -> CmdResult<f64> {
    session(&state)
        .await?
        .meow_read_position(motor_id)
        .await
        .map_err(|e| format!("{e:#}"))
}

#[tauri::command]
pub async fn meow_test_set_position(
    state: State<'_, AppState>,
    motor_id: u8,
    position_rev: f64,
) -> CmdResult<()> {
    session(&state)
        .await?
        .meow_set_position(motor_id, position_rev)
        .await
        .map_err(|e| format!("{e:#}"))
}

#[tauri::command]
pub async fn meow_test_read_node_id(state: State<'_, AppState>, motor_id: u8) -> CmdResult<u8> {
    session(&state)
        .await?
        .meow_read_node_id(motor_id)
        .await
        .map_err(|e| format!("{e:#}"))
}

#[tauri::command]
pub async fn meow_test_save_node_id(
    state: State<'_, AppState>,
    motor_id: u8,
    new_id: u8,
) -> CmdResult<()> {
    session(&state)
        .await?
        .meow_save_node_id(motor_id, new_id)
        .await
        .map_err(|e| format!("{e:#}"))
}

#[tauri::command]
pub async fn meow_test_enable(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.enable().await.map_err(error)
}

#[tauri::command]
pub async fn meow_test_stop(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.stop().await.map_err(error)
}

#[tauri::command]
pub async fn meow_test_clear_fault(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state).await?.clear_fault().await.map_err(error)
}

#[tauri::command]
pub async fn meow_test_send_target(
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
pub async fn meow_test_start_experiment(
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
pub async fn meow_test_experiment_data(
    state: State<'_, AppState>,
    after_sequence: Option<u64>,
) -> CmdResult<ExperimentData> {
    Ok(session(&state).await?.experiment_data_since(after_sequence))
}

#[tauri::command]
pub async fn meow_test_capture_gravity_reference(
    state: State<'_, AppState>,
) -> CmdResult<GravityReference> {
    session(&state)
        .await?
        .capture_gravity_reference()
        .await
        .map_err(error)
}

#[tauri::command]
pub async fn meow_test_start_gravity_compensation(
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
pub async fn meow_test_stop_gravity_compensation(state: State<'_, AppState>) -> CmdResult<()> {
    session(&state)
        .await?
        .stop_gravity_compensation()
        .await
        .map_err(error)
}
