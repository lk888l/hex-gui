//! Adapt the two independent Meow TPDO streams to the pendulum recorder.
use super::{
    hex_meow, record_motion_feedback, DeviceRecord, El05Protocol, El05Session, Inner, Shared,
    FEEDBACK_TIMEOUT, MIT_CONTROL_FEEDBACK_TIMEOUT, READ_TIMEOUT,
};
use anyhow::{anyhow, bail, ensure, Context, Result};
use can_transport::CanFrame;
use std::f64::consts::TAU;
use std::time::{Duration, Instant};

// TPDO2 is configured at 50 Hz. A live position stream alone cannot confirm
// the power stage, fault state or temperature.
const STATUS_TIMEOUT: Duration = Duration::from_millis(100);
const TIMESTAMP_WINDOW: Duration = Duration::from_millis(50);
const RAD_PER_TICK: f64 = TAU / (1u32 << 24) as f64;

#[derive(Default)]
pub(super) struct MeowFeedback {
    pub(super) drive: Option<hex_meow::Drive>,
    pub(super) mode_display: u8,
    status_seen: Option<Instant>,
    previous: Option<(i32, u16, Instant)>,
}

impl MeowFeedback {
    fn fresh_status(&self) -> bool {
        self.status_seen
            .is_some_and(|time| time.elapsed() <= STATUS_TIMEOUT)
    }

    fn power_stage_off(&self) -> bool {
        matches!(self.mode_display, 0 | 0xa1..=0xa6 | 0xaf)
    }
}

impl Shared {
    pub(super) fn meow_ready_to_start(&self) -> bool {
        self.mode_confirmed
            && self.meow.fresh_status()
            && self.meow.mode_display == 0
            && self.view.velocity_rad_s.is_some()
            && self
                .feedback_times
                .back()
                .is_some_and(|t| t.elapsed() <= MIT_CONTROL_FEEDBACK_TIMEOUT)
    }
}

impl Inner {
    pub(super) fn clear_meow_selection(&self) {
        let mut s = self.state.lock().unwrap();
        let mut view = super::El05State::with_protocol(s.view.host_id, true, self.protocol);
        view.tx_count = s.view.tx_count;
        s.view = view;
        s.last_seen = None;
        s.feedback_times.clear();
        s.position_window.clear();
        s.receive_error = None;
        s.last_sent_target = None;
        s.last_target_sent = None;
        s.selection_generation = s.selection_generation.wrapping_add(1);
        s.gravity
            .invalidate_reference("Hex-Meow motor selection cleared");
    }

    pub(super) fn meow_settings_drive(&self, motor_id: u8) -> Result<hex_meow::Drive> {
        self.check_running()?;
        let s = self.state.lock().unwrap();
        ensure!(
            self.protocol == El05Protocol::HexMeow
                && s.view.attached
                && s.view.motor_id == Some(motor_id),
            "select the requested Hex-Meow motor first"
        );
        ensure!(
            s.mode_confirmed
                && s.receive_error.is_none()
                && s.meow.fresh_status()
                && s.feedback_times
                    .back()
                    .is_some_and(|time| time.elapsed() <= FEEDBACK_TIMEOUT),
            "select the motor again to confirm fresh Hex-Meow feedback"
        );
        ensure!(
            !s.armed
                && !s.view.enabled
                && s.target.is_none()
                && !s.safety_hold
                && !s.experiment.status.active
                && !s.gravity.status.active,
            "stop motor control and bench tests before accessing settings"
        );
        s.meow
            .drive
            .ok_or_else(|| anyhow!("select a compatible Hex-Meow motor first"))
    }

    pub(super) fn meow_drive(&self) -> Result<hex_meow::Drive> {
        self.state
            .lock()
            .unwrap()
            .meow
            .drive
            .ok_or_else(|| anyhow!("select a compatible Hex-Meow motor first"))
    }

    pub(super) async fn attach_meow(&self, node: u8, host: u8) -> Result<()> {
        let result = async {
            let drive = hex_meow::Drive::attach(self.bus.as_ref(), node, host).await?;
            {
                let mut s = self.state.lock().unwrap();
                s.meow.drive = Some(drive);
                s.view.torque_limit_nm = Some(drive.torque_limit_nm());
            }
            let deadline = Instant::now() + READ_TIMEOUT;
            loop {
                {
                    let mut s = self.state.lock().unwrap();
                    if let Some(error) = &s.receive_error {
                        bail!("{error}");
                    }
                    if s.meow.fresh_status()
                        && s.meow.power_stage_off()
                        && !s.feedback_times.is_empty()
                    {
                        s.mode_confirmed = true;
                        s.view.attached = true;
                        s.view.reporting = true;
                        return Ok(());
                    }
                }
                if Instant::now() >= deadline {
                    bail!("node {node} did not provide fresh TPDO motion and disabled status");
                }
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
        }
        .await;
        if let Err(error) = &result {
            if self.meow_drive().is_ok() {
                // Keep a handle for a Stop/disconnect retry if rollback fails.
                if let Err(cleanup) = self.detach_meow().await {
                    let mut s = self.state.lock().unwrap();
                    s.safety_hold = true;
                    s.view.last_error = Some(format!("{error:#}; disconnect: {cleanup:#}"));
                    bail!("{}", s.view.last_error.as_ref().unwrap());
                }
            }
            let mut s = self.state.lock().unwrap();
            s.view.motor_id = None;
            s.view.attached = false;
            s.view.last_error = Some(format!("{error:#}"));
        }
        result
    }

    pub(super) async fn detach_meow(&self) -> Result<()> {
        self.meow_drive()?.detach(self.bus.as_ref()).await?;
        let mut s = self.state.lock().unwrap();
        s.meow = MeowFeedback::default();
        s.mode_confirmed = false;
        s.view.reporting = false;
        Ok(())
    }
}

impl El05Session {
    pub async fn meow_read_position(&self, motor_id: u8) -> Result<f64> {
        let _guard = self.inner.gate.lock().await;
        self.inner
            .meow_settings_drive(motor_id)?
            .read_position(self.inner.bus.as_ref())
            .await
    }

    pub async fn meow_set_position(&self, motor_id: u8, position_rev: f64) -> Result<()> {
        ensure!(
            (-0.5..=0.5).contains(&position_rev),
            "position preset must be within -0.5..0.5 rev"
        );
        let _start_guard = self.start_gate.lock().await;
        let _guard = self.inner.gate.lock().await;
        let drive = self.inner.meow_settings_drive(motor_id)?;
        self.inner.stop_locked(false).await?;
        ensure!(
            self.inner.state.lock().unwrap().meow.mode_display == 0,
            "position preset requires Disabled mode"
        );
        // Release the old origin and its compressed MIT mapping before the
        // commit, even if the device applies it but its SDO reply is lost.
        self.inner.detach_meow().await?;
        self.inner.clear_meow_selection();
        drive
            .preset_position(self.inner.bus.as_ref(), position_rev as f32)
            .await
            .context("position preset not confirmed; select the motor and read its position")?;
        tokio::time::sleep(Duration::from_millis(20)).await;
        self.attach_locked(motor_id).await.context(
            "position preset committed; select the motor again to refresh its coordinates",
        )?;
        Ok(())
    }

    pub async fn meow_read_node_id(&self, motor_id: u8) -> Result<u8> {
        let _guard = self.inner.gate.lock().await;
        let drive = self.inner.meow_settings_drive(motor_id)?;
        drive.stored_node_id(self.inner.bus.as_ref()).await
    }

    pub async fn meow_save_node_id(&self, motor_id: u8, new_id: u8) -> Result<()> {
        let _start_guard = self.start_gate.lock().await;
        let _guard = self.inner.gate.lock().await;
        let drive = self.inner.meow_settings_drive(motor_id)?;
        let occupied = || {
            new_id != motor_id
                && self
                    .devices()
                    .iter()
                    .any(|node| node.motor_id == new_id && node.online)
        };
        let host = self.inner.state.lock().unwrap().view.host_id;
        if !(1..=126).contains(&new_id) || matches!(new_id, 100 | 101) || new_id == host {
            bail!("invalid, reserved, or host CANopen node ID {new_id}");
        }
        if occupied() {
            bail!("CANopen node ID {new_id} is already online");
        }
        // Settings are writable in Pre-Operational. Release the motor first
        // so a power cycle at the new ID never strands the bench at the old ID.
        self.inner.stop_locked(false).await?;
        self.inner.detach_meow().await?;
        self.inner.clear_meow_selection();
        let bus = self.inner.bus.as_ref();
        async {
            drive.check_id_available(bus, new_id).await?;
            ensure!(!occupied(), "CANopen node ID {new_id} is already online");
            drive.save_node_id(bus, new_id).await
        }.await.with_context(|| format!(
            "node ID save was not confirmed; select the motor at its current address {motor_id} to retry"
        ))
    }
}

pub(super) fn observe(inner: &Inner, frame: CanFrame) {
    let mut s = inner.state.lock().unwrap();
    let now = Instant::now();
    if let Some(node) = hex_meow::heartbeat_node(&frame) {
        if node != s.view.host_id && (1..=127).contains(&node) {
            let entry = s.devices.entry(node).or_insert(DeviceRecord {
                uid: None,
                seen: now,
                count: 0,
            });
            entry.seen = now;
            entry.count = entry.count.saturating_add(1);
            if s.view.motor_id == Some(node) && s.meow.drive.is_some() && frame.data() != [5] {
                s.mode_confirmed = false;
                s.receive_error = Some(format!(
                    "node {node} left CANopen Operational; select it again"
                ));
                s.view.last_error = s.receive_error.clone();
                s.gravity
                    .invalidate_reference("CANopen node left Operational");
            }
        }
        return;
    }
    let Some(drive) = s.meow.drive else { return };
    if let Some(status) = drive.status(&frame) {
        let old_status_stale = !s.meow.fresh_status();
        s.meow.mode_display = status.mode_display;
        s.meow.status_seen = Some(now);
        s.view.rx_count = s.view.rx_count.saturating_add(1);
        s.view.enabled = matches!(status.mode_display, 1..=4);
        s.view.status_code = match status.mode_display {
            0 => 0,
            4 => 2, // The recorder's confirmed MIT-running state.
            _ => 1,
        };
        s.view.fault_bits = u8::from(
            status.logic().is_err() || status.mode_display >= 0xa0 || status.detailed_error != 0,
        );
        s.view.fault_code = u32::from(status.detailed_error);
        s.view.temperature_c = Some(f64::from(status.motor_temp_c().max(status.driver_temp_c())));
        if s.armed && (old_status_stale || (status.mode_display != 4 && !s.drive_faulted())) {
            s.receive_error = Some(format!(
                "Hex-Meow MIT status lost (mode {:#04X}, error {:#06X})",
                status.mode_display, status.detailed_error
            ));
        }
        return;
    }
    let Some((raw, stamp, torque)) = drive.motion(&frame) else {
        return;
    };
    s.view.rx_count = s.view.rx_count.saturating_add(1);
    let Some((previous, previous_stamp, previous_time)) =
        s.meow.previous.replace((raw, stamp, now))
    else {
        return;
    };
    let dt_us = stamp.wrapping_sub(previous_stamp);
    if dt_us == 0
        || Duration::from_micros(u64::from(dt_us)) > TIMESTAMP_WINDOW
        || now.duration_since(previous_time) > TIMESTAMP_WINDOW
    {
        s.view.velocity_rad_s = None;
        s.view.unwrapped_position_rad = None;
        s.position_window.clear();
        s.gravity.invalidate_reference(
            "discontinuous Hex-Meow TPDO1 timestamp; recapture the reference",
        );
        if s.armed || s.experiment.status.active {
            s.receive_error = Some("Hex-Meow motion feedback timestamp discontinuity".into());
        }
        return;
    }
    if !s.meow.fresh_status() {
        // Never append a sample with temperatures or mode from an older run.
        if s.armed || s.experiment.status.active {
            s.receive_error = Some("Hex-Meow TPDO2 status timed out".into());
        }
        return;
    }
    let position = f64::from(raw) * RAD_PER_TICK;
    let delta = f64::from(raw.wrapping_sub(previous)) * RAD_PER_TICK;
    s.view.position_rad = Some(position);
    s.view.velocity_rad_s = Some(delta * 1e6 / f64::from(dt_us));
    s.view.torque_nm = Some(torque);
    record_motion_feedback(&mut s, now, frame.id().raw(), frame.data());
}
