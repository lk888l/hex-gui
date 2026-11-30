//! Adapt the two independent Meow TPDO streams to the pendulum recorder.
use super::{
    hex_meow, record_motion_feedback, DeviceRecord, Inner, Shared, MIT_CONTROL_FEEDBACK_TIMEOUT,
    READ_TIMEOUT,
};
use anyhow::{anyhow, bail, Result};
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
