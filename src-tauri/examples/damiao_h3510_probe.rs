//! Read-only DM-H3510 diagnostics plus confirmed Disable, with no motion,
//! parameter writes, zero changes or Flash storage. Uses the GUI session code.
//! Usage: cargo run --example damiao_h3510_probe -- can3 0x05
//! For strictly read-only bitrate diagnosis (not even Disable):
//! cargo run --example damiao_h3510_probe -- can3 0x01 --read-bitrate

#![allow(dead_code, unused_imports)]

#[path = "../src/damiao.rs"]
mod damiao;

use std::sync::Arc;
use std::time::Duration;

use anyhow::{ensure, Context, Result};
use can_transport::{
    CanBus, CanBusState, CanCapabilities, CanFilter, CanFrame, CanId, CanIoError, CanRx, FrameKind,
};
use damiao::{DamiaoConfig, DamiaoMode, DamiaoModel, DamiaoSession};

#[tokio::main]
async fn main() -> Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("warn")).init();
    let mut args = std::env::args().skip(1);
    let iface = args
        .next()
        .context("usage: damiao_h3510_probe <can3> <0x05>")?;
    let id = args.next().context("motor ID is required")?;
    let motor_id = match id.strip_prefix("0x").or_else(|| id.strip_prefix("0X")) {
        Some(hex) => u16::from_str_radix(hex, 16)?,
        None => id.parse()?,
    };
    let operation = args.next();
    ensure!(
        operation
            .as_deref()
            .is_none_or(|value| value == "--read-bitrate"),
        "unknown operation"
    );
    ensure!(args.next().is_none(), "unexpected arguments");
    ensure!(motor_id <= 0x0F, "use an unambiguous motor ID in 0x0..0xF");
    if operation.is_some() {
        return probe_bitrate(open_bus(&iface)?, motor_id).await;
    }
    let session = DamiaoSession::start(
        open_bus(&iface)?,
        DamiaoConfig {
            model: DamiaoModel::DmH3510,
            motor_id,
            master_id: 0,
            mode: DamiaoMode::Mit,
            // Placeholders are replaced by live reads before decoding feedback.
            p_max: 12.5,
            v_max: 280.0,
            t_max: 1.0,
        },
    )
    .await?;

    let result: Result<()> = async {
        session.disable().await?;
        println!(
            "BITRATE {}",
            serde_json::to_string(&session.get_bitrate().await?)?
        );
        println!(
            "UNDERVOLTAGE {}",
            serde_json::to_string(&session.read_register(0x00).await?)?
        );
        let mut positions = 0;
        let mut failures = 0;
        for _ in 0..10 {
            match session.read_positions().await {
                Ok(state) => {
                    ensure!(state.position_rad.is_some(), "missing control position");
                    ensure!(
                        state.position_rad == state.output_position_rad,
                        "H3510 coordinates disagree"
                    );
                    println!("POSITION {}", serde_json::to_string(&state)?);
                    positions += 1;
                }
                Err(error) => {
                    failures += 1;
                    eprintln!("POSITION read failed: {error:#}");
                }
            }
            tokio::time::sleep(Duration::from_millis(150)).await;
        }
        println!("POSITION READS successful={positions} failed={failures}");
        ensure!(positions > 0, "no successful position reads");
        let state = session.snapshot();
        ensure!(
            state.online && !state.enabled && state.status_code == 0,
            "fresh Disabled feedback is required"
        );
        println!("PROBE {}", serde_json::to_string(&state)?);
        Ok(())
    }
    .await;

    if let Err(error) = &result {
        eprintln!("PROBE failed: {error:#}");
        eprintln!("LAST STATE {}", serde_json::to_string(&session.snapshot())?);
    }
    let stopped = session.disable().await;
    session.force_stop();
    stopped.context("final Disable was not confirmed (no Enable or motion commands were sent)")?;
    println!("STOP confirmed Disabled; no parameter or Flash writes");
    result
}

// Enforce the no-motion promise at the transport boundary, independently of
// future changes to the shared reader. Even Disable and status probes fail.
struct BitrateReadOnlyBus {
    inner: Arc<dyn CanBus>,
    motor_id: u16,
}

#[async_trait::async_trait]
impl CanBus for BitrateReadOnlyBus {
    async fn send(&self, frame: CanFrame) -> std::result::Result<(), CanIoError> {
        let allowed = frame.id() == CanId::Standard(0x7FF)
            && frame.kind() == FrameKind::Data
            && frame.data() == [self.motor_id as u8, (self.motor_id >> 8) as u8, 0x33, 0x23];
        if !allowed {
            return Err(CanIoError::backend(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "read-only probe refuses all commands except can_br reads",
            )));
        }
        self.inner.send(frame).await
    }

    async fn subscribe(
        &self,
        filter: CanFilter,
    ) -> std::result::Result<Box<dyn CanRx>, CanIoError> {
        self.inner.subscribe(filter).await
    }

    fn capabilities(&self) -> CanCapabilities {
        self.inner.capabilities()
    }

    async fn bus_state(&self) -> std::result::Result<Option<CanBusState>, CanIoError> {
        self.inner.bus_state().await
    }
}

async fn probe_bitrate(inner: Arc<dyn CanBus>, motor_id: u16) -> Result<()> {
    let bus = BitrateReadOnlyBus { inner, motor_id };
    let mut feedback_can_id = None;
    let mut failures = 0;
    let mut retries = 0;
    for index in 1..=20 {
        let start = std::time::Instant::now();
        match damiao::read_bitrate_on_bus(&bus, motor_id, feedback_can_id).await {
            Ok((state, id)) => {
                feedback_can_id = Some(id);
                retries += u32::from(state.read_attempts.saturating_sub(1));
                println!(
                    "READ {index}/20 RX=0x{id:03X} elapsed_ms={} {}",
                    start.elapsed().as_millis(),
                    serde_json::to_string(&state)?
                );
            }
            Err(error) => {
                failures += 1;
                eprintln!("READ {index}/20 failed: {error:#}");
            }
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    println!("READ-ONLY SUMMARY successes={} failures={failures} extra_read_requests={retries}; no enable, disable, target, zero or write commands", 20 - failures);
    ensure!(failures == 0, "some bitrate reads were not verified");
    Ok(())
}

#[cfg(target_os = "linux")]
fn open_bus(iface: &str) -> Result<Arc<dyn CanBus>> {
    Ok(Arc::new(can_transport::socketcan::SocketCanBus::open(
        iface,
    )?))
}

#[cfg(not(target_os = "linux"))]
fn open_bus(_iface: &str) -> Result<Arc<dyn CanBus>> {
    anyhow::bail!("this hardware probe requires Linux SocketCAN")
}
