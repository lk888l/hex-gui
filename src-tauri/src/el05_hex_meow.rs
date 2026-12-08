//! Single-node CANopen bench transport. Qualification uses the firmware's live
//! object dictionary; the test motor has no manufacturer identity.
use super::El05Target;
use anyhow::{bail, ensure, Context, Result};
use can_transport::{CanBus, CanFilter, CanFrame, CanId};
use hex_motor::canopen::{
    nmt::{build_nmt_command, parse_heartbeat, NmtCommand, NmtState},
    rpdo_config::build_rpdo_config_writes,
    sdo,
    tpdo_config::{build_tpdo_config_writes, SdoWrite},
};
use hex_motor::cia402::PdoProfile;
use hex_motor::meow_motor::{
    build_clear_error_rearm_sdo_write, build_clear_error_sdo_write,
    build_compressed_mit_setup_sdo_writes, build_disable_sdo_write, build_max_torque_sdo_write,
    build_mode_command_sdo_write, compressed_mit_rpdo1_recipe, decode_tpdo1, decode_tpdo2,
    device_tpdo1_recipe, device_tpdo2_recipe, pdo_frame_kind, CompressedMitMapping,
    CompressedMitTarget, MeowMotorMode, SignedQ8_24, Tpdo2Frame,
};
use std::{collections::BTreeMap, f64::consts::TAU, time::Duration};
use tokio::time::{sleep, timeout};

const SDO_TIMEOUT: Option<Duration> = Some(Duration::from_millis(350));
const MODE_TIMEOUT: Duration = Duration::from_millis(400);
const CONSUMER_MS: u32 = 500;
const POSITION_LIMIT_RAD: f64 = 12.57;
const TORQUE_LIMIT_NM: f64 = 6.0;

pub(super) fn heartbeat_node(frame: &CanFrame) -> Option<u8> {
    parse_heartbeat(frame).map(|(node, _)| node)
}

pub(super) fn host_heartbeat(host: u8) -> Result<CanFrame> {
    ensure!((1..=127).contains(&host), "invalid CANopen host node ID");
    Ok(CanFrame::new_data(
        CanId::Standard(0x700 + u16::from(host)),
        &[5],
    )?)
}

async fn write(bus: &dyn CanBus, node: u8, value: &SdoWrite) -> Result<()> {
    sdo::download(
        bus,
        node,
        value.index,
        value.subindex,
        &value.data,
        SDO_TIMEOUT,
    )
    .await
    .with_context(|| {
        format!(
            "node {node} SDO 0x{:04X}:{:02X}",
            value.index, value.subindex
        )
    })
}

async fn read<const N: usize>(bus: &dyn CanBus, node: u8, index: u16, sub: u8) -> Result<[u8; N]> {
    let data = sdo::upload(bus, node, index, sub, SDO_TIMEOUT)
        .await
        .with_context(|| format!("node {node} SDO 0x{index:04X}:{sub:02X}"))?;
    data.try_into().map_err(|v: Vec<u8>| {
        anyhow::anyhow!(
            "node {node} SDO 0x{index:04X}:{sub:02X} returned {} bytes, expected {N}",
            v.len()
        )
    })
}

async fn wait_mode(bus: &dyn CanBus, node: u8, expected: u8) -> Result<()> {
    timeout(MODE_TIMEOUT, async {
        loop {
            let [mode] = read(bus, node, 0x4402, 0).await?;
            if mode == expected {
                return Ok(());
            }
            sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .with_context(|| format!("node {node} did not confirm mode 0x{expected:02X}"))?
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Drive {
    node: u8,
    host: u8,
    brs: bool,
    origin: SignedQ8_24,
    pub(super) peak_torque_nm: f64,
    original_consumer: u32,
    original_max_torque: u16,
}

impl Drive {
    pub(super) async fn stored_node_id(self, bus: &dyn CanBus) -> Result<u8> {
        let [id] = read(bus, self.node, 0x2001, 1).await?;
        ensure!(
            (1..=127).contains(&id),
            "invalid stored CANopen node ID {id}"
        );
        Ok(id)
    }

    pub(super) async fn check_id_available(self, bus: &dyn CanBus, new_id: u8) -> Result<()> {
        use canopen_sdo::{asynch::AsyncSdoError, SdoAbortCode, SdoError};
        if new_id == self.node {
            return Ok(());
        }
        // A node without a heartbeat or identity object can still answer SDO.
        // Only a local response timeout qualifies as an unanswered address.
        match sdo::upload(bus, new_id, 0x2001, 1, SDO_TIMEOUT).await {
            Err(hex_motor::Error::Sdo(AsyncSdoError::Sdo(SdoError::ClientAborted(
                SdoAbortCode::ProtocolTimeout,
            )))) => Ok(()),
            Ok(_) | Err(hex_motor::Error::Sdo(AsyncSdoError::Sdo(SdoError::ServerAborted(_)))) => {
                bail!("CANopen node ID {new_id} is occupied")
            }
            Err(error) => Err(error).context("could not check target CANopen node ID"),
        }
    }

    pub(super) async fn save_node_id(self, bus: &dyn CanBus, new_id: u8) -> Result<()> {
        let capability = u32::from_le_bytes(read(bus, self.node, 0x1010, 4).await?);
        ensure!(
            capability == 1,
            "0x1010:04 does not support saving CAN settings"
        );
        if self.stored_node_id(bus).await? != new_id {
            write(bus, self.node, &SdoWrite::u8(0x2001, 1, new_id)).await?;
            ensure!(
                self.stored_node_id(bus).await? == new_id,
                "0x2001:01 node ID readback mismatch"
            );
        }
        // A retry may see the desired ID in RAM after a failed flash write.
        // 0x1010:04 saves just the Meow CAN settings, including that staged ID.
        write(
            bus,
            self.node,
            &SdoWrite::u32(0x1010, 4, u32::from_le_bytes(*b"save")),
        )
        .await
    }

    pub(super) async fn attach(bus: &dyn CanBus, node: u8, host: u8) -> Result<Self> {
        ensure!(
            (1..=127).contains(&node) && (1..=127).contains(&host) && node != host,
            "choose distinct CANopen motor and host IDs in 1–127"
        );

        // Only read until the selected node has answered protocol-specific objects
        // with the correct sizes and values. No 0x1018 identity is required.
        let [mode] = read(bus, node, 0x4402, 0).await?;
        ensure!(
            matches!(mode, 0..=4 | 0xA1..=0xA6 | 0xAF),
            "invalid Meow mode display 0x{mode:02X}"
        );
        let peak_torque_nm = f64::from(f32::from_le_bytes(read(bus, node, 0x4576, 0).await?));
        ensure!(
            peak_torque_nm.is_finite() && peak_torque_nm > 0.0,
            "invalid Meow peak torque"
        );
        let [compressed] = read(bus, node, 0x4103, 1).await?;
        ensure!(compressed <= 1, "invalid compressed MIT selector");
        let [brs] = read(bus, node, 0x2001, 4).await?;
        ensure!(brs <= 1, "invalid Meow PDO BRS setting");
        if brs == 1 {
            let link = bus.link_config().await?;
            ensure!(
                bus.capabilities().fd && link.and_then(|l| l.fd_enabled) != Some(false),
                "node {node} transmits FD+BRS PDOs; open an FD-enabled adapter"
            );
            let drive_bitrate = u32::from_le_bytes(read(bus, node, 0x2001, 3).await?);
            if let Some(bitrate) = link.and_then(|l| l.data).and_then(|t| t.bitrate) {
                ensure!(bitrate == drive_bitrate, "node {node} requires CAN FD data bitrate {drive_bitrate}, adapter uses {bitrate}");
            }
        }
        let original_consumer = u32::from_le_bytes(read(bus, node, 0x1016, 1).await?);
        ensure!(
            original_consumer & 0xffff == 0
                || ((original_consumer >> 16) & 0xff) == u32::from(host),
            "node {node} monitors another heartbeat producer; select its configured host ID"
        );
        let original_max_torque = u16::from_le_bytes(read(bus, node, 0x4572, 0).await?);
        ensure!((1..=1000).contains(&original_max_torque),
            "node {node} has an invalid or zero motor torque limit (0x4572 = {original_max_torque}‰)");
        let origin = SignedQ8_24::from_le_bytes(read(bus, node, 0x4564, 0).await?);
        let mut drive = Self {
            node,
            host,
            brs: brs == 1,
            origin,
            peak_torque_nm,
            original_consumer,
            original_max_torque,
        };
        // Continue feeding the host heartbeat through all SDO configuration and
        // while waiting for the node's first post-NMT process data.
        let mut timer = tokio::time::interval(Duration::from_millis(100));
        let result = {
            let configure = drive.initialize(bus);
            tokio::pin!(configure);
            loop {
                tokio::select! {
                    result = &mut configure => break result,
                    _ = timer.tick() => {
                        if let Err(error) = bus.send(host_heartbeat(host)?).await {
                            break Err(error.into());
                        }
                    }
                }
            }
        };
        if let Err(error) = result {
            // Disable is confirmed before reverting either protection setting.
            if let Err(cleanup) = drive.detach(bus).await {
                return Err(error.context(format!(
                    "node {node} initialization failed; cleanup: {cleanup:#}"
                )));
            }
            return Err(error);
        }
        Ok(drive)
    }

    async fn initialize(&mut self, bus: &dyn CanBus) -> Result<()> {
        let node = self.node;
        self.disable(bus).await?;
        self.origin = SignedQ8_24::from_le_bytes(read(bus, node, 0x4564, 0).await?);
        self.change_nmt(
            bus,
            NmtCommand::EnterPreOperational,
            NmtState::PreOperational,
        )
        .await?;
        let mut writes = build_compressed_mit_setup_sdo_writes(&self.mapping())?;
        writes.push(build_max_torque_sdo_write(self.max_permille())?);
        for recipe in [
            device_tpdo1_recipe(node, PdoProfile::from_event_timer_ms(2)?)?,
            device_tpdo2_recipe(node)?,
        ] {
            writes.extend(build_tpdo_config_writes(&recipe)?);
        }
        let mut command_recipe = compressed_mit_rpdo1_recipe(0, 1, self.host)?;
        command_recipe.cob_id = self.command_cob_id();
        writes.extend(build_rpdo_config_writes(&command_recipe)?);
        let consumer = (u32::from(self.host) << 16) | CONSUMER_MS;
        writes.push(SdoWrite::u32(0x1016, 1, consumer));
        let mut readback = BTreeMap::new();
        for entry in &writes {
            write(bus, node, entry).await?;
            // The two live target words are control inputs; verify the
            // selector, ranges, mappings and limits, which are configuration.
            if !matches!((entry.index, entry.subindex), (0x4103, 2 | 3)) {
                readback.insert((entry.index, entry.subindex), &entry.data);
            }
            sleep(Duration::from_millis(2)).await;
        }
        // Several entries are intentionally written twice (disabled/then
        // enabled COB-ID and empty/then populated mapping). Verify their final
        // values while the motor is disabled before using position or torque.
        for ((index, subindex), expected) in readback {
            let actual = sdo::upload(bus, node, index, subindex, SDO_TIMEOUT).await?;
            ensure!(
                actual == *expected,
                "Hex-Meow configuration readback mismatch at 0x{index:04X}:{subindex:02X}"
            );
        }
        self.change_nmt(bus, NmtCommand::StartRemoteNode, NmtState::Operational)
            .await?;
        // Subscribe after operational confirmation so previous sessions or PDOs
        // with an old mapping cannot qualify the initial measurement.
        let mut rx = bus.subscribe(CanFilter::pass_all_standard()).await?;
        timeout(Duration::from_millis(350), async {
            let mut motion = false;
            let mut status = false;
            while !motion || !status {
                let frame = rx.recv().await?;
                motion |= self.motion(&frame).is_some();
                if let Some(s) = self.status(&frame) {
                    ensure!(
                        matches!(s.mode_display, 0 | 0xA1..=0xA6 | 0xAF),
                        "node {node} still reports an active mode after Disable"
                    );
                    status = true;
                }
            }
            Ok::<_, anyhow::Error>(())
        })
        .await
        .context("waiting for Hex-Meow TPDO1 and TPDO2 after initialization")??;
        Ok(())
    }

    async fn change_nmt(self, bus: &dyn CanBus, cmd: NmtCommand, state: NmtState) -> Result<()> {
        let mut rx = bus
            .subscribe(CanFilter::exact_standard(0x700 + u16::from(self.node)))
            .await?;
        bus.send(build_nmt_command(cmd, self.node)?).await?;
        timeout(Duration::from_secs(3), async {
            loop {
                if parse_heartbeat(&rx.recv().await?) == Some((self.node, state)) {
                    return Ok(());
                }
            }
        })
        .await
        .with_context(|| format!("node {} did not heartbeat in {state:?}", self.node))?
    }

    pub(super) async fn enable(self, bus: &dyn CanBus) -> Result<()> {
        // The session sends its zero-effort lane under the same command gate
        // before enabling. Never reuse a target from an earlier test.
        write(
            bus,
            self.node,
            &build_mode_command_sdo_write(MeowMotorMode::Mit),
        )
        .await?;
        wait_mode(bus, self.node, MeowMotorMode::Mit.command_code()).await
    }

    pub(super) async fn disable(self, bus: &dyn CanBus) -> Result<u8> {
        write(bus, self.node, &build_disable_sdo_write()).await?;
        // A drive in fault already has its power stage disabled. Keeping its
        // error latched lets the operator inspect and explicitly clear it.
        let mode = read::<1>(bus, self.node, 0x4402, 0).await?[0];
        if matches!(mode, 0 | 0xA1..=0xA6 | 0xAF) {
            return Ok(mode);
        }
        wait_mode(bus, self.node, 0).await?;
        Ok(0)
    }

    pub(super) async fn clear_fault(self, bus: &dyn CanBus) -> Result<()> {
        write(bus, self.node, &build_clear_error_rearm_sdo_write()).await?;
        write(bus, self.node, &build_clear_error_sdo_write()).await?;
        wait_mode(bus, self.node, 0).await?;
        write(bus, self.node, &build_disable_sdo_write()).await
    }

    pub(super) async fn read_position(self, bus: &dyn CanBus) -> Result<f64> {
        Ok(SignedQ8_24::from_le_bytes(read(bus, self.node, 0x4564, 0).await?).to_revolutions())
    }

    pub(super) async fn preset_position(self, bus: &dyn CanBus, position_rev: f32) -> Result<()> {
        // A fault also disables the power stage, but the preset requires the
        // firmware's ordinary Disabled mode. Never clear a fault implicitly.
        wait_mode(bus, self.node, 0).await?;
        write(bus, self.node, &SdoWrite::f32(0x3001, 1, position_rev)).await?;
        write(
            bus,
            self.node,
            &SdoWrite::u32(0x3001, 2, u32::from_le_bytes(*b"pres")),
        )
        .await
    }

    pub(super) async fn detach(self, bus: &dyn CanBus) -> Result<()> {
        self.disable(bus).await?;
        // All bench configuration is volatile. Leave the selected node disabled
        // and uncompressed so Motor Control can initialize its own PDO layout.
        write(
            bus,
            self.node,
            &SdoWrite::u32(0x1016, 1, self.original_consumer),
        )
        .await?;
        self.change_nmt(
            bus,
            NmtCommand::EnterPreOperational,
            NmtState::PreOperational,
        )
        .await?;
        write(
            bus,
            self.node,
            &SdoWrite::u32(0x1400, 1, 0x8000_0000 | u32::from(self.command_cob_id())),
        )
        .await?;
        write(bus, self.node, &SdoWrite::u8(0x4103, 1, 0)).await?;
        write(
            bus,
            self.node,
            &build_max_torque_sdo_write(self.original_max_torque)?,
        )
        .await
    }

    fn max_permille(self) -> u16 {
        let bench_limit =
            (1000.0 * (TORQUE_LIMIT_NM / self.peak_torque_nm).min(1.0)).floor() as u16;
        self.original_max_torque.min(bench_limit)
    }

    pub(super) fn torque_limit_nm(self) -> f64 {
        self.peak_torque_nm * f64::from(self.max_permille()) / 1000.0
    }

    fn mapping(self) -> CompressedMitMapping {
        let center = self.origin.to_revolutions();
        // The Meow configuration builder requires every range to contain zero.
        CompressedMitMapping {
            position_min: (center - POSITION_LIMIT_RAD / TAU).min(0.0) as f32,
            position_max: (center + POSITION_LIMIT_RAD / TAU).max(0.0) as f32,
            velocity_min: (-50.0 / TAU) as f32,
            velocity_max: (50.0 / TAU) as f32,
            torque_min: -self.torque_limit_nm() as f32,
            torque_max: self.torque_limit_nm() as f32,
            kp_min: 0.0,
            kp_max: (500.0 * TAU) as f32,
            kd_min: 0.0,
            kd_max: (5.0 * TAU) as f32,
        }
    }

    fn command_cob_id(self) -> u16 {
        0x200 + u16::from(self.node)
    }

    fn pdo_frame(self, target: CompressedMitTarget) -> CanFrame {
        let bytes = target.to_le_bytes(&self.mapping());
        let id = CanId::Standard(self.command_cob_id());
        if self.brs {
            CanFrame::new_fd(id, &bytes, true)
        } else {
            CanFrame::new_data(id, &bytes)
        }
        .expect("valid 8-byte single-node RPDO")
    }

    pub(super) fn target(self, target: El05Target) -> Result<CanFrame> {
        let El05Target::Mit {
            position_rad,
            velocity_rad_s,
            torque_nm,
            kp,
            kd,
        } = target
        else {
            bail!("Hex-Meow bench requires an MIT target");
        };
        ensure!(
            position_rad.abs() <= POSITION_LIMIT_RAD
                && velocity_rad_s.abs() <= 50.0
                && (0.0..=500.0).contains(&kp)
                && (0.0..=5.0).contains(&kd)
                && torque_nm.abs() <= self.torque_limit_nm(),
            "target exceeds the configured Hex-Meow MIT range (torque limit {:.3} Nm)",
            self.torque_limit_nm()
        );
        let position = self.origin.to_revolutions() + position_rad / TAU;
        ensure!(
            (SignedQ8_24::MIN_REVOLUTIONS..=SignedQ8_24::MAX_REVOLUTIONS).contains(&position),
            "position crosses the motor's Q8.24 coordinate boundary"
        );
        Ok(self.pdo_frame(CompressedMitTarget {
            position: position as f32,
            velocity: (velocity_rad_s / TAU) as f32,
            torque: torque_nm as f32,
            // Compressed gain ranges are physical Nm/rev, unlike the raw u16
            // gain counts of the uncompressed SDO object 0x4102.
            kp: (kp * TAU) as f32,
            kd: (kd * TAU) as f32,
        }))
    }

    pub(super) fn motion(self, frame: &CanFrame) -> Option<(i32, u16, f64)> {
        if frame.id() != CanId::Standard(0x180 + u16::from(self.node))
            || frame.kind() != pdo_frame_kind(8, self.brs)
        {
            return None;
        }
        let pdo = decode_tpdo1(frame.data()).ok()?;
        Some((
            pdo.position.raw().wrapping_sub(self.origin.raw()),
            pdo.timestamp_us,
            f64::from(pdo.torque_permille) * self.peak_torque_nm / 1000.0,
        ))
    }

    pub(super) fn status(self, frame: &CanFrame) -> Option<Tpdo2Frame> {
        if frame.id() != CanId::Standard(0x280 + u16::from(self.node))
            || frame.kind() != pdo_frame_kind(7, self.brs)
        {
            return None;
        }
        decode_tpdo2(frame.data()).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(brs: bool) -> Drive {
        Drive {
            node: 7,
            host: 10,
            brs,
            origin: SignedQ8_24::ZERO,
            peak_torque_nm: 12.0,
            original_consumer: 0,
            original_max_torque: 1000,
        }
    }

    #[test]
    fn compressed_mit_target_is_a_little_endian_node_specific_rpdo() {
        for brs in [false, true] {
            let d = drive(brs);
            let target = El05Target::Mit {
                position_rad: 12.57,
                velocity_rad_s: -50.0,
                torque_nm: 6.0,
                kp: 250.0,
                kd: 0.0,
            };
            let frame = d.target(target).unwrap();
            assert_eq!(frame.id(), CanId::Standard(0x207));
            assert_eq!(frame.kind(), pdo_frame_kind(8, brs));
            assert_eq!(
                frame.data(),
                &[0xff, 0x0f, 0x00, 0xff, 0x07, 0x00, 0xff, 0xff]
            );
        }
    }

    #[test]
    fn measured_position_is_relative_to_attachment_and_torque_uses_motor_peak() {
        let mut d = drive(false);
        d.origin = SignedQ8_24::from_revolutions(2.0).unwrap();
        let data = [0, 0, 0x80, 0x01, 0x34, 0x12, 0x06, 0xff];
        let frame = CanFrame::new_data(0x187u16, &data).unwrap();
        assert_eq!(d.motion(&frame), Some((-(1 << 23), 0x1234, -3.0)));
        assert_eq!(
            d.motion(&CanFrame::new_fd(0x187u16, &data, true).unwrap()),
            None
        );
        assert_eq!(
            d.motion(&CanFrame::new_data(0x188u16, &data).unwrap()),
            None
        );
        assert_eq!(
            d.motion(&CanFrame::new_data(0x187u16, &data[..7]).unwrap()),
            None
        );
    }

    #[test]
    fn a_motor_with_lower_peak_rejects_targets_beyond_it() {
        let mut d = drive(false);
        d.peak_torque_nm = 2.5;
        assert_eq!(d.max_permille(), 1000);
        assert_eq!(d.torque_limit_nm(), 2.5);
        assert!(d
            .target(El05Target::Mit {
                position_rad: 0.0,
                velocity_rad_s: 0.0,
                torque_nm: 2.6,
                kp: 0.0,
                kd: 0.0
            })
            .is_err());
        d.original_max_torque = 100;
        assert_eq!(d.torque_limit_nm(), 0.25);
    }
}
