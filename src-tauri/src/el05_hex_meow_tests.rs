//! Wire-level tests with a CANopen drive that has no identity object.
use super::*;
use can_transport::CanCapabilities;
use std::f64::consts::TAU;
use std::sync::atomic::{AtomicU16, AtomicU8};
use tokio::sync::mpsc;

const NODE: u8 = 1;
const HOST: u8 = 10;

struct VendorlessBus {
    listeners: StdMutex<Vec<(CanFilter, mpsc::UnboundedSender<CanFrame>)>>,
    sent: StdMutex<Vec<CanFrame>>,
    dictionary: StdMutex<BTreeMap<(u16, u8), Vec<u8>>>,
    nmt: AtomicU8,
    mode: AtomicU8,
    timestamp: AtomicU16,
    emit_motion: AtomicBool,
    emit_status: AtomicBool,
}

impl VendorlessBus {
    fn new() -> Arc<Self> {
        let dictionary = BTreeMap::from([
            ((0x1016, 1), 0u32.to_le_bytes().to_vec()),
            ((0x1010, 4), 1u32.to_le_bytes().to_vec()),
            ((0x2001, 1), vec![NODE]),
            ((0x2001, 3), 5_000_000u32.to_le_bytes().to_vec()),
            ((0x2001, 4), vec![1]),
            ((0x4103, 1), vec![0]),
            ((0x4564, 0), (1i32 << 22).to_le_bytes().to_vec()),
            ((0x4572, 0), 1000u16.to_le_bytes().to_vec()),
            ((0x4576, 0), 6.0f32.to_le_bytes().to_vec()),
        ]);
        Arc::new(Self {
            listeners: StdMutex::new(Vec::new()),
            sent: StdMutex::new(Vec::new()),
            dictionary: StdMutex::new(dictionary),
            nmt: AtomicU8::new(127),
            mode: AtomicU8::new(0),
            timestamp: AtomicU16::new(0),
            emit_motion: AtomicBool::new(true),
            emit_status: AtomicBool::new(true),
        })
    }

    fn emit(&self, frame: CanFrame) {
        self.listeners.lock().unwrap().retain(|(filter, tx)| {
            !tx.is_closed() && (!filter.matches(&frame) || tx.send(frame.clone()).is_ok())
        });
    }

    fn start_periodic_messages(self: &Arc<Self>) {
        let weak = Arc::downgrade(self);
        tokio::spawn(async move {
            let mut timer = tokio::time::interval(Duration::from_millis(2));
            timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            let mut tick = 0u8;
            loop {
                timer.tick().await;
                let Some(bus) = weak.upgrade() else { return };
                let nmt = bus.nmt.load(Ordering::Acquire);
                if tick == 0 {
                    bus.emit(CanFrame::new_data(0x701u16, &[nmt]).unwrap());
                }
                tick = (tick + 1) % 10;
                if nmt == 5 {
                    if bus.emit_motion.load(Ordering::Acquire) {
                        // Half a turn absolute, a quarter turn from attachment.
                        let mut payload = [0; 8];
                        payload[..4].copy_from_slice(&(1i32 << 23).to_le_bytes());
                        let timestamp = bus.timestamp.fetch_add(2000, Ordering::AcqRel);
                        payload[4..6].copy_from_slice(&timestamp.to_le_bytes());
                        payload[6..].copy_from_slice(&(-250i16).to_le_bytes());
                        bus.emit(CanFrame::new_fd(0x181u16, &payload, true).unwrap());
                    }
                    if tick == 0 && bus.emit_status.load(Ordering::Acquire) {
                        let mode = bus.mode.load(Ordering::Acquire);
                        let detail = if mode == 0xaf { [0x40, 0x81] } else { [0, 0] };
                        bus.emit(
                            CanFrame::new_fd(
                                0x281u16,
                                &[mode, detail[0], detail[1], 0xfa, 0, 0x2c, 1],
                                true,
                            )
                            .unwrap(),
                        );
                    }
                }
            }
        });
    }

    fn answer_sdo(&self, data: &[u8]) {
        assert_eq!(data.len(), 8);
        let index = u16::from_le_bytes([data[1], data[2]]);
        let subindex = data[3];
        let mut response = [0; 8];
        response[1..4].copy_from_slice(&data[1..4]);
        let mut dictionary = self.dictionary.lock().unwrap();
        if data[0] == 0x40 {
            let value = if index == 0x4402 && subindex == 0 {
                Some(vec![self.mode.load(Ordering::Acquire)])
            } else {
                dictionary.get(&(index, subindex)).cloned()
            };
            if let Some(bytes) = value {
                response[0] = 0x43 | (((4 - bytes.len()) as u8) << 2);
                response[4..4 + bytes.len()].copy_from_slice(&bytes);
            } else {
                response[0] = 0x80;
                response[4..].copy_from_slice(&0x0602_0000u32.to_le_bytes());
            }
        } else {
            assert!(matches!(data[0], 0x23 | 0x2b | 0x2f));
            assert!(
                matches!(index, 0x1016 | 0x1017 | 0x1400..=0x1401 | 0x1600..=0x1601
                | 0x1800..=0x1801 | 0x1a00..=0x1a01 | 0x3001 | 0x4102..=0x4103 | 0x4401 | 0x4572)
                    || matches!((index, subindex), (0x1010, 4) | (0x2001, 1)),
                "unexpected write to 0x{index:04x}:{subindex}"
            );
            let len = 4 - usize::from((data[0] >> 2) & 3);
            dictionary.insert((index, subindex), data[4..4 + len].to_vec());
            if (index, subindex) == (0x3001, 2) {
                assert_eq!(&data[4..], b"pres");
                assert_eq!(self.mode.load(Ordering::Acquire), 0);
                let preset =
                    f32::from_le_bytes(dictionary[&(0x3001, 1)].as_slice().try_into().unwrap());
                let raw = (preset * (1 << 24) as f32) as i32;
                dictionary.insert((0x4564, 0), raw.to_le_bytes().to_vec());
            }
            if index == 0x4401 && subindex == 0 {
                if data[4] == 0xff {
                    self.mode.store(0, Ordering::Release);
                } else if self.mode.load(Ordering::Acquire) != 0xaf {
                    self.mode.store(data[4], Ordering::Release);
                }
            }
            response[0] = 0x60;
        }
        self.emit(CanFrame::new_data(0x581u16, &response).unwrap());
    }
}

struct BenchRx(mpsc::UnboundedReceiver<CanFrame>);

#[async_trait::async_trait]
impl CanRx for BenchRx {
    async fn recv(&mut self) -> std::result::Result<CanFrame, CanIoError> {
        self.0.recv().await.ok_or(CanIoError::Disconnected)
    }

    fn try_recv(&mut self) -> std::result::Result<Option<CanFrame>, CanIoError> {
        match self.0.try_recv() {
            Ok(frame) => Ok(Some(frame)),
            Err(mpsc::error::TryRecvError::Empty) => Ok(None),
            Err(mpsc::error::TryRecvError::Disconnected) => Err(CanIoError::Disconnected),
        }
    }
}

#[async_trait::async_trait]
impl CanBus for VendorlessBus {
    async fn send(&self, frame: CanFrame) -> std::result::Result<(), CanIoError> {
        self.sent.lock().unwrap().push(frame.clone());
        match frame.id() {
            CanId::Standard(0) => {
                let data = frame.data();
                assert_eq!(frame.kind(), FrameKind::Data);
                assert_eq!(
                    data.get(1),
                    Some(&NODE),
                    "NMT must address the selected node"
                );
                let nmt = match data[0] {
                    0x01 => 5,
                    0x80 => 127,
                    state => panic!("unexpected NMT command 0x{state:x}"),
                };
                self.nmt.store(nmt, Ordering::Release);
                self.emit(CanFrame::new_data(0x701u16, &[nmt]).unwrap());
            }
            CanId::Standard(0x601) => {
                assert_eq!(frame.kind(), FrameKind::Data);
                self.answer_sdo(frame.data());
            }
            CanId::Standard(0x70a) => assert_eq!(frame.kind(), FrameKind::Data),
            CanId::Standard(0x201) => {
                assert_eq!(frame.kind(), FrameKind::Fd { brs: true });
                assert_eq!(frame.data().len(), 8);
            }
            CanId::Standard(0x602) if frame.data().first() == Some(&0x40) => {}
            other => panic!("unexpected host frame {other:?} {:?}", frame.data()),
        }
        Ok(())
    }

    async fn subscribe(
        &self,
        filter: CanFilter,
    ) -> std::result::Result<Box<dyn CanRx>, CanIoError> {
        let (tx, rx) = mpsc::unbounded_channel();
        self.listeners.lock().unwrap().push((filter, tx));
        Ok(Box::new(BenchRx(rx)))
    }

    fn capabilities(&self) -> CanCapabilities {
        CanCapabilities {
            fd: true,
            max_dlen: 64,
        }
    }
}

async fn connected() -> (Arc<VendorlessBus>, Arc<El05Session>) {
    let bus = VendorlessBus::new();
    let app = El05Session::start_with_protocol(bus.clone(), HOST, El05Protocol::HexMeow)
        .await
        .unwrap();
    bus.start_periodic_messages();
    (bus, app)
}

async fn wait_for(app: &El05Session, predicate: impl Fn(&El05State) -> bool) {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        let state = app.snapshot();
        if predicate(&state) {
            return;
        }
        assert!(Instant::now() < deadline, "timed out: {state:?}");
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

#[tokio::test]
async fn node_id_is_verified_and_saved_in_preoperational_without_switching_the_live_address() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    assert_eq!(app.meow_read_node_id(NODE).await.unwrap(), NODE);
    for bad in [0, 100, 101, 127, 128, HOST] {
        assert!(app.meow_save_node_id(NODE, bad).await.is_err());
    }
    bus.emit(CanFrame::new_data(0x703u16, &[127]).unwrap());
    wait_for(&app, |s| s.devices.iter().any(|node| node.motor_id == 3)).await;
    assert!(app.meow_save_node_id(NODE, 3).await.is_err());
    assert!(app.meow_save_node_id(2, 2).await.is_err());
    assert_eq!(app.meow_read_node_id(NODE).await.unwrap(), NODE);
    app.meow_save_node_id(NODE, 2).await.unwrap();
    assert!(app.snapshot().motor_id.is_none());
    assert!(app.enable().await.is_err());
    assert_eq!(bus.nmt.load(Ordering::Acquire), 127);
    let settings_traffic: Vec<_> = bus
        .sent
        .lock()
        .unwrap()
        .iter()
        .filter(|frame| frame.id() == CanId::Standard(0x601))
        .map(|frame| frame.data().to_vec())
        .filter(|data| {
            matches!(
                (u16::from_le_bytes([data[1], data[2]]), data[3]),
                (0x2001, 1) | (0x1010, 4)
            )
        })
        .collect();
    assert!(settings_traffic.ends_with(&[
        vec![0x2f, 1, 0x20, 1, 2, 0, 0, 0],
        vec![0x40, 1, 0x20, 1, 0, 0, 0, 0],
        vec![0x23, 0x10, 0x10, 4, b's', b'a', b'v', b'e'],
    ]));
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn vendorless_drive_can_record_and_run_a_sweep_in_joint_units() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    app.start_experiment(ExperimentConfig::default())
        .await
        .unwrap();
    wait_for(&app, |s| s.experiment.samples >= 3).await;
    let data = app.experiment_data_since(None);
    assert_eq!(data.protocol, El05Protocol::HexMeow);
    assert!(data.uid.is_none() && data.commands.is_empty());
    let sample = data.samples.last().unwrap();
    assert_eq!(sample.can_id, 0x181);
    assert!((sample.position_rad - TAU / 4.).abs() < 1e-6);
    assert!((sample.torque_nm + 1.5).abs() < 1e-6);
    assert_eq!(sample.temperature_c, 30.);
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    app.stop().await.unwrap();

    // Taking over from manual control confirms Disable before starting the sweep.
    app.enable().await.unwrap();
    app.start_experiment(ExperimentConfig {
        kind: ExperimentKind::SineSweep,
        duration_s: 2.,
        ..Default::default()
    })
    .await
    .unwrap();
    wait_for(&app, |s| s.enabled && s.experiment.samples >= 8).await;
    let data = app.experiment_data_since(None);
    assert!(data.commands.len() >= 2);
    assert!(data.commands.iter().all(|cmd| cmd.can_id == 0x201));
    assert!(data
        .commands
        .windows(2)
        .any(|cmd| cmd[0].payload != cmd[1].payload));
    // Independently unpack the drive's little-endian RPDO and compare against
    // the host recorder in SI units using the programmed dictionary ranges.
    let cmd = data.commands.last().unwrap();
    let packed = u64::from_le_bytes(cmd.payload);
    let El05Target::Mit {
        position_rad,
        velocity_rad_s,
        torque_nm,
        kp,
        kd,
    } = cmd.target
    else {
        panic!("expected MIT target");
    };
    {
        let dictionary = bus.dictionary.lock().unwrap();
        for (start_sub, shift, bits, value) in [
            (4, 48, 16, 0.25 + position_rad / TAU),
            (6, 36, 12, velocity_rad_s / TAU),
            (8, 24, 12, kp * TAU),
            (10, 12, 12, kd * TAU),
            (12, 0, 12, torque_nm),
        ] {
            let bound = |sub| {
                f64::from(f32::from_le_bytes(
                    dictionary[&(0x4103, sub)].as_slice().try_into().unwrap(),
                ))
            };
            let (low, high) = (bound(start_sub), bound(start_sub + 1));
            let levels = (1u64 << bits) - 1;
            let resolution = (high - low) / levels as f64;
            let drive_value = low + ((packed >> shift) & levels) as f64 * resolution;
            assert!((drive_value - value).abs() <= 1.001 * resolution);
        }
    }
    app.stop().await.unwrap();
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    app.shutdown().await.unwrap();
    let dictionary = bus.dictionary.lock().unwrap();
    assert_eq!(dictionary[&(0x1016, 1)], 0u32.to_le_bytes());
    assert_eq!(dictionary[&(0x4572, 0)], 1000u16.to_le_bytes());
    assert_eq!(dictionary[&(0x4103, 1)], [0]);
}

#[tokio::test]
async fn vendorless_axis3_runs_urdf_compensation_with_the_selected_motor_limit() {
    let (bus, app) = connected().await;
    bus.dictionary
        .lock()
        .unwrap()
        .insert((0x4572, 0), 500u16.to_le_bytes().to_vec());
    let selected = app.attach(NODE).await.unwrap();
    assert!(selected.attached && selected.identity.is_none());
    assert_eq!(selected.torque_limit_nm, Some(3.));

    let joint_angle_rad = 0.3;
    let reference = app
        .capture_axis3_reference(crate::arm_axis3::Axis3Calibration {
            joint_angle_rad,
            encoder_direction: -1,
        })
        .await
        .unwrap();
    assert_eq!(reference.motor_id, NODE);
    assert!((reference.position_rad - TAU / 4.).abs() < 1e-6);
    let assembly = crate::arm_axis3::Axis3GravityConfig::default();
    let [a, b] = assembly.coefficients().unwrap();
    let expected_nm = -(a * joint_angle_rad.sin() + b * joint_angle_rad.cos());
    let mut config = GravityCompensationConfig {
        axis3: Some(assembly),
        reference_id: reference.id,
        mass_kg: 0.,
        length_m: 0.18,
        arm_mass_kg: 0.,
        compensation_scale: 1.,
        damping_nm_s_rad: 0.1,
        torque_limit_nm: 3.1,
        max_velocity_rad_s: 0.,
        max_temperature_c: 60.,
        ramp_s: 0.1,
    };
    assert!(app
        .start_gravity_compensation(config.clone())
        .await
        .is_err());
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);

    config.torque_limit_nm = 3.;
    app.start_gravity_compensation(config).await.unwrap();
    wait_for(&app, |s| {
        s.gravity_compensation.active
            && (s.gravity_compensation.command_torque_nm - expected_nm).abs() < 1e-6
    })
    .await;
    assert_eq!(bus.mode.load(Ordering::Acquire), 4);
    app.stop_gravity_compensation().await.unwrap();
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    assert!(!app.snapshot().gravity_compensation.active);
    // Compressed RPDO1 packs torque in the low 12 bits over the configured ±3 Nm.
    assert!(bus.sent.lock().unwrap().iter().any(|frame| {
        if frame.id() != CanId::Standard(0x201) {
            return false;
        }
        let encoded = u16::from_le_bytes([frame.data()[0], frame.data()[1]]) & 0xfff;
        let torque_nm = -3. + f64::from(encoded) * 6. / 4095.;
        (torque_nm - expected_nm).abs() <= 6. / 4095.
    }));
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn stale_motion_stops_the_selected_drive_even_while_status_is_fresh() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    app.enable().await.unwrap();
    assert_eq!(bus.mode.load(Ordering::Acquire), 4);
    bus.emit_motion.store(false, Ordering::Release);
    wait_for(&app, |s| !s.enabled && !s.streaming).await;
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    assert!(app.enable().await.is_err());
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn stale_status_stops_a_drive_with_continuing_motion_feedback() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    app.enable().await.unwrap();
    bus.emit_status.store(false, Ordering::Release);
    let before = bus.timestamp.load(Ordering::Acquire);
    wait_for(&app, |s| !s.enabled && !s.streaming).await;
    assert_ne!(bus.timestamp.load(Ordering::Acquire), before);
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    assert!(app.enable().await.is_err());
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn position_preset_uses_absolute_revolutions_and_refreshes_the_selection() {
    let (bus, app) = connected().await;
    assert!(app.meow_set_position(NODE, 0.0).await.is_err());
    app.attach(NODE).await.unwrap();
    assert_eq!(app.meow_read_position(NODE).await.unwrap(), 0.25);
    for invalid in [f64::NAN, -0.51, 0.51] {
        assert!(app.meow_set_position(NODE, invalid).await.is_err());
    }
    assert!(app.meow_set_position(NODE + 1, 0.0).await.is_err());
    app.enable().await.unwrap();
    assert!(app.meow_set_position(NODE, 0.0).await.is_err());
    app.stop().await.unwrap();
    assert!(!bus.dictionary.lock().unwrap().contains_key(&(0x3001, 1)));

    app.meow_set_position(NODE, -0.125).await.unwrap();
    assert_eq!(app.meow_read_position(NODE).await.unwrap(), -0.125);
    let state = app.snapshot();
    assert!(state.attached && !state.enabled && !state.streaming);
    // The fixture's TPDO position is 0.5 rev, now relative to the new origin.
    assert!((state.position_rad.unwrap() - 0.625 * TAU).abs() < 1e-6);
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn attach_preserves_latched_fault_until_operator_clears_it() {
    let (bus, app) = connected().await;
    bus.mode.store(0xaf, Ordering::Release);
    let attached = app.attach(NODE).await.unwrap();
    assert!(attached.attached && !attached.enabled);
    assert_eq!(attached.fault_code, 0x8140);
    assert_ne!(attached.fault_bits, 0);
    assert!(app.enable().await.is_err());
    assert!(app.meow_set_position(NODE, 0.0).await.is_err());
    assert!(!bus.dictionary.lock().unwrap().contains_key(&(0x3001, 1)));
    assert_eq!(bus.mode.load(Ordering::Acquire), 0xaf);
    app.clear_fault().await.unwrap();
    wait_for(&app, |s| s.fault_bits == 0 && s.fault_code == 0).await;
    app.enable().await.unwrap();
    assert_eq!(bus.mode.load(Ordering::Acquire), 4);
    app.shutdown().await.unwrap();
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
}

#[tokio::test]
async fn torque_accuracy_uses_this_selection_downward_reference_without_a_uid() {
    let (bus, app) = connected().await;
    let attached = app.attach(NODE).await.unwrap();
    assert!(attached.identity.is_none());
    let reference = app.capture_gravity_reference().await.unwrap();
    assert_eq!(reference.motor_id, NODE);
    assert!(reference.axis3.is_none());
    let config = ExperimentConfig {
        kind: ExperimentKind::TorqueAccuracy,
        kp: 80.0,
        kd: 2.0,
        gravity_compensation: true,
        pendulum: Some(experiment::PendulumConfig {
            mass_kg: 3.0,
            length_m: 0.18,
            zero_measured: true,
            // Backend must use the angle captured from the drive.
            downward_zero_rad: -10.0,
            ..Default::default()
        }),
        torque_accuracy: Some(experiment::torque_accuracy::TorqueAccuracyConfig {
            reference_id: reference.id,
            start_nm: 3.7,
            end_nm: 5.2,
            step_nm: 0.05,
            hold_s: 1.0,
            move_speed_rad_s: 0.3,
            direction: 1,
        }),
        ..Default::default()
    };
    app.start_experiment(config.clone()).await.unwrap();
    wait_for(&app, |s| s.experiment.active && s.experiment.samples >= 4).await;
    let run = app.experiment_data_since(None);
    assert!(run.uid.is_none() && run.status.torque_accuracy.is_some());
    assert_eq!(
        run.status
            .config
            .unwrap()
            .pendulum
            .unwrap()
            .downward_zero_rad,
        reference.position_rad
    );
    assert_eq!(bus.mode.load(Ordering::Acquire), 4);
    app.stop().await.unwrap();
    app.attach(NODE).await.unwrap();
    assert!(app.start_experiment(config).await.is_err());
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn invalid_node_selection_cannot_issue_motion_or_select_a_different_node() {
    let (bus, app) = connected().await;
    for id in [0, HOST, 128, 2] {
        assert!(app.attach(id).await.is_err());
        assert!(app.enable().await.is_err());
    }
    for frame in bus.sent.lock().unwrap().iter() {
        assert!(
            matches!(frame.id(), CanId::Standard(0x70a))
                || (frame.id() == CanId::Standard(0x602) && frame.data().first() == Some(&0x40)),
            "unexpected output without a compatible selected node: {frame:?}"
        );
    }
    app.shutdown().await.unwrap();
}

fn single_point_config(reference_id: Option<String>) -> ExperimentConfig {
    ExperimentConfig {
        kind: ExperimentKind::SinglePointHold,
        reference_id,
        center_angle_rad: -0.5,
        duration_s: 4.0,
        kp: 12.0,
        kd: 0.5,
        pendulum: Some(experiment::PendulumConfig {
            mass_kg: 1.0,
            length_m: 0.18,
            zero_measured: true,
            // The captured reference in the backend is authoritative.
            downward_zero_rad: -9.0,
            ..Default::default()
        }),
        ..Default::default()
    }
}

#[tokio::test]
async fn single_point_hold_sends_one_down_relative_mit_target_and_records_feedback() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    let down = app.capture_gravity_reference().await.unwrap();
    assert!((down.position_rad - TAU / 4.0).abs() < 1e-6);
    let config = single_point_config(Some(down.id));
    let setpoint = down.position_rad + config.center_angle_rad;
    app.start_experiment(config).await.unwrap();
    wait_for(&app, |s| s.experiment.samples >= 8).await;
    let data = app.experiment_data();
    assert_eq!(
        data.status
            .config
            .unwrap()
            .pendulum
            .unwrap()
            .downward_zero_rad,
        down.position_rad
    );
    assert!(data.commands.len() >= 2);
    for cmd in &data.commands {
        assert_eq!(cmd.can_id, 0x201);
        let El05Target::Mit {
            position_rad,
            velocity_rad_s,
            torque_nm,
            kp,
            kd,
        } = cmd.target
        else {
            panic!("expected a direct MIT position target")
        };
        assert!((position_rad - setpoint).abs() < 1e-9);
        assert_eq!((velocity_rad_s, torque_nm, kp, kd), (0.0, 0.0, 12.0, 0.5));
        assert_eq!(cmd.payload, data.commands[0].payload);
    }
    let sample = data.samples.last().unwrap();
    // This fixture reports a stationary shaft and a nonzero measured torque
    // even when the commanded position differs from the measured position.
    assert!((sample.unwrapped_position_rad - down.position_rad).abs() < 1e-6);
    assert!((sample.torque_nm + 1.5).abs() < 1e-6);
    bus.emit_motion.store(false, Ordering::Release);
    wait_for(&app, |s| !s.experiment.active && !s.enabled && !s.streaming).await;
    assert_eq!(bus.mode.load(Ordering::Acquire), 0);
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn single_point_hold_rejects_unbound_references_and_unreachable_targets_before_enable() {
    let (bus, app) = connected().await;
    app.attach(NODE).await.unwrap();
    assert!(app
        .start_experiment(single_point_config(None))
        .await
        .is_err());
    let down = app.capture_gravity_reference().await.unwrap();
    let valid = single_point_config(Some(down.id));
    let mut overload = valid.clone();
    overload.pendulum.as_mut().unwrap().mass_kg = 10.0;
    for config in [
        ExperimentConfig {
            reference_id: Some("wrong capture".into()),
            ..valid.clone()
        },
        ExperimentConfig {
            center_angle_rad: 12.0,
            ..valid.clone()
        },
        ExperimentConfig {
            kp: 0.0,
            ..valid.clone()
        },
        ExperimentConfig {
            pendulum: None,
            ..valid.clone()
        },
        overload,
    ] {
        assert!(app.start_experiment(config).await.is_err());
    }
    // The next attachment starts at -1.5 turns. By the time the operator
    // captures down the shaft is at +0.5 turns, about +12.566 rad in the
    // new command coordinates. A further +0.2 rad cannot be sent intact.
    bus.dictionary
        .lock()
        .unwrap()
        .insert((0x4564, 0), (-3i32 << 23).to_le_bytes().to_vec());
    app.attach(NODE).await.unwrap();
    assert!(app.start_experiment(valid).await.is_err());
    let near_limit = app.capture_gravity_reference().await.unwrap();
    assert!((near_limit.position_rad - 2.0 * TAU).abs() < 1e-6);
    let outside_wire_range = ExperimentConfig {
        center_angle_rad: 0.2,
        ..single_point_config(Some(near_limit.id))
    };
    assert!(app.start_experiment(outside_wire_range).await.is_err());
    assert!(bus.sent.lock().unwrap().iter().all(|frame| {
        frame.id() != CanId::Standard(0x201)
            && !(frame.id() == CanId::Standard(0x601)
                && frame.data().starts_with(&[0x2f, 0x01, 0x44, 0, 4]))
    }));
    app.shutdown().await.unwrap();
}

#[tokio::test]
async fn single_point_hold_is_exclusive_to_the_hex_meow_workspace() {
    let bus = VendorlessBus::new();
    let app = El05Session::start_with_protocol(bus.clone(), HOST, El05Protocol::Rs05CanFd)
        .await
        .unwrap();
    let error = app
        .start_experiment(single_point_config(Some("capture".into())))
        .await
        .unwrap_err();
    assert!(error.to_string().contains("Hex-Meow"), "{error}");
    assert!(bus.sent.lock().unwrap().is_empty());
    app.shutdown().await.unwrap();
}
