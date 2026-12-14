//! Classic CANopen `hex_imu` telemetry (four TPDOs, not the CAN-FD IMU).

use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{anyhow, bail, ensure, Context, Result};
use can_transport::{CanBus, CanFilter, CanFrame, CanId, CanIoError, CanRx, FrameKind};
use canopen_sdo::{SdoAbortCode, SdoFrame};
use serde::Serialize;
use tokio::sync::oneshot;
use tokio::task::JoinHandle;
use tokio::time::{timeout, timeout_at, Instant};

const BOOTUP: u8 = 0x00;
const STOPPED: u8 = 0x04;
const OPERATIONAL: u8 = 0x05;
const PREOP: u8 = 0x7f;
const SCALE_INDICES: [u16; 3] = [0x6001, 0x6002, 0x6003];
const SCALE_SUB: u8 = 1;
const IO_WAIT: Duration = Duration::from_millis(750);
const HEARTBEAT_WAIT: Duration = Duration::from_secs(2);
const HEARTBEAT_FRESH: Duration = Duration::from_millis(1500);
// There is no cycle counter in these TPDOs. Bound the whole set, not just
// the time since the most recent part (or the most recent unrelated frame).
const SET_WINDOW: Duration = Duration::from_millis(100);

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct HexImuSample {
    /// W, X, Y, Z in wire order; no normalization or clamping.
    pub quaternion: [f32; 4],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub mag: [f32; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct HexImuSnapshot {
    pub node_id: u8,
    pub heartbeat: Option<u8>,
    pub heartbeat_age_ms: Option<u64>,
    pub sample_age_ms: Option<u64>,
    pub samples: u64,
    /// Multipliers per raw signed count, in gyro, accelerometer, magnetometer order.
    pub scales: [f32; 3],
    pub sample: Option<HexImuSample>,
}

/// Subtracting the *selected* node ID leaves the exact expected COB-ID base.
/// Don't trust the subscription's filter, nor treat a short FD frame as classic.
fn classic_base(nid: u8, frame: &CanFrame) -> Option<u16> {
    match (frame.id(), frame.kind()) {
        (CanId::Standard(id), FrameKind::Data) => id.checked_sub(u16::from(nid)),
        _ => None,
    }
}

#[derive(Clone, Copy)]
struct Heartbeat {
    state: u8,
    at: Instant,
}

impl Heartbeat {
    fn parse(nid: u8, frame: &CanFrame, at: Instant) -> Option<Self> {
        match (classic_base(nid, frame)?, frame.data()) {
            (0x700, &[state @ (BOOTUP | STOPPED | OPERATIONAL | PREOP)]) => {
                Some(Self { state, at })
            }
            _ => None,
        }
    }

    fn fresh(self, now: Instant) -> bool {
        now - self.at < HEARTBEAT_FRESH
    }

    fn lost() -> anyhow::Error {
        anyhow!(
            "heartbeat lost (no valid heartbeat for {} ms)",
            HEARTBEAT_FRESH.as_millis()
        )
    }

    fn require_fresh(self, now: Instant) -> Result<()> {
        if self.fresh(now) {
            Ok(())
        } else {
            Err(Self::lost())
        }
    }

    fn name(self) -> &'static str {
        match self.state {
            BOOTUP => "Boot-up",
            STOPPED => "Stopped",
            PREOP => "PreOp",
            OPERATIONAL => "Operational",
            _ => unreachable!("unrecognized heartbeat passed the parser"),
        }
    }

    fn observe_during_setup(&mut self, nid: u8, frame: &CanFrame) -> Result<()> {
        if let Some(hb) = Self::parse(nid, frame, Instant::now()) {
            self.require_fresh(hb.at)?;
            ensure!(
                hb.state == OPERATIONAL || (self.state == PREOP && hb.state == PREOP),
                "node changed from {} to {} (0x{:02X}) during scale reads",
                self.name(),
                hb.name(),
                hb.state
            );
            *self = hb;
        }
        Ok(())
    }
}

#[derive(Default)]
struct PartialSet {
    first: Option<Instant>,
    seen: u8,
    sample: HexImuSample,
}

impl PartialSet {
    fn push(
        &mut self,
        base: u16,
        data: &[u8],
        scales: [f32; 3],
        at: Instant,
    ) -> Option<HexImuSample> {
        let slot = match (base, data.len()) {
            (0x180, 8) => 0,
            (0x280, 6) => 1,
            (0x380, 6) => 2,
            (0x480, 6) => 3,
            _ => return None,
        };
        let count = |i: usize| f32::from(i16::from_le_bytes([data[2 * i], data[2 * i + 1]]));
        let bit = 1 << slot;
        // Seeing the same part twice before completion is evidence of a new cycle.
        if self.seen & bit != 0 || self.first.is_some_and(|first| at - first >= SET_WINDOW) {
            *self = Self::default();
        }
        if slot == 0 {
            self.sample.quaternion = std::array::from_fn(|i| count(i) / 32767.0);
        } else {
            let v: [f32; 3] = std::array::from_fn(|i| count(i) * scales[slot - 1]);
            if !v.iter().all(|x| x.is_finite()) {
                return None;
            }
            match slot {
                1 => self.sample.gyro = v,
                2 => self.sample.accel = v,
                _ => self.sample.mag = v,
            }
        }
        self.first.get_or_insert(at);
        self.seen |= bit;
        (self.seen == 0b1111).then(|| std::mem::take(self).sample)
    }
}

struct Telemetry {
    nid: u8,
    scales: [f32; 3],
    heartbeat: Heartbeat,
    stream_error: Option<String>,
    partial: PartialSet,
    samples: u64,
    last: Option<(HexImuSample, Instant)>,
}

impl Telemetry {
    fn new(nid: u8, scales: [f32; 3], heartbeat: Heartbeat) -> Self {
        Self {
            nid,
            scales,
            heartbeat,
            stream_error: None,
            partial: PartialSet::default(),
            samples: 0,
            last: None,
        }
    }

    fn ingest(&mut self, frame: &CanFrame, now: Instant) -> Result<()> {
        // Even an Operational heartbeat arriving after the gap could be from
        // a different device with the same node ID and different scales.
        self.heartbeat.require_fresh(now)?;
        if let Some(next) = Heartbeat::parse(self.nid, frame, now) {
            self.heartbeat = next;
            ensure!(
                next.state == OPERATIONAL,
                "node left Operational: {} heartbeat (0x{:02X})",
                next.name(),
                next.state
            );
        } else if let Some(base) = classic_base(self.nid, frame) {
            if let Some(sample) = self.partial.push(base, frame.data(), self.scales, now) {
                self.last = Some((sample, now));
                self.samples = self.samples.saturating_add(1);
            }
        }
        Ok(())
    }

    fn snapshot(&self, now: Instant) -> HexImuSnapshot {
        let age = |at: Instant| (now - at).as_millis() as u64;
        HexImuSnapshot {
            node_id: self.nid,
            heartbeat: Some(self.heartbeat.state),
            heartbeat_age_ms: Some(age(self.heartbeat.at)),
            sample_age_ms: self.last.map(|(_, at)| age(at)),
            samples: self.samples,
            scales: self.scales,
            sample: self.last.map(|(sample, _)| sample),
        }
    }
}

#[derive(Debug, PartialEq)]
enum ScaleReply {
    Unrelated,
    Value(f32),
    GeneralAbort,
}

// The general upload helper also accepts segmented and size-unspecified data.
// These three device objects specifically require a size-indicated expedited f32.
fn scale_reply(nid: u8, index: u16, frame: &CanFrame) -> Result<ScaleReply> {
    let d = frame.data();
    if frame.id() != CanId::Standard(SdoFrame::tsdo_id(nid)) || frame.is_remote() {
        return Ok(ScaleReply::Unrelated);
    }
    ensure!(d.len() >= 4, "truncated SDO header (DLC {})", d.len());
    if u16::from_le_bytes([d[1], d[2]]) != index || d[3] != SCALE_SUB {
        return Ok(ScaleReply::Unrelated);
    }
    ensure!(
        frame.kind() == FrameKind::Data && d.len() == 8,
        "expected a classic 8-byte SDO reply, got {:?} with DLC {}",
        frame.kind(),
        d.len()
    );
    let bytes = [d[4], d[5], d[6], d[7]];
    match d[0] {
        0x43 => {
            let scale = f32::from_le_bytes(bytes);
            ensure!(
                scale.is_finite() && scale > 0.0,
                "expected a finite positive scale, got {scale}"
            );
            Ok(ScaleReply::Value(scale))
        }
        0x80 => match SdoAbortCode::from(u32::from_le_bytes(bytes)) {
            SdoAbortCode::General => Ok(ScaleReply::GeneralAbort),
            code => bail!("SDO abort {code}"),
        },
        cmd => bail!("expected a four-byte expedited float (0x43), got command 0x{cmd:02X}"),
    }
}

// None means our receive deadline expired; a transport error is never a retry hint.
async fn recv_before(
    rx: &mut dyn CanRx,
    deadline: Instant,
) -> Result<Option<CanFrame>, CanIoError> {
    // timeout_at can still return an immediately-ready frame past the deadline.
    if Instant::now() >= deadline {
        return Ok(None);
    }
    timeout_at(deadline, rx.recv()).await.ok().transpose()
}

fn drain_pending(rx: &mut dyn CanRx, mut visit: impl FnMut(&CanFrame) -> Result<()>) -> Result<()> {
    // Don't let a permanently busy/broken receiver monopolize the executor.
    for _ in 0..1024 {
        let Some(frame) = rx.try_recv()? else {
            return Ok(());
        };
        visit(&frame)?;
    }
    bail!("receive queue did not drain; cannot establish a fresh frame boundary")
}

async fn wait_heartbeat(rx: &mut dyn CanRx, nid: u8, require_op: bool) -> Result<Heartbeat> {
    let deadline = Instant::now() + HEARTBEAT_WAIT;
    let wanted = if require_op {
        "Operational heartbeat after NMT Start"
    } else {
        "PreOp or Operational heartbeat"
    };
    let waiting = || format!("hex_imu node 0x{nid:02X}: waiting for {wanted}");
    loop {
        let frame = recv_before(rx, deadline)
            .await
            .with_context(waiting)?
            .with_context(|| format!("{}: receive timed out", waiting()))?;
        if let Some(hb) = Heartbeat::parse(nid, &frame, Instant::now()) {
            match hb.state {
                OPERATIONAL => return Ok(hb),
                PREOP if !require_op => return Ok(hb),
                STOPPED => bail!("hex_imu node 0x{nid:02X} is Stopped; expected {wanted}"),
                _ => continue,
            }
        }
    }
}

async fn read_scale(
    bus: &dyn CanBus,
    rx: &mut dyn CanRx,
    nid: u8,
    index: u16,
    hb: &mut Heartbeat,
) -> Result<f32> {
    let [lo, hi] = index.to_le_bytes();
    let request = CanFrame::new_data(
        SdoFrame::rsdo_id(nid),
        &[0x40, lo, hi, SCALE_SUB, 0, 0, 0, 0],
    )?;
    let mut first_failure = None;
    loop {
        // Establish a fresh response boundary for *each* request, including
        // the retry. A queued NMT change still invalidates the scale reads.
        drain_pending(rx, |frame| hb.observe_during_setup(nid, frame))?;
        hb.require_fresh(Instant::now())?;
        let deadline = Instant::now() + IO_WAIT;
        timeout_at(deadline, bus.send(request))
            .await
            .context("SDO request send timed out")??;
        let reason = loop {
            let Some(frame) = recv_before(rx, deadline).await? else {
                break "receive timed out";
            };
            hb.observe_during_setup(nid, &frame)?;
            match scale_reply(nid, index, &frame)? {
                ScaleReply::Unrelated => continue,
                ScaleReply::Value(scale) => return Ok(scale),
                ScaleReply::GeneralAbort => break "SDO general abort 0x08000000",
            }
        };
        if let Some(first) = first_failure {
            bail!("{reason} on retry (first attempt: {first})");
        }
        log::debug!("hex_imu node 0x{nid:02X}: scale 0x{index:04X}:01: {reason}; retrying once");
        first_failure = Some(reason);
    }
}

async fn prepare(bus: &dyn CanBus, nid: u8) -> Result<(Box<dyn CanRx>, Heartbeat, [f32; 3])> {
    // One FIFO preserves the order between heartbeats and TPDOs. Narrow to the
    // node's low seven bits here; the protocol parsers check full IDs and DLCs.
    let mut rx = timeout(
        IO_WAIT,
        bus.subscribe(CanFilter::standard(u16::from(nid), 0x7f)),
    )
    .await
    .with_context(|| format!("hex_imu node 0x{nid:02X}: subscribe timed out"))?
    .with_context(|| format!("hex_imu node 0x{nid:02X}: subscribe"))?;
    let mut hb = wait_heartbeat(&mut *rx, nid, false).await?;
    let mut scales = [0.0; 3];
    for (scale, index) in scales.iter_mut().zip(SCALE_INDICES) {
        *scale = read_scale(bus, &mut *rx, nid, index, &mut hb)
            .await
            .with_context(|| format!("hex_imu node 0x{nid:02X}: read scale 0x{index:04X}:01"))?;
    }
    // Never claim a node that went Operational during our reads, confirm Start
    // with a heartbeat already in the FIFO, or reuse scales after a heartbeat gap.
    drain_pending(&mut *rx, |frame| hb.observe_during_setup(nid, frame))
        .with_context(|| format!("hex_imu node 0x{nid:02X}: check state before streaming"))?;
    ensure!(
        hb.fresh(Instant::now()),
        "hex_imu node 0x{nid:02X}: stale heartbeat before streaming"
    );
    Ok((rx, hb, scales))
}

async fn nmt(bus: &dyn CanBus, nid: u8, command: u8) -> Result<()> {
    let frame = CanFrame::new_data(0u16, &[command, nid])?;
    let what = || format!("hex_imu node 0x{nid:02X}: NMT command 0x{command:02X}");
    timeout(IO_WAIT, bus.send(frame))
        .await
        .with_context(|| format!("{} send timed out", what()))?
        .with_context(what)
}

type Shared = Arc<Mutex<Telemetry>>;

/// Ok only on a local close with an uninterrupted Operational stream. Any
/// error here invalidates both the scales and permission to restore PreOp.
async fn stream(
    rx: &mut dyn CanRx,
    state: &Shared,
    close: &mut oneshot::Receiver<()>,
) -> Result<()> {
    let mut deadline = state.lock().unwrap().heartbeat.at + HEARTBEAT_FRESH;
    loop {
        let frame = tokio::select! {
            biased;
            _ = &mut *close => {
                // Stop may race a queued Boot-up or an already-expired watchdog.
                // Check both before allowing the worker to send cleanup NMT.
                let mut s = state.lock().unwrap();
                drain_pending(rx, |frame| s.ingest(frame, Instant::now()))?;
                return s.heartbeat.require_fresh(Instant::now());
            }
            next = recv_before(rx, deadline) => next?,
        };
        let frame = frame.ok_or_else(Heartbeat::lost)?;
        let mut s = state.lock().unwrap();
        s.ingest(&frame, Instant::now())?;
        deadline = s.heartbeat.at + HEARTBEAT_FRESH;
    }
}

async fn session_task(
    bus: Arc<dyn CanBus>,
    nid: u8,
    ready: oneshot::Sender<Shared>,
    mut close: oneshot::Receiver<()>,
) -> Result<()> {
    let (mut rx, mut hb, scales) = tokio::select! {
        biased;
        _ = &mut close => return Ok(()),
        setup = prepare(&*bus, nid) => setup?,
    };
    if ready.is_closed() {
        return Ok(());
    }
    let mut restore_preop = hb.state == PREOP;
    let result: Result<()> = async {
        if restore_preop {
            // Once submitted, delivery may be uncertain even on a send error.
            // Finish this bounded send before honouring cancellation and restoring.
            nmt(&*bus, nid, 0x01).await?;
            hb = tokio::select! {
                biased;
                _ = &mut close => return Ok(()),
                confirmed = wait_heartbeat(&mut *rx, nid, true) => confirmed?,
            };
        }
        let state = Arc::new(Mutex::new(Telemetry::new(nid, scales, hb)));
        let _ = ready.send(state.clone()); // A cancelled caller also closes `close`.
        if let Err(error) = stream(&mut *rx, &state, &mut close).await {
            restore_preop = false;
            let reason = format!("hex_imu node 0x{nid:02X}: {error:#}; stop this session and reconnect to re-read the scales");
            log::warn!("{reason}");
            state.lock().unwrap().stream_error = Some(reason);
        }
        Ok(())
    }
    .await;
    drop(rx);
    if restore_preop {
        if let Err(cleanup) = nmt(&*bus, nid, 0x80).await {
            let cleanup = cleanup.context("could not restore PreOp");
            log::warn!("{cleanup:#}");
            return Err(match result {
                Ok(()) => cleanup,
                Err(first) => anyhow!("{first:#}; {cleanup:#}"),
            });
        }
    }
    result
}

pub struct HexImuSession {
    state: Shared,
    close: oneshot::Sender<()>,
    task: JoinHandle<Result<()>>,
}

impl HexImuSession {
    pub async fn start(bus: Arc<dyn CanBus>, nid: u8) -> Result<Self> {
        crate::can_node_policy::check(nid).map_err(anyhow::Error::msg)?;
        let (close, closed) = oneshot::channel();
        let (ready, setup) = oneshot::channel();
        // The worker owns NMT cleanup even if the caller drops start/stop or
        // the session. Explicit stop additionally joins it and reports errors.
        let task = tokio::spawn(session_task(bus, nid, ready, closed));
        match setup.await {
            Ok(state) => Ok(Self { state, close, task }),
            Err(_) => {
                task.await.context("join hex_imu startup task")??;
                bail!("hex_imu node 0x{nid:02X}: startup ended before Operational")
            }
        }
    }

    pub fn snapshot(&self) -> HexImuSnapshot {
        self.state.lock().unwrap().snapshot(Instant::now())
    }

    /// Sticky reason why this confirmed stream ended. Its snapshot is then
    /// historical only; stop/join the session before starting a new one.
    pub fn stream_error(&self) -> Option<String> {
        self.state.lock().unwrap().stream_error.clone()
    }

    /// A terminal stream has already relinquished NMT ownership; only join it.
    pub async fn stop(self) -> Result<()> {
        let _ = self.close.send(());
        self.task.await.context("join hex_imu telemetry task")?
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use async_trait::async_trait;
    use can_transport::CanCapabilities;
    use std::collections::VecDeque;
    use tokio::sync::broadcast;

    const NID: u8 = 0x10;
    const SCALES: [f32; 3] = [2.0, 0.25, 0.5];

    fn data(id: u16, bytes: &[u8]) -> CanFrame {
        CanFrame::new_data(id, bytes).unwrap()
    }
    fn hb(state: u8) -> CanFrame {
        data(0x710, &[state])
    }
    fn quartet() -> [CanFrame; 4] {
        [
            data(0x190, &[0xff, 0x7f, 0, 0x80, 0x34, 0x12, 0xff, 0xff]),
            data(0x290, &[2, 0, 0xfd, 0xff, 0, 1]),
            data(0x390, &[4, 0, 0xfe, 0xff, 0, 0x80]),
            data(0x490, &[0xff, 0xff, 2, 0, 8, 0]),
        ]
    }
    fn expected() -> HexImuSample {
        HexImuSample {
            quaternion: [1.0, -32768.0 / 32767.0, 4660.0 / 32767.0, -1.0 / 32767.0],
            gyro: [4.0, -6.0, 512.0],
            accel: [1.0, -0.5, -8192.0],
            mag: [-0.5, 1.0, 4.0],
        }
    }
    fn telemetry(at: Instant) -> Telemetry {
        Telemetry::new(
            NID,
            SCALES,
            Heartbeat {
                state: OPERATIONAL,
                at,
            },
        )
    }

    #[test]
    fn four_distinct_classic_tpdos_publish_one_wxyz_sample_with_host_ages() {
        let t = Instant::now();
        let mut s = telemetry(t);
        let [q, g, a, m] = quartet();
        for frame in [
            a,
            q,
            g,
            data(0x491, m.data()),
            CanFrame::new_data(CanId::Extended(0x490), m.data()).unwrap(),
            CanFrame::new_fd(0x490u16, m.data(), false).unwrap(),
            CanFrame::new_remote(0x490u16, 6).unwrap(),
            data(0x490, &[0; 8]),
            data(0x490, &[0; 5]),
            data(0x710, &[0x85]),
        ] {
            s.ingest(&frame, t).unwrap();
        }
        assert_eq!(s.snapshot(t).sample_age_ms, None);
        let at = t + Duration::from_millis(5);
        s.ingest(&m.with_timestamp_us(u64::MAX), at).unwrap();
        s.ingest(&m, at).unwrap();
        let snap = s.snapshot(at + Duration::from_millis(20));
        assert_eq!(snap.sample, Some(expected()));
        assert_eq!(snap.samples, 1);
        assert_eq!(snap.heartbeat, Some(OPERATIONAL));
        assert_eq!(snap.heartbeat_age_ms, Some(25));
        assert_eq!(snap.sample_age_ms, Some(20));
    }

    #[test]
    fn partial_sets_do_not_cross_deadlines_or_repeated_parts() {
        let t = Instant::now();
        let mut s = telemetry(t);
        let [q, g, a, m] = quartet();
        s.ingest(&q, t).unwrap();
        s.ingest(&g, t + SET_WINDOW / 2).unwrap();
        s.ingest(&a, t + SET_WINDOW / 2).unwrap();
        let now = t + SET_WINDOW;
        s.ingest(&m, now).unwrap();
        assert_eq!(s.samples, 0);
        for f in [q, g, q, a] {
            s.ingest(&f, now).unwrap();
        }
        assert_eq!(s.samples, 0);
        for f in [m, g] {
            s.ingest(&f, now).unwrap();
        }
        assert_eq!(s.samples, 1);
        // A newly received Operational heartbeat cannot renew an expired session.
        assert!(s.ingest(&hb(OPERATIONAL), t + HEARTBEAT_FRESH).is_err());
        assert_eq!(s.heartbeat.at, t);
    }

    fn reply(cmd: u8, index: u16, sub: u8, bytes: [u8; 4]) -> CanFrame {
        let [lo, hi] = index.to_le_bytes();
        data(
            0x590,
            &[cmd, lo, hi, sub, bytes[0], bytes[1], bytes[2], bytes[3]],
        )
    }

    #[test]
    fn scale_requires_exact_address_envelope_size_and_finite_positive_value() {
        let value = 0.0125f32.to_le_bytes();
        let ok = reply(0x43, 0x6001, 1, value);
        assert_eq!(
            scale_reply(NID, 0x6001, &ok).unwrap(),
            ScaleReply::Value(0.0125)
        );
        for unrelated in [
            reply(0x43, 0x6101, 1, value),
            reply(0x43, 0x6002, 1, value),
            reply(0x43, 0x6001, 2, value),
            reply(0x80, 0x6001, 0, value),
            data(0x591, ok.data()),
            CanFrame::new_remote(0x590u16, 8).unwrap(),
            CanFrame::new_data(CanId::Extended(0x590), ok.data()).unwrap(),
        ] {
            assert_eq!(
                scale_reply(NID, 0x6001, &unrelated).unwrap(),
                ScaleReply::Unrelated
            );
        }
        for malformed in [
            data(0x590, &ok.data()[..7]),
            CanFrame::new_fd(0x590u16, ok.data(), true).unwrap(),
        ] {
            assert!(scale_reply(NID, 0x6001, &malformed).is_err());
        }
        for cmd in [0x41, 0x42, 0x47, 0x4b, 0x4f] {
            assert!(scale_reply(NID, 0x6001, &reply(cmd, 0x6001, 1, value)).is_err());
        }
        for bad in [
            0.0f32,
            -0.0,
            -0.1,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ] {
            assert!(scale_reply(NID, 0x6001, &reply(0x43, 0x6001, 1, bad.to_le_bytes())).is_err());
        }
        let abort = reply(0x80, 0x6001, 1, 0x0602_0000u32.to_le_bytes());
        assert!(scale_reply(NID, 0x6001, &abort)
            .unwrap_err()
            .to_string()
            .contains("0x06020000"));
    }

    // Each send releases the next scripted batch. Deliberately leak even
    // non-matching frames through the filter to exercise the protocol boundary.
    struct MockBus {
        initial: Vec<CanFrame>,
        replies: Mutex<VecDeque<Vec<CanFrame>>>,
        sent: Mutex<Vec<CanFrame>>,
        wire: broadcast::Sender<CanFrame>,
    }
    impl MockBus {
        fn new(initial: Vec<CanFrame>, replies: Vec<Vec<CanFrame>>) -> Arc<Self> {
            Arc::new(Self {
                initial,
                replies: Mutex::new(replies.into()),
                sent: Mutex::new(Vec::new()),
                wire: broadcast::channel(64).0,
            })
        }
        fn emit(&self, frames: impl IntoIterator<Item = CanFrame>) {
            for f in frames {
                let _ = self.wire.send(f);
            }
        }
        fn assert_closed(&self, sent: &[CanFrame]) {
            assert_eq!(self.sent.lock().unwrap().as_slice(), sent);
            assert_eq!(
                self.wire.receiver_count(),
                0,
                "subscription outlived session"
            );
        }
    }
    struct Rx(broadcast::Receiver<CanFrame>);
    #[async_trait]
    impl CanRx for Rx {
        async fn recv(&mut self) -> Result<CanFrame, CanIoError> {
            self.0.recv().await.map_err(|err| match err {
                broadcast::error::RecvError::Lagged(dropped) => CanIoError::Lagged { dropped },
                broadcast::error::RecvError::Closed => CanIoError::Disconnected,
            })
        }
        fn try_recv(&mut self) -> Result<Option<CanFrame>, CanIoError> {
            match self.0.try_recv() {
                Ok(f) => Ok(Some(f)),
                Err(broadcast::error::TryRecvError::Empty) => Ok(None),
                Err(broadcast::error::TryRecvError::Lagged(dropped)) => {
                    Err(CanIoError::Lagged { dropped })
                }
                Err(broadcast::error::TryRecvError::Closed) => Err(CanIoError::Disconnected),
            }
        }
    }
    #[async_trait]
    impl CanBus for MockBus {
        async fn send(&self, f: CanFrame) -> Result<(), CanIoError> {
            self.sent.lock().unwrap().push(f);
            self.emit(self.replies.lock().unwrap().pop_front().unwrap_or_default());
            Ok(())
        }
        async fn subscribe(&self, _: CanFilter) -> Result<Box<dyn CanRx>, CanIoError> {
            let rx = self.wire.subscribe();
            self.emit(self.initial.iter().copied());
            Ok(Box::new(Rx(rx)))
        }
        fn capabilities(&self) -> CanCapabilities {
            CanCapabilities {
                fd: true,
                max_dlen: 64,
            }
        }
    }

    fn scale_replies() -> Vec<Vec<CanFrame>> {
        SCALES
            .into_iter()
            .enumerate()
            .map(|(i, s)| vec![reply(0x43, 0x6001 + i as u16, 1, s.to_le_bytes())])
            .collect()
    }
    fn scale_requests() -> Vec<CanFrame> {
        (1..=3)
            .map(|i| data(0x610, &[0x40, i, 0x60, 1, 0, 0, 0, 0]))
            .collect()
    }
    fn local_start_stop() -> Vec<CanFrame> {
        let mut frames = scale_requests();
        frames.extend([data(0, &[0x01, NID]), data(0, &[0x80, NID])]);
        frames
    }
    async fn until(done: impl Fn() -> bool) {
        timeout(Duration::from_secs(1), async {
            while !done() {
                tokio::task::yield_now().await;
            }
        })
        .await
        .unwrap();
    }
    async fn start_error(bus: &Arc<MockBus>, nid: u8) -> String {
        let err = HexImuSession::start(bus.clone(), nid)
            .await
            .err()
            .expect("startup should fail");
        format!("{err:#}")
    }

    /// Opt in with HEX_IMU_CAN_IFACE set to a bench adapter containing the
    /// example IMU at 0x10. This uses the same backend and session as the GUI.
    #[tokio::test]
    #[ignore = "requires a connected hex_imu; sends node-targeted NMT on the test interface"]
    async fn hardware_stream() -> Result<()> {
        use crate::can_lease::{CanOwner, CanTransportGate};
        let spec =
            std::env::var("HEX_IMU_CAN_IFACE").context("set HEX_IMU_CAN_IFACE explicitly")?;
        let gate = CanTransportGate::default();
        let lease = gate
            .try_acquire(CanOwner::HexImu)
            .map_err(anyhow::Error::msg)?;
        let bus = crate::backend::open_classic_1m_bus(&spec, lease).await?;
        let session = HexImuSession::start(bus, NID).await?;
        tokio::time::sleep(Duration::from_secs(2)).await;
        let snapshot = session.snapshot();
        session.stop().await?;
        println!("{spec}: {}", serde_json::to_string(&snapshot)?);
        ensure!(
            snapshot.heartbeat == Some(OPERATIONAL),
            "no Operational heartbeat"
        );
        ensure!(
            snapshot.samples > 1 && snapshot.sample.is_some(),
            "no stream of complete four-PDO samples"
        );
        ensure!(
            snapshot.sample_age_ms.is_some_and(|ms| ms < 1000),
            "stale sample"
        );
        ensure!(
            gate.try_acquire(CanOwner::HexImu).is_ok(),
            "adapter wasn't released"
        );
        Ok(())
    }

    #[tokio::test]
    async fn starts_only_target_confirms_op_streams_and_joins_before_returning() {
        let bus = MockBus::new(vec![hb(BOOTUP), hb(PREOP)], scale_replies());
        let start = tokio::spawn(HexImuSession::start(bus.clone(), NID));
        until(|| bus.sent.lock().unwrap().last() == Some(&data(0, &[1, NID]))).await;
        bus.emit([data(0x711, &[OPERATIONAL]), hb(PREOP)]);
        bus.emit(quartet()); // TPDOs cannot stand in for the Operational heartbeat.
        tokio::task::yield_now().await;
        assert!(!start.is_finished());
        bus.emit([hb(OPERATIONAL)]);
        let session = start.await.unwrap().unwrap();
        let snap = session.snapshot();
        assert_eq!(snap.node_id, NID);
        assert_eq!(snap.heartbeat, Some(OPERATIONAL));
        assert_eq!(snap.scales, SCALES);
        assert_eq!(snap.samples, 0);
        bus.emit(quartet());
        until(|| session.snapshot().samples == 1).await;
        assert_eq!(session.snapshot().sample, Some(expected()));
        session.stop().await.unwrap();
        bus.assert_closed(&local_start_stop());
    }

    #[tokio::test]
    async fn operational_before_or_during_scale_reads_is_never_claimed() {
        for initial in [OPERATIONAL, PREOP] {
            let mut replies = scale_replies();
            replies[2].push(hb(OPERATIONAL)); // queued behind the last matched SDO
            let bus = MockBus::new(vec![hb(initial)], replies);
            let session = HexImuSession::start(bus.clone(), NID).await.unwrap();
            assert_eq!(session.snapshot().heartbeat, Some(OPERATIONAL));
            session.stop().await.unwrap();
            bus.assert_closed(&scale_requests());
        }
    }

    async fn locally_started() -> (Arc<MockBus>, HexImuSession) {
        let mut replies = scale_replies();
        replies.push(vec![hb(OPERATIONAL)]);
        let bus = MockBus::new(vec![hb(PREOP)], replies);
        let session = HexImuSession::start(bus.clone(), NID).await.unwrap();
        (bus, session)
    }

    #[tokio::test]
    async fn leaving_operational_is_terminal_even_if_a_node_immediately_reappears() {
        for (state, name) in [(BOOTUP, "Boot-up"), (STOPPED, "Stopped"), (PREOP, "PreOp")] {
            let (bus, session) = locally_started().await;
            bus.emit(quartet());
            until(|| session.snapshot().samples == 1).await;
            bus.emit([quartet()[0], hb(state), hb(OPERATIONAL)]);
            bus.emit(quartet());
            until(|| bus.wire.receiver_count() == 0).await;
            let reason = session.stream_error().unwrap();
            assert!(
                reason.contains("0x10") && reason.contains(name) && reason.contains("reconnect"),
                "{reason}"
            );
            let snap = session.snapshot();
            assert_eq!(snap.heartbeat, Some(state));
            assert_eq!(snap.samples, 1);
            assert_eq!(session.stream_error(), Some(reason));
            session.stop().await.unwrap();
            bus.assert_closed(&local_start_stop()[..4]); // Start but never PreOp
            assert_eq!(Arc::strong_count(&bus), 1);
        }
    }

    #[tokio::test]
    async fn stop_racing_a_queued_reboot_does_not_control_the_replacement() {
        let (bus, session) = locally_started().await;
        bus.emit([hb(BOOTUP), hb(OPERATIONAL)]);
        session.stop().await.unwrap();
        bus.assert_closed(&local_start_stop()[..4]);
    }

    #[tokio::test]
    async fn heartbeat_watchdog_expires_on_a_silent_or_noisy_bus_without_polling() {
        let run = |noisy| async move {
            let (bus, session) = locally_started().await;
            timeout(HEARTBEAT_FRESH + Duration::from_secs(1), async {
                while bus.wire.receiver_count() != 0 {
                    if noisy {
                        bus.emit([
                            data(0x711, &[OPERATIONAL]),
                            data(0x710, &[0x85]),
                            quartet()[0],
                        ]);
                    }
                    tokio::time::sleep(Duration::from_millis(20)).await;
                }
            })
            .await
            .expect("worker must end at the heartbeat deadline");
            bus.emit([hb(OPERATIONAL)]);
            let reason = session.stream_error().unwrap();
            assert!(
                reason.contains("heartbeat lost")
                    && reason.contains("1500 ms")
                    && reason.contains("reconnect"),
                "{reason}"
            );
            assert_eq!(session.snapshot().samples, 0);
            session.stop().await.unwrap();
            bus.assert_closed(&local_start_stop()[..4]);
        };
        tokio::join!(run(false), run(true));
    }

    #[tokio::test]
    async fn lost_rx_frames_also_invalidate_ownership() {
        let (bus, session) = locally_started().await;
        bus.emit([hb(OPERATIONAL); 100]); // overrun the mock's 64-frame queue
        until(|| session.stream_error().is_some()).await;
        assert!(session.stream_error().unwrap().contains("lagged"));
        session.stop().await.unwrap();
        bus.assert_closed(&local_start_stop()[..4]);
    }

    #[tokio::test]
    async fn invalid_reserved_or_stopped_node_never_receives_tx() {
        let bus = MockBus::new(vec![hb(STOPPED)], vec![]);
        for nid in [0, 100, 101, 128] {
            assert!(start_error(&bus, nid).await.contains("Node-ID"));
        }
        assert!(start_error(&bus, NID).await.contains("Stopped"));
        bus.assert_closed(&[]);
    }

    #[tokio::test]
    async fn wrong_node_and_malformed_heartbeats_time_out_without_tx() {
        let bus = MockBus::new(
            vec![
                data(0x711, &[PREOP]),
                data(0x710, &[PREOP, 0]),
                hb(0xff),
                CanFrame::new_remote(0x710u16, 1).unwrap(),
                CanFrame::new_fd(0x710u16, &[PREOP], true).unwrap(),
                CanFrame::new_data(CanId::Extended(0x710), &[PREOP]).unwrap(),
            ],
            vec![],
        );
        let err = start_error(&bus, NID).await;
        assert!(
            err.contains("0x10") && err.contains("heartbeat") && err.contains("timed out"),
            "{err}"
        );
        bus.assert_closed(&[]);
    }

    #[tokio::test]
    async fn bad_scale_stops_before_nmt_and_reports_the_object() {
        let mut replies = scale_replies();
        replies[1] = vec![reply(0x43, 0x6002, 1, f32::NAN.to_le_bytes())];
        let bus = MockBus::new(vec![hb(PREOP)], replies);
        let err = start_error(&bus, NID).await;
        assert!(
            err.contains("0x10") && err.contains("0x6002:01") && err.contains("finite positive"),
            "{err}"
        );
        bus.assert_closed(&scale_requests()[..2]);
    }

    #[tokio::test]
    async fn heartbeat_but_no_matching_scale_times_out_without_nmt() {
        let bytes = 1.0f32.to_le_bytes();
        let bus = MockBus::new(
            vec![hb(PREOP)],
            vec![vec![
                reply(0x43, 0x6101, 1, bytes),
                reply(0x43, 0x6001, 0, bytes),
            ]],
        );
        let err = start_error(&bus, NID).await;
        assert!(
            err.contains("0x10") && err.contains("0x6001:01") && err.contains("timed out"),
            "{err}"
        );
        bus.assert_closed(&[scale_requests()[0]; 2]);
    }

    #[tokio::test]
    async fn retries_only_the_scale_with_a_general_abort_or_missing_reply() {
        let mut replies = scale_replies();
        replies.insert(
            0,
            vec![reply(0x80, 0x6001, 1, 0x0800_0000u32.to_le_bytes())],
        );
        replies.insert(2, vec![]);
        let bus = MockBus::new(vec![hb(OPERATIONAL)], replies);
        let session = HexImuSession::start(bus.clone(), NID).await.unwrap();
        assert_eq!(session.snapshot().scales, SCALES);
        assert_eq!(session.stream_error(), None);
        session.stop().await.unwrap();
        let req = scale_requests();
        bus.assert_closed(&[req[0], req[0], req[1], req[1], req[2]]);
    }

    #[tokio::test]
    async fn repeated_general_abort_is_bounded_and_other_failures_are_not_retried() {
        let general = reply(0x80, 0x6001, 1, 0x0800_0000u32.to_le_bytes());
        let req = scale_requests()[0];
        for (replies, expected, count) in [
            (vec![vec![general], vec![general]], "0x08000000 on retry", 2),
            (
                vec![vec![reply(0x80, 0x6001, 1, 0x0800_0021u32.to_le_bytes())]],
                "0x08000021",
                1,
            ),
            (vec![vec![reply(0x4b, 0x6001, 1, [0; 4])]], "four-byte", 1),
            (vec![vec![data(0x590, &general.data()[..7])]], "DLC 7", 1),
            // Even the retryable abort cannot override a subsequent state change.
            (vec![vec![general, hb(STOPPED)]], "Stopped", 1),
        ] {
            let bus = MockBus::new(vec![hb(PREOP)], replies);
            let err = start_error(&bus, NID).await;
            assert!(
                err.contains("0x10") && err.contains("0x6001:01") && err.contains(expected),
                "{err}"
            );
            bus.assert_closed(&vec![req; count]);
        }
    }

    #[tokio::test]
    async fn unconfirmed_local_start_times_out_and_rolls_back_before_error() {
        let mut replies = scale_replies();
        replies.push(vec![
            hb(PREOP),
            data(0x711, &[OPERATIONAL]),
            CanFrame::new_fd(0x710u16, &[OPERATIONAL], false).unwrap(),
        ]);
        let bus = MockBus::new(vec![hb(PREOP)], replies);
        let err = start_error(&bus, NID).await;
        assert!(
            err.contains("Operational heartbeat") && err.contains("timed out"),
            "{err}"
        );
        bus.assert_closed(&local_start_stop());
    }

    #[tokio::test]
    async fn cancelling_start_after_nmt_still_restores_preop_and_releases_rx() {
        let bus = MockBus::new(vec![hb(PREOP)], scale_replies());
        let start = tokio::spawn(HexImuSession::start(bus.clone(), NID));
        until(|| bus.sent.lock().unwrap().len() == 4).await;
        start.abort();
        assert!(start.await.is_err());
        until(|| bus.sent.lock().unwrap().len() == 5).await;
        bus.assert_closed(&local_start_stop());
    }
}
