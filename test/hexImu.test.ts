import assert from "node:assert/strict";
import test from "node:test";
import {
  appendHexImuPoint, defaultHexImuSpec, hexImuReadout, HEX_IMU_STALE_MS, HEX_IMU_TREND_POINTS,
  parseHexImuNodeId, type AccelPoint,
} from "../src/hexImu.ts";
import { normalizeQuaternion, quatToEuler, tiltCompensatedHeadingDeg, type QuaternionWxyz } from "../src/hexImuMath.ts";
import type { HexImuSnapshot } from "../src/types.ts";

test("platform defaults and whole-string decimal/hex IMU node IDs", () => {
  assert.equal(defaultHexImuSpec("Mozilla/5.0 (X11; Linux x86_64)"), "can2");
  for (const platform of ["Windows", "Macintosh"]) assert.equal(defaultHexImuSpec(platform), "gs_usb0");
  for (const [text, nid] of [["01", 1], [" 16 ", 16], ["0x10", 16], [" 0X7F ", 127], ["127", 127]] as const) {
    assert.equal(parseHexImuNodeId(text), nid, text);
  }
  for (const text of ["", " ", "0", "0x00", "128", "0x80", "100", "101", "0x64", "0X65", "-1", "+1",
    "1.0", "1e1", "0b10", "0o10", "0x", "0x1g", "0x10z", "16abc", "1 6", "NaN", "Infinity"]) {
    assert.equal(parseHexImuNodeId(text), null, text);
  }
});

test("WXYZ normalization and ZYX Euler angles preserve axes and sign", () => {
  const rotations: [QuaternionWxyz, [number, number, number]][] = [
    [[2, 0, 0, 0], [0, 0, 0]], [[2, 2, 0, 0], [90, 0, 0]],
    [[Math.cos(Math.PI / 8), 0, -Math.sin(Math.PI / 8), 0], [0, -45, 0]], [[-3, 0, 0, -3], [0, 0, 90]],
  ];
  for (const [raw, expected] of rotations) {
    const q = normalizeQuaternion(raw);
    assert.ok(q);
    assert.ok(Math.abs(Math.hypot(...q) - 1) < 1e-12);
    const { roll, pitch, yaw } = quatToEuler(q);
    [roll, pitch, yaw].forEach((angle, i) => assert.ok(Math.abs(angle - expected[i]) < 1e-6));
  }
  const vertical = normalizeQuaternion([1, 0, 1, 0])!;
  assert.ok(Math.abs(quatToEuler(vertical).pitch - 90) < 1e-5);
  for (const raw of [[0, 0, 0, 0], [1e-15, 0, 0, 0], [1, NaN, 0, 0], [Infinity, 0, 0, 0]] as QuaternionWxyz[]) {
    assert.equal(normalizeQuaternion(raw), null);
  }
});

test("magnetic heading is clockwise from magnetic north and compensates both roll and pitch", () => {
  const level = [0, 0, 9.81] as const;
  for (const [field, expected] of [
    [[2e-5, 0, 4e-5], 0], [[0, -2e-5, 4e-5], 90], [[-2e-5, 0, 4e-5], 180], [[0, 2e-5, 4e-5], 270],
  ] as const) assert.equal(tiltCompensatedHeadingDeg(field, level), expected);

  // Level field (30, -40, 20) µT in a sensor tilted about both axes.
  const heading = tiltCompensatedHeadingDeg([1.2e-5, -1.16e-5, 5.12e-5], [-6, 4.8, 6.4]);
  assert.ok(heading !== null && Math.abs(heading - 53.130102) < 1e-6);
});

test("unusable gravity or horizontal field yields no magnetic heading, not zero degrees", () => {
  for (const accel of [[0, 0, 0], [0, 1e-12, 0], [0, NaN, 9.81]] as const) {
    assert.equal(tiltCompensatedHeadingDeg([2e-5, 0, 0], accel), null);
  }
  for (const field of [[0, 0, 0], [0, 0, 4e-5], [2e-12, 0, 4e-5], [0, 0, Infinity]] as const) {
    assert.equal(tiltCompensatedHeadingDeg(field, [0, 0, 9.81]), null);
  }
  assert.equal(tiltCompensatedHeadingDeg([-6e-5, 4.8e-5, 6.4e-5], [-6, 4.8, 6.4]), null);
});

const waiting: HexImuSnapshot = {
  node_id: 16, heartbeat: 0, heartbeat_age_ms: 0, samples: 0, sample_age_ms: null, scales: [2, 3, 4], sample: null,
};
const sample: NonNullable<HexImuSnapshot["sample"]> = {
  quaternion: [1, 0, 0, 0], gyro: [0, 0, 0], accel: [1, 2, 3], mag: [-1, 0, 1],
};

test("heartbeat-only, unknown age and expired samples never supply live readouts", () => {
  assert.deepEqual(hexImuReadout(null, 10), { status: "awaiting", sampleAge: null, heartbeatAge: null, sample: null });
  assert.equal(hexImuReadout(waiting, 10).status, "awaiting");
  const received = { ...waiting, sample, samples: 1, sample_age_ms: 0, heartbeat: null, heartbeat_age_ms: null };
  assert.deepEqual(hexImuReadout(received, 0), { status: "live", sampleAge: 0, heartbeatAge: null, sample });
  assert.equal(hexImuReadout(received, HEX_IMU_STALE_MS - 1).status, "live");
  for (const age of [null, -1, Infinity, HEX_IMU_STALE_MS]) {
    assert.equal(hexImuReadout({ ...received, sample_age_ms: age }, 0).status, "stale");
    assert.equal(hexImuReadout({ ...received, sample_age_ms: age }, 0).sample, null);
  }
  assert.deepEqual(hexImuReadout({ ...waiting, sample, sample_age_ms: 5 }, HEX_IMU_STALE_MS), {
    status: "stale", sampleAge: HEX_IMU_STALE_MS + 5, heartbeatAge: HEX_IMU_STALE_MS, sample: null,
  });
});

test("the acceleration trend is bounded, deduplicated by the host's complete sample count and resets on rollback", () => {
  let points: AccelPoint[] = [];
  for (let i = 0; i <= HEX_IMU_TREND_POINTS; i++) points = appendHexImuPoint(points, i, [i, -i, 0]);
  assert.equal(points.length, HEX_IMU_TREND_POINTS);
  assert.equal(points[0].count, 1);
  assert.equal(appendHexImuPoint(points, HEX_IMU_TREND_POINTS, [99, 99, 99]), points);
  assert.deepEqual(appendHexImuPoint(points, 1, [0, 0, 0]), [{ count: 1, accel: [0, 0, 0] }]);
});
