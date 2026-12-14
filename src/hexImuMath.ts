export type QuaternionWxyz = [number, number, number, number];

/** A zero or invalid quaternion carries no attitude; it is not the identity. */
export function normalizeQuaternion(q: QuaternionWxyz): QuaternionWxyz | null {
  if (!q.every(Number.isFinite)) return null;
  const length = Math.hypot(...q);
  if (!Number.isFinite(length) || length < 1e-8) return null;
  const [w, x, y, z] = q;
  return [w / length, x / length, y / length, z / length];
}

const RAD2DEG = 180 / Math.PI;
type Axes = readonly [number, number, number];

/** Magnetic heading in [0, 360), clockwise from magnetic north. Matches
 * hex_imu/magnetic_heading_printer.py with tilt compensation and no mounting offset.
 */
export function tiltCompensatedHeadingDeg(mag: Axes, accel: Axes): number | null {
  if (!mag.every(Number.isFinite) || !accel.every(Number.isFinite)) return null;
  const gravity = Math.hypot(...accel);
  if (!Number.isFinite(gravity) || gravity < 1e-9) return null;

  // atan2 needs only the gravity direction, not its magnitude.
  const [ax, ay, az] = accel;
  const roll = Math.atan2(ay, az);
  const pitch = Math.atan2(-ax, Math.hypot(ay, az));
  const sr = Math.sin(roll), cr = Math.cos(roll), sp = Math.sin(pitch);
  const [mx, my, mz] = mag;
  const xh = mx * Math.cos(pitch) + my * sr * sp + mz * cr * sp;
  const yh = my * cr - mz * sr;
  const horizontal = Math.hypot(xh, yh);
  // Don't turn a sub-nT signal or roundoff from a vertical field into a bearing.
  if (!Number.isFinite(horizontal) || horizontal <= Math.max(1e-9, Math.hypot(...mag) * 1e-12)) return null;
  return (Math.atan2(-yh, xh) * RAD2DEG + 360) % 360;
}

/** Unit quaternion [w,x,y,z] → roll/pitch/yaw in degrees (aerospace ZYX). */
export function quatToEuler([w, x, y, z]: QuaternionWxyz) {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  let sp = 2 * (w * y - z * x);
  sp = Math.max(-1, Math.min(1, sp));
  const pitch = Math.asin(sp);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { roll: roll * RAD2DEG, pitch: pitch * RAD2DEG, yaw: yaw * RAD2DEG };
}
