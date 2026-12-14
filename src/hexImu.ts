import { isReservedCanNode } from "./canNodePolicy.ts";
import type { HexImuSnapshot } from "./types";

export const HEX_IMU_STALE_MS = 1000;
export const HEX_IMU_TREND_POINTS = 80;

export function defaultHexImuSpec(userAgent: string): string {
  return /linux/i.test(userAgent) ? "can2" : "gs_usb0";
}

export function parseHexImuNodeId(input: string): number | null {
  const text = input.trim();
  if (!/^(?:[0-9]+|0x[0-9a-f]+)$/i.test(text)) return null;
  const node = Number(text);
  return node >= 1 && node <= 127 && !isReservedCanNode(node) ? node : null;
}

function ageMs(age: number | null, elapsed: number): number | null {
  if (age == null || !Number.isFinite(age) || age < 0) return null;
  return age + Math.max(0, Math.floor(elapsed));
}

/** Heartbeat and sample freshness are independent. Never supply substitute measurements. */
export function hexImuReadout(snapshot: HexImuSnapshot | null, elapsedMs: number) {
  const sampleAge = ageMs(snapshot?.sample_age_ms ?? null, elapsedMs);
  const heartbeatAge = ageMs(snapshot?.heartbeat_age_ms ?? null, elapsedMs);
  const status = !snapshot?.sample ? "awaiting" : sampleAge != null && sampleAge < HEX_IMU_STALE_MS ? "live" : "stale";
  return { status, sampleAge, heartbeatAge, sample: status === "live" ? snapshot!.sample : null } as const;
}

export interface AccelPoint {
  count: number;
  accel: [number, number, number];
}

/** The host increments count for each complete four-TPDO set; repeated polls aren't new points. */
export function appendHexImuPoint(points: AccelPoint[], count: number, accel: AccelPoint["accel"]): AccelPoint[] {
  const last = points[points.length - 1];
  if (last?.count === count) return points;
  const next = { count, accel };
  if (last && count < last.count) return [next];
  return [...points.slice(1 - HEX_IMU_TREND_POINTS), next];
}
