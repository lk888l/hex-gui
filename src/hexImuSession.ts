import { useEffect, useLayoutEffect, useRef, useState } from "react";
import { errMsg, type api } from "./api.ts";
import { appendHexImuPoint, hexImuReadout, type AccelPoint } from "./hexImu.ts";
import type { HexImuSnapshot } from "./types";

type Commands = Pick<typeof api, "hexImuStart" | "hexImuStop" | "hexImuGetState">;
type Connection =
  | { phase: "disconnected" | "starting" | "stopping" }
  | { phase: "running"; nid: number }
  | { phase: "startError" | "stopError"; message: string };

type ReadError = { kind: "ipc"; message: string } | { kind: "wrongNode"; node: number };
interface Telemetry {
  snapshot: HexImuSnapshot | null;
  elapsedMs: number;
  error: ReadError | null;
  trend: AccelPoint[];
}
const EMPTY: Telemetry = { snapshot: null, elapsedMs: 0, error: null, trend: [] };
const POLL_MS = 125;

export function useHexImuSession(commands: Commands, onBusyChange: (busy: boolean) => void) {
  const [connection, setConnection] = useState<Connection>({ phase: "disconnected" });
  const current = useRef(connection);
  const [telemetry, setTelemetry] = useState(EMPTY);
  const mounted = useRef(true);
  const readPending = useRef(false);
  const notify = useRef(onBusyChange);
  notify.current = onBusyChange;

  useLayoutEffect(() => {
    mounted.current = true;
    return () => {
      mounted.current = false;
      if (current.current.phase === "starting" || current.current.phase === "stopping") notify.current(false);
      // The parent owns native teardown, including a start that finishes late.
      // An unmount must not send a second Stop into a subsequent session.
    };
  }, []);

  function transition(next: Connection) {
    current.current = next;
    setConnection(next);
  }

  async function command(action: "start" | "stop", invoke: () => Promise<void>, success: Connection) {
    const { phase } = current.current;
    if (!mounted.current || (action === "start"
      ? phase !== "disconnected" && phase !== "startError"
      : phase !== "running" && phase !== "stopError")) return;
    transition({ phase: action === "start" ? "starting" : "stopping" });
    setTelemetry(EMPTY);
    notify.current(true);
    try {
      await invoke();
      if (mounted.current) transition(success);
    } catch (error) {
      if (mounted.current) transition({ phase: action === "start" ? "startError" : "stopError", message: errMsg(error) });
    } finally {
      if (mounted.current) notify.current(false);
    }
  }

  useEffect(() => {
    if (connection.phase !== "running") return;
    let active = true;
    let observedAt = performance.now();
    const isCurrent = () => active && mounted.current && current.current === connection;
    const poll = async () => {
      if (!isCurrent()) return;
      const started = performance.now();
      if (readPending.current) {
        // Even a stuck IPC read must not freeze the last good sample as "live".
        const elapsedMs = started - observedAt;
        setTelemetry((prev) => prev.snapshot ? { ...prev, elapsedMs } : prev);
        return;
      }
      readPending.current = true;
      try {
        const snapshot = await commands.hexImuGetState();
        if (!isCurrent()) return;
        if (snapshot.node_id !== connection.nid) {
          setTelemetry({ ...EMPTY, error: { kind: "wrongNode", node: snapshot.node_id } });
          return;
        }
        // Use request time conservatively: an IPC-delayed reply is not a new sample.
        observedAt = started;
        const elapsedMs = performance.now() - started;
        const { sample } = hexImuReadout(snapshot, elapsedMs);
        setTelemetry((prev) => ({
          snapshot, elapsedMs, error: null,
          trend: sample ? appendHexImuPoint(prev.trend, snapshot.samples, sample.accel) : [],
        }));
      } catch (error) {
        if (isCurrent()) setTelemetry({ ...EMPTY, error: { kind: "ipc", message: errMsg(error) } });
      } finally {
        readPending.current = false;
      }
    };
    void poll();
    const timer = window.setInterval(poll, POLL_MS);
    return () => { active = false; window.clearInterval(timer); };
  }, [commands, connection]);

  return {
    connection, telemetry, ...hexImuReadout(telemetry.snapshot, telemetry.elapsedMs),
    start: (spec: string, nid: number) => command("start", () => commands.hexImuStart(spec, nid), { phase: "running", nid }),
    stop: () => command("stop", () => commands.hexImuStop(), { phase: "disconnected" }),
  };
}
