import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import test, { type TestContext } from "node:test";
import ts from "typescript";
import * as format from "../src/format.ts";
import * as hexImu from "../src/hexImu.ts";
import * as math from "../src/hexImuMath.ts";
import { useHexImuSession } from "../src/hexImuSession.ts";
import type { HexImuSnapshot } from "../src/types.ts";

const require = createRequire(import.meta.url);
const React = require("react");
const { act, create } = require("react-test-renderer");
const panelUrl = new URL("../src/components/HexImuPanel.tsx", import.meta.url);
const { outputText } = ts.transpileModule(readFileSync(panelUrl, "utf8"), {
  fileName: panelUrl.pathname,
  compilerOptions: { module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2021, esModuleInterop: true },
});

function deferred<T>() {
  let resolve!: (value: T) => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<T>((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
}

const waiting: HexImuSnapshot = {
  node_id: 16, heartbeat: 0, heartbeat_age_ms: 0, sample_age_ms: null, samples: 0,
  scales: [0.00017453294, 0.01, 0.000003], sample: null,
};
const live: HexImuSnapshot = { ...waiting, samples: 19, sample_age_ms: 2, heartbeat: null, heartbeat_age_ms: null,
  sample: { quaternion: [2, 0, 0, 2], gyro: [-2, 0, 7], accel: [0.14, 0.15, 9.85], mag: [-0.00032, -0.00042, -0.00039] },
};

// Exercise the actual panel, form and hook. Only IPC, time, translations and
// presentation hosts (including WebGL) are replaced; no device is opened.
function mount(t: TestContext, platform = "Linux", lang = "en") {
  const starts: Array<ReturnType<typeof deferred<void>> & { spec: string; nid: number }> = [];
  const stops: Array<ReturnType<typeof deferred<void>>> = [];
  const reads: Array<ReturnType<typeof deferred<HexImuSnapshot>>> = [];
  const busy: boolean[] = [];
  const api = {
    hexImuStart(spec: string, nid: number) { const r = { spec, nid, ...deferred<void>() }; starts.push(r); return r.promise; },
    hexImuStop() { const r = deferred<void>(); stops.push(r); return r.promise; },
    hexImuGetState() { const r = deferred<HexImuSnapshot>(); reads.push(r); return r.promise; },
  };
  const timers = new Map<number, () => void>();
  let id = 0;
  let now = 0;
  t.mock.method(performance, "now", () => now);
  const originals = ["window", "navigator"].map((key) => Object.getOwnPropertyDescriptor(globalThis, key));
  Object.defineProperty(globalThis, "navigator", { configurable: true, value: { userAgent: platform } });
  Object.defineProperty(globalThis, "window", { configurable: true, value: {
    setInterval(fn: () => void) { timers.set(++id, fn); return id; },
    clearInterval(key: number) { timers.delete(key); },
  } });
  const mocks: Record<string, unknown> = {
    antd: { Alert: "Alert", Button: "Button", Input: "Input", Tag: "Tag",
      Card: (p: any) => React.createElement("Card", null, p.title, p.extra, p.children) },
    "echarts-for-react": "Chart", "../api": { api }, "../format": format, "../hexImu": hexImu, "../hexImuMath": math,
    "../hexImuSession": { useHexImuSession }, "../i18n": { useI18n: () => ({ lang, t: (key: string) => key }) },
    "./ImuViewer": { ImuViewer: "Viewer" }, "./HexImuPanel.css": {},
  };
  const mod = { exports: {} as any };
  new Function("require", "module", "exports", outputText)(
    (name: string) => Object.hasOwn(mocks, name) ? mocks[name] : require(name), mod, mod.exports,
  );
  let renderer: any;
  act(() => { renderer = create(React.createElement(mod.exports.HexImuPanel, { onBusyChange: (v: boolean) => busy.push(v) })); });
  function unmount() { if (renderer) act(() => { renderer.unmount(); renderer = null; }); }
  t.after(() => {
    unmount();
    ["window", "navigator"].forEach((key, i) => {
      if (originals[i]) Object.defineProperty(globalThis, key, originals[i]!);
      else Reflect.deleteProperty(globalThis, key);
    });
  });
  const all = (name: string): any[] => renderer.root.findAllByType(name);
  const submit = () => act(() => { all("form")[0].props.onSubmit({ preventDefault() {} }); });
  return {
    starts, stops, reads, busy, timers, all, submit, unmount,
    get status() { return all("Tag")[0].props.children; },
    get button() { return all("Button")[0].props; },
    fact(label: string) { return all("dt").find((n) => n.props.children === label)?.parent.findByType("dd").children.join(""); },
    edit(i: number, value: string) { act(() => all("Input")[i].props.onChange({ target: { value } })); },
    stop() { act(() => { all("Button")[0].props.onClick(); }); },
    async tick(ms = 125) { await act(async () => { now += ms; for (const fn of timers.values()) fn(); }); },
    async start() { submit(); await act(async () => { starts[starts.length - 1].resolve(); }); },
    async reply(snapshot: HexImuSnapshot) { await act(async () => { reads[reads.length - 1].resolve(snapshot); }); },
  };
}

test("connection is explicit, validates before IPC, and locks navigation only during start/stop", async (t) => {
  const h = mount(t);
  assert.equal(h.status, "disconnectedMsg");
  assert.deepEqual(h.all("Input").map((i) => i.props.value), ["can2", "0x10"]);
  await h.tick();
  assert.deepEqual([h.starts.length, h.reads.length, h.stops.length, h.timers.size], [0, 0, 0, 0]);
  h.edit(0, "   "); h.submit();
  assert.equal(h.button.disabled, true);
  h.edit(0, " gs_usb:1 "); h.edit(1, "0x64"); h.submit();
  assert.equal(h.button.disabled, true);
  assert.equal(h.starts.length, 0);
  h.edit(1, " 42 "); h.submit(); h.submit();
  assert.deepEqual(h.starts.map(({ spec, nid }) => [spec, nid]), [["gs_usb:1", 42]]);
  assert.ok(h.all("Input").every((i) => i.props.disabled));
  assert.deepEqual(h.busy, [true]);
  assert.equal(h.reads.length, 0);
  await act(async () => { h.starts[0].reject(new Error("adapter unavailable")); });
  assert.equal(h.status, "Start failed");
  assert.equal(h.all("Alert")[0].props.description, "adapter unavailable");
  assert.equal(h.button.disabled, false);
  await h.start();
  assert.equal(h.status, "Awaiting sample");
  h.stop(); h.stop();
  assert.equal(h.stops.length, 1);
  assert.equal(h.timers.size, 0);
  await act(async () => { h.stops[0].reject(new Error("stop not confirmed")); });
  assert.equal(h.status, "Stop failed");
  assert.equal(h.button.children, "Close local monitor");
  const stopHint = h.all("Alert")[0].props.description;
  assert.match(stopHint, /local monitor may already be closed/);
  assert.match(stopHint, /NMT state is unconfirmed/);
  assert.match(stopHint, /only closes the local monitor; it does not replay NMT/);
  assert.ok(h.all("Input").every((i) => i.props.disabled));
  h.stop();
  await act(async () => { h.stops[1].resolve(); });
  assert.equal(h.status, "disconnectedMsg");
  assert.deepEqual(h.busy, [true, false, true, false, true, false, true, false]);
});

test("fresh samples render normalized 3D, Euler, reported WXYZ, correctly scaled rows and a non-duplicating trend", async (t) => {
  const h = mount(t);
  await h.start(); await h.reply(waiting);
  assert.equal(h.status, "Awaiting sample");
  assert.equal(h.fact("Heartbeat"), "0x00");
  assert.equal(h.fact("Sample age"), "—");
  const countLabel = "Host sample count (all 4 TPDOs)";
  assert.equal(h.fact(countLabel), "0");
  assert.equal(h.all("Viewer").length + h.all("table").length, 0);
  await h.tick(); await h.reply(live);
  assert.equal(h.status, "Live");
  assert.equal(h.fact("Heartbeat"), "—");
  assert.equal(h.fact("Sample age"), "2 ms");
  const headingLabel = "Magnetic heading (tilt-compensated)";
  assert.equal(h.fact("Yaw (quaternion)"), "90.0°");
  assert.equal(h.fact(headingLabel), "127.2°");
  assert.equal(h.fact(countLabel), "19");
  assert.equal(h.all("code")[0].children.join(""), "[2, 0, 0, 2]");
  assert.deepEqual(h.all("Viewer")[0].props.quaternion, math.normalizeQuaternion(live.sample!.quaternion));
  assert.ok(h.all("th").some((cell) => cell.children.join("") === "Scale per raw count"));
  assert.deepEqual(h.all("tbody")[0].findAllByType("tr").map((row: any) => [
    row.findByType("th").children.join(""), ...row.findAllByType("td").map((cell: any) => cell.children.join("")),
  ]), [
    ["Angular rate (rad/s)", "-2", "0", "7", "0.00017453294"],
    ["Acceleration (m/s²)", "0.14", "0.15", "9.85", "0.01"],
    ["Magnetic field (T)", "-0.00032", "-0.00042", "-0.00039", "0.000003"],
  ]);
  await h.tick(); await h.reply(live);
  const chart = h.all("Chart")[0].props.option;
  assert.equal(chart.xAxis.name, countLabel);
  assert.equal(chart.yAxis.name, "m/s²");
  assert.deepEqual(chart.series.map((s: any) => s.data), [[[19, 0.14]], [[19, 0.15]], [[19, 9.85]]]);
  await h.tick(); await h.reply({ ...live, sample: { ...live.sample!, quaternion: [0, 0, 0, 0] } });
  assert.equal(h.all("Viewer").length, 0);
  assert.equal(h.fact("Yaw (quaternion)"), "—");
  assert.equal(h.fact(headingLabel), "127.2°", "heading does not depend on the quaternion");
  assert.equal(h.all("table").length, 1);
  await h.tick(); await h.reply({ ...live, sample: { ...live.sample!, accel: [0, 0, 9.81], mag: [0, 0, 4e-5] } });
  assert.equal(h.fact(headingLabel), "—");
  assert.equal(h.fact("Yaw (quaternion)"), "90.0°");
  await h.tick(); await h.reply({ ...live, sample: { ...live.sample!, accel: [0, 0, 9.81], mag: [4e-5, 1e-8, 0] } });
  assert.equal(h.fact(headingLabel), "0.0°", "rounding at north must not display 360.0°");
});

test("slow reads expire live data without overlap; failures and wrong-node replies cannot masquerade as live", async (t) => {
  const h = mount(t);
  await h.start(); await h.reply(live);
  await h.tick(); await h.tick(hexImu.HEX_IMU_STALE_MS);
  assert.equal(h.reads.length, 2);
  assert.equal(h.status, "Stale sample");
  assert.equal(h.all("Viewer").length + h.all("table").length + h.all("Chart").length, 0);
  await h.reply(live);
  assert.equal(h.status, "Stale sample", "a delayed IPC reply is not a fresh observation");
  await h.tick(); await act(async () => { h.reads[2].reject(new Error("read interrupted")); });
  assert.equal(h.status, "Read failed");
  assert.match(h.all("Alert")[0].props.description, /read interrupted.*stop the monitor and start a new session/);
  assert.equal(h.fact("Heartbeat"), undefined);
  await h.tick(); await h.reply({ ...live, node_id: 17 });
  assert.match(h.all("Alert")[0].props.description, /different node \(0x11\)/);
  assert.equal(h.all("Viewer").length, 0);
  await h.tick(); await h.reply(live);
  assert.equal(h.status, "Live");
  assert.equal(h.all("Alert").length, 0);
  assert.deepEqual(h.busy, [true, false]);
});

test("stop/restart ignores the previous in-flight read, and unmount cancels ticks but not the native session", async (t) => {
  const h = mount(t);
  await h.start(); await h.reply(live); await h.tick();
  h.stop();
  assert.equal(h.all("Viewer").length, 0);
  await act(async () => { h.stops[0].resolve(); });
  await h.start(); await h.tick();
  assert.equal(h.reads.length, 2, "finish the old IPC read before requesting another");
  await act(async () => { h.reads[1].resolve(live); });
  assert.equal(h.status, "Awaiting sample", "even a reply for the same node belongs to the old session");
  await h.tick(); await h.reply({ ...live, samples: 20 });
  assert.deepEqual(h.all("Chart")[0].props.option.series[0].data, [[20, 0.14]]);
  await h.tick(); h.unmount();
  await act(async () => { h.reads[3].reject(new Error("late read")); });
  await h.tick();
  assert.deepEqual([h.timers.size, h.reads.length, h.stops.length], [0, 4, 1]);
});

test("a late start after unmount neither polls nor stops a subsequent session", async (t) => {
  const h = mount(t, "Windows", "zh");
  assert.equal(h.all("Input")[0].props.value, "gs_usb0");
  assert.equal(h.button.children, "启动");
  h.submit(); h.unmount();
  assert.deepEqual(h.busy, [true, false]);
  await act(async () => { h.starts[0].resolve(); });
  await h.tick();
  assert.deepEqual([h.timers.size, h.reads.length, h.stops.length], [0, 0, 0]);
  assert.deepEqual(h.busy, [true, false]);
});
