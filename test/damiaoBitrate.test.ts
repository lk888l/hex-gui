import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import test, { type TestContext } from "node:test";
import ts from "typescript";
import type { DamiaoBitrateState, DamiaoIdChangeResult, DamiaoState } from "../src/types.ts";

const require = createRequire(import.meta.url);
const React = require("react");
const { act, create } = require("react-test-renderer");
const SAVE = "Disable & save all parameters";
const CHANGE = "Disable & change bitrate";

function deferred<T>() {
  let resolve!: (value: T) => void;
  const promise = new Promise<T>((yes) => { resolve = yes; });
  return { promise, resolve };
}

function bitrateState(bitrate = 5_000_000): DamiaoBitrateState {
  return {
    motor_id: 1, bitrate, register_code: bitrate === 5_000_000 ? 9 : 5,
    can_fd: true, acknowledged: true, requires_reconnect: false,
  };
}

function snapshot(): DamiaoState {
  return {
    model: "DM-J4310-2EC", attached: true, requires_reconnect: false, motor_id: 1, master_id: 0,
    feedback_can_id: 0, mode: "Mit", p_max: 12.5, v_max: 30, t_max: 10,
    online: true, enabled: false, streaming: false, status_code: 0, status: "Disabled",
    position_rad: 0, feedback_position_rad: 0, precise_position_rad: 0,
    output_position_rad: 0, position_read_age_ms: 0, position_read_count: 1,
    position_read_error: null, velocity_rad_s: 0, torque_nm: 0,
    mos_temp_c: 25, rotor_temp_c: 25, feedback_age_ms: 0,
    feedback_rate_hz: 10, rx_count: 1, last_error: null,
  };
}

// Exercise the actual detail component and its async handlers; all IPC is mocked.
async function mountBitrate(t: TestContext, options: {
  read?: () => Promise<DamiaoBitrateState>;
  save?: () => Promise<void>;
  acknowledged?: boolean;
  initialIdChange?: DamiaoIdChangeResult;
} = {}) {
  const requests = { read: [] as number[], change: [] as [number, number][], save: [] as number[] };
  const messages = { success: [] as string[], error: [] as string[] };
  const idChanges: DamiaoIdChangeResult[] = [];
  let motorState = snapshot();
  let currentBitrate = bitrateState();
  let read = options.read ?? (async () => currentBitrate);
  let save = options.save ?? (async () => {});
  const host = (name: string) => (props: any) => React.createElement(name, props, props.children);
  const antd: any = Object.fromEntries([
    "Alert", "Button", "Card", "Collapse", "Descriptions", "Divider", "Empty", "Input",
    "InputNumber", "List", "Popconfirm", "Segmented", "Select", "Space", "Switch", "Tag", "Tooltip",
  ].map((name) => [name, host(name)]));
  antd.Descriptions.Item = host("DescriptionsItem");
  antd.Typography = { Text: host("Text"), Paragraph: host("Paragraph"), Title: host("Title") };
  antd.App = { useApp: () => ({ message: {
    success: (message: string) => messages.success.push(message),
    error: (message: string) => messages.error.push(message),
    info() {}, warning() {},
  } }) };
  const mocks: Record<string, unknown> = {
    antd,
    "@ant-design/icons": Object.fromEntries(
      ["ControlOutlined", "QuestionCircleOutlined", "SettingOutlined"].map((name) => [name, host(name)]),
    ),
    "../api": { api: {
      async damiaoGetBitrate(motorId: number) { requests.read.push(motorId); return read(); },
      async damiaoSetBitrate(motorId: number, bitrate: number) {
        requests.change.push([motorId, bitrate]);
        currentBitrate = bitrateState(bitrate);
        motorState = { ...motorState, requires_reconnect: true, online: false };
        return { ...currentBitrate, acknowledged: options.acknowledged ?? true, requires_reconnect: true };
      },
      async damiaoSaveParameters(motorId: number) { requests.save.push(motorId); await save(); },
      async damiaoGetState() { return motorState; },
    }, errMsg: (error: Error) => error.message },
    "../i18n": { useI18n: () => ({ lang: "en" }) },
    "../useDamiaoTelemetry": { useDamiaoTelemetry: () => ({
      latest: motorState, samples: { current: [] }, chartVersion: 0,
      resetHistory() {}, acceptSnapshot(next: DamiaoState) { motorState = next; },
    }) },
    "./DamiaoLiveChart": { DamiaoLiveChart: host("LiveChart") },
    "./DamiaoRegisterPanel": { DamiaoRegisterPanel: host("RegisterPanel") },
    "./DamiaoMotorPanel.css": {},
  };
  const url = new URL("../src/components/DamiaoMotorPanel.tsx", import.meta.url);
  const { outputText } = ts.transpileModule(readFileSync(url, "utf8") + "\nexport { DamiaoMotorDetail };\n", {
    compilerOptions: { module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2021 },
    fileName: url.pathname,
  });
  const module = { exports: {} as any };
  new Function("require", "module", "exports", outputText)(
    (name: string) => Object.hasOwn(mocks, name) ? mocks[name] : require(name), module, module.exports,
  );
  let props = {
    connected: true, workspaceTab: "settings", externallyBusy: false,
    initialDevice: {
      motor_id: 1, feedback_can_id: 0, online: true, attached: true,
      status_code: 0, status: "Disabled", feedback_age_ms: 0, rx_count: 1,
    },
    initialIdChange: options.initialIdChange ?? null,
    onMotorIdChanged: (result: DamiaoIdChangeResult) => idChanges.push(result),
    onDevicesChanged: async () => {}, onBusyChange() {},
  };
  let renderer: any;
  const render = () => React.createElement(module.exports.DamiaoMotorDetail, props);
  await act(async () => { renderer = create(render()); });
  t.after(() => { act(() => renderer.unmount()); });
  const card = (title: string) => renderer.root.findAllByType("Card")
    .find((node: any) => node.props.title === title);
  const button = (label: string, title = "CAN bitrate") => card(title).findAllByType("Button")
    .find((node: any) => node.props.children === label);
  return {
    requests, messages, idChanges, button,
    get saved() { return card("CAN bitrate").findAllByType("Text")
      .some((node: any) => node.props.children === "Saved to Flash"); },
    get errors() { return renderer.root.findAllByType("Alert")
      .filter((node: any) => node.props.type === "error").map((node: any) => node.props.description); },
    get warnings() { return card("CAN bitrate").findAllByType("Alert")
      .filter((node: any) => node.props.type === "warning").map((node: any) => node.props.message); },
    setRead(next: () => Promise<DamiaoBitrateState>) { read = next; },
    setSave(next: () => Promise<void>) { save = next; },
    setBitrate(value: number) {
      act(() => card("CAN bitrate").findByType("Select").props.onChange(value));
    },
    async click(label: string, title?: string) {
      const node = button(label, title);
      assert.ok(node, `Missing ${label} button`);
      assert.equal(node.props.disabled, false, `${label} must be enabled`);
      await act(async () => { await node.props.onClick(); });
    },
    async update(next: Partial<typeof props>) {
      props = { ...props, ...next };
      await act(async () => { renderer.update(render()); });
    },
    async reconnect() {
      props = { ...props, connected: false };
      await act(async () => { renderer.update(render()); });
      motorState = snapshot();
      props = { ...props, connected: true };
      await act(async () => { renderer.update(render()); });
    },
  };
}

test("bitrate saving is optional and waits for readback, not the selected target", async (t) => {
  const pending = deferred<DamiaoBitrateState>();
  const h = await mountBitrate(t, { read: () => pending.promise });
  assert.equal(h.button(SAVE).props.disabled, true);
  assert.deepEqual(h.requests.save, []);
  await act(async () => { pending.resolve(bitrateState()); });
  assert.equal(h.button(SAVE).props.disabled, false);
  assert.equal(h.saved, false);
  assert.deepEqual(h.requests.save, [], "Reading must not write Flash automatically");
  h.setBitrate(2_000_000);
  await h.click(SAVE);
  assert.deepEqual(h.requests.change, [], "Saving must not apply the unsubmitted target bitrate");
  assert.deepEqual(h.requests.save, [1]);
  assert.equal(h.saved, true);
  assert.equal(h.button(SAVE).props.disabled, true, "Avoid repeatedly saving the same bitrate");
});

for (const acknowledged of [false, true]) {
  test(`bitrate change (${acknowledged ? "acknowledged" : "uncertain"}) requires reconnect before optional save`, async (t) => {
    const h = await mountBitrate(t, { acknowledged });
    h.setBitrate(2_000_000);
    await h.click(CHANGE);
    assert.deepEqual(h.requests.change, [[1, 2_000_000]]);
    assert.equal(h.button(SAVE).props.disabled, true);
    assert.equal(h.button("Read bitrate").props.disabled, true);
    assert.deepEqual(h.requests.save, [], "Never save through the old-rate connection");
    await h.reconnect();
    assert.equal(h.button(SAVE).props.disabled, false);
    assert.equal(h.saved, false);
    assert.deepEqual(h.requests.save, [], "Reconnecting must not save automatically");
    await h.click(SAVE);
    assert.deepEqual(h.requests.save, [1]);
    assert.equal(h.saved, true);
  });
}

test("failed bitrate readback keeps saving disabled until a successful retry", async (t) => {
  const h = await mountBitrate(t, { read: async () => { throw new Error("CAN read timed out"); } });
  assert.equal(h.button(SAVE).props.disabled, true);
  assert.deepEqual(h.requests.read, [1], "Failed automatic reads must not loop");
  assert.deepEqual(h.requests.save, []);
  h.setRead(async () => bitrateState());
  await h.click("Read bitrate");
  assert.equal(h.button(SAVE).props.disabled, false);
});

test("a retried bitrate read stays verified but warns without writing anything", async (t) => {
  const h = await mountBitrate(t, { read: async () => ({ ...bitrateState(), read_attempts: 3 }) });
  assert.ok(h.warnings.includes("Bitrate verified, but check CAN communication"));
  assert.equal(h.button(SAVE).props.disabled, false);
  assert.deepEqual(h.requests.save, []);
  assert.deepEqual(h.requests.change, []);
  h.setRead(async () => ({ ...bitrateState(), read_attempts: 1, link_warning: null }));
  await h.click("Read bitrate");
  assert.deepEqual(h.warnings, []);
});

test("CAN link errors remain visible even if the first read reply succeeds", async (t) => {
  const h = await mountBitrate(t, { read: async () => ({
    ...bitrateState(), read_attempts: 1, link_warning: "CAN ErrorWarning; RX errors=126",
  }) });
  assert.ok(h.warnings.includes("Bitrate verified, but check CAN communication"));
  assert.deepEqual(h.requests.save, []);
  assert.deepEqual(h.requests.change, []);
  h.setRead(async () => { throw new Error("can_br read not acknowledged after 4 read-only attempts"); });
  await h.click("Read bitrate");
  assert.deepEqual(h.warnings, ["Bitrate not verified"]);
  assert.equal(h.button(SAVE).props.disabled, true);
});

test("unverified bitrate values cannot enable the save button", async (t) => {
  const h = await mountBitrate(t, {
    read: async () => ({ ...bitrateState(), acknowledged: false }),
  });
  assert.equal(h.button(SAVE).props.disabled, true);
  assert.equal(h.saved, false);
  assert.deepEqual(h.requests.save, []);
});

test("Flash-save failure remains retryable and never reports a saved bitrate", async (t) => {
  const h = await mountBitrate(t, { save: async () => { throw new Error("Flash acknowledgement timed out"); } });
  await h.click(SAVE);
  assert.equal(h.saved, false);
  assert.equal(h.button(SAVE).props.disabled, false);
  assert.deepEqual(h.messages.success, []);
  assert.ok(h.errors.includes("Flash acknowledgement timed out"));
  h.setSave(async () => {});
  await h.click(SAVE);
  assert.deepEqual(h.requests.save, [1, 1]);
  assert.equal(h.saved, true);
});

test("pending saves block repeated saves and other bitrate changes", async (t) => {
  const pending = deferred<void>();
  const h = await mountBitrate(t, { save: () => pending.promise });
  const onSave = h.button(SAVE).props.onClick;
  await act(async () => { onSave(); onSave(); });
  assert.deepEqual(h.requests.save, [1]);
  assert.equal(h.button(SAVE).props.disabled, true);
  assert.equal(h.button("Read bitrate").props.disabled, true);
  h.setBitrate(2_000_000);
  assert.equal(h.button(CHANGE).props.disabled, true);
  assert.equal(h.saved, false);
  await act(async () => { pending.resolve(); });
  assert.equal(h.saved, true);
});

test("changing bitrate clears saved status and disconnecting disables saving", async (t) => {
  const h = await mountBitrate(t);
  await h.click(SAVE);
  await h.click("Read bitrate");
  assert.equal(h.saved, true, "Refreshing an unchanged value retains its save acknowledgement");
  h.setBitrate(2_000_000);
  await h.click(CHANGE);
  assert.equal(h.saved, false);
  assert.equal(h.button(SAVE).props.disabled, true);
  await h.update({ connected: false });
  assert.equal(h.button(SAVE).props.disabled, true);
  assert.deepEqual(h.requests.save, [1]);
});

test("the shared save action still updates ID results and saves the confirmed bitrate", async (t) => {
  const h = await mountBitrate(t, { initialIdChange: {
    previous_motor_id: 2, requested_motor_id: 1, verified: true, saved: false,
    error: null, state: snapshot(),
  } });
  await h.click(SAVE, "Motor ID");
  assert.deepEqual(h.requests.save, [1]);
  assert.equal(h.idChanges.length, 1);
  assert.equal(h.idChanges[0].saved, true);
  assert.equal(h.saved, true);
});
