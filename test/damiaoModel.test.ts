import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import test, { type TestContext } from "node:test";
import ts from "typescript";
import type { DamiaoConfig, DamiaoModel, DamiaoRegisterDefinition, DamiaoState } from "../src/types.ts";

const require = createRequire(import.meta.url);
const React = require("react");
const { act, create } = require("react-test-renderer");
const J4310: DamiaoModel = "DM-J4310-2EC";
const H3510: DamiaoModel = "DM-H3510";

function loadSource(relative: string, mocks: Record<string, unknown>, extra = "") {
  const url = new URL(relative, import.meta.url);
  const { outputText } = ts.transpileModule(readFileSync(url, "utf8") + extra, {
    compilerOptions: { module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2021 },
    fileName: url.pathname,
  });
  const module = { exports: {} as any };
  new Function("require", "module", "exports", outputText)(
    (name: string) => Object.hasOwn(mocks, name) ? mocks[name] : require(name), module, module.exports,
  );
  return module.exports;
}

function presentation() {
  const host = (name: string) => (props: any) => React.createElement(name, props, props.children);
  const antd: any = Object.fromEntries([
    "Alert", "Button", "Card", "Collapse", "Descriptions", "Divider", "Empty", "Input", "InputNumber",
    "List", "Popconfirm", "Progress", "Segmented", "Select", "Space", "Switch", "Table", "Tag", "Tooltip",
  ].map((name) => [name, host(name)]));
  antd.Descriptions.Item = host("DescriptionsItem");
  antd.Typography = { Text: host("Text"), Paragraph: host("Paragraph"), Title: host("Title") };
  antd.App = { useApp: () => ({ message: { success() {}, error() {}, info() {}, warning() {} } }) };
  return { host, antd };
}

function snapshot(model: DamiaoModel, position: number | null): DamiaoState {
  return {
    model, attached: true, requires_reconnect: false, motor_id: 5, master_id: 0,
    feedback_can_id: 0x25, mode: "Mit", p_max: 12.5, v_max: 280, t_max: 1,
    online: true, enabled: false, streaming: false, status_code: 0, status: "Disabled",
    position_rad: position, feedback_position_rad: position, precise_position_rad: position,
    output_position_rad: position, position_read_age_ms: 0, position_read_count: 1,
    position_read_error: position == null ? "position read timed out" : null,
    velocity_rad_s: 0, torque_nm: 0, mos_temp_c: 35, rotor_temp_c: 28,
    feedback_age_ms: 0, feedback_rate_hz: 10, rx_count: 1, last_error: null,
  };
}

async function mountDetail(t: TestContext, model: DamiaoModel, position: number | null = -2.195) {
  const requests: DamiaoConfig[] = [];
  const state = snapshot(model, position);
  const { antd, host } = presentation();
  const { DamiaoMotorDetail } = loadSource("../src/components/DamiaoMotorPanel.tsx", {
    antd,
    "@ant-design/icons": Object.fromEntries(
      ["ControlOutlined", "QuestionCircleOutlined", "SettingOutlined"].map((name) => [name, host(name)]),
    ),
    "../api": { api: {
      async damiaoAttach(config: DamiaoConfig) { requests.push(config); return state; },
      async damiaoReadPositions() { return state; },
      async damiaoGetState() { return state; },
      async damiaoGetBitrate() { return {
        motor_id: 5, bitrate: 5_000_000, register_code: 9, can_fd: true,
        acknowledged: true, requires_reconnect: false,
      }; },
    }, errMsg: String },
    "../i18n": { useI18n: () => ({ lang: "en" }) },
    "../useDamiaoTelemetry": { useDamiaoTelemetry: (id: number | null) => ({
      latest: id == null ? null : state, samples: { current: [] }, chartVersion: 0,
      resetHistory() {}, acceptSnapshot() {},
    }) },
    "./DamiaoLiveChart": { DamiaoLiveChart: host("LiveChart") },
    "./DamiaoRegisterPanel": { DamiaoRegisterPanel: host("RegisterPanel") },
    "./DamiaoMotorPanel.css": {},
  }, "\nexport { DamiaoMotorDetail };\n");
  let renderer: any;
  await act(async () => { renderer = create(React.createElement(DamiaoMotorDetail, {
    model, connected: true, workspaceTab: "control", externallyBusy: false,
    initialIdChange: null, onMotorIdChanged() {}, onDevicesChanged: async () => {}, onBusyChange() {},
  })); });
  t.after(() => { act(() => renderer.unmount()); });
  return {
    requests,
    get root() { return renderer.root; },
    async initialize() {
      act(() => { renderer.root.findAllByType("Input")[0].props.onChange({ target: { value: "0x05" } }); });
      const button = renderer.root.findAllByType("Button").find((node: any) => node.props.children === "Initialize motor");
      assert.ok(button && !button.props.disabled);
      await act(async () => { await button.props.onClick(); });
    },
  };
}

for (const model of [J4310, H3510]) {
  test(`${model} selection reaches initialization, summary and register catalog`, async (t: TestContext) => {
    const h = await mountDetail(t, model);
    assert.ok(h.root.findAllByType("Title").some((node: any) => node.props.children === model));
    await h.initialize();
    assert.equal(h.requests.length, 1);
    assert.equal(h.requests[0].model, model);
    assert.equal(h.requests[0].motor_id, 5);
    assert.equal(h.root.findByType("RegisterPanel").props.model, model);
    assert.ok(h.root.findAllByType("InputNumber").some((node: any) => node.props.max === 280 && node.props.min === -280),
      "The drive's live VMAX must replace UI defaults");
    const torqueStep = model === H3510 ? 0.005 : 0.05;
    assert.ok(h.root.findAllByType("InputNumber").some((node: any) => node.props.step === torqueStep));
    const dampingStep = model === H3510 ? 0.001 : 0.01;
    const dampingValue = model === H3510 ? 0.01 : 0.1;
    assert.ok(h.root.findAllByType("InputNumber").some((node: any) =>
      node.props.step === dampingStep && node.props.value === dampingValue));
    const send = h.root.findAllByType("Button").find((node: any) => node.props.children === "Send target");
    assert.equal(send.props.disabled, true, "Initialization must not enable motion");
  });
}

test("H3510 displays nonzero p_m as output angle, rather than an absent second encoder", async (t: TestContext) => {
  const h = await mountDetail(t, H3510);
  await h.initialize();
  const angle = h.root.findAllByType("DescriptionsItem")
    .find((node: any) => node.props.label === "Output-shaft single-turn angle");
  const values = angle.findAll((node: any) => typeof node.type === "function" && node.type.name === "TelemetryNumber");
  assert.ok(values.some((node: any) => Math.abs(node.props.value + 2.195) < 1e-6));
});

test("H3510 keeps missing precise positions unavailable", async (t: TestContext) => {
  const h = await mountDetail(t, H3510, null);
  await h.initialize();
  const angle = h.root.findAllByType("DescriptionsItem")
    .find((node: any) => node.props.label === "Output-shaft single-turn angle");
  const values = angle.findAll((node: any) => typeof node.type === "function" && node.type.name === "TelemetryNumber");
  assert.ok(values.length > 0);
  assert.ok(values.every((node: any) => node.props.value == null));
});

function deferred<T>() {
  let resolve!: (value: T) => void;
  const promise = new Promise<T>((yes) => { resolve = yes; });
  return { promise, resolve };
}

function register(address: number, name: string): DamiaoRegisterDefinition {
  return {
    address, name, label_zh: name, label_en: name, group: "motor", data_type: "Float32", writable: false,
    min: null, max: null, min_inclusive: false, max_inclusive: false,
    range: "—", unit: "", note_zh: "", note_en: "",
  };
}

test("register model changes reject a late catalog from the previous model", async (t: TestContext) => {
  const requests: DamiaoModel[] = [];
  const old = deferred<DamiaoRegisterDefinition[]>();
  const next = deferred<DamiaoRegisterDefinition[]>();
  const { antd } = presentation();
  const { DamiaoRegisterPanel } = loadSource("../src/components/DamiaoRegisterPanel.tsx", {
    antd, "../api": { api: { damiaoListRegisters(model: DamiaoModel) {
      requests.push(model);
      return model === J4310 ? old.promise : next.promise;
    } }, errMsg: String },
  });
  const common = { motorId: null, ready: false, busy: false, zh: false, runOperation() {}, onWrite() {} };
  let props: typeof common & { model: DamiaoModel } = { ...common, model: J4310 };
  const render = () => React.createElement(DamiaoRegisterPanel, props);
  let renderer: any;
  await act(async () => { renderer = create(render()); });
  t.after(() => { act(() => renderer.unmount()); });
  props = { ...props, model: H3510 };
  await act(async () => { renderer.update(render()); });
  assert.deepEqual(requests, [J4310, H3510]);
  await act(async () => { next.resolve([register(0x36, "m_off"), register(0x50, "p_m")]); });
  await act(async () => { old.resolve([register(0x38, "m_off"), register(0x3C, "VBus")]); });
  assert.deepEqual(renderer.root.findByType("Table").props.dataSource.map((entry: any) => entry.address), [0x36, 0x50]);
});
