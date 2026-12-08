import { useCallback, useEffect, useRef, useState } from "react";
import { Alert, App, Button, Card, Descriptions, Input, InputNumber, Segmented, Select, Space, Tag, Typography } from "antd";
import { errMsg } from "../api";
import { isGsUsbSpec, MEOW_TEST_BITRATE_OPTIONS } from "../canProfile";
import { meowTestApi, type El05State, type El05Target } from "../el05Api";
import { fmtNum, nid2hex, parseNid } from "../format";
import { useI18n } from "../i18n";
import { El05ExperimentPanel } from "./El05ExperimentPanel";
import { El05GravityPanel } from "./El05GravityPanel";
import { HexMeowTestSettings } from "./HexMeowTestSettings";
import "./El05MotorPanel.css";

type Tab = "bench" | "accuracy" | "gravity" | "manual" | "settings";
type MitTarget = Extract<El05Target, { kind: "Mit" }>;
const NEUTRAL: MitTarget = { kind: "Mit", position_rad: 0, velocity_rad_s: 0, torque_nm: 0, kp: 0, kd: 0 };

function benchNodeId(value: string): number {
  if (!/^(?:\d+|0x[0-9a-f]+)$/i.test(value.trim())) throw new Error(`Invalid node ID / 无效的节点号: ${value}`);
  return parseNid(value);
}

export function HexMeowTestPanel() {
  const { lang } = useI18n();
  const zh = lang === "zh";
  const tr = (cn: string, en: string) => zh ? cn : en;
  const { message } = App.useApp();
  const [iface, setIface] = useState(() => /linux/i.test(navigator.userAgent) ? "can0" : "gs_usb0");
  const [host, setHost] = useState("0x0A");
  const [dataBitrate, setDataBitrate] = useState(5_000_000);
  const [node, setNode] = useState("1");
  const [tab, setTab] = useState<Tab>("bench");
  const [state, setState] = useState<El05State | null>(null);
  const [busy, setBusy] = useState(false);
  const [benchBusy, setBenchBusy] = useState(false);
  const [stopping, setStopping] = useState(false);
  const [pollError, setPollError] = useState("");
  const [coordinates, setCoordinates] = useState(0);
  const [savedNodeId, setSavedNodeId] = useState<number | null>(null);
  const [target, setTarget] = useState(NEUTRAL);
  const stateRequest = useRef(0);
  const operationPending = useRef(false);
  const refresh = useCallback(async () => {
    const request = ++stateRequest.current;
    const next = await meowTestApi.getState();
    if (request === stateRequest.current) {
      setState(next);
      setPollError("");
    }
  }, []);

  useEffect(() => {
    let disposed = false;
    let timer: number | undefined;
    const poll = async () => {
      try { await refresh(); }
      catch (error) { if (!disposed) setPollError(errMsg(error)); }
      finally { if (!disposed) timer = window.setTimeout(poll, 100); }
    };
    void poll();
    return () => { disposed = true; stateRequest.current++; window.clearTimeout(timer); };
  }, [refresh]);

  const run = useCallback(async (operation: () => Promise<unknown>, success?: string) => {
    if (operationPending.current) return;
    operationPending.current = true;
    setBusy(true);
    try {
      await operation();
      await refresh();
      if (success) message.success(success);
    } catch (error) { message.error(errMsg(error)); }
    finally { operationPending.current = false; setBusy(false); }
  }, [message, refresh]);
  const stop = async () => {
    setStopping(true);
    try { await meowTestApi.stop(); await refresh(); }
    catch (error) { message.error(errMsg(error)); }
    finally { setStopping(false); }
  };
  const connected = !!state?.connected;
  const attached = !!state?.attached;
  const automatic = !!(state?.experiment.active || state?.gravity_compensation.active);
  const locked = busy || benchBusy || stopping || automatic;
  const faulted = !!(state?.fault_bits || state?.fault_code || state?.warning_code);
  const torqueLimit = state?.torque_limit_nm ?? 6;
  const select = (id: number) => run(async () => {
    const next = await meowTestApi.selectMotor(id);
    setSavedNodeId(null);
    setCoordinates(v => v + 1);
    setTarget({ ...NEUTRAL, position_rad: next.position_rad ?? 0 });
    setNode(String(id));
  });
  const fields: [keyof Omit<MitTarget, "kind">, string, number, number, number][] = [
    ["position_rad", tr("位置 (rad)", "Position (rad)"), -12.57, 12.57, 0.01],
    ["velocity_rad_s", tr("速度 (rad/s)", "Velocity (rad/s)"), -50, 50, 0.1],
    ["torque_nm", tr("前馈转矩 (Nm)", "Feedforward (Nm)"), -torqueLimit, torqueLimit, 0.05],
    ["kp", "Kp (Nm/rad)", 0, 500, 0.1], ["kd", "Kd (Nm·s/rad)", 0, 5, 0.01],
  ];

  return <div className="el05-panel">
    <Card size="small"><div className="el05-connection">
      <label className="el05-field">{tr("CAN 接口", "CAN interface")}<Input value={iface} disabled={connected || busy} onChange={e => setIface(e.target.value)} /></label>
      <label className="el05-field">{tr("主机节点号", "Host node ID")}<Input value={host} disabled={connected || busy} onChange={e => setHost(e.target.value)} style={{ width: 95 }} /></label>
      <label className="el05-field">{tr("CAN 速率", "CAN bitrate")}<Select value={dataBitrate} disabled={connected || busy} onChange={setDataBitrate}
        options={MEOW_TEST_BITRATE_OPTIONS} /></label>
      {connected ? <Button danger loading={busy} onClick={() => void run(meowTestApi.disconnect)}>{tr("停止并断开", "Stop & disconnect")}</Button>
        : <Button type="primary" disabled={!iface.trim()} loading={busy} onClick={() => void run(async () => {
          await meowTestApi.connect(iface.trim(), benchNodeId(host), dataBitrate);
          setSavedNodeId(null);
        })}>{tr("连接", "Connect")}</Button>}
      <Tag color={connected ? "green" : "default"}>{connected ? tr("已连接", "Connected") : tr("未连接", "Disconnected")}</Tag>
    </div>{!isGsUsbSpec(iface.trim()) && <Typography.Text type="secondary">{tr("使用 SocketCAN 时，请先在系统中配置相同的 CAN 速率。", "For SocketCAN, configure matching bitrates in the operating system first.")}</Typography.Text>}</Card>
    {pollError && <Alert type="error" showIcon message={pollError} />}
    <div className="el05-workspace">
      <aside className="el05-sidebar"><Card size="small" title={tr("CANopen 节点", "CANopen nodes")} extra={<Button size="small" disabled={!connected || locked} onClick={() => void run(meowTestApi.scan)}>{tr("刷新", "Refresh")}</Button>}>
        <Typography.Paragraph type="secondary">{tr("选择总线上观察到的节点，或输入待测电机的节点号。", "Select an observed node or enter the test motor’s node ID.")}</Typography.Paragraph>
        {state?.devices.map(device => <button key={device.motor_id} type="button" className={`el05-device${device.selected ? " el05-device--selected" : ""}`} disabled={locked} onClick={() => void select(device.motor_id)}>
          <span className="el05-device__title"><strong>{tr("节点", "Node")} {device.motor_id}</strong><code>{nid2hex(device.motor_id)}</code></span>
        </button>)}
        <label className="el05-field">{tr("电机节点号 (1–127)", "Motor node ID (1–127)")}<Input value={node} disabled={!connected || locked} onChange={e => setNode(e.target.value)} /></label>
        <Button disabled={!connected || locked} onClick={() => {
          try { void select(benchNodeId(node)); } catch (error) { message.error(errMsg(error)); }
        }}>{tr("选择电机", "Select motor")}</Button>
      </Card></aside>
      <section className="el05-detail"><Space direction="vertical" size={12} style={{ width: "100%" }}>
        <Card size="small"><div className="el05-summary"><Space wrap>
          <Typography.Text strong>{attached && state?.motor_id != null ? `${tr("电机", "Motor")} ${nid2hex(state.motor_id)}` : tr("请选择待测电机", "Select the test motor")}</Typography.Text>
          {attached && <Tag color={faulted ? "red" : state?.enabled ? "green" : undefined}>{faulted ? tr("故障", "Fault") : !state?.online ? tr("离线", "Offline") : state.enabled ? tr("已使能", "Enabled") : tr("已停止", "Stopped")}</Tag>}
        </Space><Button danger disabled={!attached} loading={stopping} onClick={() => void stop()}>{tr("停止电机", "Stop motor")}</Button></div>
          {attached && <Descriptions size="small" style={{ marginTop: 12 }} column={{ xs: 1, md: 3 }}>
            <Descriptions.Item label={tr("相对位置", "Relative position")}>{fmtNum(state?.unwrapped_position_rad)} rad</Descriptions.Item>
            <Descriptions.Item label={tr("位置差分速度", "Position-derived speed")}>{fmtNum(state?.velocity_rad_s)} rad/s</Descriptions.Item>
            <Descriptions.Item label={tr("驱动反馈转矩", "Drive torque")}>{fmtNum(state?.torque_nm)} Nm</Descriptions.Item>
            <Descriptions.Item label={tr("电机与驱动最高温度", "Max. motor/drive temperature")}>{fmtNum(state?.temperature_c, 1)} °C</Descriptions.Item>
            <Descriptions.Item label={tr("测试转矩上限", "Test torque limit")}>{fmtNum(state?.torque_limit_nm)} Nm</Descriptions.Item>
            <Descriptions.Item label={tr("反馈频率", "Feedback rate")}>{fmtNum(state?.feedback_rate_hz, 1)} Hz</Descriptions.Item>
          </Descriptions>}
        </Card>
        {state?.last_error && <Alert type="error" showIcon message={state.last_error} />}
        {faulted && <Alert type="error" showIcon message={state?.faults.join(" · ") || tr("驱动故障", "Drive fault")} action={<Button disabled={locked} onClick={() => void run(meowTestApi.clearFault)}>{tr("清除故障", "Clear fault")}</Button>} />}
        <Segmented block className="el05-workspace-tabs" value={tab} onChange={v => setTab(v as Tab)} options={[
          { value: "bench", label: tr("摆锤性能测试", "Pendulum tests") }, { value: "accuracy", label: tr("力矩准确度", "Torque accuracy") },
          { value: "gravity", label: tr("零重力保持", "Zero-gravity hold") }, { value: "manual", label: tr("手动控制", "Manual control") },
          { value: "settings", label: tr("设备设置", "Device settings") },
        ]} />
        <div hidden={tab !== "bench" && tab !== "accuracy"}><El05ExperimentPanel protocol="HexMeow" api={meowTestApi} state={state} zh={zh} busy={busy || stopping}
          coordinateRevision={coordinates} refresh={refresh} onWorkingChange={setBenchBusy} accuracyMode={tab === "accuracy"} onAccuracyModeChange={on => setTab(on ? "accuracy" : "bench")} /></div>
        <div hidden={tab !== "gravity"}><El05GravityPanel state={state} api={meowTestApi} zh={zh} busy={busy || benchBusy} stopping={stopping} run={run} stop={stop} /></div>
        {tab === "settings" && (attached && state?.online && state.motor_id != null
          ? <HexMeowTestSettings key={`${coordinates}-${state.motor_id}`} state={state} motorId={state.motor_id} locked={locked} run={run}
              onPositionSaved={() => { setCoordinates(v => v + 1); setTarget(NEUTRAL); }}
              onIdSaved={newId => { setSavedNodeId(newId); setNode(String(newId)); setTarget(NEUTRAL); }} />
          : connected && savedNodeId != null
            ? <Alert showIcon type="success" message={tr(`节点 ID ${nid2hex(savedNodeId)} 已保存。请将电机断电重启，再选择此 ID。`,
                `Node ID ${nid2hex(savedNodeId)} saved. Power-cycle the motor, then select this ID.`)} />
            : <Alert showIcon type="info" message={tr("请连接并选择一台在线电机。", "Connect and select an online motor.")} />)}
        {tab === "manual" && <Card size="small" title={tr("MIT 手动控制", "Manual MIT control")}>
          <div className="el05-target__fields">{fields.map(([key, label, min, max, step]) => <label className="el05-field" key={key}>{label}
            <InputNumber value={target[key]} disabled={locked} min={min} max={max} step={step} onChange={v => { if (v != null) setTarget(prev => ({ ...prev, [key]: v })); }} />
          </label>)}</div>
          <Space wrap style={{ marginTop: 12 }}>
            <Button disabled={!state?.online || state.enabled || faulted || locked} onClick={() => void run(meowTestApi.enable)}>{tr("使能", "Enable")}</Button>
            <Button type="primary" disabled={!state?.enabled || !state.online || faulted || locked} onClick={() => void run(() => meowTestApi.sendTarget(target, true))}>{tr("发送目标", "Send target")}</Button>
          </Space>
        </Card>}
      </Space></section>
    </div>
  </div>;
}
