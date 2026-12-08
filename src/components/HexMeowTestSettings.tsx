import { useCallback, useEffect, useRef, useState } from "react";
import { Alert, Button, Card, InputNumber, Space, Typography } from "antd";
import { errMsg } from "../api";
import { RESERVED_NODE_IDS } from "../canProfile";
import { meowTestApi, type El05State } from "../el05Api";
import { fmtNum, nid2hex } from "../format";
import { useI18n } from "../i18n";

interface Props {
  state: El05State;
  motorId: number;
  locked: boolean;
  run: (operation: () => Promise<unknown>, success?: string) => Promise<void>;
  onPositionSaved: () => void;
  onIdSaved: (newId: number) => void;
}

export function HexMeowTestSettings({ state, motorId, locked, run, onPositionSaved, onIdSaved }: Props) {
  const { t, lang } = useI18n();
  const zh = lang === "zh";
  const [position, setPosition] = useState<number | null>(null);
  const [preset, setPreset] = useState<number | null>(0);
  const [newId, setNewId] = useState<number | null>(null);
  const autoRead = useRef(false);
  const stopped = !state.enabled && !state.streaming && !state.experiment.active && !state.gravity_compensation.active;
  const available = stopped && !locked;
  const faulted = !!(state.fault_bits || state.fault_code || state.warning_code);

  const readSettings = useCallback(async () => {
    const [stored, actual] = await Promise.allSettled([
      meowTestApi.readNodeId(motorId),
      meowTestApi.readPosition(motorId),
    ]);
    if (stored.status === "fulfilled") setNewId(stored.value);
    setPosition(actual.status === "fulfilled" ? actual.value : null);
    const errors = [stored, actual].flatMap(result => result.status === "rejected" ? [errMsg(result.reason)] : []);
    if (errors.length) throw new Error(errors.join("\n"));
  }, [motorId]);

  useEffect(() => {
    if (!available || autoRead.current) return;
    autoRead.current = true;
    void run(readSettings);
  }, [available, readSettings, run]);

  let idError: string | null = null;
  if (newId != null) {
    if (!Number.isInteger(newId) || newId < 1 || newId > 127) idError = t("settingsInvalidNodeId");
    else if (RESERVED_NODE_IDS.has(newId)) idError = t("settingsReservedNodeId");
    else if (newId === state.host_id) idError = zh ? "该节点号已由主机使用。" : "The host uses this node ID.";
    else if (newId !== motorId && state.devices.some(d => d.online && d.motor_id === newId)) idError = t("settingsNodeIdCollision");
  }

  return <Space direction="vertical" size={12} style={{ width: "100%", maxWidth: 720 }}>
    {!stopped && <Alert type="info" showIcon message={zh ? "请先停止电机，再读取或保存设置。" : "Stop the motor to read or save settings."} />}
    <Card size="small" title={zh ? "位置预设" : "Position preset"}>
      <Space wrap>
        <Typography.Text>{zh ? "当前绝对位置" : "Current absolute position"} <b>{fmtNum(position, 4)} rev</b></Typography.Text>
        <Button disabled={!available} onClick={() => void run(async () => {
          setPosition(null);
          setPosition(await meowTestApi.readPosition(motorId));
        })}>{t("readPos")}</Button>
      </Space>
      <div className="el05-target__fields">
        <label className="el05-field">{t("presetPos")}
          <InputNumber min={-0.5} max={0.5} step={0.01} value={preset} disabled={!available} onChange={setPreset} />
        </label>
        <Button type="primary" disabled={!available || faulted || preset == null || !Number.isFinite(preset) || Math.abs(preset) > 0.5}
          onClick={() => preset != null && void run(async () => {
            await meowTestApi.setPosition(motorId, preset);
            onPositionSaved();
          }, `${t("zeroDone")} · ${preset} rev`)}>{t("savePos")}</Button>
      </div>
      <Typography.Text type="secondary">{zh
        ? "将当前轴位置设为预设值。保存后，测试台会更新相对位置原点，请重新采集重力参考。"
        : "Assign the preset to the current shaft position. Saving resets the bench origin. Capture the gravity reference again before testing."}</Typography.Text>
    </Card>
    <Card size="small" title={zh ? "节点 ID" : "Node ID"}>
      <div className="el05-settings-row">
        <div className="el05-field">{t("settingsActiveNodeId")}<Typography.Text code>{nid2hex(motorId)}</Typography.Text></div>
        <label className="el05-field">{t("settingsStoredTargetNodeId")}
          <InputNumber min={1} max={127} step={1} value={newId} disabled={!available}
            status={idError ? "error" : undefined} onChange={setNewId} />
        </label>
        <Button type="primary" disabled={!available || newId == null || !!idError}
          onClick={() => newId != null && void run(async () => {
            await meowTestApi.saveNodeId(motorId, newId);
            onIdSaved(newId);
          })}>{zh ? "保存节点 ID" : "Save node ID"}</Button>
      </div>
      {idError && <Typography.Text type="danger" className="el05-description">{idError}</Typography.Text>}
      <Typography.Text type="secondary" className="el05-description">{zh
        ? "保存后，请将电机断电重启，再按新 ID 选择电机。"
        : "After saving, power-cycle the motor and select it at its new ID."}</Typography.Text>
    </Card>
  </Space>;
}
