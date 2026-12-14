import { useMemo, useState, type ReactNode } from "react";
import { Alert, Button, Card, Input, Tag } from "antd";
import ReactECharts from "echarts-for-react";
import { api } from "../api";
import { fmtHex, nid2hex } from "../format";
import { defaultHexImuSpec, HEX_IMU_STALE_MS, HEX_IMU_TREND_POINTS, parseHexImuNodeId, type AccelPoint } from "../hexImu";
import { normalizeQuaternion, quatToEuler, tiltCompensatedHeadingDeg } from "../hexImuMath";
import { useHexImuSession } from "../hexImuSession";
import { useI18n } from "../i18n";
import type { HexImuSnapshot } from "../types";
import { ImuViewer } from "./ImuViewer";
import "./HexImuPanel.css";

const AXES = ["X", "Y", "Z"] as const;
const showValue = (n: number, digits = 6) => Number.isFinite(n) ? String(Number(n.toPrecision(digits))) : "—";
const showAge = (ms: number | null) => ms == null ? "—" : `${ms} ms`;

function Fact({ label, children }: { label: string; children: ReactNode }) {
  return <div><dt>{label}</dt><dd>{children}</dd></div>;
}

function AccelTrend({ points, countLabel }: { points: AccelPoint[]; countLabel: string }) {
  const { lang } = useI18n();
  const zh = lang === "zh";
  const option = useMemo(() => ({
    animation: false,
    color: ["#ff6b6b", "#2ecc71", "#4f8cff"],
    textStyle: { color: "#9aa4b2" },
    legend: { data: AXES, textStyle: { color: "#9aa4b2" } },
    tooltip: { trigger: "axis" },
    grid: { left: 12, right: 22, top: 30, bottom: 34, containLabel: true },
    xAxis: { type: "value", scale: true, minInterval: 1, name: countLabel, nameLocation: "middle", nameGap: 25 },
    yAxis: { type: "value", name: "m/s²", scale: true, splitLine: { lineStyle: { color: "#303640" } } },
    // Plot observed samples only: don't interpolate across unread counts or outages.
    series: AXES.map((name, i) => ({
      name, type: "scatter", symbolSize: 5,
      data: points.map(({ count, accel }) => [count, Number.isFinite(accel[i]) ? accel[i] : null]),
    })),
  }), [points, countLabel]);
  return (
    <Card size="small" title={zh ? "加速度趋势 (m/s²)" : "Acceleration trend (m/s²)"}>
      <ReactECharts option={option} lazyUpdate style={{ height: 200 }} />
      <p className="hex-imu-hint">{zh
        ? `最多显示界面轮询到的 ${HEX_IMU_TREND_POINTS} 个样本。主机每收齐四个 TPDO 才计为一个样本，图中不对缺失样本插值。`
        : `Up to ${HEX_IMU_TREND_POINTS} polled samples. The host counts a sample only after receiving all four TPDOs; gaps are not interpolated.`}</p>
    </Card>
  );
}

function Measurements({ sample, scales }: {
  sample: NonNullable<HexImuSnapshot["sample"]>;
  scales: HexImuSnapshot["scales"];
}) {
  const { lang, t } = useI18n();
  const zh = lang === "zh";
  const q = normalizeQuaternion(sample.quaternion);
  const angles = q && quatToEuler(q);
  const heading = tiltCompensatedHeadingDeg(sample.mag, sample.accel);
  const rows = [
    [zh ? "角速度" : "Angular rate", "rad/s", sample.gyro, scales[0]],
    [zh ? "加速度" : "Acceleration", "m/s²", sample.accel, scales[1]],
    [zh ? "磁场" : "Magnetic field", "T", sample.mag, scales[2]],
  ] as const;
  return (
    <div className="hex-imu-details">
      <Card size="small" title={t("imuOrientation")}>
        {q ? <ImuViewer quaternion={q} /> : <Alert type="warning" showIcon message={zh
          ? "四元数无效，无法显示三维姿态和欧拉角。"
          : "The quaternion is invalid. The 3D attitude and Euler angles are unavailable."} />}
      </Card>
      <Card size="small" title={zh ? "姿态与传感器读数" : "Attitude and sensor readings"}>
        <dl className="hex-imu-facts">
          <Fact label={t("imuRoll")}>{angles ? `${angles.roll.toFixed(1)}°` : "—"}</Fact>
          <Fact label={t("imuPitch")}>{angles ? `${angles.pitch.toFixed(1)}°` : "—"}</Fact>
          <Fact label={zh ? "偏航角（四元数）" : "Yaw (quaternion)"}>{angles ? `${angles.yaw.toFixed(1)}°` : "—"}</Fact>
          <Fact label={zh ? "磁航向（倾斜补偿）" : "Magnetic heading (tilt-compensated)"}>
            {heading === null ? "—" : `${((Math.round(heading * 10) / 10) % 360).toFixed(1)}°`}
          </Fact>
        </dl>
        <p className="hex-imu-hint">{zh ? "磁北为 0°，顺时针增加。倾斜补偿以加速度估计重力方向。"
          : "0° is magnetic north, increasing clockwise. Tilt compensation uses acceleration to estimate gravity."}
          {heading === null && (zh ? " 无可用的重力方向或水平磁场。" : " No usable gravity direction or horizontal magnetic field.")}
        </p>
        <p>{t("imuQuaternion")} <code>[{sample.quaternion.map((v) => showValue(v)).join(", ")}]</code></p>
        <div style={{ overflowX: "auto" }}>
          <table>
            <caption>{zh ? "ROS SI 单位 · 各轴读数已换算" : "ROS SI units · axis values are already scaled"}</caption>
            <thead><tr>
              <th scope="col">{zh ? "传感器" : "Sensor"}</th>
              {AXES.map((axis) => <th scope="col" key={axis}>{axis}</th>)}
              <th scope="col">{zh ? "每原始计数的比例" : "Scale per raw count"}</th>
            </tr></thead>
            <tbody>{rows.map(([name, unit, values, scale]) => <tr key={name}>
              <th scope="row">{name} ({unit})</th>
              {values.map((v, i) => <td key={AXES[i]}>{showValue(v)}</td>)}
              <td>{showValue(scale, 9)}</td>
            </tr>)}</tbody>
          </table>
        </div>
      </Card>
    </div>
  );
}

export function HexImuPanel({ controlsLocked = false, onBusyChange }: {
  controlsLocked?: boolean;
  onBusyChange: (busy: boolean) => void;
}) {
  const { t, lang } = useI18n();
  const tr = (en: string, zh: string) => lang === "zh" ? zh : en;
  const countLabel = tr("Host sample count (all 4 TPDOs)", "主机采样计数（收齐 4 个 TPDO）");
  const [spec, setSpec] = useState(() => defaultHexImuSpec(navigator.userAgent));
  const [nodeText, setNodeText] = useState("0x10");
  const nid = parseHexImuNodeId(nodeText);
  const { connection, telemetry, sample, sampleAge, heartbeatAge, status, start, stop } = useHexImuSession(api, onBusyChange);
  const { snapshot, error } = telemetry;
  const { phase } = connection;
  const editable = phase === "disconnected" || phase === "startError";
  const canStart = !controlsLocked && editable && spec.trim() !== "" && nid !== null;
  const state = phase === "running" ? (error ? "readError" : status) : phase;
  const labels = {
    disconnected: t("disconnectedMsg"), starting: t("imuStarting"), stopping: tr("Stopping…", "停止中…"),
    awaiting: tr("Awaiting sample", "等待样本"), stale: tr("Stale sample", "样本已过期"), live: tr("Live", "实时"),
    startError: tr("Start failed", "启动失败"), stopError: tr("Stop failed", "停止失败"), readError: tr("Read failed", "读取失败"),
  };
  const failed = state === "readError" || state === "startError" || state === "stopError";
  const color = failed ? "error" : state === "live" ? "success" : state === "stale" ? "warning" : state === "disconnected" ? "default" : "processing";
  const help = state === "disconnected" ? tr("Start the stream to see measurements.", "启动数据流以查看测量值。")
    : state === "awaiting" ? tr("Listening for the first complete sample. A heartbeat alone is not a measurement.", "正在等待首个完整样本。仅收到心跳不代表已有测量值。")
    : state === "stale" ? tr(`No sample known to be fresh within ${HEX_IMU_STALE_MS} ms. Readings are hidden.`, `没有可确认在 ${HEX_IMU_STALE_MS} ms 内采集的样本，已隐藏读数。`)
    : null;
  return (
    <section className="hex-imu-panel" aria-label="hex_imu">
      <Card size="small" className="app-command-card" title={tr("Classic hex_imu", "经典版 hex_imu")}
        extra={<Tag role="status" color={color}>{labels[state]}</Tag>}>
        <form className="hex-imu-controls" onSubmit={(event) => {
          event.preventDefault();
          if (canStart) void start(spec.trim(), nid);
        }}>
          <label>{tr("CAN interface", "CAN 接口")}
            <Input value={spec} onChange={(e) => setSpec(e.target.value)} disabled={!editable || controlsLocked}
              spellCheck={false} autoComplete="off" placeholder="can2 / gs_usb0" aria-invalid={!spec.trim()} />
          </label>
          <label>{tr("Device node ID", "设备节点 ID")}
            <Input value={nodeText} onChange={(e) => setNodeText(e.target.value)} disabled={!editable || controlsLocked}
              spellCheck={false} autoComplete="off" placeholder="0x10 / 16" aria-invalid={nid === null}
              aria-describedby={nid === null ? "hex-imu-node-error" : undefined} />
          </label>
          {editable || phase === "starting" ? (
            <Button type="primary" htmlType="submit" disabled={!canStart} loading={phase === "starting"}>{tr("Start", "启动")}</Button>
          ) : (
            <Button htmlType="button" onClick={stop} disabled={controlsLocked || phase === "stopping"} loading={phase === "stopping"}>
              {phase === "stopError" ? tr("Close local monitor", "关闭本地监视器") : t("canStop")}
            </Button>
          )}
        </form>
        {!spec.trim() && <p className="hex-imu-hint hex-imu-invalid">{tr("Enter a CAN interface.", "请输入 CAN 接口。")}</p>}
        {nid === null && <p id="hex-imu-node-error" className="hex-imu-hint hex-imu-invalid">{tr(
          "Use 1–127 in decimal or 0x hex. IDs 100 and 101 (0x64, 0x65) are reserved.",
          "请输入 1–127 的十进制或 0x 十六进制数。100 和 101（0x64、0x65）为保留地址。",
        )}</p>}
        {help && <p className="hex-imu-hint">{help}</p>}
      </Card>
      {failed && <Alert type="error" showIcon message={labels[state]} description={
        connection.phase === "startError" ? connection.message
        : connection.phase === "stopError" ? `${connection.message} · ${tr(
                  "The local monitor may already be closed. Restoration of the node's NMT state is unconfirmed. Retrying only closes the local monitor; it does not replay NMT commands.",
                  "本地监视器可能已关闭，无法确认节点是否已恢复到原 NMT 状态。重试只关闭本地监视器，不会重发 NMT 命令。",
                )}`
        : error?.kind === "wrongNode" ? tr(`Received a snapshot for a different node (${nid2hex(error.node)}).`, `收到其他节点（${nid2hex(error.node)}）的快照。`)
        : error?.kind === "ipc" ? `${error.message} · ${tr("If readings do not resume, stop the monitor and start a new session.", "若读取仍未恢复，请停止监视器并重新启动会话。")}` : undefined
      } />}
      {snapshot && <Card size="small">
        <dl className="hex-imu-facts">
          <Fact label={tr("Node ID", "节点 ID")}>{nid2hex(snapshot.node_id)}</Fact>
          <Fact label={tr("Heartbeat", "心跳")}>{fmtHex(snapshot.heartbeat, 2)}</Fact>
          <Fact label={tr("Heartbeat age", "距上次心跳")}>{showAge(heartbeatAge)}</Fact>
          <Fact label={countLabel}>{snapshot.samples}</Fact>
          <Fact label={tr("Sample age", "距上次采样")}>{showAge(sampleAge)}</Fact>
        </dl>
      </Card>}
      {sample && snapshot && <>
        <Measurements sample={sample} scales={snapshot.scales} />
        <AccelTrend points={telemetry.trend} countLabel={countLabel} />
      </>}
    </section>
  );
}
