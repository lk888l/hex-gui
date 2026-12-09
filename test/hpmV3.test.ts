import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";
import { hpmCanCaptureOptions, isUsbPermissionError } from "../src/hpmV3.ts";

const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const fields = { spec: " can0 ", unconfigured: false, node: "31", assignedNode: "32", vendor: "0x6865786D", product: "0x45564B33", uid: "" };

test("configured HPM capture targets one node without requesting LSS writes", () => {
  const o = hpmCanCaptureOptions(fields);
  assert.equal(o.nodeId, 31); assert.equal(o.assignNodeId, null); assert.equal(o.spec, "can0");
});
test("unconfigured HPM capture requires an explicit usable address and known LSS identity", () => {
  const o = hpmCanCaptureOptions({ ...fields, unconfigured: true });
  assert.equal(o.nodeId, null); assert.equal(o.assignNodeId, 32); assert.equal(o.vendor, 0x6865786D); assert.equal(o.product, 0x45564B33);
  for (const id of ["0", "128", "100", "101", "1.5", ""]) assert.throws(() => hpmCanCaptureOptions({ ...fields, unconfigured: true, assignedNode: id }));
  for (const vendor of ["", "-1", "0x100000000", "garbage"]) assert.throws(() => hpmCanCaptureOptions({ ...fields, unconfigured: true, vendor }));
});
test("capture rejects invalid interface, address, and truncated target UID", () => {
  assert.throws(() => hpmCanCaptureOptions({ ...fields, spec: " " }));
  assert.throws(() => hpmCanCaptureOptions({ ...fields, node: "0" }));
  assert.throws(() => hpmCanCaptureOptions({ ...fields, uid: "0102" }));
  assert.equal(hpmCanCaptureOptions({ ...fields, uid: "01".repeat(16) }).uid, "01".repeat(16));
});

test("detects Linux USB DFU permission errors without matching unrelated USB failures", () => {
  assert.equal(isUsbPermissionError("USB error: open failed: Permission denied (os error 13)"), true);
  assert.equal(isUsbPermissionError("claim interface 0 failed: EACCES; on Linux install the 34b7:beef udev rule"), true);
  assert.equal(isUsbPermissionError("HPM USB bootloader 34B7:BEEF was not found"), false);
  assert.equal(isUsbPermissionError("USB deadline expired"), false);
});

test("HPM USB DFU exposes Linux system authorization commands and triggers only in USB mode", async () => {
  const api = await readFile(path.join(repoRoot, "src/dfuApi.ts"), "utf8");
  const ui = await readFile(path.join(repoRoot, "src/components/HpmDfuFlow.tsx"), "utf8");

  assert.match(api, /usbPermissionStatus:\s*\(\)\s*=>\s*invoke<HpmUsbPermissionStatus>\("hpm_dfu_usb_permission_status"\)/);
  assert.match(api, /authorizeUsb:\s*\(\)\s*=>\s*invoke<HpmUsbAuthorizationResult>\("hpm_dfu_authorize_usb"\)/);
  assert.match(ui, /if \(mode !== "usb"\) return;[\s\S]*?hpmDfuApi\.usbPermissionStatus\(\)/);
  assert.match(ui, /status\.platform_requires_check && !status\.authorized && status\.pkexec_available[\s\S]*?requestUsbAuthorization\(\)/);
});
