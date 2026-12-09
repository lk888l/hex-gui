#!/bin/sh
set -eu

RULE='# hexmeow-gui: allow non-root USB access to HPM Bootloader (34b7:beef)
SUBSYSTEM=="usb", ATTR{idVendor}=="34b7", ATTR{idProduct}=="beef", MODE="0666", TAG+="uaccess"'

if [ -d /etc/udev/rules.d ] && [ -w /etc/udev/rules.d ]; then
  TARGET=/etc/udev/rules.d/99-hexmeow-hpm-dfu.rules
else
  mkdir -p /run/udev/rules.d
  TARGET=/run/udev/rules.d/99-hexmeow-hpm-dfu.rules
fi

TMP="${TARGET}.tmp.$$"
printf '%s\n' "$RULE" > "$TMP"
chmod 0644 "$TMP"
mv -f "$TMP" "$TARGET"

if command -v udevadm >/dev/null 2>&1; then
  udevadm control --reload-rules
  udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=34b7 --attr-match=idProduct=beef || true
  udevadm settle --timeout=5 || true
fi

for dev in /sys/bus/usb/devices/*; do
  [ -f "$dev/idVendor" ] && [ -f "$dev/idProduct" ] || continue
  vid="$(tr 'A-Z' 'a-z' < "$dev/idVendor" 2>/dev/null || true)"
  pid="$(tr 'A-Z' 'a-z' < "$dev/idProduct" 2>/dev/null || true)"
  if [ "$vid" = "34b7" ] && [ "$pid" = "beef" ]; then
    bus="$(cat "$dev/busnum" 2>/dev/null || true)"
    num="$(cat "$dev/devnum" 2>/dev/null || true)"
    case "$bus:$num" in
      *[!0-9:]*) continue ;;
    esac
    if [ -n "$bus" ] && [ -n "$num" ]; then
      node="$(printf '/dev/bus/usb/%03d/%03d' "$bus" "$num")"
      [ -e "$node" ] && chmod 0666 "$node" || true
    fi
  fi
done
