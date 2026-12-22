#!/usr/bin/env bash
# Install the /dev/wheeltec_IMU udev alias on the Jetson Nano.
# Usage: sudo ./setup_udev.sh
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
  echo "[ERROR] Run with sudo: sudo ./setup_udev.sh" >&2
  exit 1
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RULES_SRC="$(cd "$HERE/.." && pwd)/rules/99-wheeltec-h30.rules"
if [[ ! -f "$RULES_SRC" ]]; then
  # Installed layout: lib/<package>/script -> share/<package>/rules.
  RULES_SRC="$(cd "$HERE/../.." && pwd)/share/hexapod_estimation_ros/rules/99-wheeltec-h30.rules"
fi
[[ -f "$RULES_SRC" ]] || { echo "[ERROR] Rule file missing: $RULES_SRC" >&2; exit 1; }
RULES_DST=/etc/udev/rules.d/99-wheeltec-h30.rules

cp "$RULES_SRC" "$RULES_DST"
udevadm control --reload-rules
# Apply on the next IMU reconnect; do not retrigger unrelated CAN devices.

echo "[OK] rules installed: $RULES_DST"
echo
echo "Now UNPLUG and RE-PLUG the H30 USB cable, then check:"
echo "  ls -l /dev/wheeltec_IMU"
echo "  lsusb | grep -i -E 'Qinheng|1a86|10c4'"
echo
echo "Rules match VID/PID only - no CH34xSerCfg / Serial String chip write needed."
echo "If /dev/wheeltec_IMU does not appear, check the real USB attributes:"
echo "  udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct|serial'"
echo "If another identical 1a86:55d4 device is plugged in, add"
echo "  ATTRS{serial}==\"<real value>\" to the matching line in $RULES_DST."
echo
echo "Make sure the account running ROS is in the dialout group:"
echo "  sudo usermod -aG dialout \$USER   # log out and back in"

if [[ -e /dev/wheeltec_IMU ]]; then
  ls -l /dev/wheeltec_IMU
else
  echo "[WARN] /dev/wheeltec_IMU not present yet - re-plug the device."
fi
