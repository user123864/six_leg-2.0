#!/usr/bin/env bash
# Install only. Starting or enabling this service is an explicit hardware handover.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
if [ "$EUID" -ne 0 ]; then printf 'Run with sudo to install the inactive service.\n' >&2; exit 1; fi
if systemctl is-active --quiet hexapod-can.service; then
    printf 'Stop hexapod-can.service before replacing its files.\n' >&2
    exit 1
fi
install -d /usr/local/lib/hexapod /etc/hexapod
install -m 644 "$root/scripts/deployment/can_service.py" "$root/scripts/deployment/check_slcan_mapping.py" /usr/local/lib/hexapod/
if [ ! -e /etc/hexapod/can.json ]; then
    install -m 644 "$root/deploy/systemd/can.jetson.json" /etc/hexapod/can.json
fi
python3 /usr/local/lib/hexapod/can_service.py --config /etc/hexapod/can.json --check
install -m 644 "$root/deploy/systemd/hexapod-can.service" /etc/systemd/system/
systemd-analyze verify /etc/systemd/system/hexapod-can.service
systemctl daemon-reload
printf 'Installed hexapod-can.service; it has not been started or enabled.\n'
