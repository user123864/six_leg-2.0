#!/usr/bin/env bash
# Read-only deployment inventory. Sends no CAN frames or motor commands.
set -u

section() { printf '\n--- %s ---\n' "$1"; }

section 'Device model and architecture'
hostname
if [ -r /proc/device-tree/model ]; then
    tr -d '\000' < /proc/device-tree/model
    printf '\n'
fi
uname -m
uname -r

section 'Operating system'
if [ -r /etc/os-release ]; then cat /etc/os-release; fi
if [ -r /etc/nv_tegra_release ]; then cat /etc/nv_tegra_release; fi

section 'SocketCAN interfaces, counters and adapter identities'
can_interfaces_found=false
for device_type in /sys/class/net/*/type; do
    # ARPHRD_CAN is 280. SocketCAN exposes both classical CAN and CAN FD here.
    [ -r "$device_type" ] && [ "$(cat "$device_type")" = 280 ] || continue
    can_interfaces_found=true
    interface_dir=${device_type%/type}
    interface=${interface_dir##*/}
    if command -v ip >/dev/null 2>&1; then
        ip -details -statistics link show dev "$interface" 2>&1 || true
    else
        printf 'ip is not on PATH\n'
    fi
    printf '%s\tsysfs=%s\n' "$interface" "$(readlink -e "$interface_dir")"
    device=$(readlink -e "$interface_dir/device" 2>/dev/null) || device=''
    serial=''
    # A USB interface may expose the serial number on its parent USB device.
    while [[ "$device" == /sys/devices/* ]]; do
        if [ -r "$device/serial" ]; then
            serial=$(cat "$device/serial")
            break
        fi
        device=${device%/*}
    done
    printf '%s\tadapter_serial=%s\n' "$interface" "${serial:-unavailable}"
done
if [ "$can_interfaces_found" = false ]; then
    printf 'No CAN network interfaces found in sysfs\n'
fi

section 'Hexapod control and CAN health services'
if command -v systemctl >/dev/null 2>&1; then
    systemctl --no-pager show hexapod.service hexapod-can-health.service \
        -p Id -p LoadState -p ActiveState -p SubState -p MainPID -p FragmentPath 2>&1 || true
else
    printf 'systemctl is not on PATH\n'
fi

section 'Resources'
if command -v free >/dev/null 2>&1; then free -h; fi
df -h / "$HOME"

section 'Python and build tools'
for tool in python3 cmake g++ colcon ros2; do
    command -v "$tool" || true
done
if command -v python3 >/dev/null 2>&1; then python3 --version; fi

section 'Installed ROS prefixes (no setup script is sourced)'
if [ -d /opt/ros ]; then
    for prefix in /opt/ros/*; do
        [ -d "$prefix" ] && printf '%s\n' "$prefix"
    done
else
    printf '/opt/ros is absent\n'
fi

section 'Relevant installed packages'
if command -v dpkg-query >/dev/null 2>&1; then
    dpkg-query -W -f='${binary:Package}\t${Version}\n' \
        'nvidia-l4t-core' 'nvidia-jetpack' 'docker.io' 'docker-ce' \
        'ros-*-ros-base' 'ros-*-controller-manager' 2>/dev/null || true
fi

section 'Docker (read-only queries, no container start)'
if command -v docker >/dev/null 2>&1; then
    if command -v timeout >/dev/null 2>&1; then
        timeout 8 docker version 2>&1 || true
        timeout 8 docker ps --format '{{.Names}}\t{{.Image}}\t{{.Status}}' 2>&1 || true
    else
        printf 'Docker found; query skipped because timeout is unavailable\n'
    fi
else
    printf 'docker is not on PATH\n'
fi

section 'Result'
printf 'Read-only inventory finished. No hardware control program was started.\n'
