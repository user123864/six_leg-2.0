#!/usr/bin/env bash
# Read-only deployment inventory. No sudo, ROS launch, CAN I/O or motor commands.
set -u

section() { printf '\n--- %s ---\n' "$1"; }

section 'Device model and architecture'
if [ -r /proc/device-tree/model ]; then
    tr -d '\000' < /proc/device-tree/model
    printf '\n'
fi
uname -m
uname -r

section 'Operating system'
if [ -r /etc/os-release ]; then cat /etc/os-release; fi
if [ -r /etc/nv_tegra_release ]; then cat /etc/nv_tegra_release; fi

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
