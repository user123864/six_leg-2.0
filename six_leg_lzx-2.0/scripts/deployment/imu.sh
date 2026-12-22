#!/usr/bin/env bash
# Independent H30 acquisition. Does not start or restart a motor/CAN service.
set -euo pipefail
imu_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
imu_container=hexapod-imu
imu_image="${HEXAPOD_IMU_IMAGE:-hexapod-platform:whole-body-20261213-directions}"
imu_install="${HEXAPOD_IMU_INSTALL:-$imu_root/output/20261213-imu-codecheck/install}"
imu_device="${HEXAPOD_IMU_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029167-if00}"
imu_shell='source /opt/ros/humble/setup.bash && source /imu_ws/install/local_setup.bash'
case "${1:-status}" in
  start)
    [[ -c "$imu_device" ]] || { echo "IMU serial device missing: $imu_device" >&2; exit 1; }
    [[ -f "$imu_install/hexapod_estimation_ros/share/hexapod_estimation_ros/launch/h30_imu.launch.py" ]] || {
      echo "IMU workspace not built: $imu_install" >&2; exit 1;
    }
    if sudo -n docker inspect "$imu_container" >/dev/null 2>&1; then
      if [[ "$(sudo -n docker inspect -f '{{.State.Running}}' "$imu_container")" == true ]]; then
        echo 'IMU container already running; use read to verify data.'; exit 0
      fi
      sudo -n docker rm "$imu_container" >/dev/null
    fi
    if sudo -n fuser "$imu_device" >/dev/null 2>&1; then
      echo "IMU serial device is occupied; refusing a second driver." >&2; exit 1
    fi
    mkdir -p "$imu_root/logs/imu"
    sudo -n docker run -d --name "$imu_container" --runtime runc --init \
      --network host --ipc host --restart unless-stopped --stop-signal SIGINT --stop-timeout 10 \
      --device "$imu_device:/dev/hexapod_imu:rwm" \
      -e ROS_DOMAIN_ID=63 -e ROS_LOCALHOST_ONLY=1 -e ROS_LOG_DIR=/imu_logs \
      --log-opt max-size=10m --log-opt max-file=3 \
      -v "$imu_install:/imu_ws/install:ro" \
      -v "$imu_root/scripts/deployment/imu_read.py:/opt/hexapod/imu_read.py:ro" \
      -v "$imu_root/logs/imu:/imu_logs" \
      "$imu_image" bash -lc "$imu_shell && exec ros2 launch hexapod_estimation_ros h30_imu.launch.py serial_port:=/dev/hexapod_imu" >/dev/null
    echo 'IMU acquisition started; verify with: bash scripts/deployment/imu.sh read'
    ;;
  stop) sudo -n docker stop -t 10 "$imu_container" ;;
  restart) bash "$0" stop; bash "$0" start ;;
  status) sudo -n docker inspect "$imu_container" --format '{{.Name}} {{.State.Status}} {{.Config.Image}}' ;;
  logs) sudo -n docker logs --tail 40 "$imu_container" ;;
  read)
    sudo -n docker exec "$imu_container" bash -lc "$imu_shell && exec python3 -B /opt/hexapod/imu_read.py --seconds \"\$1\"" -- "${2:-5}"
    ;;
  *) echo 'Usage: imu.sh {start|stop|restart|status|logs|read [seconds]}' >&2; exit 2 ;;
esac
