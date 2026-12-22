#!/usr/bin/env bash
# Foreground MuJoCo analysis/replay only. Never launches hardware services.
set -euo pipefail
standup_project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
standup_python="${HEXAPOD_MUJOCO_PYTHON:-/home/lee/SpiderBot/.venv/bin/python}"
standup_tools="$standup_project/ros2_ws/src/hexapod_gait/tools"
standup_mode="${1:-help}"
if (( $# )); then shift; fi
case "$standup_mode" in
  view)
    standup_recording="${1:-$standup_project/output/simulation/20261206-zero-to-stand-collision-final/selected}"
    if (( $# )); then shift; fi
    exec "$standup_python" "$standup_tools/view_lift_torque.py" --recording "$standup_recording" "$@"
    ;;
  run|sweep)
    standup_output="$standup_project/output/simulation/standup-$(date +%Y%m%d-%H%M%S-%N)"
    if [[ "$standup_mode" == run ]]; then
      exec "$standup_python" "$standup_tools/analyze_standup.py" \
        --kp 20 20 20 --kd .5 .5 .5 --duration 12 --output "$standup_output" "$@"
    fi
    exec "$standup_python" "$standup_tools/analyze_standup.py" --output "$standup_output" "$@"
    ;;
  help|--help|-h)
    cat <<'HELP'
MuJoCo zero-joint prone-to-stand simulation (foreground, no hardware).
  bash sim_standup.sh view [recording-directory] [--speed 0.5]
  bash sim_standup.sh run [--kp 20 20 20] [--kd .5 .5 .5] [--duration 12]
  bash sim_standup.sh sweep
Kp/Kd order: coxa, femur, tibia. run/sweep create a new output directory.
Override Python with HEXAPOD_MUJOCO_PYTHON if needed.
HELP
    ;;
  *) printf 'Unknown mode: %s\n' "$standup_mode" >&2; exit 2 ;;
esac
