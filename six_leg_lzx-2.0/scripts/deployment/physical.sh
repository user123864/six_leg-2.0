#!/usr/bin/env bash
set -euo pipefail

project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
image=${HEXAPOD_PHYSICAL_IMAGE:-hexapod-platform:physical}
control_image=${HEXAPOD_CONTROL_IMAGE:-hexapod-platform:control}
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo docker)
fi

mode=${1:-help}
if [ "$mode" = bench ]; then
    image=${HEXAPOD_BENCH_IMAGE:-hexapod-platform:bench-20261204-software-estop}
fi
if [ "$mode" = build ] && [ "$#" -eq 1 ]; then
    "${docker_cmd[@]}" build \
        --build-arg "UBUNTU_PORTS_MIRROR=${UBUNTU_PORTS_MIRROR:-http://ports.ubuntu.com/ubuntu-ports}" \
        --build-arg "ROS2_APT_MIRROR=${ROS2_APT_MIRROR:-http://packages.ros.org/ros2/ubuntu}" \
        -f "$project_root/deploy/docker/Dockerfile.dryrun" -t "$control_image" "$project_root"
    "${docker_cmd[@]}" build --build-arg "CONTROL_IMAGE=$control_image" \
        -f "$project_root/deploy/docker/Dockerfile.physical" -t "$image" "$project_root"
    exit
fi
if ! { [ "$mode" = observe-raw ] && { [ "$#" -eq 1 ] || [ "$#" -eq 2 ]; }; } &&
   ! { [ "$mode" = observe ] && [ "$#" -eq 2 ]; } &&
   ! { [ "$mode" = bench ] && [ "$#" -eq 2 ]; } &&
   ! { [ "$mode" = run ] && [ "$#" -eq 3 ]; }; then
    printf 'Usage: %s build | observe-raw [MOTORS_YAML] | observe CALIBRATED_MOTORS_YAML | bench CALIBRATED_MOTORS_YAML | run CALIBRATED_MOTORS_YAML GAINS_JSON\n' "$0" >&2
    exit 2
fi

if [ "$mode" = run ] || [ "$mode" = bench ]; then
    if [ "$("${docker_cmd[@]}" inspect hexapod-single-motor --format '{{.State.Running}}' 2>/dev/null || true)" = true ]; then
        printf 'Stop the single-motor CAN owner before starting another physical controller.\n' >&2
        exit 1
    fi
    # The legacy service manages the adapters today and also sends motor commands.
    # Its replacement CAN setup must be running before using the physical backend.
    legacy_state=$(systemctl show hexapod.service -p ActiveState --value)
    if [ "$legacy_state" != inactive ]; then
        printf 'The legacy hexapod.service must be inactive before starting the physical container.\n' >&2
        exit 1
    fi
    # A live operator-controlled source replaces the previously required GPIO input.
    # Releasing this latch does not activate hardware or arm a motion session.
    bash "$project_root/scripts/deployment/estop.sh" require-released
fi

working_config=$(mktemp -d)
trap 'rm -f -- "$working_config/input.yaml" "$working_config/motors.yaml" "$working_config/gains.json"; rmdir -- "$working_config"' EXIT
if [ "$mode" = observe-raw ] && [ "$#" -eq 1 ]; then
    cp -- "$project_root/ros2_ws/src/hexapod_can/config/motors.yaml" "$working_config/input.yaml"
else
    cp -- "$2" "$working_config/input.yaml"
fi

serials=$(python3 - "$working_config/input.yaml" "$mode" <<'PY'
import sys
import yaml

with open(sys.argv[1]) as stream:
    config = yaml.safe_load(stream)
profile = config.get('profile', {})
allowed = profile.get('allowed_control_modes')
if allowed is not None and sys.argv[2] not in allowed:
    sys.exit('This profile does not permit ' + sys.argv[2] + '; validate the corresponding physical motion first.')
if sys.argv[2] == 'bench' and profile.get('coordinate_alignment_confirmed') is not True:
    sys.exit('Bench mode requires explicitly confirmed URDF alignment.')
if sys.argv[2] != 'observe-raw' and profile.get('source') == 'legacy_import' and \
        profile.get('coordinate_alignment_confirmed') is not True:
    sys.exit('Legacy motor coordinates are not yet aligned to URDF; use observe-raw for passive inspection.')
if len(config['motors']) != 18 or (sys.argv[2] != 'observe-raw' and
        any(not motor.get('calibration') for motor in config['motors'])):
    sys.exit('The physical profile must contain calibration for all 18 joints.')
for side in ('left', 'right'):
    serial = config['buses'][side]['expected_adapter_serial']
    if not isinstance(serial, str) or not serial or any(c.isspace() for c in serial):
        sys.exit('Invalid USB adapter serial for ' + side)
    print(serial)
PY
)
mapfile -t expected_serials <<< "$serials"
mapping=$(python3 "$project_root/scripts/deployment/check_slcan_mapping.py" \
    --left-serial "${expected_serials[0]}" --right-serial "${expected_serials[1]}")
interfaces=$(python3 - "$working_config/input.yaml" "$working_config/motors.yaml" "$mapping" <<'PY'
import json
import sys
import yaml

with open(sys.argv[1]) as stream:
    config = yaml.safe_load(stream)
mapping = json.loads(sys.argv[3])
for side in ('left', 'right'):
    adapter = mapping[side]
    if not adapter['up'] or adapter['mtu'] != 16:
        sys.exit(side + ' must be up and expose the 16-byte SLCAN host frame.')
    # This deployment uses the DaMiao firmware's vendor-specific CAN FD 5 Mbps code.
    if adapter['speed_selector'] != '8':
        sys.exit(side + ' must be configured with the DaMiao CAN FD selector -s8.')
    config['buses'][side]['interface'] = adapter['interface']
    print(adapter['interface'])
with open(sys.argv[2], 'w') as stream:
    yaml.safe_dump(config, stream)
PY
)
mapfile -t can_interfaces <<< "$interfaces"
printf 'Verified CAN mapping: left=%s right=%s\n' "${can_interfaces[0]}" "${can_interfaces[1]}"

if [ "$mode" = observe ] || [ "$mode" = observe-raw ]; then
    can_mode=read_only
    if [ "$mode" = observe-raw ]; then can_mode=raw_observe; fi
    launch=(ros2 launch hexapod_bringup control.launch.py hardware_dry_run:=false "hardware_can_mode:=$can_mode"
        hardware_motor_config:=/run/hexapod/motors.yaml
        "hardware_left_can_interface:=${can_interfaces[0]}" "hardware_right_can_interface:=${can_interfaces[1]}")
elif [ "$mode" = bench ]; then
    launch=(ros2 launch hexapod_bringup bench.launch.py
        motor_config:=/run/hexapod/motors.yaml
        "joint:=${HEXAPOD_BENCH_JOINT:-lf_coxa_joint}"
        "left_can_interface:=${can_interfaces[0]}" "right_can_interface:=${can_interfaces[1]}")
else
    cp -- "$3" "$working_config/gains.json"
    launch=(ros2 launch hexapod_gait_ros physical_gait.launch.py
        motor_config:=/run/hexapod/motors.yaml gains_file:=/run/hexapod/gains.json
        "left_can_interface:=${can_interfaces[0]}" "right_can_interface:=${can_interfaces[1]}")
fi

"${docker_cmd[@]}" run --rm --init --stop-signal SIGINT --runtime=runc --network host --ipc host \
    --name hexapod-physical \
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-63}" -e "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}" \
    --mount "type=bind,src=$working_config,dst=/run/hexapod,readonly" \
    "$image" "${launch[@]}"
