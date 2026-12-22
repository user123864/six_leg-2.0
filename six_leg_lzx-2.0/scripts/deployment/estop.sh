#!/usr/bin/env bash
# One operator stop endpoint. Never sends CAN itself or arms a motor.
set -euo pipefail
image=${HEXAPOD_ESTOP_IMAGE:-${HEXAPOD_BENCH_IMAGE:-hexapod-platform:single-motor-20261204}}
container=hexapod-estop
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo -n docker); fi
case "${1:-}" in
    start)
        if "${docker_cmd[@]}" container inspect "$container" >/dev/null 2>&1; then
            "${docker_cmd[@]}" start "$container" >/dev/null
        else
            "${docker_cmd[@]}" run -d --init --restart unless-stopped --runtime=runc \
                --network host --ipc host --name "$container" --stop-signal SIGINT \
                -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-63}" \
                -e "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}" \
                "$image" ros2 run hexapod_bringup software_estop_node.py >/dev/null
        fi
        # Discovery is allowed to settle within the client's bounded timeout.
        operation=status
        ;;
    stop|disable-all|reset|status|require-released)
        operation=$1
        if [ "$operation" = disable-all ]; then operation=stop; fi
        ;;
    *) printf 'Usage: %s start | stop | disable-all | reset | status\n' "$0" >&2; exit 2;;
esac
"${docker_cmd[@]}" exec "$container" /opt/hexapod/dryrun_entrypoint.sh \
    ros2 run hexapod_bringup software_estop_cli.py "$operation"
