#!/usr/bin/env bash
# Isolated CPU/ROS command-loopback deployment. Never enables a physical backend.
set -euo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
image=hexapod-platform:dryrun
container=hexapod-platform-dryrun
label_key=hexapod.platform.backend
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo docker)
fi
operation=${1:-help}
case "$operation" in
    build)
        cd "$project_root"
        "${docker_cmd[@]}" build -f deploy/docker/Dockerfile.dryrun -t "$image" .
        ;;
    check)
        output="$project_root/logs/deployment/check_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$output"
        "${docker_cmd[@]}" run --rm --runtime=runc --network bridge \
            --label "$label_key=dry_run" -v "$output:/logs" \
            "$image" /opt/hexapod/dryrun_smoke.sh
        printf 'Check report: %s/dryrun_check.json\n' "$output"
        ;;
    start)
        if "${docker_cmd[@]}" container inspect "$container" >/dev/null 2>&1; then
            printf 'Container already exists; inspect its status before stopping it.\n' >&2
            exit 1
        fi
        output="$project_root/logs/deployment/session_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$output"
        "${docker_cmd[@]}" run -d --init --stop-signal SIGINT --runtime=runc --network bridge \
            --name "$container" --label "$label_key=dry_run" \
            -v "$output:/logs" "$image"
        printf 'Backend: dry_run (command loopback). Logs: %s\n' "$output"
        ;;
    status|logs|stop|snapshot)
        if [ "$operation" = snapshot ]; then
            existing=$("${docker_cmd[@]}" ps -a --filter "name=^/$container$" --format '{{.Names}}')
            if [ -z "$existing" ]; then
                printf '%s\n' '{"backend":"dry_run","container_state":"missing","ready":false,"controllers":{},"joints":[],"error":null}'
                exit 0
            fi
        fi
        actual=$("${docker_cmd[@]}" inspect --format '{{index .Config.Labels "hexapod.platform.backend"}}' "$container")
        if [ "$actual" != dry_run ]; then
            printf 'Container ownership/backend label mismatch; refusing operation.\n' >&2
            exit 1
        fi
        case "$operation" in
            status) "${docker_cmd[@]}" inspect --format '{{.Name}} {{.State.Status}}' "$container" ;;
            logs) "${docker_cmd[@]}" logs --tail 100 "$container" ;;
            snapshot)
                state=$("${docker_cmd[@]}" inspect --format '{{.State.Status}}' "$container")
                if [ "$state" != running ] || ! "${docker_cmd[@]}" logs "$container" 2>&1 | grep -F 'HEXAPOD_CONTROLLERS_READY' >/dev/null; then
                    printf '{"backend":"dry_run","container_state":"%s","ready":false,"controllers":{},"joints":[],"error":null}\n' "$state"
                    exit 0
                fi
                "${docker_cmd[@]}" exec -i "$container" /opt/hexapod/dryrun_entrypoint.sh \
                    python3 - < "$project_root/deploy/docker/read_dryrun_state.py"
                ;;
            stop)
                "${docker_cmd[@]}" stop --time 20 "$container"
                "${docker_cmd[@]}" rm "$container"
                ;;
        esac
        ;;
    *) printf 'Usage: bash scripts/deployment/dryrun.sh {build|check|start|status|logs|stop|snapshot}\n' ;;
esac
