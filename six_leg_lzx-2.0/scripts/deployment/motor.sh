#!/usr/bin/env bash
# Use the deployed Humble image as a client for the Jetson host motor service.
set -euo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo docker)
fi

gateway=$("${docker_cmd[@]}" network inspect bridge --format '{{(index .IPAM.Config 0).Gateway}}')
if [ -z "$gateway" ]; then
    printf 'Cannot resolve the Jetson host address on Docker bridge.\n' >&2
    exit 1
fi

"${docker_cmd[@]}" run --rm --runtime=runc --network bridge \
    --mount "type=bind,src=$project_root/deploy/docker/jetson_joint.py,dst=/opt/jetson_joint.py,readonly" \
    hexapod-platform:dryrun python3 /opt/jetson_joint.py --host "$gateway" "$@"
