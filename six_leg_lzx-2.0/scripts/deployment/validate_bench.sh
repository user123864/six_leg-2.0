#!/usr/bin/env bash
# Isolated software acceptance only. Does not mount devices or host networking.
set -uo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
image=${HEXAPOD_BENCH_IMAGE:-hexapod-platform:bench-20261204-software-estop}
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo -n docker); fi
failed=0
run_dir=${HEXAPOD_BENCH_LOG_DIR:-$project_root/logs/bench-acceptance}
for scenario in software-estop bench controller gait dryrun; do
    output="$run_dir/$scenario"
    mkdir -p "$output"
    case "$scenario" in
        software-estop) command=(python3 /checks/check_software_estop.py --output /logs/result.json);;
        bench) command=(python3 /checks/check_bench.py --output /logs/result.json);;
        controller) command=(python3 /checks/check_bench_controller.py --output /logs/result.json);;
        gait) command=(python3 /checks/check_physical_gait.py --output /logs/result.json);;
        dryrun) command=(bash /opt/hexapod/dryrun_smoke.sh);;
    esac
    "${docker_cmd[@]}" run --rm --runtime=runc --network none \
        -e ROS_DOMAIN_ID=187 -e ROS_LOCALHOST_ONLY=1 \
        --mount "type=bind,src=$output,dst=/logs" \
        --mount "type=bind,src=$project_root/deploy/docker,dst=/checks,readonly" \
        "$image" "${command[@]}" > "$output/run.log" 2>&1
    result=$?
    echo "$result" > "$output/exit-code"
    if [ "$result" -ne 0 ]; then failed=1; fi
done
exit "$failed"
