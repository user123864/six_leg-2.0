#!/usr/bin/env bash
set -e
mkdir -p /logs
ros2 launch hexapod_bringup control.launch.py hardware_dry_run:=true > /logs/bringup.log 2>&1 &
bringup_pid=$!
cleanup() {
    if kill -0 "$bringup_pid" 2>/dev/null; then
        kill -TERM "$bringup_pid" 2>/dev/null || true
        for attempt in {1..50}; do
            if ! kill -0 "$bringup_pid" 2>/dev/null; then break; fi
            sleep 0.2
        done
        if kill -0 "$bringup_pid" 2>/dev/null; then
            kill -KILL "$bringup_pid" 2>/dev/null || true
        fi
        wait "$bringup_pid" || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# The launch event is emitted only after the single spawner exits successfully.
# Avoid competing with controller initialization using extra service queries.
ready=false
for attempt in {1..300}; do
    if grep -q 'HEXAPOD_CONTROLLERS_READY' /logs/bringup.log; then
        ready=true
        break
    fi
    if ! kill -0 "$bringup_pid" 2>/dev/null; then
        printf 'Bringup exited before controller initialization completed.\n' >&2
        exit 1
    fi
    sleep 0.2
done
if [ "$ready" != true ]; then
    printf 'Controller initialization did not complete within the startup budget.\n' >&2
    exit 1
fi
python3 /opt/hexapod/check_dryrun.py --output /logs/dryrun_check.json
