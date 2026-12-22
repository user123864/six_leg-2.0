#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
image=${HEXAPOD_SINGLE_MOTOR_IMAGE:-hexapod-platform:whole-body-20261213-directions}
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo -n docker); fi
case "${1:-}" in
 start)
  legacy_state=$(systemctl show hexapod.service -p ActiveState --value)
  if [ "$legacy_state" != inactive ]; then
   echo "旧 hexapod.service 状态为 $legacy_state，仍占用 CAN；Docker 控制后台未启动。" >&2
   echo '请先执行 sudo systemctl stop hexapod.service，再执行 sudo systemctl restart hexapod-can.service。' >&2
   exit 1
  fi
  if [ "$("${docker_cmd[@]}" inspect hexapod-physical --format '{{.State.Running}}' 2>/dev/null || true)" = true ]; then
   echo 'Stop hexapod-physical before selecting the single-motor CAN owner.' >&2;exit 1
  fi
  mkdir -p "$root/logs/20261204_single_motor" "$root/output/single-motor-run"
  python3 - "$root/config/coordinates-20261204/motors.bench.yaml" "$root/output/single-motor-run/can-mapping.json" <<'PY'
import json,sys
from pathlib import Path
import yaml
sys.path.insert(0,str(Path(sys.argv[1]).resolve().parents[2]/'scripts/deployment'))
from check_slcan_mapping import resolve_mapping
config=yaml.safe_load(Path(sys.argv[1]).read_text())
mapping=resolve_mapping({s:config['buses'][s]['expected_adapter_serial'] for s in ('left','right')})
path=Path(sys.argv[2]);temp=path.with_suffix('.tmp');temp.write_text(json.dumps(mapping));temp.replace(path)
PY
  if "${docker_cmd[@]}" inspect hexapod-single-motor >/dev/null 2>&1; then
   "${docker_cmd[@]}" start hexapod-single-motor >/dev/null
  else
   "${docker_cmd[@]}" run -d --init --restart unless-stopped --runtime=runc --network host --ipc host \
    --name hexapod-single-motor --stop-signal SIGINT -e ROS_DOMAIN_ID=63 -e ROS_LOCALHOST_ONLY=1 \
    --mount "type=bind,src=$root/config/coordinates-20261204,dst=/profile,readonly" \
    --mount "type=bind,src=$root/logs/20261204_single_motor,dst=/logs" \
    --mount "type=bind,src=$root/output/single-motor-run,dst=/run/hexapod" \
    "$image" python3 /opt/hexapod/scripts/deployment/single_motor_node.py --config /profile/motors.bench.yaml >/dev/null
  fi
  if ! python3 - "$root/scripts/deployment" <<'PY'
import sys,time
sys.path.insert(0,sys.argv[1])
from single_motor_client import request
deadline=time.monotonic()+20.;last='等待后台监听 127.0.0.1:8768'
while time.monotonic()<deadline:
    try:
        r=request('status');s=r['session'];rows=r['joints']
        fresh=sum(m['feedback_fresh'] for m in rows)
        if s['disable_confirmed'] and not s['active'] and fresh==18:
            print('控制后台已就绪：18/18 反馈新鲜、全部失能；软件急停'+('锁定' if s['estop'] else '已复位'))
            break
        last='phase=%s, reason=%s, fresh=%s/18, disable_confirmed=%s'%(s['phase'],s['reason'],fresh,s['disable_confirmed'])
    except (OSError,RuntimeError,ValueError) as error:last=str(error)
    time.sleep(.25)
else:
    print('控制后台未就绪：'+last,file=sys.stderr)
    sys.exit(1)
PY
  then
   "${docker_cmd[@]}" inspect hexapod-single-motor --format '容器状态={{.State.Status}} 重启次数={{.RestartCount}}' >&2
   "${docker_cmd[@]}" logs --tail 15 hexapod-single-motor >&2
   exit 1
  fi
  ;;
 restart)
  if "${docker_cmd[@]}" inspect hexapod-single-motor >/dev/null 2>&1; then
   "${docker_cmd[@]}" stop -t 5 hexapod-single-motor >/dev/null
  fi
  exec bash "${BASH_SOURCE[0]}" start
  ;;
 status|stop|reset)
  python3 "$root/scripts/deployment/single_motor_client.py" "$1"
  ;;
 *) echo 'Usage: single_motor.sh start | restart | status | stop | reset' >&2;exit 2;;
esac
