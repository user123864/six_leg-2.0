#!/usr/bin/env python3
"""Keep each simulator, gait node and acceptance client in one environment."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument("--output-dir", type=Path, required=True)
parser.add_argument("--cases", nargs="+", default=["nominal","velocity_loss","joint_loss","base_loss","ik_failure"])
args = parser.parse_args()
root = args.output_dir.resolve(); root.mkdir(parents=True,exist_ok=True)
workspace = Path(__file__).resolve().parents[3]
environment = os.environ.copy(); environment["ROS_LOG_DIR"] = str(root/"ros_logs")
results = []
for case in args.cases:
    directory = root/case; directory.mkdir(exist_ok=True)
    launch_command = ["ros2","launch","hexapod_gait_ros","mujoco_gait.launch.py"]
    # Healthy runs use the production input topics directly. Only feedback-loss
    # tests need a relay; stopping the recorder must not look like a live fault.
    if case == "joint_loss":
        launch_command.append("joint_states_topic:=/gait_test/joints")
    if case == "base_loss":
        launch_command.append("base_state_topic:=/gait_test/base")
    if case == "ik_failure":
        launch_command.append("enable_test_faults:=true")
    check_command = [sys.executable,str(Path(__file__).with_name("check_gait.py")),"--case",case,"--output-dir",str(directory)]
    with (directory/"launch.log").open("w") as log, (directory/"check.log").open("w") as check_log:
        launch = subprocess.Popen(launch_command,cwd=workspace,env=environment,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            time.sleep(1)
            try:
                check = subprocess.run(check_command,cwd=workspace,env=environment,
                    stdout=check_log,stderr=subprocess.STDOUT,timeout=60)
                code = check.returncode
            except subprocess.TimeoutExpired:
                code = 124
        finally:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try: launch.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid,signal.SIGKILL);launch.wait()
        item = {"case":case,"launch":launch_command,"check":check_command,"check_exit":code,"launch_exit":launch.returncode}
        results.append(item);print(json.dumps(item),flush=True)
    if code:
        break
(root/"commands.json").write_text(json.dumps(results,indent=2)+"\n")
sys.exit(0 if len(results)==len(args.cases) and all(r["check_exit"]==0 and r["launch_exit"]==0 for r in results) else 1)
