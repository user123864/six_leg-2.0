#!/usr/bin/env python3
"""Launch/check/stop each ROS graph in one environment (including local SHM)."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("all", "mujoco", "dry-run"), default="all")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = args.output_dir.resolve()
    root.mkdir(parents=True, exist_ok=True)
    workspace = Path(__file__).resolve().parents[3]
    environment = os.environ.copy()
    environment["ROS_LOG_DIR"] = str(root / "ros_logs")
    modes = ("mujoco", "dry-run") if args.mode == "all" else (args.mode,)
    results = []
    for mode in modes:
        directory = root / mode
        directory.mkdir(exist_ok=True)
        if mode == "mujoco":
            launch_command = ["ros2", "launch", "hexapod_sim", "mujoco.launch.py"]
            check_command = [sys.executable, str(workspace / "src/hexapod_sim/tools/check_mujoco_chain.py"),
                             "--output-dir", str(directory)]
        else:
            launch_command = ["ros2", "launch", "hexapod_bringup", "control.launch.py"]
            check_command = [sys.executable, str(workspace / "src/hexapod_bringup/test/check_dry_run_chain.py"),
                             "--output", str(directory / "result.json")]
        result = {"mode": mode, "launch_command": launch_command, "check_command": check_command,
                  "check_exit": None}
        with (directory / "launch.log").open("w") as launch_log, (directory / "check.log").open("w") as check_log:
            launch = subprocess.Popen(launch_command, cwd=workspace, env=environment,
                stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
            check = None
            try:
                # Catch immediate resource/package errors without pretending
                # that a client discovery timeout is a physics test failure.
                time.sleep(1)
                if launch.poll() is None:
                    check = subprocess.Popen(check_command, cwd=workspace, env=environment,
                        stdout=check_log, stderr=subprocess.STDOUT)
                    try:
                        result["check_exit"] = check.wait(timeout=60)
                    except subprocess.TimeoutExpired:
                        check.send_signal(signal.SIGINT)
                        try:
                            check.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            check.kill()
                            check.wait()
                        result["check_exit"] = 124
                else:
                    result["error"] = "Launch exited before the topic test could run"
                    (directory / "result.json").write_text(json.dumps({
                        "status": "not_run", "error": result["error"]}, indent=2)+"\n")
            finally:
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)  # launch forwards once to each child
                    try:
                        launch.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(launch.pid, signal.SIGKILL)
                        launch.wait()
                result["launch_exit"] = launch.returncode
        results.append(result)
        print(json.dumps(result), flush=True)
    (root / "commands.json").write_text(json.dumps(results, indent=2)+"\n")
    return 0 if all(r["check_exit"] == 0 and r["launch_exit"] == 0 for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
