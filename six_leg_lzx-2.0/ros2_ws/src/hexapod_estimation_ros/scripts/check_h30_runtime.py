#!/usr/bin/env python3
"""Read-only preflight check for the H30 IMU on Jetson Nano.

Does not open the serial port and does not start any ROS node, so it is safe to
run before bringup. Uses only the Python standard library.

Usage:
    python3 check_h30_runtime.py [--workspace /absolute/path/to/ros2_ws]
"""

import argparse
import grp
import os
import platform
import struct
import subprocess
from pathlib import Path

MACHINES = {0x28: "ARM 32-bit", 0x3E: "x86-64", 0xB7: "AArch64"}
results = []


def report(level, label, detail):
    results.append((level, label, detail))
    print(f"[{level:4s}] {label}: {detail}")


def elf_machine(path):
    """Read e_machine from an ELF header (2 bytes at offset 18, little endian)."""
    with open(path, "rb") as handle:
        head = handle.read(20)
    if len(head) < 20 or head[:4] != b"\x7fELF":
        return None
    return struct.unpack_from("<H", head, 18)[0]


def main():
    parser = argparse.ArgumentParser()
    default_ws = next((str(parent) for parent in Path(__file__).resolve().parents
                       if (parent / "src/hexapod_estimation_ros/package.xml").is_file()), os.getcwd())
    parser.add_argument("--workspace", default=default_ws)
    parser.add_argument("--topic", action="store_true",
                        help="additionally try `ros2 topic echo --once /imu/data_raw`")
    args = parser.parse_args()
    ws = Path(args.workspace)

    machine = platform.machine()
    report("OK" if machine == "aarch64" else "WARN", "CPU architecture",
           f"{machine} (Jetson Nano should be aarch64)")

    dev = Path("/dev/wheeltec_IMU")
    if dev.exists():
        target = os.readlink(str(dev)) if dev.is_symlink() else str(dev)
        mode = oct(dev.stat().st_mode & 0o777)
        report("OK", "udev alias", f"{dev} -> {target}, mode {mode}")
    else:
        report("FAIL", "udev alias",
               "/dev/wheeltec_IMU missing: run sudo setup_udev.sh, then re-plug USB")

    rules = Path("/etc/udev/rules.d/99-wheeltec-h30.rules")
    report("OK" if rules.exists() else "WARN", "udev rules",
           str(rules) + ("" if rules.exists() else " (not installed)"))

    try:
        groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
        report("OK" if "dialout" in groups else "WARN", "dialout group",
               "member" if "dialout" in groups else "not a member; run: sudo usermod -aG dialout $USER")
    except (KeyError, OSError):
        report("WARN", "dialout group", "could not resolve groups")

    candidates = [
        ws / "src/yesense_std_ros2/src/serial/libserial.so",
        ws / "src/third_party/yesense_std_ros2/src/serial/libserial.so",
        ws / "install/serial/lib/libserial.so",
        Path("/usr/local/lib/libserial.so"),
        Path("/usr/lib/libserial.so"),
    ]
    found = False
    for path in candidates:
        if not path.exists():
            continue
        found = True
        code = elf_machine(path)
        name = MACHINES.get(code, f"unknown (0x{code:x})" if code else "not an ELF file")
        ok = code == (0xB7 if machine == "aarch64" else None) or (
            machine != "aarch64" and code == 0x3E)
        report("OK" if ok else "FAIL", "libserial.so", f"{path}: {name}")
        if not ok:
            report("WARN", "fix", "run build_serial_arm64.sh to rebuild for this CPU")
    if not found:
        archive = ws / "install/serial/lib/libserial.a"
        if archive.exists():
            report("OK", "serial library", str(archive) + " (built static dependency; validate executable below)")
        else:
            report("WARN", "serial library", "not found; build source dependencies first")

    for path in (
        ws / "install/hexapod_estimation_ros/lib/hexapod_estimation_ros/h30_imu_bridge",
        ws / "install/yesense_std_ros2/lib/yesense_std_ros2/yesense_node_publisher",
    ):
        if not path.exists():
            report("FAIL", "executable", str(path) + " missing")
            continue
        code = elf_machine(path)
        expected = {"aarch64": 0xB7, "x86_64": 0x3E}.get(machine)
        report("OK" if code == expected and expected is not None else "FAIL", "executable",
               str(path) + ": " + MACHINES.get(code, "unknown architecture"))

    report("OK" if os.environ.get("ROS_DISTRO") else "WARN", "ROS_DISTRO",
           os.environ.get("ROS_DISTRO", "unset; run: source /opt/ros/humble/setup.bash"))

    if args.topic:
        try:
            out = subprocess.run(
                ["ros2", "topic", "echo", "/imu/data_raw", "--once"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                universal_newlines=True, timeout=8, check=False)
            if out.returncode == 0 and "angular_velocity" in out.stdout:
                report("OK", "IMU topic", "/imu/data_raw delivers data")
            else:
                report("FAIL", "IMU topic", (out.stderr or out.stdout or "no data").strip()[:300])
        except (FileNotFoundError, subprocess.TimeoutExpired) as error:
            report("FAIL", "IMU topic", f"ros2 topic echo failed: {error}")

    failures = [label for level, label, _ in results if level == "FAIL"]
    print()
    if failures:
        print(f"PREFLIGHT FAILED: {', '.join(failures)}")
        return 1
    print("PREFLIGHT OK (no ROS node started). Next:")
    print("  source /opt/ros/humble/setup.bash && source", ws / "install/setup.bash")
    print("  ros2 launch hexapod_estimation_ros h30_imu.launch.py")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
