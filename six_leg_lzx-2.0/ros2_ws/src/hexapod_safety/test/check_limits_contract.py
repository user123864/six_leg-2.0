"""Compare compiled safety defaults against the canonical URDF source."""

import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--executable", required=True)
    parser.add_argument("--urdf", type=Path, required=True)
    args = parser.parse_args()
    output = subprocess.run([args.executable, "--limits"], check=True,
                            capture_output=True, text=True)
    limits = json.loads(output.stdout)
    # All 18 actuated joints are explicit in the canonical Xacro source.
    root = ET.parse(args.urdf).getroot()
    joints = [joint for joint in root.findall("joint") if joint.get("type") == "revolute"]
    assert len(joints) == len(limits) == 18, "expected exactly 18 joint limits"
    for joint, (name, lower, upper, velocity, effort) in zip(joints, limits):
        assert joint.attrib["name"] == name, "safety joint order differs from URDF"
        expected = joint.find("limit").attrib
        for key, value in (("lower", lower), ("upper", upper),
                           ("velocity", velocity), ("effort", effort)):
            assert abs(float(expected[key]) - value) < 1e-9, f"{name} {key} differs from URDF"
    print("Safety limits match all 18 canonical URDF joints")


if __name__ == "__main__":
    main()
