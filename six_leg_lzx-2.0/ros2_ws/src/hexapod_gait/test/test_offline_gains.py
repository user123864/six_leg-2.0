"""Per-joint gain configuration validation and real bridge routing regression."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from joint_gains import load_joint_gains

NAMES = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
         for joint in ("coxa", "femur", "tibia")]
BRIDGE = None
DESCRIPTION = None


def configuration():
    return {"schema_version": 1,
            "gains": {name: {"kp": (48.0, 60.0, 72.0)[i % 3],
                             "kd": (1.2, 1.5, 1.8)[i % 3]}
                      for i, name in enumerate(NAMES)}}


class GainTests(unittest.TestCase):
    def load(self, data):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gains.json"
            path.write_text(json.dumps(data), encoding="utf-8")
            return load_joint_gains(path, NAMES)

    def test_named_order(self):
        data = configuration()
        data["gains"] = dict(reversed(list(data["gains"].items())))
        values = self.load(data)
        self.assertEqual(values[0], [48.0, 1.2])
        self.assertEqual(values[17], [72.0, 1.8])

    def test_invalid_values(self):
        for value in (-1, 501, float("nan"), float("inf"), True, "60"):
            data = configuration()
            data["gains"][NAMES[2]]["kp"] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.load(data)
        data = configuration()
        data["gains"][NAMES[0]]["kd"] = 5.01
        with self.assertRaises(ValueError):
            self.load(data)

    def test_missing_and_unknown_joints(self):
        data = configuration()
        del data["gains"][NAMES[0]]
        with self.assertRaises(ValueError):
            self.load(data)
        data["gains"]["unknown_joint"] = {"kp": 60, "kd": 1.5}
        with self.assertRaises(ValueError):
            self.load(data)

    def test_schema_and_fields(self):
        for version in (True, 2):
            data = configuration()
            data["schema_version"] = version
            with self.assertRaises(ValueError):
                self.load(data)
        data = configuration()
        data["gains"][NAMES[0]]["unexpected"] = 0
        with self.assertRaises(ValueError):
            self.load(data)

    def test_duplicate_keys(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "duplicate.json"
            path.write_text('{"schema_version":1,"gains":{},"gains":{}}')
            with self.assertRaises(ValueError):
                load_joint_gains(path, NAMES)

    def test_nonuniform_gains_in_mujoco(self):
        if BRIDGE is None:
            self.skipTest("bridge not provided")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gains.json"
            path.write_text(json.dumps(configuration()), encoding="utf-8")
            script = Path(__file__).resolve().parents[1] / "tools" / "validate_mujoco.py"
            subprocess.run([sys.executable, str(script), "--bridge", str(BRIDGE),
                            "--description", str(DESCRIPTION), "--scenario", "walk",
                            "--gains", str(path)], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--bridge", type=Path)
    parser.add_argument("--description", type=Path)
    args = parser.parse_args()
    BRIDGE, DESCRIPTION = args.bridge, args.description
    if BRIDGE is not None and DESCRIPTION is None:
        parser.error("--description is required with --bridge")
    unittest.main(argv=[sys.argv[0]])
