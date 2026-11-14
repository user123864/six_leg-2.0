#!/usr/bin/env python3
"""Expand the installed description, then exercise the real C++ plugin."""
from pathlib import Path
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
import xacro

with tempfile.TemporaryDirectory(prefix="hexapod-mujoco-test-") as directory:
    source = Path(get_package_share_directory("hexapod_description")) / "urdf/hexapod.urdf.xacro"
    urdf = Path(directory) / "hexapod.urdf"
    urdf.write_text(xacro.process_file(str(source), mappings={
        "hardware_plugin": "hexapod_sim/MujocoSystemHardware"}).toxml())
    subprocess.run([sys.argv[1], str(urdf)], check=True)
