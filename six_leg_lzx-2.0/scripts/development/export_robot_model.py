#!/usr/bin/env python3
"""Export the canonical Xacro and existing MJCF as a relocatable model bundle."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET


PROJECT = Path(__file__).resolve().parents[2]
DESCRIPTION = PROJECT / "ros2_ws/src/hexapod_description"
PREFIX = "package://hexapod_description/meshes/"


def export(output, validate_mujoco=False):
    import xacro

    output = output.resolve()
    if output.exists():
        raise ValueError(f"Output already exists; choose a new directory: {output}")
    source = DESCRIPTION / "urdf/hexapod.urdf.xacro"
    # Override $(find hexapod_can) so exporting needs Xacro, but no ROS install.
    document = xacro.process_file(str(source), mappings={
        "hardware_motor_config": str(PROJECT / "ros2_ws/src/hexapod_can/config/motors.yaml"),
    })
    robot = ET.fromstring(document.toxml())
    for control in robot.findall("ros2_control"):
        robot.remove(control)
    joints = [j.get("name") for j in robot.findall("joint") if j.get("type") == "revolute"]
    expected = [f"{leg}_{joint}_joint" for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
                for joint in ("coxa", "femur", "tibia")]
    if joints != expected:
        raise ValueError("Canonical 18-joint order changed")
    mesh_names = set()
    for mesh in robot.iter("mesh"):
        filename = mesh.get("filename", "")
        if not filename.startswith(PREFIX):
            raise ValueError(f"Unexpected mesh URI: {filename}")
        name = filename[len(PREFIX):]
        if Path(name).name != name or not (DESCRIPTION / "meshes" / name).is_file():
            raise ValueError(f"Missing or invalid mesh: {filename}")
        mesh.set("filename", f"meshes/{name}")
        mesh_names.add(name)
    if len(mesh_names) != 19:
        raise ValueError("Expected 19 robot meshes")
    xml = ET.tostring(robot, encoding="unicode")
    if "$(" in xml or "${" in xml or "http://www.ros.org/wiki/xacro" in xml:
        raise ValueError("Unexpanded Xacro in exported model")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".hexapod-export-", dir=output.parent) as temporary:
        bundle = Path(temporary) / "model"
        bundle.mkdir()
        shutil.copytree(DESCRIPTION / "meshes", bundle / "meshes")
        (bundle / "mujoco").mkdir()
        shutil.copy2(DESCRIPTION / "mujoco/hexapod_dynamic.xml", bundle / "mujoco/hexapod_dynamic.xml")
        ET.indent(robot)
        ET.ElementTree(robot).write(bundle / "hexapod.urdf", encoding="utf-8", xml_declaration=True)
        mjcf = ET.parse(bundle / "mujoco/hexapod_dynamic.xml").getroot()
        meshdir = mjcf.find("compiler").get("meshdir")
        for mesh in mjcf.findall("./asset/mesh"):
            if not (bundle / "mujoco" / meshdir / mesh.get("file")).is_file():
                raise ValueError(f"Missing MJCF mesh: {mesh.get('file')}")
        validation = {"joint_count": len(joints), "mesh_count": len(mesh_names)}
        if validate_mujoco:
            import mujoco

            validation["mujoco_version"] = mujoco.__version__
            for label, path in (("mjcf", bundle / "mujoco/hexapod_dynamic.xml"),
                                ("urdf", bundle / "hexapod.urdf")):
                model = mujoco.MjModel.from_xml_path(str(path))
                validation[label] = {"nq": model.nq, "nv": model.nv, "nu": model.nu}
                if label == "mjcf":
                    if (model.nq, model.nv, model.nu) != (25, 24, 18):
                        raise ValueError("Unexpected MJCF floating-base/actuator contract")
                    data = mujoco.MjData(model)
                    mujoco.mj_forward(model, data)
                elif (model.nq, model.nv) != (18, 18):
                    raise ValueError("Unexpected URDF joint contract")
        sources = [*sorted((DESCRIPTION / "urdf").rglob("*.xacro")),
                   DESCRIPTION / "mujoco/hexapod_dynamic.xml"]
        manifest = {
            "generated_by": "scripts/development/export_robot_model.py",
            "sources": {str(p.relative_to(PROJECT)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in sources},
            "files": {str(p.relative_to(bundle)): hashlib.sha256(p.read_bytes()).hexdigest()
                      for p in sorted(bundle.rglob("*")) if p.is_file()},
            "validation": validation,
            "joint_order": joints,
            "urdf": {"ros2_control": False, "base": "fixed", "mesh_paths": "relative"},
        }
        (bundle / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        (bundle / "README.md").write_text(
            "# 六足机器人模型导出包\n\n"
            "- `hexapod.urdf`：展开后的普通 URDF，18 个转动关节，保留足端与 IMU 坐标系。\n"
            "- `meshes/`：19 个 STL。请整体移动此目录，保留相对路径。\n"
            "- `mujoco/hexapod_dynamic.xml`：现有 MuJoCo 动力学模型的原样副本。\n"
            "- `manifest.json`：源文件及输出文件 SHA-256、关节顺序与验证结果。\n\n"
            "URDF 用于模型查看和运动学导入，未包含 ros2_control，导入 MuJoCo 时为固定基座、"
            "无执行器；地面、浮动基座、接触参数、执行器及仿真传感器请使用上述 MJCF。\n"
            "IMU 坐标系来自现有模型，不代表实物安装已标定。修改模型应回到源 Xacro/MJCF，"
            "再运行导出脚本；不要直接修改本导出包。\n",
            encoding="utf-8",
        )
        bundle.rename(output)
    return validation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PROJECT / "output/models/hexapod")
    parser.add_argument("--validate-mujoco", action="store_true", help="Compile both models with MuJoCo")
    args = parser.parse_args()
    try:
        result = export(args.output_dir, args.validate_mujoco)
    except (ImportError, ValueError, OSError) as error:
        parser.exit(1, f"Export failed: {error}\n")
    print(json.dumps({"output": str(args.output_dir.resolve()), **result}, indent=2))


if __name__ == "__main__":
    main()
