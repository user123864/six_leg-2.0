"""Load explicit per-joint offline servo gains without ROS dependencies."""

import json
import math
from pathlib import Path


def unique_object(pairs):
    result = {}
    for name, value in pairs:
        if name in result:
            raise ValueError(f"Duplicate gain configuration key {name!r}")
        result[name] = value
    return result


def load_joint_gains(path, joint_names):
    data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=unique_object)
    if not isinstance(data, dict) or set(data) != {"schema_version", "gains"}:
        raise ValueError("Gain configuration requires schema_version and gains")
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("Unsupported gain configuration schema")
    entries = data["gains"]
    if not isinstance(entries, dict) or set(entries) != set(joint_names):
        raise ValueError("Gain configuration must name every canonical joint exactly once")
    result = []
    for name in joint_names:
        entry = entries[name]
        if not isinstance(entry, dict) or set(entry) != {"kp", "kd"}:
            raise ValueError(f"{name} requires kp and kd")
        values = []
        for field, maximum in (("kp", 500.0), ("kd", 5.0)):
            value = entry[field]
            if type(value) not in (int, float) or not 0 <= value <= maximum or not math.isfinite(value):
                raise ValueError(f"Invalid {name} {field}")
            values.append(float(value))
        result.append(values)
    return result
