#!/usr/bin/env python3
"""Capture disabled motor-shaft angles without assuming URDF zero or limits."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import statistics
import subprocess
import time

import yaml
from check_slcan_mapping import resolve_mapping
from read_motor_parameters import REGISTERS, read_register, read_state, version_label


def summarize(samples, reference_deg=None, direction=None):
    if not samples or any(s["firmware_interpretation"]["auto"] != "disabled" for s in samples):
        raise ValueError("All samples must confirm disabled state")
    values = [s["position_rad"] for s in samples]
    if not all(math.isfinite(v) for v in values): raise ValueError("Nonfinite position")
    if (reference_deg is None) != (direction is None): raise ValueError("Reference and direction must be supplied together")
    if direction not in (None, -1, 1) or reference_deg is not None and not math.isfinite(reference_deg):
        raise ValueError("Invalid reference pose")
    mean = statistics.mean(values)
    span = max(values) - min(values)
    max_velocity = max(abs(s["velocity_rad_s"]) for s in samples)
    stable = span <= .003 and max_velocity <= .05
    return {"sample_count":len(values),"mean_motor_rad":mean,"mean_motor_deg":math.degrees(mean),
            "span_rad":span,"standard_deviation_rad":statistics.pstdev(values),"max_abs_velocity_rad_s":max_velocity,
            "stable_for_reference_capture":stable,"reference_urdf_deg":reference_deg,"direction":direction,
            "candidate_motor_zero_rad":None if reference_deg is None or not stable else mean-direction*math.radians(reference_deg),
            "mechanical_limits_confirmed":False,"ready_for_motion":False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config",type=Path,required=True)
    parser.add_argument("--joint",required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--samples",type=int,default=40)
    parser.add_argument("--label",default="current_pose_unconfirmed")
    parser.add_argument("--reference-urdf-deg",type=float)
    parser.add_argument("--direction",type=int,choices=(-1,1))
    args=parser.parse_args()
    if args.output.exists() or not 10<=args.samples<=200: parser.error("Use a new output file and 10..200 samples")
    if (args.reference_urdf_deg is None)!=(args.direction is None):parser.error("Reference angle and direction are a pair")
    config=yaml.safe_load(args.config.read_text())
    motor=next(m for m in config["motors"] if m["joint"]==args.joint)
    if subprocess.check_output(["systemctl","show","hexapod.service","-p","ActiveState","--value"],universal_newlines=True).strip()!="inactive":
        raise RuntimeError("Stop motion controller before manual calibration")
    mapping=resolve_mapping({s:config["buses"][s]["expected_adapter_serial"] for s in ("left","right")})
    adapter=mapping[motor["bus"]]
    if not adapter["up"] or adapter["mtu"]!=16 or adapter["speed_selector"]!="8":raise RuntimeError("Unexpected CAN setup")
    report={"joint":args.joint,"label":args.label,"captured_at_utc":datetime.now(timezone.utc).isoformat(),
            "position_frame":"motor","read_requests_only":True,"parameter_writes":0,"enable_frames_sent":0,"samples":[]}
    with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_SOCKET,getattr(socket,"SO_TIMESTAMPNS",35),1);bus.bind((adapter["interface"],))
        parameters={name:read_register(bus,motor["command_id"],rid) for name,rid in REGISTERS.items()}
        if not all(v is not None for v in parameters.values()):raise RuntimeError("Parameter read failed")
        report["parameters"]=parameters;report["firmware"]=version_label(parameters)
        for _ in range(args.samples):
            started=time.monotonic()
            sample=read_state(bus,motor,parameters)
            if sample is None or sample["firmware_interpretation"]["auto"]!="disabled":raise RuntimeError("Fresh disabled state required")
            report["samples"].append(sample)
            time.sleep(max(0.,.05-(time.monotonic()-started)))
    report["summary"]=summarize(report["samples"],args.reference_urdf_deg,args.direction)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("x") as stream:stream.write(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps({"joint":args.joint,**report["summary"]},indent=2))


if __name__=="__main__":main()
