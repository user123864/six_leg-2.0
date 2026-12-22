#!/usr/bin/env python3
"""Observe the real IMU topics; never publish commands or change parameters."""
import argparse
import json
import math
import os
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


def describe(message):
    gyro = [getattr(message.angular_velocity, a) for a in 'xyz']
    acc = [getattr(message.linear_acceleration, a) for a in 'xyz']
    q = [getattr(message.orientation, a) for a in 'xyzw']
    norm = math.sqrt(sum(v*v for v in q))
    available = all(math.isfinite(v) for v in q) and abs(norm-1.) <= 1e-3
    euler = None
    if available:
        x,y,z,w = [v/norm for v in q]
        euler = [math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
                 math.degrees(math.asin(max(-1.,min(1.,2*(w*y-z*x))))),
                 math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))]
    return {'frame_id': message.header.frame_id, 'angular_velocity_rad_s': gyro,
            'angular_velocity_deg_s': [math.degrees(v) for v in gyro],
            'specific_force_m_s2': acc, 'specific_force_norm_m_s2': math.sqrt(sum(v*v for v in acc)),
            'sensor_orientation_xyzw': q if available else None,
            'sensor_euler_deg': euler, 'orientation_available': available,
            'mount_calibrated': False, 'body_orientation_available': False}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=5.)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 60:
        parser.error('seconds must be between 1 and 60')
    rclpy.init()
    node = rclpy.create_node('hexapod_imu_read_'+str(os.getpid()))
    arrivals = []
    stamps = []
    latest = None
    bridge = None
    bad = 0
    orientation_samples = 0

    def imu_callback(message):
        nonlocal latest,bad,orientation_samples
        data = describe(message)
        arrivals.append(time.monotonic())
        stamps.append(message.header.stamp.sec*10**9+message.header.stamp.nanosec)
        if (data['frame_id'] != 'imu_sensor' or
                not all(math.isfinite(v) for key in ('angular_velocity_rad_s','specific_force_m_s2') for v in data[key])):
            bad += 1
        orientation_samples += int(data['orientation_available'])
        latest = data

    def status_callback(message):
        nonlocal bridge
        bridge = dict(part.split('=',1) for part in message.data.split() if '=' in part)

    subscriptions = [node.create_subscription(Imu,'/imu/data_raw',imu_callback,qos_profile_sensor_data),
                     node.create_subscription(String,'/h30_imu_bridge/status',status_callback,10)]
    end = time.monotonic()+args.seconds
    try:
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=min(.1,max(0.,end-time.monotonic())))
        age = time.monotonic()-arrivals[-1] if arrivals else None
        stamp_errors = sum(b<=a for a,b in zip(stamps,stamps[1:]))
        ok = bool(len(arrivals)>1 and age<.1 and bad==0 and stamp_errors==0 and bridge and bridge.get('status')=='ready')
        result = {'ok':ok,'sample_count':len(arrivals),'window_sec':args.seconds,
                  'rate_hz':(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else None,
                  'max_receive_gap_ms':max((b-a for a,b in zip(arrivals,arrivals[1:])),default=0.)*1000,
                  'latest_age_ms':age*1000 if age is not None else None,
                  'bad_samples':bad,'nonincreasing_header_stamps':stamp_errors,
                  'orientation_sample_count':orientation_samples,'bridge_status':bridge,'latest':latest}
        print(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2))
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
