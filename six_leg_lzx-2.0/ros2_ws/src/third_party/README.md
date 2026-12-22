# IMU source dependencies

These packages were recovered from the existing Nano directory
`/home/robot/h30_imu_integration/h30_src` on 2026-12-13. They are the previously
supplied SDK sources, including their existing local modifications; they are
not represented as a fresh upstream release or an unmodified vendor checkout.

The package manifests declare Apache 2.0. See [the license text](LICENSE-Apache-2.0).
Serial library files retain their upstream copyright and MIT notices.

| Directory / ROS package | Role |
|---|---|
| `serial` | Source-built serial library; original README identifies wjwwood/serial and the serial_ros2 port |
| `yesense_interface` | Vendor protocol ROS messages |
| `yesense_std_ros2` | Existing Yesense serial/UDP decoder and publishers |

The original `src/serial/libserial.so` is excluded. Colcon builds and links the
`serial` source dependency for the current CPU. Do not copy an x86 library onto
Nano or install a second serial driver to work around architecture errors.

The project integration entry is
[`hexapod_estimation_ros`](../hexapod_estimation_ros/README.md), with shared
parameters in `config/h30_imu.yaml`. The vendor's example configurations and
rules remain as reference material; their frame names differ from the project
configuration. Use the project's `h30_imu.launch.py` to start the matched pair.

The old host `serial_to_udp.py` workaround is archived under
`output/deployment/20261213-imu-audit/`; it is not a second default startup path.
No USB forwarding process or sensor node was enabled during this reorganization.
