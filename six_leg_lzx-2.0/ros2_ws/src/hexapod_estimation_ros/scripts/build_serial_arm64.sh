#!/usr/bin/env bash
# Historical filename retained. Build for the current CPU through colcon;
# never copy a bundled x86 library or change the system linker configuration.
set -eo pipefail

imu_workspace="${1:?Usage: build_serial_arm64.sh /absolute/path/to/ros2_ws}"
imu_workspace="$(cd "$imu_workspace" && pwd)"
if [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
fi
command -v colcon >/dev/null || { echo 'Source ROS 2 Humble first.' >&2; exit 1; }
[[ -f "$imu_workspace/src/third_party/serial/package.xml" ]] || {
  echo "Missing source dependency: $imu_workspace/src/third_party/serial" >&2; exit 1;
}
cd "$imu_workspace"
echo "Building IMU sources for $(uname -m) in $imu_workspace"
export CMAKE_BUILD_PARALLEL_LEVEL=1
colcon build --executor sequential --parallel-workers 1 \
  --packages-up-to hexapod_estimation_ros \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
echo 'Build complete. No sensor or motor node was started.'
echo "Source: $imu_workspace/install/setup.bash"
