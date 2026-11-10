# Sensor frames

- `imu_link` is instantiated in the main model using the existing MuJoCo IMU
  site transform.
- `camera_mount.xacro` reserves `camera_link` and
  `camera_optical_frame` using the REP-103 optical-frame convention.
- `lidar_mount.xacro` reserves `lidar_link`.

Camera and lidar macros are intentionally not instantiated yet. Their physical
mounting transforms must come from measurement/calibration; a zero transform
would create a plausible-looking but incorrect TF tree.
