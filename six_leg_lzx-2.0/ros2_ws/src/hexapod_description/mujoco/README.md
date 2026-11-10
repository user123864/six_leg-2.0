# MuJoCo model

`hexapod_dynamic.xml` is the authoritative MuJoCo model migrated from the
existing simulator. It keeps:

- 2 ms physics timestep (500 Hz);
- floating base and 18 hinge joints;
- 18 torque actuators limited to +/-7 N*m;
- joint position, velocity and actuator-force sensors;
- gyroscope, accelerometer and base orientation sensors;
- six explicit foot collision spheres.

The model resolves meshes through `../meshes`, so it remains relocatable with
the package. Files under `generated/` are derived artifacts and must not be
edited as model sources.
