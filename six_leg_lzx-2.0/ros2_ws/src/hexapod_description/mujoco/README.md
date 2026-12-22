# MuJoCo model

`hexapod_dynamic.xml` is the authoritative MuJoCo model migrated from the
existing simulator. It keeps:

- 2 ms physics timestep (500 Hz);
- floating base and 18 hinge joints;
- 18 torque actuators limited to +/-7 N*m;
- joint position, velocity and actuator-force sensors;
- gyroscope, accelerometer and base orientation sensors;
- six explicit foot collision spheres.

The complete tibia mesh on each leg also collides with the ground. The small
foot spheres are FK/reference approximations and do not enclose the visual
foot pads. Disabling tibia mesh collision lets the visible pads penetrate
the ground by centimetres even if sphere penetration appears small.

Ground contacts use `solref="0.004 1"`, `solimp="0.99 0.999 0.001"`; small
soft-contact penetration remains possible and must be measured. The stand
keyframe starts its lowest complete mesh 0.1 mm above the plane (base height
about 0.16245 m), avoiding the former deeply penetrating 0.13 m initial pose.
Joint angles, visual meshes, masses and inertias are unchanged. The collision
masks still disable contacts between robot links.

The model resolves meshes through `../meshes`, so it remains relocatable with
the package. Files under `generated/` are derived artifacts and must not be
edited as model sources.
