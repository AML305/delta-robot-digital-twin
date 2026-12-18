# Simscape helical spring trajectory

In MATLAB, set the Current Folder to this directory and run:

```matlab
RUN_SIMSCAPE_HELIX
PLOT_HELIX_TRACKING
REPLAY_HELIX_TRACKING(1)
```

`RUN_SIMSCAPE_HELIX` builds/updates `DeltaRobot_Simscape_Helix.slx`, runs
Simscape, saves sensor results and creates the tracking figures and CSV.
`BUILD_SIMSCAPE_HELIX` builds the model without simulating it.
Open the model and use Run to simulate after building it; run
`RUN_SIMSCAPE_HELIX` when exported plots/CSV are required.

Change radius, turns, pitch, timing and sample interval in `HELIX_CONFIG.m`.
Defaults: 25 mm radius, 3 turns, 20 mm pitch; 2 s approach, 12 s helix,
1 s hold. Quintic time scaling gives smooth starts/stops. The trajectory
generator checks every IK point and model joint limits before execution.

The measuring frame is the centroid of the six platform ball-joint
attachment points, in their plane. It is not the arbitrary CAD origin,
the mass center, or the tip of an unspecified tool. A physical Rigid
Transform places the Transform Sensor follower at this center.

Sensor XYZ is measured in the CAD world frame in mm and converted to the
robot frame for plots: robot X = world X - origin X, robot Y =
-(world Z - origin Z), robot Z = world Y - origin Y. The origin comes
from `smiData.RigidTransform(39).translation`. Both world and robot data
are retained in `helix_tracking.mat`.

The plant inverts its three inputs; therefore joint commands are the
negative IK angles in radians. Measured center tracking comes from the
physical Transform Sensor, not from FK applied to commanded angles.
The model prescribes joint motions and includes the existing 1 ms
second-order input filters; it does not implement a torque controller
or demonstrate closed-loop tracking on a real robot. No ROS2/STM32 is used.

The original offline model is retained. The helix SLX and its helper .m
files plus `helix_inputs.mat` should stay in the same directory. CAD assets
remain in the original project and are referenced by absolute paths.
