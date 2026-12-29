# IMU mounting and calibration: future work

Canonical status and acceptance are in
[IMU-01](../../docs/ARM_LAYER_TODOS.md#imu-01--choose-record-and-calibrate-the-imu-mounting-deferred).
Connections are established. The operator has not selected the mounting location
and explicitly deferred this work to another day.

Choose the location/bracket, mount the sensor, record its measured position and
axis orientation in a named chassis frame, then calibrate and validate robot-frame
tilt for the intended mount orientations. Coordinate versioned CAD/TF extrinsics
with robot_description and CHASSIS-04; keep unknown transforms unset. Observation
and replay precede any recovery-controller use. Gravity alone does not recover
yaw or absolute position.

See [IMU setup and existing acquisition evidence](../../docs/IMU_SETUP.md).
There is no new connection task or automatic sensor-write/hardware session here.
