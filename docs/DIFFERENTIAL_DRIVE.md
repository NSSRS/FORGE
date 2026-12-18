# Differential chassis control

Differential control is integrated into the existing `motor_driver`.
The existing `keyboard_teleop` handles both straight motion and turning:

```text
keyboard_teleop (or one planner)
  -> /cmd_vel [geometry_msgs/TwistStamped]
  -> motor_driver (differential mixing + command watchdog) -> MotorBus -> C11/SOEM -> EtherCAT/CAN -> ENCOS Mode 2
```

The driver still owns the bridge, publishes output-shaft `/joint_states`, and
enforces the existing current, speed, feedback and command protections. No
EtherCAT work occurs in the keyboard. The keyboard/RC teleop supports only
`command_mode: chassis`. Its
`input_source` selects keyboard, radio, or a read-only radio monitor; see
[RADIO_CONTROL.md](RADIO_CONTROL.md). The driver retains direct-RPM support
for legacy automated commissioning, but it is no longer a teleop mode.
The driver subscribes to only one command topic for the selected mode. There
is no separate base-controller or chassis-keyboard executable.
Use only one chassis command publisher; source arbitration is not implemented.

## Model source and hardware mapping

Read against `main` at `7cc4cf0` and `forge_sim` at `7aa258d`.
The source is `src/simulation/simulation/velocity_control.py` and `src/robot_description/mujoco/robot.xml`, not the
older placeholder at `de5130d`. The source code currently sets DRIVE_RPM=60 and
TURN_RPM=30; older README examples still say 10 and 6. Hardware defaults here
are lower commissioning settings, not copied simulation speed requests.

| Wheel joint | Position | Forward ENCOS command sign | CAN ID |
|---|---|---|---|
| wheel_1 | left front | +1 | 1 |
| wheel_2 | left rear | +1 | 2 |
| wheel_3 | right front | -1 | 3 |
| wheel_4 | right rear | -1 | 4 |
| wheel_5, wheel_6 | passive | no command | none |

The loaded model's driven joint centers have wall-frame X coordinates
`+0.3685,+0.3685,-0.3685,-0.3685` m: track width 0.737 m. Front/rear driven
centers are separated by approximately 0.496 m. The four driven wheels have
a 0.040 m tread radius. The model compatibility test compares the controller's
configured radius and track against the visual and collision geometry and the
driven wheel joint centers. Integration centers the exported wheel 4 tread on
its hinge before merging visual meshes.
Suspension motion, skid slip and surface curvature can change effective track
and rolling radius. This controller provides nominal velocity mixing, not
closed-loop yaw tracking, odometry or a dynamic contact model.

Define the command `base_link` frame as x forward toward the CAD front, y robot
left, z outward from the work surface. At the initial wall pose, these correspond
to CAD/world +Z, +X, +Y. Positive angular.z means a left turn within the local
surface plane; it does not mean rotation about world vertical on a wall.
This is a command convention; no TF or URDF is published by this change.

For forward speed v and yaw rate w:

```text
left_m_s  = v - w * track_width_m / 2
right_m_s = v + w * track_width_m / 2
motor_RPM[i] = side_m_s * 60 / (2*pi*wheel_radius_m)
               * wheel_directions[i] * external_ratios[i] * wheel_rpm_scales[i]
```

The sim's `(forward_RPM +/- turn_RPM) * direction * scale` mixing is equivalent
under `v=forward_RPM*2*pi*r/60`, `w=turn_RPM*2*pi*r*2/(60*track)`.
Thus forward at 10 wheel RPM yields `[-10,-10,+10,+10]`; a left pivot at
6 wheel RPM yields `[+6,+6,+6,+6]` in CAD joint coordinates.
The ENCOS 36:1 internal reduction is already included in output-shaft RPM.
`external_ratios` covers only gearing between that shaft and a wheel.
The simulation's 12 Nm torque cap and provisional servo gain are not ENCOS
current/gain settings and are not copied into hardware packets.

All per-wheel arrays are ordered wheel_1 through wheel_4. `wheel_motor_ids`
maps those wheels to physical IDs; `motor_ids` is independently the driver's
PDO order. The controller reorders its output to match the latter. By default, the first
three driver entries use CAN1, and the fourth uses CAN2 (overridable through
`motor_slots`); the number of a motor
ID does not choose its CAN bus. The driver uses one configuration for wheel mapping, PDO order and RPM
limits, validated before opening the bridge.

On 2026-11-25, the operator confirmed the wheel locations and 1:1
output-shaft-to-wheel gearing for all four wheels. On Dec 18, the assembled
chassis drove backward during welding with the previous `[-1,-1,+1,+1]`
protocol signs. At the operator's request, the forward motor signs are now
`[+1,+1,-1,-1]`, as listed above. CAD joint signs in the simulation examples
remain separate; the generic and historical three-motor profiles retain their
original signs. The
[four-motor split-bus profile](../src/bringup/config/chassis_four_motor_bench.yaml)
records this mapping, with IDs 1/2 on CAN1 and IDs 3/4 on CAN2 in slots
0/1/3/4. Hardware launch still requires explicit execution and mapping
confirmation. The [Nov 24 bench record](measurements/encos-four-motor-physical-review-2026-11-24.json)
covers signed shaft motion and stops.

Set `wheel_directions` directly to the protocol sign that drives each wheel
forward. Preserve `motor_ids` slot order when changing wheel assignments.

## Build and run

On the Ubuntu ROS 2 Jazzy host, from the hardware checkout:

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base logs/colcon build --base-paths src \
  --build-base build/ros2 --install-base install/ros2 --symlink-install
source scripts/ros2_env.sh
ros2 launch bringup chassis.launch.py
```

This starts the four-motor Python simulator, not MuJoCo or physical motors.
In another terminal in the same checkout/account:

```bash
source scripts/ros2_env.sh
ros2 run teleop keyboard_teleop
```

Hold W/S for forward/reverse, A/D for left/right pivot. Space requests zero;
X latches the shared E-stop; R requests reconnect without replaying commands.
Q/Escape exits. See [E-stop controls and limits](EMERGENCY_STOP.md). A second matching key event starts motion; key repeat refreshes it and
release stops after 0.15 s. Unlike the simulation viewer, motion does not latch.
Default requests are 0.02 m/s and 0.07 rad/s (about 4.77 and 6.16 wheel RPM).
Keyboard speeds and `command_frame` are ROS parameters; to use an edited YAML,
pass `--ros-args --params-file /absolute/path/chassis.yaml` to the keyboard too.

For reviewed hardware mapping, use the same launch with an edited config:

```bash
ros2 launch bringup chassis.launch.py \
  config:=/absolute/path/chassis.yaml \
  simulate:=false execute:=true mapping_confirmed:=true
```

Use the root-account procedure below for
both hardware launch and teleop, sourcing `scripts/ros2_env.sh` inside that
account. The launch flag acknowledges configuration review; it does not measure
the wiring. No physical motion was performed as part of this implementation.

## Three-motor differential bench (motor 4 absent)

Use `chassis_bench.yaml` on both the driver and keyboard. It retains the complete
four-wheel geometry and mixing, but explicitly sets `bench_omit_motor_id: 4`.
Only IDs 1, 2, 3 are opened, queried, commanded and published in `/joint_states`.
IDs 1/2 use CAN1 slots 0/1; ID 3 uses CAN2 slot 3. The unused slot stays empty.
There is no automatic omission of unresponsive motors: a missing active motor
still causes startup failure or the normal feedback fault.

Stop the previous driver and keyboard before switching profiles. Driver pane:

```bash
sudo bash -lc '
cd /path/to/FORGE
source scripts/ros2_env.sh
export ROS_DOMAIN_ID=44
ros2 launch bringup chassis.launch.py \
  config:=/path/to/FORGE/src/bringup/config/chassis_bench.yaml \
  simulate:=false execute:=true mapping_confirmed:=true
'
```

Keyboard pane:

```bash
sudo bash -lc '
cd /path/to/FORGE
source scripts/ros2_env.sh
export ROS_DOMAIN_ID=44
ros2 run teleop keyboard_teleop --ros-args \
  --params-file src/bringup/config/chassis_bench.yaml
'
```

Keep the existing root/domain-44 `/joint_states` echo pane. W/S requests
forward/reverse (motor signs `--+` / `++-`); A/D requests left/right pivot
(`+++` / `---`). The bench keyboard requests 0.08 m/s forward (about 19.1 wheel RPM) and
0.28 rad/s yaw, with a 20 RPM ceiling. Pivot requests are uniformly limited
to 20 RPM per motor. These are 4x the previous bench steady-state speeds;
the native 60 RPM/s slew and watchdogs are unchanged. Release or Space requests
zero speed; X instead latches E-stop and shuts down bridge outputs. Test with secured, unloaded motors; three-motor bench mixing is
not validation of a complete chassis's physical turning behavior.

For the four-motor bench confirmed on Nov 24, use the separate
`chassis_four_motor_bench.yaml` and `bash scripts/run_motor_test.sh --four-motors`
instead of editing the existing bench profile. It requires slots 0/1/3/4 and
starts at a 5 RPM ceiling. Follow the
[isolated ID and direction checks](CAN2_BENCH.md#motor-4-identification-and-four-motor-test)
for initial setup. The Nov 24 four-motor motion/stop test passed; routine runs
do not require repeating discovery or ID assignment.
The original `chassis.yaml` remains the default complete four-motor layout
(IDs 1/2/3 CAN1, ID 4 CAN2), without omission. The `can2_bench.yaml` profile
remains a legacy direct-RPM driver profile; the WASD/RC teleop rejects it.

## Commands, limits and verification

Publish `TwistStamped` on `/cmd_vel` with a fresh nonzero ROS timestamp and
`header.frame_id=base_link`. Only linear.x (m/s) and angular.z (rad/s) may be
nonzero. Publish faster than the 0.15 s command lease, typically 50 Hz. Use one
publisher, synchronized ROS clocks and system time on hardware. Empty/wrong
frames, nonfinite values, unsupported axes and stale/future/replayed timestamps
are rejected and cancel any active target. A backwards ROS clock jump stops
the old target; monotonic receipt time also expires commands if ROS time freezes.

Speed limiting scales all four outputs together to preserve the requested
turning ratio. Default motor ceiling remains 30 RPM and provisional phase-current
ceiling 2 A. Native 60 RPM/s slew remains unchanged, so transient wheel ratios
can differ from the requested steady-state curvature. Source expiry requests
zero RPM; it is not an instantaneous mechanical stop or a holding brake.

The driver remains query-only until a valid command arrives. It requests zero
RPM when the chassis lease expires (0.15 s in chassis.yaml). Direct-RPM
commissioning retains its 0.20 s receipt watchdog. The native 0.25 s lease
remains in place if the ROS driver stops refreshing motor commands. The
[software E-stop](EMERGENCY_STOP.md) additionally latches commands off and
shuts down bridge outputs; explicit reconnect reopens a query-only session and
rejects commands stamped before recovery. Unstamped direct-RPM sessions require
an explicit restart after E-stop. This does not establish ENCOS torque-off,
a safety supervisor, source arbitration or loaded wall-motion validation.

```bash
PYTHONPATH=src python3 -m unittest discover -s tests -p 'test_*.py' -v
```

`test_differential_drive.py` checks signs, arcs, limits, configuration, timestamp
rejection, expiry and keyboard dead-man behavior. The native test suite also
sends forward/left/right/stop mappings through the actual C worker and fake
four-slot bridge. `test_ros_chassis.py` exercises real topic delivery and motor
feedback with `simulate=true`; it skips when ROS 2 is absent. Run that test on
an isolated ROS domain with no hardware driver or other command publishers.


Current nathan model compatibility: the Onshape chassis names are mapped back to
wheel_1..wheel_6 during integration. The four drive signs and side assignments
are retained. The current preview defaults are 60 forward / 30 turn RPM;
historical values above describe their referenced revision, not today's keyboard
speed. The new arm and DOF1 zero offset do not modify chassis hardware profiles.
