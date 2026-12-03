# FORGE robot platform development roadmap

This is a future system-design roadmap, not the current bench-test queue.
Use the [consolidated arm work list](ARM_LAYER_TODOS.md) and
[chassis work list](CHASSIS_MODEL_COMMS_TODOS.md) for current scope and deferrals.

## Arm welding and telemetry update — 2026-11-15

Cached telemetry now covers ENCOS and Damiao, with freshness/health diagnostics
from existing owners; see [MOTOR_TELEMETRY.md](MOTOR_TELEMETRY.md). Measured candidate
alignment, closed-chain planning, physical motor envelopes, multi-start CMA-ES,
actual motor adapters and checked plan animation are implemented in
[the weld controller](WELD_MOTION.md). Independent arm/chassis switches gate output.
The configured target remains 2 Hz; the checked provisional-model solution is
about 1.815288 Hz. The later v7 motion check and review completed ACCURACY-01
on Nov 26; remaining tuning is deferred under SPEED-01. See the
[current handoff](ARM_SESSION_HANDOFF.md#accuracy-01-and-speed-01-review).
LOAD-01 weight compensation and FEEDBACK-01 sensor/ESO feedback remain future
features; a completed weld does not automatically select them. These additions do not complete localization or production
hold/stop qualification; the proposed system below remains a roadmap.

## IMU implementation update — 2026-10-15

HWT9052 serial acquisition and a ROS sensor node are implemented and tested
with physical readings in Ubuntu 24.04 / WSL 2. The interface is
`/imu/data_raw`, `/imu/data_rpy`, and `/imu/mag`; see [IMU setup](IMU_SETUP.md).
Nine-axis is the intended operating mode, but its register value has not yet
been verified. Startup does not trigger calibration. Robot mounting transforms,
orientation convention validation, uncertainty characterization, and fusion
with wheel odometry/other localization sources are still pending. This sensor
integration does not complete the state-estimation milestones below.

## Purpose

Implementation update: [differential chassis control](DIFFERENTIAL_DRIVE.md) now
integrates differential mixing into `motor_driver`, with stamped chassis
commands and WASD in `keyboard_teleop`, using
the four driven wheels in the integrated `robot_description` MuJoCo model. The
operator confirmed the [four-motor mapping](DIFFERENTIAL_DRIVE.md#model-source-and-hardware-mapping)
on Nov 25. Effective rolling geometry, odometry, arbitration, localization and
the safety supervisor described below remain open.

This document defines the planned control architecture and staged development of
the four-motor magnetic wall-climbing welding robot. It is the working roadmap for
keyboard testing, gamepad operation, autonomous trajectory tracking, localization,
and safety integration on an Ubuntu 24.04 Intel NUC running ROS 2 Jazzy.

The plan keeps one chassis-command interface across all operating modes. Keyboard,
gamepad, and autonomous control differ only in how they generate a requested chassis
velocity. The chassis controller converts that request into four wheel commands,
and the existing native ENCOS driver handles the EtherCAT/CAN timing.

An existing MuJoCo MJCF model supplies geometry for the motor viewer; see
[MOTOR_MIRROR.md](MOTOR_MIRROR.md). This checkout has a robot_description package with inventories and Xacro macros,
but no completed full-robot MoveIt description. The current chassis/arm MJCF
and posing tools are documented in ONSHAPE_ARM_PREVIEW.md. Validated IMU/camera mounting transforms are still missing. Extend and validate robot geometry,
linkage properties, mass, inertia, sensor poses, collision geometry, and joint limits
for the ROS description. Prefer ROS URDF with Xacro where
parameters or repeated structures are needed. Hardware limits that affect safe
operation must also live in reviewed configuration rather than relying only on URDF.

The current chassis interface and keyboard/RC teleop are documented in
[ROS 2 motor control](ROS2_MOTOR_CONTROL_STATUS.md) and
[radio control](RADIO_CONTROL.md). The architecture below describes the target
system; unimplemented responsibilities and interfaces are proposals, not
current node capabilities. There is no command mux or safety supervisor yet; dated hardware evidence lives in the
[bench record](ENCOS_TEST_BENCH.md#commissioning-record-2026-09-16).

## System architecture

```mermaid
flowchart TD
    KEY[Keyboard teleop] --> MUX[Command mux and arbitration]
    PAD[Gamepad teleop] --> MUX
    AUTO[Trajectory tracker] --> MUX
    MUX --> LIMIT[Velocity and acceleration limits]
    LIMIT --> BASE[Chassis kinematics controller]
    BASE --> MOTOR[ROS motor hardware node]
    MOTOR --> CDRV[C11 ENCOS driver]
    CDRV --> BRIDGE[EtherCAT-to-CAN bridge]
    BRIDGE --> MOTORS[Four motors]

    MOTORS --> STATE[Encoder and motor state]
    STATE --> ODOM[Wheel odometry]
    IMU[IMU] --> FUSION[State estimator]
    ODOM --> FUSION
    CAMERA[Stereo visual odometry] --> FUSION
    GLOBAL[Markers or mapped landmarks] --> FUSION
    FUSION --> POSE[Robot pose and velocity]
    POSE --> AUTO

    HEALTH[Health monitors] --> SAFE[Safety supervisor]
    POSE --> SAFE
    MOTOR --> HEALTH
    SAFE --> MUX
    SAFE --> MOTOR
    SAFE --> PWR[Safety power interface]
    PHYSICAL[Physical ESTOP circuit] --> PWR
    PWR --> CONTACTOR[STO or motor-power contactor]
```

## Control and ROS 2 nodes

### `motor_driver`

This node wraps the existing Python interface. Python calls the C11 shared library
through `ctypes`; a native worker owns the SOEM EtherCAT loop. ROS and Python must
not perform individual EtherCAT cycles.

Target responsibilities (the current ROS node accepts velocity commands and
publishes position/velocity plus cached current, temperature, errors and health
diagnostics; native MotorBus also supports position mode):

- Open and exclusively own the dedicated EtherCAT interface.
- Map four configured motors to bridge slots and CAN buses.
- Accept independent Mode 2 velocity and Mode 1 position commands.
- Publish position, velocity, phase current, temperature, errors, and driver state.
- Enforce motor, current, speed, position, and command-age limits.
- Latch communication and motor faults without automatic restart.
- Enter a stopping state when commands expire.
- Report diagnostic data needed to distinguish EtherCAT health from CAN feedback.

Initial bridge mapping:

| Configuration entry | PDO slot | CAN bus |
|---:|---:|---:|
| 1 | 0 | CAN1 |
| 2 | 1 | CAN1 |
| 3 | 2 | CAN1 |
| 4 | 3 | CAN2 |

Motor ID does not select the CAN bus. This mapping must be confirmed on physical
hardware before four-motor operation.

Suggested interfaces:

```text
Subscriptions:
  /drive/wheel_commands
  /safety/protective_stop

Publications:
  /joint_states
  /motors/status
  /diagnostics

Services or lifecycle transitions:
  configure
  arm
  disarm
  clear_fault
```

The final ROS integration should use `ros2_control` when its hardware boundary is
stable. The early Python ROS node remains useful for commissioning and experiments.

### `base_controller`

Differential mixing of `geometry_msgs/TwistStamped` into wheel RPM is already
implemented inside `motor_driver`; there is no separate base-controller
executable. A future extraction may add wheel odometry, which is not implemented.

Its model will be completed from the robot XML and supporting configuration:

- Wheel centers and axes in `base_link`.
- Wheel radius and effective rolling radius.
- Driven, caster, fixed, or steerable wheel roles.
- External gearing and per-motor direction.
- Differential, skid-steer, Ackermann, or custom kinematics.
- Chassis speed, yaw-rate, acceleration, and deceleration limits.
- Expected slip and surface-contact assumptions.

### Teleoperation nodes

Keyboard and gamepad nodes publish timestamped chassis velocity commands. They do
not contain motor IDs, gear ratios, or ENCOS packets.

Implemented keyboard mapping:

| Input | Action |
|---|---|
| W / S | Forward / reverse request |
| A / D | Left / right turn request |
| Space / X | Zero-speed request |
| Q / Escape | Zero-speed request and exit |

The implemented ESP32 radio input uses the same executable and output interface:
one calibrated stick sets forward speed and turn rate, with a center dead zone,
neutral acquisition and serial freshness checks. RF failsafe validation, a held
dead-man control, generic gamepad support and precision-speed profiles remain
future work. Keyboard release is detected through key-repeat expiry.

### `command_mux`

Only one motion source controls the chassis at a time. Each command carries a source,
timestamp, and expiry. Proposed priority is:

1. Safety stop.
2. Gamepad dead-man stop.
3. Manual gamepad command.
4. Manual keyboard command.
5. Autonomous trajectory command.

Changing control source requires a deliberate transition and zero or near-zero
measured speed. A stale command always results in a stop request.

### Localization and state estimation

Use the standard ROS frame structure:

```text
map
└── odom
    └── base_link
        ├── imu_link
        ├── camera_link
        └── wheel and linkage frames
```

The workpiece frame should also be explicit because the robot may operate on a
vertical or curved surface. The future XML must define sensor transforms relative
to `base_link` and the tool or welding torch transform.

Sensor roles:

- Wheel encoders: high-rate local wheel motion and short-term odometry.
- IMU: angular rate, attitude support, and dynamic measurements.
- Stereo visual odometry: camera motion relative to tracked visual features.
- Known markers or mapped landmarks: correction into the global/workpiece frame.
- Seam sensing, if available: lateral and angular relation to the weld path.

Stereo depth alone is not an absolute position reference. Visual odometry drifts,
and smooth, reflective, repetitive, dark, or arc-lit surfaces may reduce tracking
quality. The estimator must consume camera quality/status and reject degraded data.
Known workpiece markers or surveyed features are the preferred global reference.

### `trajectory_tracker`

The automatic controller consumes a time-parameterized reference containing desired
position, orientation, and process speed. It compares the reference with the fused
state estimate and emits `TwistStamped` corrections through the same command mux
used for teleoperation.

The wheel motors normally remain in ENCOS Mode 2. Chassis position tracking is an
outer feedback loop around motor velocity control. Mode 1 remains available for
bounded wheel-angle tests; Mode 0 is reserved for later work requiring compliance
or explicit torque feedforward.

For welding, path alignment and process speed should normally take precedence over
recovering a lost time schedule. The trajectory should include acceleration, cruise,
and deceleration segments. Completion requires position, heading, and speed to stay
inside tolerances for a configured settling time.

## Stop and ESTOP architecture

This section describes the planned independent safety hardware/supervisor.
The current [software stop implementation](EMERGENCY_STOP.md) uses
`/safety/estop` and `/safety/reconnect`; it does not implement the safety-output
hardware, physical circuit or complete supervisor proposed below. Remaining
software interface work is tracked under [SAFETY-01](ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration).

The platform design distinguishes three stop paths:

| Stop type | Trigger | Intended action |
|---|---|---|
| Normal stop | Operator releases command or trajectory completes | Limited deceleration to zero, then hold or disarm as configured |
| Protective stop | Software fault, stale command, lost localization, or limit violation | Rapid controlled zero-speed request and latched fault |
| Emergency stop | ESTOP button or software ESTOP request | Drop the safety output that removes drive power or activates STO |

### Software ESTOP request

The proposed supervisor needs a latched stop-request path with higher priority than all motion
commands. The safety supervisor sends this request to a hardware safety interface,
which de-energizes a safety relay/contactor or asserts a drive-level Safe Torque Off
input. The implementation should use de-energize-to-trip logic so broken wiring,
loss of NUC power, or loss of the safety-output heartbeat moves toward the safe state.

The software path is useful for faults detected by localization, the motor driver,
or a remote operator. It is not the sole emergency-stop channel: normal ROS nodes,
USB devices, Ethernet, Python, and the NUC are not assumed to remain operational
during an emergency.

### Physical ESTOP and motor power isolation

A hardwired, latching ESTOP must directly interrupt the motor torque-producing
energy path through appropriately rated safety hardware. It must work independently
of ROS and the NUC. Resetting the physical button restores only the safety circuit;
it must not re-arm the motors or resume an earlier command.

The final electrical design must decide whether to use:

- A motor-controller STO input, if the exact drive supports a suitable documented one.
- A safety-rated contactor in the motor supply path.
- A coordinated STO/contactor arrangement with a mechanical holding brake.

The bridge's 5 V supply and motor power must be treated separately. Cutting motor
power may leave control electronics alive for diagnosis, if the verified hardware
design supports it. Gravity-loaded or wall-climbing mechanisms may need a brake or
other retention method before torque is removed. Regenerative energy and contactor
ratings must be addressed in the electrical design.

### ESTOP state and reset behavior

Proposed safety states:

```text
DISARMED -> ARMING -> ACTIVE -> STOPPING -> DISARMED
                       |            |
                       +-> FAULT_LATCHED
                       +-> ESTOP_LATCHED
```

`ESTOP_LATCHED` requires all of the following before returning to `DISARMED`:

1. The physical ESTOP circuit is healthy and manually reset.
2. The software ESTOP request is released by an authorized action.
3. Motor and communication faults are acknowledged.
4. Commands are zero and old messages have been discarded.
5. The operator explicitly resets the safety supervisor.

Reset never transitions directly to `ACTIVE`; arming is a separate deliberate step.

## Safety supervisor

Movement is permitted only when all required conditions are true:

- Physical ESTOP loop healthy.
- Safety power interface healthy.
- EtherCAT bridge operational.
- Motor configuration valid and no motor fault active.
- Feedback freshness proven and inside its deadline.
- Motion command fresh and selected by the command mux.
- Chassis and motor limits satisfied.
- Dead-man control held where required.
- Localization quality sufficient for autonomous mode.
- Mechanism and brake state compatible with motion.

The supervisor publishes the active stop cause and keeps it latched. It must never
automatically resume motion after reconnection, process restart, or power recovery.

Required fault-injection tests include Python freeze/exit, ROS node failure, NUC
power loss, Ethernet loss, EtherCAT failure, missing or cached CAN feedback, motor
fault, IMU failure, camera tracking loss, gamepad disconnect, ESTOP activation, and
power restoration. Each test records whether the chassis coasts, brakes, holds, or
moves unexpectedly and how long each transition takes.

## Configuration and robot XML

Use URDF/Xacro XML for physical structure and ROS transforms:

- Link and joint hierarchy.
- Joint axes, origins, and motion limits.
- Visual and collision geometry.
- Mass, center of mass, and inertia tensors.
- Wheel, IMU, camera, and tool poses.
- Transmission descriptions where useful.

Use reviewed YAML for electrical and operational values that may vary by hardware
or test profile:

```yaml
motors:
  - name: front_left
    id: 1
    slot: 0
    can_bus: 1
    direction: 1
    external_ratio: 1.0
    max_rpm: null
    max_current_a: null
    max_acceleration_rpm_s: null
```

The loader must cross-check XML and YAML for missing joints, duplicate motor IDs,
invalid slot/bus combinations, non-finite values, and limits inconsistent with the
motor or mechanism. Configuration errors prevent arming.

## Logging and diagnostics

ROS bags should capture commands, joint states, IMU, visual odometry, localization,
control-source selection, trajectory state, and safety transitions. The native
driver should separately retain concise timing and transport diagnostics.

Record at least:

- Requested chassis and wheel velocities.
- Measured wheel position and velocity.
- Phase current, motor temperature, and errors.
- Command age and verified feedback age.
- EtherCAT state, working counter, loop jitter, and missed cycles.
- IMU and camera tracking status/confidence.
- Fused pose and covariance.
- Active command source and safety state.
- ESTOP input, software request, safety output, and reset events.

## Development phases and acceptance gates

### Phase 0 - development without the NUC

- Maintain four-motor simulation and fake-bridge tests.
- Define ROS messages, configuration schemas, frames, and launch structure.
- Implement keyboard input, command mux, limits, and the safety state machine.
- Add kinematics once robot XML and wheel geometry are available.
- Simulate ESTOP requests and verify latching/reset rules.

Exit gate: deterministic simulated motion, command expiry, source arbitration,
four-motor limits, and safety transitions pass automated tests.

### Phase 1 - NUC and communication commissioning

- Install Ubuntu 24.04, ROS 2 Jazzy, SOEM dependencies, and the ROS workspace.
- Configure the dedicated EtherCAT interface.
- Verify bridge layout, motor identity, telemetry, and CAN feedback freshness.
- Test one secured motor before expanding one at a time to four motors.

Exit gate: every motor passes discovery, signed low-speed motion, bounded position
motion, feedback, normal stop, communication loss, and restart-inhibited tests.

### Phase 2 - keyboard chassis testing

- Add geometry-based four-wheel kinematics.
- Run low-speed supported chassis tests.
- Calibrate motor directions, wheel radii, and encoder distance.
- Measure acceleration, deceleration, stopping distance, and straight-line bias.
- Test normal stop, protective stop, software ESTOP, and physical ESTOP.

Exit gate: repeatable commanded motion and stop behavior within agreed tolerances.

### Phase 3 - gamepad operation

- Add axes, dead zones, speed profiles, dead-man behavior, and disconnect detection.
- Verify command-source handover at zero speed.
- Conduct operator usability and stop-access tests.

Exit gate: manual operation remains bounded through disconnects and mode changes.

### Phase 4 - localization

- Calibrate IMU and stereo camera intrinsics/extrinsics.
- Fuse wheel odometry, IMU, and visual odometry.
- Establish `map`, `odom`, workpiece, chassis, camera, and tool frames.
- Evaluate tracking on real plate surfaces and with welding illumination.
- Add global markers or mapped references as required by measured drift.

Exit gate: pose accuracy, covariance behavior, and tracking-loss detection meet the
defined path and endpoint requirements.

### Phase 5 - trajectory tracking

- Generate acceleration/cruise/deceleration references.
- Track chassis position, heading, and process speed using motor Mode 2.
- Define localization-degradation and path-deviation responses.
- Validate endpoint settling and safe interruption/resume procedures.

Exit gate: representative paths meet geometric, speed, stopping, and safety goals.

### Phase 6 - welding-system integration

- Add seam/tool offsets and process coordination.
- Test camera behavior with arc light, fumes, vibration, and occlusion.
- Coordinate welding enable with motion, localization, and safety state.
- Validate loaded wall-climbing retention and emergency behavior.

Exit gate: system-level review and supervised validation under representative load.

## Information still required

Future XML/configuration should provide:

- Linkage geometry and joint types.
- Four wheel-center positions, axes, radii, and widths.
- Driven/caster/steered wheel roles and expected turning model.
- Motor assignment, direction, external gearing, models, firmware, and brakes.
- Link masses, centers of mass, inertias, payload, and welding forces.
- Joint, travel, speed, acceleration, current, and temperature limits.
- IMU and stereo-camera models and mounting transforms.
- Work surface geometry and expected curvature.
- Target path-speed, heading, lateral, and endpoint tolerances.
- Proposed safety relay, contactor/STO, physical ESTOP, and brake circuitry.

## Immediate next milestone

IMU serial acquisition and sensor topics are implemented; mounting validation and
state estimation remain pending. See [source ownership](SOURCE_LAYOUT.md) for the
current package boundaries.

Differential mixing, simulated chassis tests, WASD teleop and a read-only
MuJoCo motor-feedback viewer are implemented. The three-motor bench uses
IDs 1/2 on CAN1 and ID 3 on CAN2, with motor 4 explicitly omitted.
Single-stick radio input now shares the WASD command path; measure its channel
assignments/endpoints and verify RF-loss behavior before physical commissioning.
Next confirm the complete physical wheel mapping, external gearing, brake
details and model-specific limits, and implement command arbitration and the
safety supervisor. Controlled host/link-loss and loaded stopping tests remain
outstanding. Software simulation results do not establish those hardware properties.
