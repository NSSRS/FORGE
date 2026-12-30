# FORGE robot controls and simulation

**Main 3 is the primary application:** [launch, modes and workflow](docs/MAIN_PROGRAM.md).
`bash scripts/main_program.sh --simulate` opens wall control and the simulated
welder in one application. Standard arm/chassis motion remains available with
`--motion-mode standard`; `--welder off` selects motion-only rehearsal.
Main 1/2 are [archived](docs/archive/main_1_main_2/2026-12-29/README.md);
their old launch names redirect to Main 3 without automatic hardware or sudo.
Actual welding output remains disconnected.

Motor control, sensing, teleoperation and visualization for the magnetic
wall-climbing welding robot. Native Ubuntu 24.04 is the deployment target.
ENCOS drives the chassis; six Damiao motors drive the arm through DM-MC02.

**December 29 mounted recovery study:** [vertical/inverted candidate poses and CAD clearance](docs/MOUNTED_RECOVERY.md).
Thirteen mounted cases have checked offline paths; four head-down rests remain
blocked. Start recovery to settled weld-ready is limited to 10 s (8.74–9.60 s in
the accepted simulation sweep). Reserve 732 mm nominal space outward from steel
before real cable/shield/tracking allowances. Hardware qualification is pending.
Depth seam sensing and spatter protection are queued in the
[TODO registry](docs/ARM_LAYER_TODOS.md). The shared camera/IMU mounting area is
pla_7_2 and the main CF tube; the [mounting-space reference](docs/design/camera_imu_mount/README.md)
is saved for the operator's bracket design. IMU connections are established;
physical mounting and calibration remain deferred.

## Current status — December 29

- **Welder research (December 25):** [full handoff](src/welding_machine/HANDOFF_2026-12-25.md).
  DC/Cre/OFF panel mapping and two short V6 arc tests are recorded. Preserve
  the successful V6 baseline; V7 initial-ignition retries are explicitly
  **EXPERIMENTAL**, with offline tests only and no production qualification.
  The subsequent [first MAIN 3.0 crawl and raw logs](docs/measurements/main3-crawl-2026-12-25-171302/)
  are published: average wheel speed matched 3 mm/s. Qt startup and Ctrl+C
  cleanup were repaired; torque remains a partially covered current-derived estimate.

- **Main consolidation (December 29):** one Main 3 application now owns
  standard and wall motion plus simulated welding. See the
  [primary guide](docs/MAIN_PROGRAM.md) and
  [verification record](docs/measurements/main-consolidation-2026-12-29.json).

- **December 23 welding torque update:** both planning and hardware default to
  `arm_rig_weld_125_percent.json`, allowing 125% rated torque on A1–A6.
  A1 requires updated MC02 firmware capability `0x08000000`; see
  [the effective limits and compatibility](docs/DAMIAO_TORQUE_LIMITS.md#welding-at-125-of-rated-torque-2026-12-23).

- **Mounted arm and chassis welding:** use the [combined launch and sequence](docs/WELD_MOTION.md#driving-the-installed-chassis-during-welding).
  `scripts/main_program.sh` loads ROS after sudo and uses the workspace Python.
  Hardware uses the Dec 18 mapping/standby and fixed A4 cable center at
  −184.262166° raw. The explicit supported A2 rest retreat and faster runtime
  geometry checks retain the 80 ms feedback cutoff and mechanical guards.
  Chassis feed starts only with welding; slots are 0/1/3/4 and the corrected
  forward signs are **+,+,−,−** for IDs 1–4, with 5 RPM / 2 A limits.
  See the [Dec 18 change and verification record](docs/measurements/assembled-weld-integration-2026-12-18.md).

- **Software E-stop:** keyboard/dashboard **X** latches stop and **R** requests
  recovery without resuming old commands. The arm requests torque disable,
  chassis outputs shut down, welding motion cancels and the light is commanded
  red. Pocket SA/SD mappings and the physical gun stop hook remain blank;
  ENCOS torque-off and lamp wiring remain unverified. See the
  [controls and limits](docs/EMERGENCY_STOP.md) and
  [remaining integration work](docs/ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration).
- **Welding-gun selection:** the arm mirror and main program default to the
  **1.75 kg APG35F air-cooled** assembly. The preview floor is advisory for
  the arm. Select `--gun apw503_water` for the **1.96 kg APW503**. Both
  six-cycle plans pass offline with the gun-load profile. See
  [selection and comparison](docs/WELDING_GUN_SELECTION.md).
- **Historical water-cooled welding:** the operator selected **v7**, with exact sampled commands and
  bounded A1/A6 response compensation. Matched-cycle tip RMS is 2.168 mm and
  orientation peak 0.759 deg; startup still peaks at 1.095 deg. Further tuning
  and ILC are deferred. Preserve the [baseline and reusable scheme](docs/measurements/arm-weld-v7-baseline-2026-11-24.json).
- **ENCOS:** all four motors passed the 5 RPM signed-motion/stop test on
  slots 0/1/3/4; the operator reported normal viewer/keyboard behavior. Use
  `bash scripts/run_motor_test.sh --four-motors`. IDs 1/2 are on CAN1 and 3/4
  on CAN2. The operator confirmed the [wheel mapping](docs/DIFFERENTIAL_DRIVE.md#model-source-and-hardware-mapping)
  on Nov 25. The operator closed [COMMS-01](docs/ARM_SESSION_HANDOFF.md#comms-01-closure)
  on Nov 26 after isolated reply loss and recovery passed on both CAN ports.
  [Loaded stopping and host-loss qualification](docs/CHASSIS_MODEL_COMMS_TODOS.md) remain open.
- **Arm setup:** the gun-load firmware/ranges are deployed; routine runs need
  no setup or flash. Use the explicit matching profile. HOLD-01, PLAN-01 and
  BASE-04 are closed; do not reopen their historical incidents.
- **ROS integration:** the broader ROS-02 production lifecycle remains deferred;
  the Dec 3 software E-stop work is tracked separately under SAFETY-01.
- **Atomic arm commands:** BASE-06 is complete on firmware `cd93f9b3 / 0x7FFFF8F`.
  Supported six-joint group holding, configuration readback and final
  disable/mode restoration passed Nov 26; see the [deployment record](docs/measurements/arm-base06-deployment-2026-11-26.json).

Read [the current handoff](docs/ARM_SESSION_HANDOFF.md), then the
[mounted arm/chassis command](docs/WELD_MOTION.md#driving-the-installed-chassis-during-welding).
The [V7 operator command](docs/ARM_RIG_TEST.md#weld-motion-accuracy-test)
and response measurements describe the previous arm-only mounting.
Open work lives in the [arm registry](docs/ARM_LAYER_TODOS.md) and
[chassis registry](docs/CHASSIS_MODEL_COMMS_TODOS.md). Original V7/motor source
logs and checksums are in the [Nov 24 archive](docs/measurements/weld/2026-11-24/README.md).
Unknown calibration stays null and production qualification stays false.

Pocket combined control uses **left stick for chassis**, **right stick for the
selected arm motor**, SB/SC selection and held SE. See [Pocket controls](docs/POCKET_ARM_CONTROL.md).
The combined launcher still defaults to the retained three-motor profile;
select the four-motor profile explicitly as described below.

## Arm base-layer APIs and cross-layer work

See [base-layer contract, CAN budget and cached APIs](docs/ARM_BASE_LAYER.md)
and [cross-layer TODO registry](docs/ARM_LAYER_TODOS.md). Each affected package
has a local `TODO.md` linking its open responsibilities. Cached telemetry and
manual-travel/readback firmware are deployed; physical bus/fault/load qualification
remains open. Historical bench notes below
must not be used to infer current IDs or loaded-arm readiness.

## Damiao arm bench status

As of 2026-11-05, all six motors have distinct programmed/read-back IDs and
passed the saved 14-stage unloaded group/individual sequence, with disable
and mode restoration verified. A1 is on CAN1; A2..A6 are on CAN2.
Successful repeat sessions reuse configuration without routine resets or flashes.
See [current evidence and historical bench notes](docs/DAMIAO_ARM.md),
[ID inventory](docs/ARM_MOTOR_IDS.md) and [test commands](docs/DAMIAO_MOTOR_TESTS.md).
The old fixed CAN2/ID1 4340P script does not match the current programmed IDs.
Production ROS, calibrated joint limits and loaded-arm operation remain unvalidated.

## Keyboard remote control

Use `bash scripts/remote_control.sh --simulate --domain 95` to open the chassis
W/S/A/D pane and manual arm joint window offline. For supported hardware, close
the Main Program and use `bash scripts/remote_control.sh --supported` as the
normal desktop user. See [launch and key controls](docs/REMOTE_CONTROL.md).

## Manual arm joint control

Use `bash scripts/control_arm.sh` for the supported six-axis manual panel,
without position capture. On the currently commissioned rig, append
`--plan src/robot_description/config/arm_rig_gun_a2_a6_load.json` to match the
changed feedback ranges. `bash scripts/record_arm_positions.sh` opens the
separate reference recorder. The reusable [model-guided calibration tool](docs/ARM_MODEL_CALIBRATION.md)
calculates paths at measured poses and records constraints for changed gear.

[Position API and keyboard joint jog](docs/ARM_POSITION_JOG.md): run
`python3 scripts/jog_dm_arm.py --simulate`, select 1..6, press E once and hold an arrow in the desktop window; release stops.
Hardware execution requires the documented unloaded or mechanically supported fixture.
ENCOS WASD driving remains separate.

For A1 temporarily disconnected, follow the
[A2–A6 rig test and expected behavior](docs/ARM_RIG_TEST.md): disabled feedback
check, then optional 5°/s keyboard jogging with operator-observed manual travel. This mode
still disables torque on stop. See the
[arm file map](docs/SOURCE_LAYOUT.md#arm-controls-and-rig-test-file-map) for the
owning modules, profiles, entry points and report/log locations.

## Robot model and preview

To inspect the default APG35F in the main program with fake motors and outputs
initially off, run

```bash
.venv/bin/python scripts/main_program.py --simulate --arm --profile weld
```

Gun-specific source assets live in `src/robot_description/tool_profiles/`;
selection creates a separate cached model and preserves the original MJCF.
See the [robot-description package](src/robot_description/README.md).

See [model setup, coordinates, collisions and compatibility](docs/ONSHAPE_ARM_PREVIEW.md).
From this checkout, create .venv and install src/simulation/requirements.txt, then:

```bash
.venv/bin/python scripts/preview_native.py --renderer gpu
```

This is static posing: click Simulation > Pause to enable Joint sliders.
D3's passive linkage follows kinematically; no physics steps run.
For full physics, magnets, WASD driving, terrain and telemetry:

```bash
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA .venv/bin/python scripts/preview_sim.py
```

The default arm angles are [0, 0.0942, -0.44, 0, -0.188, 0] radians.
These are the CAD preview defaults, separate from the measurement-derived
controller standby and raw hardware encoder coordinates.

For the six-joint collision-clearance study, run
`.venv/bin/python scripts/preview_arm_sweep.py`. See
[candidate intervals and limitations](docs/ARM_COLLISION_STUDY.md). The D3 rod
assembly uses exactly 150 mm between connection centers; the 140 mm bare-rod mesh
is unchanged. These sampled intervals are not hardware operating limits.
MoveIt/Mink integration remains future work.

## Python motion interface

Write application logic in Python; the **C11** shared library owns the SOEM
EtherCAT loop. This is C, not C++. The first interface supports one bridge and
1-4 unique motor IDs, with independent commands for each motor. By default, configuration
entries 1-3 use CAN1; the fourth uses CAN2. Explicit `motor_slots` can override
this routing. The current [four-motor chassis bench](docs/CAN2_BENCH.md) uses
IDs 1/2 on CAN1 and IDs 3/4 on CAN2:

| API | Meaning |
|---|---|
| `bus.velocity(id, rpm)` | Mode 2: signed output-shaft speed |
| `bus.position(id, degrees)` | Mode 1: absolute output-shaft position |
| `bus.state(id)` | Position, velocity, phase current, temperature, motor error |
| `bus.snapshot()` | Cached per-field telemetry ages and EtherCAT health, without new bus queries |
| `bus.stop()` | Request zero speed for all active motors |
| `bus.check()` | Raise on a latched fault |

Both manual driving and future automatic chassis trajectory tracking can use
this velocity interface. The [differential chassis controller](docs/DIFFERENTIAL_DRIVE.md)
maps timestamped chassis velocity and WASD teleop to four motor RPM targets using
the preserved four-driven-wheel simulation layout. Wheel mapping, forward signs
and 1:1 gearing were operator-confirmed on Nov 25. The operator resumed mounted
weld feed on Dec 18 and requested reversal after observing backward travel;
the four-motor profile now commands forward with signs `+,+,-,-`.
State estimation and trajectory tracking remain future work. Teleoperation now
uses chassis W/S/A/D only, with keyboard or proportional
single-stick radio input in the same executable. See
[radio calibration and operation](docs/RADIO_CONTROL.md) and
[ROS 2 motor-control status](docs/ROS2_MOTOR_CONTROL_STATUS.md).

Run the independent-motor example without hardware (Python 3.10+):

```bash
PYTHONPATH=src python3 scripts/independent_motors.py
```

Or on PowerShell:

```powershell
$env:PYTHONPATH = 'src'
python scripts/independent_motors.py
```

For native Ubuntu 24.04 builds, follow the
[workspace build guide](docs/ENCOS_WORKSPACE.md#build-on-ubuntu). It builds the
C utilities and shared library and runs hardware-free protocol/Python tests.
See **[Python setup, examples, deadlines, and limitations](docs/PYTHON_CONTROL.md)**
before hardware use. Supplier files and the local equipment record stay outside Git.
The **[robot platform roadmap](docs/ROBOT_PLATFORM_ROADMAP.md)** defines the planned
ROS 2 nodes, teleoperation, localization, trajectory tracking, and ESTOP architecture.

## Repository layout

```text
src/
  encos_driver/    ENCOS chassis C11 EtherCAT driver and bench utilities
  damiao_firmware/ DM-MC02 arm firmware, USB protocol and watchdogs
  robot_description/ Shared MJCF/meshes, independent welding-tool profiles and motor inventories
  controls/       Shared planners, simulation control and real ENCOS/Damiao weld execution
  welding_machine/ Read-only Modbus RTU/TCP commissioning probe
  simulation/     MuJoCo previews, CAD integration, terrain and rendering
  motors/         Python motor API, simulator and native commissioning
  motor_control/  ROS motor driver, chassis mixing and ROS commissioning
  imu/            ROS IMU node, serial protocol and terminal reader
  stereo_cam/     Orbbec RGB/depth/stereo IR integration and stream checks
  seam_detection/ Observation-only RGB joint edge detection
  teleop/         Keyboard and radio command input
  visualization/  Measured-state relay, mirror model and MuJoCo viewer
  bringup/        System launch files, shared profiles and pane/session manager
scripts/          Thin launch wrappers and build/setup helpers
tests/            Protocol, simulator, ROS and fake-hardware verification
docs/             Architecture, setup and commissioning documentation
```

Each ROS package has an inner Python module of the same name; its outer
directory contains `package.xml`, setuptools metadata, and resources.
Build output, installed packages, and logs are generated locally and untracked.

## Welding machine Modbus

The Ready console v10 supports [measured current/voltage linearization](src/welding_machine/LINEARIZATION.md)
with offline fitting and explicit calibration profiles. E01 stays unavailable
in that console. Original manuals are held in a separate local private archive;
see the [reference index](src/welding_machine/MANUALS.md).

The [command tester](src/welding_machine/COMMANDS.md) implements the supplied
Megmeet E01–E64 send map with preview-first raw writes. See
[manufacturer research](src/welding_machine/RESEARCH.md) for interface identification.

The standalone read-only probe supports direct Modbus RTU and Modbus TCP.
The [connection and bring-up guide](src/welding_machine/README.md) covers
the supplied source archive, USB/RS-485 wiring, Ethernet and the vendor ACRN
relay. Obtain the machine-specific pinout and register map before connecting.

## IMU sensor

Connections are established. The HWT9052-H485 shares the proposed camera bracket
at pla_7_2 / the main CF tube; the operator will draw the final part from the
[saved mounting-space layout](docs/design/camera_imu_mount/README.md).
Final seat geometry, physical mounting, measured sensor-to-chassis extrinsics
and orientation calibration remain future work under
[IMU-01](docs/ARM_LAYER_TODOS.md#imu-01--choose-record-and-calibrate-the-imu-mounting-deferred).

The HWT9052 high-precision Modbus IMU has been read through native Ubuntu serial
in WSL 2. Use `./scripts/run_imu.sh` for the ROS node or
`python3 scripts/read_imu.py` for standalone terminal output; run one at a time.
ROS topics are `/imu/data_raw`, `/imu/data_rpy` (roll/pitch/yaw in radians), and
`/imu/mag`. See [IMU setup and interface](docs/IMU_SETUP.md) for USB attachment,
permissions, message fields, calibration limits, and validation. Robot-frame
orientation and pose-estimator integration remain future work.

## Stereo camera

The Orbbec Gemini 338Le uses the official ROS 2 driver through the `stereo_cam`
package. Run `./scripts/setup_stereo_cam.sh`, then `./scripts/run_stereo_cam.sh`.
See [camera setup](docs/STEREO_CAM_SETUP.md) for networking, RGB/depth/IR topics,
filters, calibration, and the RGB-only 30 FPS default and optional 60 FPS streams.

For observation-only joint edge detection on the RGB stream, run
`bash scripts/run_seam_edges.sh`. See [seam edge detection](docs/SEAM_EDGE_DETECTION.md)
for the live controls, ROS output images, and pixel-only measurement limits.

## Combined system test

Use [the full-system bench guide](docs/FULL_SYSTEM_TEST.md) to launch the IMU,
camera, calibrated Pocket controller and three-motor driver together.
`bash scripts/run_system_test.sh` starts the **actual three-motor bench**, asking
for sudo when needed, with the saved IMU/ESP32 ports and Pocket left stick.
For the four-motor configuration, close the standalone motor session, then use:

```bash
bash scripts/run_system_test.sh \
  config:=/home/forge2/forge2_ws/src/bringup/config/chassis_four_motor_bench.yaml
```

This combined four-motor/sensor run remains to be physically validated.
Use `bash scripts/run_system_test.sh simulate:=true` for simulated motors.
The camera window shows RGB at a requested 30 FPS with received-FPS and CPU/RAM
diagnostics. Camera-only wrappers use shared-memory DDS for smooth local video;
the combined motor launch retains its existing transport settings.

## Documentation

| Guide | Contents |
|---|---|
| [Transport case 866045](docs/TRANSPORT_CASE_866045.md) | Five-module packing, 42.49-degree frame tilt, foam concept, PDF and one-page overview |
| [Source organization](docs/SOURCE_LAYOUT.md) | Package ownership, script placement, and generated build folders |
| [Workspace](docs/ENCOS_WORKSPACE.md) | Repository layout, native build, and C utility commands |
| [Python control](docs/PYTHON_CONTROL.md) | Installation, API, command deadlines, and driver limitations |
| [IMU setup](docs/IMU_SETUP.md) | Native serial, standalone/ROS readers, topics, units, calibration and fusion status |
| [ROS 2 commissioning](docs/ROS2_MOTOR_CONTROL_STATUS.md) | Topics, keyboard behavior, build/run, and DDS setup |
| [E-stop and reconnect](docs/EMERGENCY_STOP.md) | X/R, pending Pocket safety mapping, motor/gun/light interfaces and delivery limits |
| [Radio control](docs/RADIO_CONTROL.md) | ESP32 serial input, single-stick calibration, and proportional WASD control |
| [Differential chassis control](docs/DIFFERENTIAL_DRIVE.md) | Simulation geometry, four-wheel mapping, chassis launch and WASD control |
| [Bench procedure and record](docs/ENCOS_TEST_BENCH.md) | Wiring, acceptance checks, dated measurements and outcomes |
| [Protocol reference](docs/ENCOS_BRINGUP.md) | Packet units/encoding, vendor findings, and original bring-up design |
| [Platform roadmap](docs/ROBOT_PLATFORM_ROADMAP.md) | Planned chassis control, localization, and safety architecture |
| [Motor telemetry](docs/MOTOR_TELEMETRY.md) | ENCOS/Damiao cached data, ROS topics, units and freshness limits |
| [Welding-gun selection](docs/WELDING_GUN_SELECTION.md) | Independent water/air profiles, corrected mounting, calibration routing and speed comparison |
| [Weld motion](docs/WELD_MOTION.md) | Measured alignment, motor constraints, CMA-ES, hardware control and plan animation |
| [Open work](docs/ARM_LAYER_TODOS.md) | Arm welding acceptance, deferred load compensation and sensor/ESO feedback |
| [Chassis/model open work](docs/CHASSIS_MODEL_COMMS_TODOS.md) | Geometry, four-wheel mapping, communication and physical acceptance |
| [Tests](tests/README.md) | Coverage and native/portable test commands |

## Live motor visualization

[Mirror measured motor movement in MuJoCo](docs/MOTOR_MIRROR.md) using the
full robot in `src/robot_description/mujoco/` and a read-only `/joint_states`
relay. Run `scripts/setup_motor_viewer.sh` once for its environment. Only wheel
feedback is displayed, and arm joints remain at their saved pose. The explicit
four-motor profile displays all four; the retained three-motor profile marks
motor 4 absent.

## Existing bench utilities

- `encos_query`: discovery and read-only telemetry.
- `encos_assign_id`: guarded ID assignment with one isolated motor.
- `encos_motion`: bounded positive position excursion and return.

The original utilities remain available. See the [workspace guide](docs/ENCOS_WORKSPACE.md),
[protocol reference](docs/ENCOS_BRINGUP.md), and [bench procedure](docs/ENCOS_TEST_BENCH.md).
Do not run more than one EtherCAT master on the interface.

## Verification and limits

The new library compiles on Ubuntu 24.04. Protocol vectors, Python simulation,
and native-thread tests with a fake SOEM bridge cover independent motion,
validation, command expiry, feedback/transport faults, and cleanup.
The native Python path and temporary ROS 2 commissioning path have completed
bounded tests with three secured, unloaded physical motors. The Nov 24 native
commissioning run also passed with all four on the split bus. This does not
validate loaded robot motion, traction, braking, or host-loss behavior.

Every active motor needs an explicit command refresh within 250 ms. The C worker
attempts zero-speed commands on timeout/fault/close, then clears its outputs.
Mechanical stopping after host loss still requires bench verification. Motor/fixture limits must
be supplied explicitly; no model-specific safe settings are assumed.

## Package migration

Package and executable names now omit `forge_`. Examples:
`ros2 run motor_control motor_driver`, `ros2 run teleop keyboard_teleop`,
`ros2 run visualization motor_state_relay`, `ros2 run imu imu`, and
`ros2 launch bringup chassis.launch.py`. Node names and YAML keys were updated
together; ROS topic names are unchanged. Start a fresh terminal and rebuild
before using the renamed packages. Source `scripts/ros2_env.sh` for the shared
configuration and source-tree `motors` API. Native library output is now under
`build/encos_driver/`. See [source organization](docs/SOURCE_LAYOUT.md).

## Damiao arm motor tests

[8009P, 4310P and full-arm test preparation](docs/DAMIAO_MOTOR_TESTS.md) provides
individual outward/return and six-motor sequential/concurrent tests through
`scripts/test_dm_arm.py`. CAN1 is reserved for the 8009P alone. All six motors
passed the saved unloaded sequence on Nov 5; six-axis disabled checks and
reference capture followed on Nov 12. These dated results do not qualify the
new welding trajectory. Use the current inventory and matching firmware;
normal sessions do not require reflashing or resetting motor configuration.


Mounted recovery correction (Dec 29): earlier overhang target/route passes are withdrawn after a 274.452 mm steel intersection. See `docs/MOUNTED_RECOVERY.md` for the all-six-unpowered v2 study and blocked cases.

Static hanging update (Dec 29): the current mounted review begins stationary and checks the complete route into the original APG35F welding pose. See `docs/MOUNTED_RECOVERY.md`; v2 release oscillations are excluded.
