# Source organization

Native Linux is the deployment target. The ROS Python packages use ament_python:
`src/<package>/package.xml`, `setup.py`, and `<package>/` importable modules.

| Directory | Responsibility |
| --- | --- |
| encos_driver | C11 EtherCAT/SOEM driver and native utilities; built with CMake |
| motors | ENCOS chassis API/simulator and separate Damiao USB arm API; editable installation via root pyproject.toml |
| damiao_firmware | Portable C11 arm controller and STM32H723 MC02 board firmware; independent build |
| motor_control | ROS driver, chassis mixing, bounded ROS commissioning |
| imu | Independent IMU serial protocol, CLI and ROS node |
| stereo_cam | Orbbec camera integration, RGB/depth viewer with CPU/RAM/FPS overlay, and bounded image/calibration check |
| seam_detection | RGB joint edge candidates and annotated/edge images; no motor output |
| teleop | Keyboard/radio command generation; uses motor_control command helpers |
| visualization | Read-only relay and measured-state MuJoCo display |
| controls | [Coordinated motion](../src/controls/README.md): shared planning/CMA-ES, simulation controller and real ENCOS/Damiao weld execution |
| welding_machine | [Read-only welder Modbus RTU/TCP and connection guide](../src/welding_machine/README.md) |
| simulation | MuJoCo model integration, previews, rendering, terrain and linkage closure |
| robot_description | Shared MJCF/meshes and resource lookup, chassis/arm motor inventories and Xacro macros |
| bringup | Shared YAML/DDS profiles, ROS launch files, four-pane session manager |

The motor simulator remains with motors because it substitutes for hardware.
Full physics simulation and the arm/chassis CAD model live in this checkout.
By default, native previews and the motor overview read src/robot_description/mujoco/ directly.
Selected weld sessions use the validated complete cache for their tool.
The seam_detection package contains the initial image-space edge detector.
robot_description contains the shared MJCF model, motor inventories and Xacro macros; no localization package has been created.

## Weld planning and telemetry ownership

`src/controls/controls/controller/` owns measured sign/offset alignment, Damiao
constraints, MuJoCo D3-closed IK, retiming and CMA-ES. `controller/preparation.py`
owns the acceleration-bounded path clock, progress watchdog and preparation-time
budget report used during recovery/approach. `controller/tracking.py` owns bounded
PID/velocity lead, finite-leg braking and exact sampled-reference command shaping.
`controller/weld_response.py` owns bounded A1/A6 periodic response compensation
and the shared startup reference; v7 is the water-cooled baseline.
`controller/motion_feedback.py` estimates mechanical Hz/travel from cached samples.
These controller modules do not own transport or write drive parameters.
Sibling `hardware/` owns
`weld_ports.py`, `weld_control.py` and `main_app.py`; sibling `simulation/` keeps
the original dynamic weave controller. The hardware `weld_plan.py` is a small
compatibility export; the shared planning algorithms live in `controller/`,
with selected-tool adapters in `tools/`.
`controller/preparation_search.py` compares bounded staging candidates and
preserves the full weld endpoint and requested raised approach. Hardware use
requires explicit `--optimize-preparation` and Start recovery in the panel;
searching or loading a plan cannot enable motors.
`controller/path_sampling.py`, `collision_filter.py` and `planning_cache.py`
own static geometric sampling, arm-pair-preserving contact filtering and bounded
reuse of unchanged model/weave inputs. `simulation/planner_benchmark.py` owns
seeded offline experiments; `scripts/benchmark_weld_planner.py` is its launcher.
`controller/endpoint_recovery.py` owns the reviewed A3 startup allowance and
inward-only backoff. It is a separate preparation stage; normal mapping and
travel limits remain strict. `simulation.arm_calibration.ExplicitStops` supplies
triangle contact depth for the separating-contact check. The controller, native
owner, preview and journal share the explicit retreat policy.
`controller/shoulder_recovery.py` adds the explicit supported A2 resting-stop
policy for the mounted APW503 map, with its own angle/contact envelope and normal
handoff. Hardware `WeldGeometry(runtime_guards=True)` keeps mechanical constraints
on the owner thread and leaves advisory scene contacts to planning/preview.
`controller/measured_start.py` owns the hardware-only observed starting pose and
temporary recovery extent. It preserves saved calibration, cable bounds and
the selected spatial policy, and expires before approach/welding. General model
clearance is advisory for hardware; explicit mechanical stops, D3 closure and
cable limits remain enforced. Simulation retains strict spatial checks.
`hardware/weld_ports.py` explicitly latches settled endpoint holds without
changing position, mode or speed allowance. Native drive-gain writes are not implemented.
`hardware/weld_dashboard.py` derives read-only state/progress presentation.
`teleop/arm_telemetry_widgets.py` shares cached torque/temperature cards, bounded
trends and peaks between manual and weld windows. No widget owns a transport.
`hardware/weld_recording.py` persists cached evidence on a bounded writer thread;
it does not own a transport or renew motor leases. `hardware/hold_analysis.py`
provides offline per-attempt/stage timing, torque, temperature and hold summaries;
`scripts/analyze_weld_hold.py` is its thin launcher. `hardware/weld_accuracy.py`
compares planned, dispatched and measured positions during a recorded pass.
`scripts/analyze_weld_accuracy.py` launches it offline.

`scripts/main_program.py`, `fit_arm_model.py` and `optimize_weld.py` are thin
entry points. `scripts/main_program.sh` sources ROS after elevation, then runs
the same Python Main Program entry point; `--check-environment` is import-only.
`scripts/render_weld.py` delegates to
`src/simulation/simulation/weld_animation.py` for checked saved-plan playback.
Motion policy is in `src/controls/config/`; candidate alignment/standby and
their provenance are in `src/robot_description/config/`. See [WELD_MOTION.md](WELD_MOTION.md).

ENCOS snapshot ABI/cache belongs to `src/encos_driver/`, its Python wrapper to
`src/motors/`. ROS messages are built in `src/motor_control/motor_control/telemetry.py`
and published by the existing arm/chassis owners. No extra bus owner or enabled
CAN register polling is added. See [MOTOR_TELEMETRY.md](MOTOR_TELEMETRY.md).

`motors/torque_limits.py` resolves the 12-20 Nm wheel budgets for the ROS and
weld owners, using the measured motor curve internally. `motors/current_limits.py`
retains legacy current-profile support and validates internal wire limits. `motors/journal.py` provides their shared bounded asynchronous
writer; weld recording re-exports the existing SessionJournal API.
`motor_control/rpm_ramp.py` is the optional ROS chassis ramp; zero requests
bypass it. `motor_control/wall_profile.py` prepares dated run profiles offline,
through the thin `scripts/prepare_wall_drive.py` wrapper. See
[wall-drive handoff](WALL_DRIVE_HANDOFF.md).

`src/controls/controls/tools/` owns gun selection, fresh-session routing and the
separate air geometry, tracking, standby and acceleration-allocation adapters.
It reuses the shared planner/controller and sole transport owner. Package data
and corrected meshes live in `src/robot_description/tool_profiles/`; the
`robot_description.tool_profiles` module validates profiles and materializes
complete, identity-bound model caches. The original `mujoco/` stays unchanged.
See [gun profiles and compatibility](WELDING_GUN_SELECTION.md).

## Software safety ownership

`src/motors/safety.py` supplies shared ROS safety messaging without taking a
motor/serial connection. Existing chassis, ROS arm, Pocket, manual keyboard and
weld owners retain their own stop latch and recovery checks. Pocket's optional
measured safety-switch policy is `teleop/pocket_safety.py`; its unconfigured
fields live beside the existing mappings in `src/bringup/config/`.
The light's existing serial owner handles red indication. The prepared gun
stop callback is intentionally unconfigured. See [E-stop/reconnect](EMERGENCY_STOP.md)
and [SAFETY-01](ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration).

## Scripts audit

Moved reusable implementations out of scripts:
- mujoco_motor_viewer.py → visualization/mujoco_motor_viewer.py
- run_motor_test.py and motor_test_session.py → bringup modules
- run_three_motor_velocity.py → motors/commissioning.py
- run_ros_motor_command_test.py → motor_control/commissioning.py
- IMU decoding, CLI and ROS implementation → imu modules

Small wrappers retain the familiar commands. Build/setup/environment shell
helpers remain scripts, as do the short independent-motor example and guarded
shell bench sequence. The standalone motor_test_session.py helper is removed
from scripts because it is imported implementation, not a user command.
Temporary Windows IMU bridge and duplicate decoder were already removed.

Topics are unchanged. Packages, node names, executable names, YAML keys and
documentation now use unprefixed names. Class names with Forge prefixes are
internal Python identifiers and were retained to avoid unrelated changes.
The C binary encos_query remains a read-only query utility inside encos_driver.
`encos_feedback_probe` also lives in `src/encos_driver/`, with passive serial
capture isolated in `probe_serial.c`. It owns the query-only EtherCAT session;
the offline `motors.encos_debug` analyzer reads saved journals and is launched
through the thin `scripts/inspect_encos_debug.py` wrapper.

## Build and validation

The detailed [arm file map](#arm-controls-and-rig-test-file-map) below identifies
the rig test's sources, profiles and generated evidence.

```bash
./scripts/build.sh
source /opt/ros/jazzy/setup.bash
colcon --log-base logs/colcon build --base-paths src --build-base build/ros2 --install-base install/ros2 --symlink-install
source scripts/ros2_env.sh
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ENCOS_TEST_LIBRARY="$PWD/build/encos_driver/libencos_driver_test.so" \
  .venv/bin/python -m unittest discover -s tests -p 'test_*.py'
./scripts/run_motor_test.sh --simulate --dry-run
./scripts/run_motor_viewer.sh --check
```

encos_driver and motors carry COLCON_IGNORE because their CMake and Python API
builds are independent of colcon. The environment helper adds the source API
to PYTHONPATH. The GUI pane manager and viewer wrappers are checkout tools;
they intentionally locate models/config relative to this workspace.
The complete suite needs the configured simulation/calibration/search environment
and ROS/PyQt5 system packages; see [test setup](../tests/README.md). Native CTest
only runs the driver/firmware tests and has no model dependency.

## Generated folders

| Path | Contents |
| --- | --- |
| `build/encos_driver/` | CMake objects, native utilities, shared libraries, and tests |
| `build/encos_driver/_deps/soem-src/` | Pinned SOEM dependency source used by the native build |
| `build/ros2/` | Colcon build products for the ROS packages |
| `build/motor_viewer/` | Viewer Python environment |
| `build/arm_tests/` | Generated arm commissioning/check/jog JSON reports |
| `build/simulation/` | Generated clearance-study JSON, MP4 and still images |
| `build/weld/` | Candidate search reports, fingerprinted plans, controller traces and rendered animations |
| `build/simulation/tool-models/` | Complete validated per-tool MJCF caches, separate from source assets |
| `build/weld/apg35f_air/` | Separate air session reports and calibration-bound derived standby poses |
| `install/ros2/` | Installed ROS executables, resources, and environment setup |
| `logs/` | Colcon and local run logs |
| `logs/arm_tests/` | Dated software-test/build evidence and artifact manifests; not physical acceptance |

These are ignored generated assets, not additional source packages. Keep the
viewer environment and SOEM dependency for offline reuse. Deleting them
requires rerunning their setup/build helpers and may require downloads.
The old encos_query build and before-rename ROS build/install folders were removed.
The source snapshot remains locally at `tmp/before-package-reorganization.tar.gz`.

## Robot descriptions and displays

The original water-cooled full-robot MuJoCo model lives in src/robot_description/mujoco/ and is
used by the previews and motor viewer. robot_description packages the MJCF assets; motor Xacro macros and inventories remain installed too; a calibrated full-robot URDF remains unavailable. See [Damiao arm](DAMIAO_ARM.md).
Robot-to-IMU and robot-to-camera mounting transforms are not implemented yet.
IMU connections are established, but location selection, physical mounting and
measured extrinsics/calibration are deferred under IMU-01; see
[the IMU package TODO](../src/imu/TODO.md). Camera mount/seam work is SEAM-02.
The stereo camera driver supplies its internal optical transforms and image
streams; see [camera setup](STEREO_CAM_SETUP.md). The IMU publishes sensor readings; it is not a pose estimator.

The convenient combined command `bash scripts/run_system_test.sh` defaults to
actual motors on the commissioned bench; add `simulate:=true` for simulation.
Camera defaults are RGB-only 1280x800/30 FPS, with optional 60 FPS streams.
Camera-only wrappers source `scripts/camera_env.sh` to select bringup's installed
`fastdds-camera-shm.xml`; combined motor transport remains unchanged. The image
viewer uses `stereo_cam/frame_buffer.py` for bounded latest-image delivery.

## Full robot modeling

`src/robot_description/mujoco/` contains the current arm/chassis meshes and MJCF. `src/simulation/simulation/` contains
geometry, D3 closure, colors, terrain fitting, magnets and simulated actuation.
The scripts/ launchers and simulation package and read-only wheel overview use this model.
The overview reads src/robot_description/mujoco/scene.xml directly; old build/motor_viewer/model
snapshots are unused. The separate Damiao host API, MC02 firmware, ROS interface and bench tests remain in their existing packages.

### Modeling package boundaries

- `src/simulation/simulation/`: all preview/export implementations and simulation helpers.
- `src/simulation/requirements.txt`: pinned simulation/export dependencies.
- `src/robot_description/mujoco/`: shared scenes, meshes, default pose and CAD export template.
- `src/robot_description/robot_description/paths.py`: one resource lookup for source and installed packages.
- `scripts/`: thin launchers only, including preview_native.py, preview_sim.py, preview_arm.py, export_onshape.py, integrate_sim.py and terrain.py.
- `tests/`: behavioral and package-layout regressions.

Both packages follow the existing ament_python setup.py/package.xml/resource layout.
Source launchers work from any current directory. Colcon installs the shared model
under share/robot_description/mujoco. Set FORGE_MODEL_DIR to an explicit writable
model copy when generating terrain from an installed package. CAD export/integration
requires a source checkout; generated backups go under build/simulation/backups/.

`scripts/remote_control.sh` selects the existing combined keyboard workspace
in `bringup/run_motor_test.py`: four-wheel driver/keyboard/relay/viewer plus
`teleop/arm_keyboard.py`. It shares the authenticated terminal-session owner
and safety domain; it does not introduce another motor transport. See
[REMOTE_CONTROL.md](REMOTE_CONTROL.md).

## Arm controls and rig test file map

All source paths below are relative to the FORGE checkout (locally
`/path/to/FORGE`). Edit source/config here; `build/` and `install/` are
generated. Rebuild the affected ROS package after changing an installed asset.

| What | Source location and owner |
| --- | --- |
| Current status and next session | [docs/ARM_SESSION_HANDOFF.md](ARM_SESSION_HANDOFF.md) |
| Operator procedure, expected behavior and run commands | [docs/ARM_RIG_TEST.md](ARM_RIG_TEST.md) |
| Future calibration, holding and acceptance | [docs/ASSEMBLED_ARM_BRINGUP.md](ASSEMBLED_ARM_BRINGUP.md), [docs/ARM_LAYER_TODOS.md](ARM_LAYER_TODOS.md) |
| Disabled A2 feedback-range setup | [scripts/setup_a2_torque_range.py](../scripts/setup_a2_torque_range.py) → [src/motors/arm_a2_range_setup.py](../src/motors/arm_a2_range_setup.py); explicit write/save, full-rig checks, evidence and MCU restart lock |
| Disabled A2-A6 gun-load range setup | [scripts/setup_arm_load_ranges.py](../scripts/setup_arm_load_ranges.py) → [src/motors/arm_load_range_setup.py](../src/motors/arm_load_range_setup.py); fixed 40/12.5 Nm encoding, per-drive evidence/save, global motion lock |
| Check entry point | [scripts/test_dm_arm.py](../scripts/test_dm_arm.py), a thin wrapper over [src/motors/arm_bench.py](../src/motors/arm_bench.py) |
| Motor transport, disabled probing/explicit recovery, manual position lifecycle and fault capture | [src/motors/arm.py](../src/motors/arm.py), [arm_bench.py](../src/motors/arm_bench.py), [arm_position.py](../src/motors/arm_position.py) |
| Explicit group holding and selection without torque disable | [src/motors/arm_group_hold.py](../src/motors/arm_group_hold.py), exercised by [tests/test_arm_group_hold.py](../tests/test_arm_group_hold.py) |
| Guided raw bounds and initial-position capture from cached group feedback | [src/motors/arm_capture.py](../src/motors/arm_capture.py), `record_arm_positions.py --capture-file`, exercised by [tests/test_arm_capture.py](../tests/test_arm_capture.py) |
| Portable eight-position recording launcher | [scripts/record_arm_positions.sh](../scripts/record_arm_positions.sh) |
| Historical saved-report jitter analysis (no hardware access) | [src/motors/arm_jitter_report.py](../src/motors/arm_jitter_report.py), [scripts/analyze_arm_jitter.py](../scripts/analyze_arm_jitter.py) |
| Offline hold/payload comparison from cached journals (no hardware access) | [src/controls/controls/hardware/hold_analysis.py](../src/controls/controls/hardware/hold_analysis.py), [scripts/analyze_weld_hold.py](../scripts/analyze_weld_hold.py) |
| Archived loaded weld session, end-effector orientation criteria and offline development commands | [Nov 23 offline handoff](measurements/weld/2026-11-23/README.md), [accuracy analyzer](../src/controls/controls/hardware/weld_accuracy.py) |
| Recorded raw references and original sample evidence | [2026-11-12 reference JSON](../src/robot_description/config/arm_reference_positions_2026-11-12.json), [capture evidence](measurements/arm-reference-2026-11-12.capture.json); observation only, not runtime limits |
| Optional 2 ms jog target slew with immediate release/hold | [src/damiao_firmware/src/arm.c](../src/damiao_firmware/src/arm.c), [tests/damiao_smooth_jog_test.c](../tests/damiao_smooth_jog_test.c), [tests/test_arm_smooth_jog.py](../tests/test_arm_smooth_jog.py) |
| A2–A6 selection, motor IDs/routes and fixture test envelope | [src/robot_description/config/arm_rig_a2_a6.json](../src/robot_description/config/arm_rig_a2_a6.json) |
| Pocket channel mapping, measured CW signs, 5°/s and explicit manual travel | [src/bringup/config/pocket_controls_rig.json](../src/bringup/config/pocket_controls_rig.json) |
| Pocket input/primer policy and single motor owner | [src/teleop/teleop/pocket_input.py](../src/teleop/teleop/pocket_input.py), [pocket_arm.py](../src/teleop/teleop/pocket_arm.py), [pocket_teleop.py](../src/teleop/teleop/pocket_teleop.py) |
| Dashboard/readout | [src/teleop/teleop/pocket_gui.py](../src/teleop/teleop/pocket_gui.py), [pocket_display.py](../src/teleop/teleop/pocket_display.py), [arm_widgets.py](../src/teleop/teleop/arm_widgets.py) |
| Keyboard entry point and implementation | [scripts/jog_dm_arm.py](../scripts/jog_dm_arm.py) → [src/teleop/teleop/arm_keyboard.py](../src/teleop/teleop/arm_keyboard.py) |
| Startup radio USB identification | [src/bringup/bringup/radio_port.py](../src/bringup/bringup/radio_port.py), called before nodes start; [tests/test_radio_port.py](../tests/test_radio_port.py) covers stream identification/exclusions |
| Combined launch and argument wiring | [src/bringup/launch/pocket.launch.py](../src/bringup/launch/pocket.launch.py) → [src/bringup/bringup/system_test.py](../src/bringup/bringup/system_test.py) |
| Native fake-motor, policy, Qt, launch and ROS/PTY tests | [tests/README.md](../tests/README.md#a2a6-supported-rig-a1-disconnected) lists the `tests/test_damiao_*`, `test_pocket_*`, `test_system_test_launch.py` and `test_ros_pocket.py` modules |
| MuJoCo constraint study | [scripts/preview_arm_sweep.py](../scripts/preview_arm_sweep.py) → [src/simulation/simulation/arm_sweep.py](../src/simulation/simulation/arm_sweep.py); shared XML/meshes in [src/robot_description/mujoco/](../src/robot_description/mujoco/); method/results in [docs/ARM_COLLISION_STUDY.md](ARM_COLLISION_STUDY.md) |

The normal six-motor profiles `arm_jog.json` and `pocket_controls.json` remain
separate from the A2–A6 rig profiles. `robot_description/setup.py` installs motor
JSON profiles under `share/robot_description/config/`; `bringup/setup.py` lists
radio profiles under `share/bringup/config/`. Both rig profiles belong in those
install manifests as well as the source tree. No reusable implementation belongs
in a copied rig script or a new top-level package.

Runtime JSON belongs in `build/arm_tests/`: the rig guide names
`rig-a2-a6-check.json`, `rig-a2-a6-pocket.json`, `rig-a2-a6-keyboard.json` and
`rig-a2-a6-recovery.json`. Explicit recovery also saves unique
`rig-a2-a6-recovery.fault-<unique>.json` evidence beside its report before clearing
the MCU latch; later report overwrites do not replace those files.
Pocket receives its destination through `arm_report:=...`; its summary is
written when the worker/session closes, not continuously. Check/keyboard use
`--report`. Reusing a filename replaces that report, so use dated filenames
when preserving multiple runs. ROS launch logs use ROS's log directory
(normally `~/.ros/log/`), separate from these structured reports.

Generated commissioning evidence belongs under `logs/arm_tests/<dated-run>/`
and `build/arm_tests/`; model media/numerical results belong under
`build/simulation/`. These folders are ignored. Keep reproduction commands,
configuration and summarized measured outcomes in tracked documentation.

`docs/ARM_SESSION_HANDOFF.md` is the current operator/agent entry point.
`docs/ARM_LAYER_TODOS.md` holds open requirements, not a chronological log.
Package `TODO.md` files point to owning IDs. Completed implementation belongs
in the API/operator guides; old incidents and exact measurements stay in dated
evidence. This avoids conflicting deployment/acceptance status across files.

Model-guided calibration: `scripts/calibrate_arm.py` → `teleop.arm_calibration`
(UI), `motors.arm_calibration` (mapping/records/bounded waypoint policy),
`simulation.arm_calibration` (offline collision/closure planner).
Manual controls use `scripts/control_arm.sh`; the capture panel lives separately
in `teleop.arm_recording`. See [operation and retuning](ARM_MODEL_CALIBRATION.md).
The separate `record_arm_positions.py --disabled-guide` entry uses
`teleop.arm_reference_guide`, `motors.arm_reference` and
`controls.controller.reference_session` for operator-led disabled observations.
`scripts/review_arm_recovery.py` delegates to `controller.standby_review` for
historical pose/standby analysis without a motor owner. The mounted mapping,
matching standby and archived November A4 cable policy are versioned under
`src/robot_description/config/`; observation records stay under `build/arm_tests/`.

Independent measured-pose comparison: `scripts/mirror_arm.py` →
`visualization.arm_pose_mirror` (GUI, view-only mapping experiments, snapshots),
`motors.arm_observation` (exclusive disabled observation with explicit feedback
refresh), `motors.arm_endpoint` (separate cable-end and straight-pose evidence,
candidate A5 bounds/offset), `motors.arm_travel` (fixed A4/A6 cable envelopes from
`arm_cable_limits.json` and `arm_a6_cable_limits.json`),
and `simulation.arm_mirror_scene` (direct six-drive kinematic
rendering and independent straight-shaft reference).
It does not import welding IK or execution policy. Observation files stay under
ignored `build/arm_mirror/`; the wheel-only ROS mirror remains separate.

## Unified Main application

`scripts/main_program.py` / `main_3.py` and their shell launchers use the single
`controls.tools.runtime:main` application. `hardware/main_options.py` validates
capabilities; `hardware/main_app.py` retains the sole motion-owner thread;
`hardware/welding_bridge.py` coordinates the existing simulated cell with wall
motion. UI panels are `welder_panel.py` and `wall_panel.py`; numbered modules
are import aliases. `tools/main_entry.py` normalizes archived launch spellings;
`tools/session_paths.py` allocates all new reports in the primary main3 namespace.
The historical Main 1/2 sources are reference-only `.txt` snapshots under
`docs/archive/main_1_main_2/2026-12-29/`, not separately maintained applications.

Mounted recovery ownership: `controller/mounted_recovery.py` and
`mounted_weld_recovery.py` create study candidates; `simulation/static_hanging.py`
finds stationary starts. `tools/mounted_session.py` validates the selected report
and supplies a fresh planning context. `controller/mounted_geometry.py`,
`motion_clearance.py` and `weld_departure.py` share strict mounted geometry,
per-stage envelope reporting and the bounded wire withdrawal guard. Rendering
stays in `simulation/`; `weld_preview.py` exchanges one frame off the Qt thread.
The source electronics clearance manifest lives in robot_description/config;
generated model caches/reports stay under ignored `build/simulation/`.
