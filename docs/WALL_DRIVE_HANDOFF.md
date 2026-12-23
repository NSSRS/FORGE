# Wall-drive handoff — 24 December 2026

## Start here

The operator intends upward, downward and sideways travel on actual walls. Earlier wheel evidence was free-running, not a loaded ground/wall test. On Dec 23 the operator confirmed **all four wheel motors are ENCOS EC-A4310-P2-36 (36 Nm peak)** and requested substantially more available torque, about 125% rated or more, with quick rollback.

This change prepares the software and an opt-in current-budget candidate. **No physical motor owner was opened, no motor was flashed, and no wall run was performed during this preparation.** Physical traction, loaded stopping, electrical capacity and overload duty remain unverified. Do not mark `hardware_qualified` true from the offline checks.

Read this file, then `docs/DIFFERENTIAL_DRIVE.md`, `docs/MOTOR_TELEMETRY.md` and the delivered `wall-drive-test-plan-2026-12-24.md` / CSV run sheet. The earlier plan describes the pre-change implementation; this handoff records the implemented additions.

## Version and rollback

- Original `nathan`: `74bb3b1e56b7529b296c714260ad6b4ebb605ad3`.
- **Pre-wheel-change checkpoint:** `70baf4449d31ae03a8187d84e06acbd5772d0e46`, tag `wall-drive-before-20261223`. This includes the requested welding-arm 125% changes, including A1; reverting the wheel work must preserve them.
- Working branch: `codex/wall-drive-prep`; completed candidate tag: `wall-drive-candidate-20261223`.
- No remote branch was pushed. The delivery includes an incremental Git bundle (requires the original commit), separate baseline/wheel patches, validation logs and checksums.

For **configuration-only rollback**, support the robot, stop the current owner through the operator's controlled procedure, and restart with `src/bringup/config/chassis_four_motor_bench.yaml`. It retains **2 A, 5 RPM**, signs `+,+,-,-`, slots `0,1,3,4`, no new host ramp, and no wall journal. Current limits are loaded at owner startup; editing YAML while running does not change them. A 2 A rollback profile may not support a robot on a wall: keep it mechanically supported.

For **complete source rollback**, first save run evidence and local edits, support the robot, and stop motor owners. From a clean checkout of the candidate use:

```bash
git revert --no-edit wall-drive-candidate-20261223
```

This reverses only the wheel-preparation commit. Rebuild native/ROS artifacts as below, then select the original 2 A profile. Alternatively, with a clean tree, `git switch -c rollback/wall-drive-20261223 wall-drive-before-20261223` creates an explicit baseline branch. Do not use a hard reset on a checkout containing later work. Do not flash/revert the arm merely to roll back wheel settings.

To import the delivery into an existing FORGE clone containing `74bb3b1`:

```bash
git bundle verify /path/to/wall-drive-commits.bundle
git fetch /path/to/wall-drive-commits.bundle \
  refs/heads/codex/wall-drive-prep:refs/heads/codex/wall-drive-prep \
  'refs/tags/wall-drive-*:refs/tags/wall-drive-*'
git switch codex/wall-drive-prep
```

If those branch/tag names already exist, inspect them rather than forcing replacements.

## Implemented behavior

| Item | Behavior |
| --- | --- |
| Candidate | `src/bringup/config/chassis_wall_test_125_candidate.yaml`; opt-in, simulation on, execution/mapping confirmation off |
| Electrical ceiling | 10.7 A phase-current command per wheel, 5.35 times the former 2 A cap |
| Native current trip | `cap + max(0.5 A, cap*0.25)`; 13.375 A for 10.7 A, either current sign; already enforced by the C driver |
| Per-wheel budgets | `current_limit_motor_ids` + `current_limits_a`, paired by ID; complete unique mapping, finite 0.1 A increments, each at most `max_current_a`; scalar fallback for old profiles |
| Owners | Both ROS `motor_driver` and combined-weld `ChassisOwner` use the same resolver |
| Ramp | ROS owner only: candidate 1.5 output RPM/s, about 3.18 s to 20 mm/s; legacy profiles default to no added host ramp; native 60 RPM/s remains |
| Stops | Zero/expired commands bypass the added ramp; E-stop/reconnect resets it; reconnect remains query-only until fresh motion |
| Journal | ROS timer captures one cached snapshot per 20 ms tick to a bounded asynchronous JSONL writer; records caps/trips, requested/emitted RPM, field timestamps, faults, temperatures and current; no extra bridge owner/polling |
| Evidence integrity | New journal files use exclusive creation; dropped samples/write errors are reported; logs with missing data are incomplete evidence |
| Unchanged | 5 RPM command cap, ordinary 6 RPM speed trip, >70 C native temperature trip, watchdogs, routing/signs, and ordinary Mode 2 velocity control |

The manufacturer lists 12 Nm rated torque, 36 Nm peak, 7.8 A rated phase current and nominal 1.4 Nm/A. The candidate uses `12*1.25/1.4 = 10.714 A`, rounded down to the protocol's **10.7 A** step. This is **nominally about 15 Nm, not a calibrated mechanical torque ceiling**. The manual's measured stall curve differs; actual output torque can be higher. 10.7 A is also above the listed rated phase current, so it does not establish continuous duty. The 36 Nm peak does not establish continuous 36 Nm capability. [Manufacturer manual, specification and stall data](https://teika-machine.co.jp/wp-content/uploads/2025/11/ENCOS%E5%85%B3%E8%8A%82%E6%A8%A1%E7%BB%84%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C-V3.10.pdf#page=5)

Do not multiply output RPM/torque by the internal 36:1 ratio again. Per-wheel caps make effort available to the existing speed loops; **automatic traction/torque allocation is not implemented**. Never use `wheel_rpm_scales` to increase torque.

The new ramp and ROS journal do not alter the weld trajectory's timing. Combined welding uses its existing trajectory and journal; only its current-cap resolution changed. Use chassis-only driving for the first wall trials. The weld adapter still limits feed to 12 mm/s.

## Inputs to record before a loaded run

The motor model is confirmed; do not ask for it again unless the physical labels differ. Still needed: supply voltage and continuous/peak capacity, wiring ratings and regeneration absorption, loaded mass, representative arm pose/hose drag, required speed and duration, and applicable above-rated duty/cooling limits. Existing targets of **12 mm/s welding and 20 mm/s travel are provisional** until the operator confirms them.

Use an independently rated restraint/catch on a low wall section. Record any tether load: an unknown upward support force invalidates the loaded torque result. Define allowable travel/rollback and recovery before enabling. Hardware operations remain operator-controlled; this handoff does not establish that an unseen robot is supported or ready to power.

## Build and offline preflight on the deployment host

Deployment target is native Ubuntu 24.04 / ROS Jazzy. Run from the repository root while no physical owner is running. The preparation host's Linux runtime is WSL Ubuntu 22.04 / ROS Humble; see the delivered verification record for exact checks and any limitations.

**Required deployment check:** the available Humble runtime fails the existing
`test_ros_chassis.RosChassisTests.test_estop_topic_and_reconnect_reject_queued_commands`
because its subscription executor omits the `MessageInfo` callback argument.
The identical failure was reproduced using the saved pre-wheel-change driver.
The new wall ROS/native test and other ROS motion/telemetry cases pass here,
but that does not qualify safety-topic delivery on this host. Do not deploy
this branch on the observed Humble runtime. Run the full ROS checks below on
the target Jazzy host and resolve any failure before a physical wall run;
do not bypass source-timestamp ordering to make an older runtime pass.

Preparation results: 72 control/native Python checks and 114 shared-owner,
recording, weld-runtime and arm-torque regression checks passed; all seven
ENCOS/arm CTest targets passed. Five of six ROS integration cases passed,
including the new native wall path; the baseline-confirmed Humble safety-topic
case above is unresolved on this host. The three affected ROS package wheels
were built and their contents checked. A full colcon build was unavailable
locally (colcon missing; its download timed out), so the target-host colcon
build below is still required. Broader CAD launcher checks also encountered
missing optional `dotenv` / `fast_simplification` dependencies; those are not
wheel-control failures. Detailed logs are included in the delivery.

```bash
./scripts/build.sh
source /opt/ros/jazzy/setup.bash
colcon --log-base logs/colcon build --base-paths src \
  --build-base build/ros2 --install-base install/ros2 --symlink-install \
  --packages-select motor_control teleop bringup
source scripts/ros2_env.sh
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=96 \
  PYTHONPATH="tests:$PYTHONPATH" \
  ENCOS_TEST_LIBRARY="$PWD/build/encos_driver/libencos_driver_test.so" \
  .venv/bin/python -m unittest test_wall_drive test_wall_drive_ros \
  test_ros_chassis test_ros_motor_telemetry test_weld_chassis -v
```

Use a domain with no physical drivers for tests. `test_wall_drive_ros` explicitly substitutes the socket-free library even though it exercises the hardware-owner code path. Do not export that test library as `FORGE_MOTORS_LIBRARY` for a real run. The production library is `build/encos_driver/libencos_driver.so`; rebuild for the target host, not by copying a WSL binary. The wheel changes require no motor firmware flash.

The previously prepared **arm** changes are separate: A1's extended trip needs the new MC02 capability `0x08000000`; the old recorded firmware lacks it. The prior welding package contains build `1629f1d3`. A chassis-only test does not require flashing it. See `docs/DAMIAO_TORQUE_LIMITS.md` before any later combined weld.

## Prepare one current/speed configuration

The generator is offline and never enables hardware. Choose current from load sizing and the reviewed electrical/duty envelope; the example 7.8 A is not a guarantee that it supports the robot. Possible comparison levels are 6.0, 7.8, 8.5 and 10.7 A. Skip an inadequate lower level on the wall; use restraint and ground/contact qualification first. Preserve each run under a new filename.

```bash
.venv/bin/python scripts/prepare_wall_drive.py \
  --current-a 7.8 --speed-mm-s 3 \
  --output logs/wall-drive/up-003-078-run1.yaml
```

This writes the run YAML, a `.review.json` with exact caps/trips, and a unique future JSONL path. For an unequal-cap comparison, use repeated ID overrides, for example `--current-a 10.7 --motor-current 2=7.8 --motor-current 4=8.5`. The resulting caps are 10.7/7.8/10.7/8.5 A; this is an example syntax, not a recommended force distribution. The generator rejects duplicate/unknown IDs, caps beyond the selected common ceiling, fractional deciamp settings, speeds above 20 mm/s and output overwrites. It preserves `simulate: true`, `execute: false`, `mapping_confirmed: false`.

Do not silently add >10.7 A settings tomorrow. If this candidate still saturates with grip and stable supply, review its torque/current relationship and overload duty before preparing a higher envelope. If wheels spin or the supply sags, more current is not the next experiment.

## Operator launch sequence

1. Inspect the selected YAML/review JSON, mass and supply notes. Verify IDs 1/2 left front/rear, 3/4 right front/rear, slots 0/1/3/4 and current signs +,+,-,- against the mounted profile. Do not reassign IDs. The inventory's older fourth-motor positive-sign record is historical; use the commissioned Dec 18 profile.
2. Rehearse the selected profile in simulation first. Use a separate generated run filename for the physical test because existing JSONL files cannot be overwritten.
3. Support the robot before starting/stopping an owner. Use one owner and one command publisher. Run driver and keyboard under the same account, using the repository loopback DDS setup; do not mix a weld owner with the ROS driver.
4. For an operator-authorized physical trial, from the repo root in terminal 1:

```bash
sudo bash -c 'cd "$1" && source scripts/ros2_env.sh && \
  unset FORGE_MOTORS_LIBRARY && \
  ros2 launch bringup chassis.launch.py config:="$2" \
    simulate:=false execute:=true mapping_confirmed:=true' \
  _ "$PWD" "$PWD/logs/wall-drive/up-003-078-run1.yaml"
```

5. In terminal 2, using the **same generated profile**:

```bash
sudo bash -c 'cd "$1" && source scripts/ros2_env.sh && \
  ros2 run teleop keyboard_teleop --ros-args --params-file "$2"' \
  _ "$PWD" "$PWD/logs/wall-drive/up-003-078-run1.yaml"
```

W/S are forward/reverse; Space requests zero; X latches the existing software E-stop; R is explicit recovery and does not resume motion. Release/deadman loss requests zero using the existing native stopping behavior. This is not a verified holding brake or torque-off. Keep independent restraint available. Turn commands are not part of the first straight wall trial.

For simulation, run the same launch without sudo using `simulate:=true execute:=false mapping_confirmed:=false`, and run keyboard under that same user. Regenerate a different filename before the physical run. Do not execute a scripted open-loop motion sequence merely to test connectivity.

## Physical sequence and decision rules

| Stage | Test | Advance only when |
| --- | --- | --- |
| Ground/contact | Actual load, fixed arm; forward/reverse at 3, 6, 12 mm/s | Directions, starts and controlled stops verified under contact |
| Upward pilot | Restrained low-height 3 mm/s, current adequate for calculated load | No rollback/contact lift; actual chassis movement confirmed |
| Upward sweep | Fix 6 mm/s while changing current; then 12 and 20 mm/s separately | Ground speed improves, current saturation decreases, grip/supply remain stable |
| Downward | 3, 6, 12, then 20 mm/s | Controlled descent/stops and bus-voltage behavior verified; regenerated energy can be absorbed |
| Sideways both ways | Reorient chassis for horizontal rolling; 3, 6, 12, 20 mm/s | No unacceptable downward lateral drift or yaw; this chassis cannot strafe |
| Unequal loading | Repeat with representative arm pose/hose drag; compare equal caps then justified per-ID caps | More effort goes only to gripping, current-limited wheels; left/right forces remain balanced |
| Repeat/duration | Three accepted runs per direction, then required duty | Temperature trend and actual overload envelope permit the duration |

At 40 mm radius, 3/6/12/20 mm/s are 0.716/1.432/2.865/4.775 output RPM. The 5 RPM cap clips any straight request above 20.94 mm/s. At constant upward speed, ideal gravity-only torque per driven wheel is `mass_kg*9.81*0.040/4`, before cable drag, losses and acceleration. Sideways gravity uses lateral friction; additional motor torque cannot repair inadequate lateral adhesion.

Measure independent wall displacement/time and yaw in addition to wheel encoders. Capture each wheel's current/RPM/temperature and field ages, commands, bus voltage/current, wall condition, mass, arm pose, cable state and support force. Encoder speed alone cannot distinguish wheel slip. Native feedback is cached bridge observation, not independently established CAN freshness. A 50 Hz log is a host sampling rate, not a claim of fresh 50 Hz measurements on every field.

Provisional acceptance: steady segment-average speed within ±5%, three repeats, no persistent slip/rollback/contact loss, no fault or supply limiting, and stops within the predeclared clearance. Review >10% wheel/ground disagreement away from zero speed. Use 60 C or the applicable lower motor limit as an operational abort threshold; the native >70 C trip remains. Thermal telemetry may lag winding temperature. Stop increasing current if speed does not improve. Above-rated duration must be justified by the installed revision's duty data; a short pass does not prove continuous operation.

On a fault: secure the load, preserve JSONL/review/config and console output, inspect the cause, then perform explicit recovery if appropriate. Never automatically clear/retry. Loaded host/link-loss fault injection and skid turns are separate future tests.

## Files and next-agent responsibilities

- `motors/current_limits.py`: shared ID-bound cap validation and reported native-trip formula.
- `motor_control/motor_driver.py`: cap wiring, optional ramp, cached JSONL producer.
- `motor_control/rpm_ramp.py`: bounded ramp; zero and recovery behavior.
- `motors/journal.py`: existing bounded writer extracted for reuse; welding retains the import/API.
- `motor_control/wall_profile.py`, `scripts/prepare_wall_drive.py`: offline dated profiles.
- `controls/hardware/weld_ports.py`: matching per-ID caps and cached cap evidence.
- `tests/test_wall_drive.py`, `test_wall_drive_ros.py`, extended owner/native tests: offline coverage.
- `wall-drive-verification.json` in the delivery: exact test results, platform limitations and rollback result.

The next agent should check the deployment host, finish the pending supply/load/duty inputs with the operator, run deployment-host preflight, generate a selected run profile, and assist the operator through the physical sequence. Record actual outcomes without upgrading offline tests into physical qualification. No automatic allocator, chassis torque calibration, >125%-nominal envelope, or verified loaded brake was completed here.
