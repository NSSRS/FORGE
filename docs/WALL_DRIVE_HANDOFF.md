# Wall-drive handoff — Nm limits, 24 December 2026

## Current request and state

The operator confirmed four **ENCOS EC-A4310-P2-36** wheel motors and will test upward, downward and sideways on actual walls. Earlier wheel tests were free-running. The latest instruction supersedes the earlier amp-based proposal: **use Nm, default to 12 Nm maximum per wheel, and allow selection from 12 to 20 Nm**. Push the completed work to `nathan` and hibernate the laptop after verification.

The implementation is in `src/bringup/config/chassis_wall_test.yaml` and `scripts/prepare_wall_drive.py`. **No physical motor was operated or flashed.** This is prepared software, not a physical wall qualification. Supply/regen capability, loaded mass, required duty and loaded stopping still require operator checks. The previous `chassis_wall_test_125_candidate.yaml` was removed so it cannot be mistaken for the current procedure.

## Select the limit in Nm

From the repository root, choose a new output filename for every run:

```bash
# Default is 12 Nm per wheel; the option is shown explicitly here.
.venv/bin/python scripts/prepare_wall_drive.py   --torque-nm 12 --speed-mm-s 3   --output logs/wall-drive/up-003-12nm-run1.yaml

# Upper selection, after the lower trial and duty/supply review.
.venv/bin/python scripts/prepare_wall_drive.py   --torque-nm 20 --speed-mm-s 3   --output logs/wall-drive/up-003-20nm-run1.yaml
```

Intermediate limits within 12–20 Nm are accepted. For different budgets on individual wheels, use `--torque-nm 20 --motor-torque 2=14 --motor-torque 4=12`; the result is 20/14/20/12 Nm on IDs 1/2/3/4. These are example weights, not a prescribed load distribution. Every per-wheel budget must stay within 12–20 Nm and below the selected common maximum. IDs are explicit, so list order cannot send a limit to the wrong wheel.

Generated YAML and the `.review.json` use Nm. They record the selected torque, the estimated effective limit after packet quantization, and the estimated feedback-fault threshold in Nm. Old `--current-a` / `--motor-current` options are no longer accepted. The generator never opens hardware and keeps simulation enabled, execution disabled and mapping unconfirmed. A unique JSONL path is assigned; existing run files cannot be overwritten.

**Selection is made before owner startup.** Changing a YAML while running does not change the motor budget. Support the robot before stopping/restarting an owner between trials. The original commissioned profile remains available for rollback.

## Conversion and protections

ENCOS Mode 2 controls wheel speed and carries a phase-current ceiling on the wire. `motors/torque_limits.py` handles that conversion inside both the ROS driver and combined-weld owner. The operator selects output Nm; current is an internal protocol detail retained in engineering logs for traceability.

The conversion interpolates the manufacturer's **24 V measured stall curve** for this exact model, then rounds down to the protocol step. It is restricted to the existing **5 output RPM** wall-test envelope. These are low-speed torque estimates, not calibrated shaft-torque measurements. Unit variation, temperature, supply conditions and traction still need physical validation. [Manufacturer manual, printed page 6](https://teika-machine.co.jp/wp-content/uploads/2025/11/ENCOS%E5%85%B3%E8%8A%82%E6%A8%A1%E7%BB%84%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C-V3.10.pdf#page=7)

| Selected limit per wheel | Estimated effective command limit | Estimated feedback fault threshold |
| ---: | ---: | ---: |
| 12 Nm (default) | 11.70 Nm | 14.26 Nm |
| 14 Nm | 13.94 Nm | 17.75 Nm |
| 16 Nm | 15.98 Nm | 19.69 Nm |
| 18 Nm | 17.93 Nm | 20.77 Nm |
| 20 Nm | 19.97 Nm | 25.88 Nm |

The last column translates the existing native electrical protection margin through the same curve. It is a fault threshold above the command budget, not additional commanded effort. Native positive/negative current protection, the ordinary **6 RPM speed trip**, **>70 C temperature trip**, command leases and transport checks remain active. There is no 80% planner cap applied to these wheel limits. Do not multiply output torque or RPM by the motor's internal 36:1 ratio again.

The 12 Nm rated / 36 Nm peak manufacturer values do not establish continuous operation at the optional 20 Nm setting. Above-rated duty needs the applicable motor revision's thermal/duty evidence. Use the lowest selected budget that meets the required speed with grip and stable supply.

## Implemented behavior and file map

- `motors/torque_limits.py`: model-bound Nm validation, measured-curve conversion, conservative packet rounding and estimated Nm metadata. Mixed current/Nm profiles, unknown models, incomplete ID maps, >20 Nm selections and >5 RPM torque-profile configurations are rejected before opening a bus.
- `motors/current_limits.py`: retained for existing bench profiles and internal packet validation. Old default profiles retain their behavior.
- `motor_control/motor_driver.py`: uses the shared limits resolver. Optional host ramp is 1.5 RPM/s in the wall profile; zero/expired commands bypass it, and E-stop/reconnect resets it. Native 60 RPM/s slew remains.
- `controls/hardware/weld_ports.py`: same Nm resolver for the combined-weld owner. Welding retains its existing trajectory timing and journal; the new host ramp applies only to the ROS chassis owner.
- `motors/journal.py`: bounded asynchronous writer. The ROS owner records one cached snapshot per 20 ms tick, with requested/emitted RPM, Nm limits, backend diagnostics, timestamps, errors and observation ages. No second owner or enabled-state polling is added. Dropped samples/write failures are reported.
- `motor_control/wall_profile.py` and its thin script wrapper: prepare dated Nm profiles and review files without enabling motors.
- `tests/test_wall_drive.py`, `test_wall_drive_ros.py`, extended native/owner tests: conversion, limits, wire packets, per-wheel trips, ramp, stale-command stops and evidence.

Per-wheel budgets let existing speed loops draw more effort at loaded contacts. **Automatic traction/torque allocation is not implemented.** Do not change RPM scaling to allocate torque. Equal limits are the first trial; unequal budgets require evidence of a gripping, current-limited wheel. The chassis cannot strafe; sideways testing means orienting it for horizontal rolling on the wall.

## Deployment-host checks before motion

Target: **native Ubuntu 24.04 / ROS Jazzy**. The preparation host has WSL Ubuntu 22.04 / ROS Humble. Its existing safety-topic test fails because the older subscription executor does not supply `MessageInfo`; the identical failure was reproduced with the saved pre-wheel-change driver. Do not treat the local ROS pass subset as safety-topic qualification. Run the complete checks on Jazzy before a physical run, and do not bypass source-timestamp ordering to make an older runtime pass.

From the repo root, while no physical owner is running:

```bash
./scripts/build.sh
source /opt/ros/jazzy/setup.bash
colcon --log-base logs/colcon build --base-paths src   --build-base build/ros2 --install-base install/ros2 --symlink-install   --packages-select motor_control teleop bringup
source scripts/ros2_env.sh
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=96   PYTHONPATH="tests:$PYTHONPATH"   ENCOS_TEST_LIBRARY="$PWD/build/encos_driver/libencos_driver_test.so"   .venv/bin/python -m unittest test_wall_drive test_wall_drive_ros   test_ros_chassis test_ros_motor_telemetry test_weld_chassis -v
```

Use a domain with no physical drivers. The native tests use a socket-free fake bridge, even when exercising the hardware-owner code path. The production library is `build/encos_driver/libencos_driver.so`; rebuild it on the deployment host. Do not export the fake test library as `FORGE_MOTORS_LIBRARY` for a physical run.

The prior production C/SOEM build, native CTests and ROS package-wheel checks passed. Colcon is unavailable on the preparation host and its attempted installation timed out, so the target-host build remains required. Optional CAD launcher checks also encounter missing `dotenv` / `fast_simplification` dependencies locally; they are unrelated to wheel control. The latest Nm-focused results are recorded in `docs/measurements/wall-drive-nm-software-review-2026-12-23.json`.

The wheel change requires no motor firmware flash. The separate prior welding-arm change needs MC02 capability `0x08000000` for A1's extended torque trip; the prepared firmware build was `1629f1d3`. A chassis-only test does not require flashing the arm. See `docs/DAMIAO_TORQUE_LIMITS.md` before a later combined weld.

## Operator run sequence

Record supply voltage/capacity, wiring ratings, regeneration absorption, loaded mass, arm pose, hose/cable drag, wall material and required speed/duration. The existing provisional targets are **12 mm/s welding** and **20 mm/s travel**. Confirm an independent rated catch/support, low-height test section, allowable rollback/travel and recovery procedure. An unknown supporting tether force invalidates the load measurement.

Rehearse the selected profile in simulation first. Generate a separate filename for the physical trial because journals cannot be overwritten. Use one bridge owner and one command publisher. Do not run a weld owner beside the ROS driver. Preserve IDs 1/2 on CAN1, 3/4 on CAN2, slots 0/1/3/4 and forward signs +,+,-,-; no ID reassignment is needed.

After operator authorization and support checks, terminal 1 from the repo root:

```bash
sudo bash -c 'cd "$1" && source scripts/ros2_env.sh &&   unset FORGE_MOTORS_LIBRARY &&   ros2 launch bringup chassis.launch.py config:="$2"     simulate:=false execute:=true mapping_confirmed:=true'   _ "$PWD" "$PWD/logs/wall-drive/up-003-12nm-run1.yaml"
```

Terminal 2 uses the same generated profile and the same account:

```bash
sudo bash -c 'cd "$1" && source scripts/ros2_env.sh &&   ros2 run teleop keyboard_teleop --ros-args --params-file "$2"'   _ "$PWD" "$PWD/logs/wall-drive/up-003-12nm-run1.yaml"
```

For simulation, omit sudo, select `simulate:=true execute:=false mapping_confirmed:=false`, and run both processes under the same user. W/S commands forward/reverse, Space requests zero, X latches the existing software E-stop, and R is explicit recovery without resumed motion. Zero-speed/output shutdown is not a verified holding brake or torque-off. Keep independent restraint available.

| Stage | Trial | Advance condition |
| --- | --- | --- |
| Ground/contact | Loaded forward/reverse at 3, 6, then 12 mm/s; fixed arm | Correct signs, controllable starts/stops, no binding or supply limitation |
| Upward pilot | Restrained, low height, 3 mm/s, normally 12 Nm selection | Actual travel, no rollback/contact lift, adequate force for the known mass |
| Upward sweep | Fix 6 mm/s while selecting 12–20 Nm as needed; then try 12 and 20 mm/s separately | Speed improves as saturation is relieved; no slipping or supply sag |
| Downward | 3, 6, 12, then 20 mm/s | Braking/stopping and regenerated bus energy are controlled |
| Sideways both ways | Orient chassis for horizontal rolling; same speed stages | No unacceptable downward drift, yaw or lost contact |
| Load distribution | Representative arm/hose state; equal budgets first, then justified per-ID budgets | Additional effort goes to gripping contacts without yaw imbalance |
| Repeat/duration | Three accepted runs per direction; intended run length/duty | Temperature trend and applicable overload duration permit extension |

Do not force an inadequate 12 Nm trial to support the robot unsupported: calculate required force first and use restraint. For upward steady travel, gravity-only equal-share torque is `mass_kg*9.81*0.040/4` per driven wheel, before drag/losses/acceleration. At 40 mm wheel radius, 3/6/12/20 mm/s require 0.716/1.432/2.865/4.775 output RPM. The unchanged 5 RPM cap limits straight travel to 20.94 mm/s. More torque cannot overcome that RPM cap.

Measure independent displacement/time and yaw as well as wheel feedback. Encoder speed alone does not detect slip. For slow, gripping wheels at the budget, consider the next Nm selection; for spinning wheels, contact loss or supply sag, diagnose that constraint. Sideways gravity consumes lateral friction regardless of available motor torque.

Provisional acceptance: steady segment-average speed within ±5%, three repeats per direction, no persistent slip/rollback/contact loss, no fault/supply limiting and all stops inside the declared clearance. Review >10% wheel/ground disagreement away from zero speed. Use 60 C or the applicable lower motor limit as an operational abort threshold; telemetry can lag winding temperature. Stop increasing the budget if actual speed does not improve. A short pass does not establish continuous duty at 20 Nm.

On a fault, secure the load, save the YAML/review/JSONL and console output, then diagnose before explicit recovery. Do not automatically clear/retry. Loaded link/host-loss injection and skid turns are separate future trials.

## Versions and quick rollback

- Original remote base: `74bb3b1e56b7529b296c714260ad6b4ebb605ad3`.
- Saved pre-wheel-change version: `70baf4449d31ae03a8187d84e06acbd5772d0e46`, tag `wall-drive-before-20261223`. It includes the requested welding-arm 125% changes, including A1.
- Earlier amp-based preparation: `d99e5d3d05cfc982b2c0450840c023e4bd20b0f1`, tag `wall-drive-candidate-20261223`. This is historical and superseded for new runs.
- Nm selection release: tag `wall-drive-nm-20261223`, pushed with the completed changes to `nathan` after verification.

For configuration rollback, support the robot, stop the owner using the controlled operator procedure, then restart with `chassis_four_motor_bench.yaml`. The former low bench budget may not support a robot on a wall. Current/torque budgets are fixed at owner startup.

For complete source rollback while preserving the arm changes, save later work and evidence, support the robot and stop owners. From a clean checkout containing both wheel commits:

```bash
git revert --no-edit wall-drive-nm-20261223 wall-drive-candidate-20261223
```

Rebuild and choose the original profile. Alternatively, create a clean baseline branch with `git switch -c rollback/wall-drive-20261223 wall-drive-before-20261223`. Never hard-reset later work or flash/revert the arm just to undo wheel settings. A rollback worktree is used to verify that the resulting tracked source tree exactly matches the saved baseline.

The next agent should read this handoff and the software-review JSON, verify the Jazzy deployment build/safety checks, complete the supply/load/duty inputs with the operator, generate the chosen **Nm** profile, and assist the operator through the supported trial sequence. Hardware readiness remains false until actual outcomes are recorded.
