> Main 3 is now the primary application, including standard/wall motion and the
> simulated welding sequencer. Main 1/2 are archived. Use the
> [current Main guide](../../docs/MAIN_PROGRAM.md); historical version-specific
> launch defaults are superseded.

# Main Program and coordinated controls

Start with [Main Program](../../docs/MAIN_PROGRAM.md) for combined arm/chassis launch and output selection.

The `controls` ROS 2 package contains the offline planner, motor execution and
original dynamic weave simulation. The `main_program` console entry point and
`scripts/main_program.py` use the same application; `scripts/main_program.sh`
sources ROS in the launching shell, including after sudo. There is one transport owner,
not a second ROS command path.

| Directory | Ownership |
| --- | --- |
| `controls/controller/` | Calibration, constraints, D3-closed IK, retiming, staging search, bounded PID tracking, cached frequency estimation and CMA-ES |
| `controls/hardware/` | Shared state machine, native/fake adapters, fixed endpoint hold, Qt panel and cached evidence |
| `controls/simulation/` | Original MuJoCo dynamic weave controller |
| `config/` | Experiment, motion-policy and pinned motor-physics inputs |

Model rendering belongs to the separate `simulation` package. Kinematic preview,
fake-motor replay and physical execution are distinct evidence types. Hardware
selection is explicit; no mode energizes a welder. Planner/panel degree units are
named explicitly; the motor API boundary uses raw output-shaft radians/rad/s.

```bash
.venv/bin/python scripts/main_program.py --simulate --profile weld --cycles 1
```

The current flow is measured pose -> verified hold -> optional checked A3
endpoint retreat or explicit supported A2 rest retreat -> recovery/staging -> approach/lowering -> Ready -> explicit
continuous weld -> Pause / Hold. The checked `--cycles` block repeats; add
`--single-pass` only for an explicitly requested finite run and endpoint hold.
Main preparation requests 100 deg/s subject to the existing 68.7549 deg/s axis
ceiling, <=30 deg/s² acceleration and torque-aware retiming. Start recovery to
settled weld-ready must fit within 10 s; a late run pauses in hold. See the
[current contract](../../docs/MAIN_PROGRAM.md#required-preparation-time-at-most-10-seconds).
Optimized staging still requires explicit `--optimize-preparation` on hardware.
Mounted static-hang recovery is opt-in and offline-only.
Offline and hardware welding default to `arm_rig_weld_125_percent.json`, with
125% of rated torque available on every axis and 20% planning headroom to its
trip. A1 requires updated MC02 capability `0x08000000`; see
[the limits and firmware requirement](../../docs/DAMIAO_TORQUE_LIMITS.md#welding-at-125-of-rated-torque-2026-12-23).
The default host PID tracker slows the preparation clock as shaft error grows,
with bounded velocity lead and acceleration-bounded braking inside each finite
leg and the existing correction envelope. Welding retains nominal timing and the tiny
nominal axis motions while omitting host correction below 0.3 deg peak-to-peak.
Frequency, measured/planned travel and torque/temperature evidence use cached
feedback. `--lowering-seconds` stretches only the final raised-approach lowering
leg. The historical Nov 23 loaded preparation took 8.22 s, within its explicit 10 s trial
goal, and was accepted by the operator; the earlier five-second goal is retired. HOLD-01 was
[resolved by operator confirmation on Nov 23](../../docs/ARM_SESSION_HANDOFF.md#hold-01-resolution).
The mounted Dec 18 setup uses the [combined arm/chassis procedure](../../docs/WELD_MOTION.md#driving-the-installed-chassis-during-welding).
It selects the current calibration/standby, bounded A2 recovery option and the
four-motor profile with forward signs +,+,−,−. Wheel feed starts only during
welding and follows the accepted plan's rate. The [accuracy analyzer](../../docs/ARM_RIG_TEST.md#weld-motion-accuracy-test)
and November response data retain their historical arm-only scope.
The operator prioritizes end-effector orientation during welding: 0.5 deg target,
1 deg maximum relative to the planned tool frame; joint errors are diagnostic.
Use the [archived logs and offline handoff](../../docs/measurements/weld/2026-11-23/README.md)
to reproduce the current A1/A6 failures without motors.
Native mode-2 drive gain writes, gravity feedforward, Cartesian outer correction
and ESO are not installed.

Start with [WELD_MOTION.md](../../docs/WELD_MOTION.md),
[the execution API](controls/hardware/README.md),
[the current handoff](../../docs/ARM_SESSION_HANDOFF.md), and [open work](TODO.md).
The sections below describe the original dynamic simulation baseline.

## Welding-gun selection (2026-12-07)

The existing simulation/physical main program has a **Welding gun** dropdown.
APG35F air-cooled is the default. Select APW503 water-cooled with the dropdown
or `--gun apw503_water` for its original geometry and corrected 1.96 kg mass.
The preview floor is advisory for the arm. Both guns pass the six-cycle
offline plan with the gun-load profile. The archived v7 response stays
bound to the original model.
See [selection, independent profiles and current planning limits](../../docs/WELDING_GUN_SELECTION.md).

The sections below describe the original water-cooled simulation baseline.

## WEAVE_XY_Z = 1 on a 20 mm floor seam

The ENCOS wheel drives feed the chassis along +X at a requested 12 mm/s. The arm
weaves the APW503 wire tip from −10 to +10 mm across the centered seam, 2 mm
above the wheel-contact plane. The gun, bracket and wire stay rigidly fixed to
DOF6 in their exported CAD positions. DOF1 holds its zero target and DOF2–6
move the mounted tool. The chassis starts at X = 0 and the seam at X = −440 mm.
Both are centered on Y = 0.

## Wire direction

The experiment assumes a flat butt joint between coplanar plates. Looking along
the seam, the wire points straight down (90° transverse work angle). From the
side, the wire points down and outward toward −X, 10° from vertical, or 80° to
the floor. With the cart feeding +X this is a drag angle. A 45° transverse work
angle is typical for an equal-leg fillet between perpendicular plates.
[Miller MIG joint guide](https://www.millerwelds.com/en-US/resources/knowledge-hub/mig-welding/how-to/mig-basics-for-automotive-welding-repair)

## Run the moving preview

```bash
.venv/bin/python scripts/preview_weave.py --gun apw503_water --hz 2 --cycles 16 --loop
```

After building and sourcing the controls ROS package in the simulation Python environment,
use `ros2 run controls preview_weave --gun apw503_water --hz 2 --cycles 16 --loop`.

On WSLg the viewer requests the NVIDIA GPU through Mesa D3D12 and prints the
active OpenGL renderer when the window opens. The viewer stops on a software
fallback. Physics and arm control run on the CPU.

Amber shows the commanded path and teal shows the measured wire tip. The
overlay reports cart travel, lateral wire position, DOF6 angle and wire
inclination. Use `--amplitude-mm 0` for a straight pass. Use `--plan` to inspect
a stationary start pose. `--wire-to-floor-deg` changes the longitudinal target
with the clamp fixed. An unreachable centered pose stops the moving run.

## Simulated results

Six cycles per frequency, 20 mm commanded stroke. Errors are measured in 3D.

| Frequency | Cart travel | Tip stroke | RMS / peak tip error |
| --- | ---: | ---: | ---: |
| 1 Hz | 70.4 mm | 20.17 mm | 0.029 / 0.116 mm |
| 2 Hz | 34.4 mm | 20.35 mm | 0.078 / 0.226 mm |
| 3 Hz | 22.4 mm | 20.61 mm | 0.149 / 0.375 mm |

The measured wire inclination was 79.97–80.03°. DOF6 swept 23.7–25.4° while
the gun stayed fixed in the clamp. The largest seam-edge overshoot was 0.32 mm
at 3 Hz. The 16-cycle viewer run at 2 Hz advanced the cart 94.5 mm.

## Tester handoff

1. Confirm the joint type and the permitted travel angle and direction for the
   weld procedure. Check the CAD neck direction, cable clearance and wire
   extension against the installed tool, leaving it fixed in the clamp.
2. Run the straight pass, then the three frequencies below. In the side view
   check the outward lean. In the top view check the centered stroke. Compare
   tip position, DOF6 travel, cart motion and D3 closure in the CSV. Record the
   accepted tracking tolerance for the intended seam. These are motion trials.
3. For the physical motor checks, follow the [pose and speed trial guide](../../docs/ARM_POSE_TEST.md).

```bash
mkdir -p build/weave
for hz in 1 2 3; do
  .venv/bin/python scripts/preview_weave.py --gun apw503_water --hz "$hz" --cycles 6 --csv "build/weave/${hz}Hz.csv"
done
```
