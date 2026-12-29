# Static hanging recovery into the existing weld pose — RECOVERY-02

The standalone v3 review begins at a **stationary hanging configuration**, with exactly
zero initial joint velocity and zero actuator effort. There is no release/fall
or oscillation playback. The standalone viewer displays the start for two seconds, then the powered
recovery proposal begins. That presentation dwell is separate from Main 3
execution, whose initial powered hold is included in the ten-second deadline. A frozen moving collision frame is never used as a
static rest.

## Existing welding pose found in the repository

The active tool is the measured 1.75 kg APG35F. Its demonstration seam is defined
in `src/robot_description/tool_profiles/apg35f_air/profile.json` and selected by
`controls.tools.air_demo`. The wire gap and orientation come from
`src/controls/controls/simulation/weave_xy_z.py`; the closed-chain solver and
approach are in `src/controls/controls/controller/weld_plan.py`.

- Surface-frame wire-tip target: **X=-460 mm, Y=0, Z=2 mm**.
- Wire inclination: **80 deg to the steel**, with 10 deg drag along the seam.
- Existing transverse motion: Shape 1, **20 mm full stroke**, nominally 2 Hz.
- Original weld-start model angles A1–A6:
  `[0.0, 34.375255, -11.104593, -0.391617, 80.797361, 0.464269]`.

The old `[0,20,-18,0,78,0]` air standby is not the weld-start pose. We solve the
existing full-stroke weld trajectory and use its exact first joint sample. The
new prep point is 30 mm outward along the steel normal from that same target,
preserving its torch inclination and IK branch: **X=-460, Y=0, Z=32 mm**.
Prep model angles are `[0.0, 29.056656, -9.358955, -0.25177, 73.734701, 0.319028]`.
These are model coordinates, not hardware commands.

The complete checked sequence is:

1. Static hanging hold, with zero velocity and no release transient.
2. Recovery to the weld-aligned raised prep point, with 2 mm clearance.
3. Stationary prep hold.
4. Checked 30 mm lowering to the exact original weld-start pose, using the
   repository's 0.5 mm approach clearance and at least two-second authored move.
5. Weld-ready hold, then the original transverse weave geometry for review.

The shared motor budgets, D3 closure, joint/cable bounds and sampled path guards
remain unchanged. An all-direction gravity envelope is used for timing. The
one-cycle nominal 2 Hz weave retimes to **1.242 Hz** in this
mounted study; the animation does not claim 2 Hz under these modeled loads.
The standalone study viewer does not simulate chassis feed or a welding arc;
the integrated Main 3 workflow below tests both with simulated endpoints. The viewer repeats the
checked transverse cycle three times, then holds; the loop reset is visual only.

## Static hanging calculation and results

Hanging configurations minimize gravitational potential under each mounting's
gravity, using the exact closed D3 geometry. Acceptance requires 2 mm clearance,
less than 0.001 Nm residual gravity torque per drive, and a locally nonnegative
potential-energy Hessian (numerical tolerance 1e-4). The largest accepted
residual is **0.0000434 Nm**. Neutral directions are allowed; these are local
model equilibria, not unique measured encoder states or simulated release paths.
They do not rely on fitted damping to suppress visible oscillation.

**13 of 17 mount/heading cases have a checked complete path to weld prep.**
The head-down cases remain unresolved because the free equilibrium search enters
the chassis or a stop. Contact-supported static rest and departure need a
separate checked model; they are not replaced with a fictitious hanging pose.

| Tilt from upright (deg) | Heading (deg) | Static start | Recovery to weld prep |
| --- | --- | --- | --- |
| 90 | 0 | static_hang_checked | sampled_model_pass |
| 90 | 90 | static_hang_checked | sampled_model_pass |
| 90 | 180 | static_hang_unresolved | blocked |
| 90 | 270 | static_hang_checked | sampled_model_pass |
| 135 | 0 | static_hang_checked | sampled_model_pass |
| 135 | 90 | static_hang_checked | sampled_model_pass |
| 135 | 180 | static_hang_unresolved | blocked |
| 135 | 270 | static_hang_checked | sampled_model_pass |
| 150 | 0 | static_hang_checked | sampled_model_pass |
| 150 | 90 | static_hang_checked | sampled_model_pass |
| 150 | 180 | static_hang_unresolved | blocked |
| 150 | 270 | static_hang_checked | sampled_model_pass |
| 165 | 0 | static_hang_checked | sampled_model_pass |
| 165 | 90 | static_hang_checked | sampled_model_pass |
| 165 | 180 | static_hang_unresolved | blocked |
| 165 | 270 | static_hang_checked | sampled_model_pass |
| 180 | 0 | static_hang_checked | sampled_model_pass |

Tilt 135/150/165 deg means 45/60/75 deg past vertical. Headings are chassis
rotation about the surface normal. Results remain offline/model-only; no
hardware standby/calibration defaults or physical owners were changed by this
study. Main speed/deadline defaults are documented in the current Main guide.

## Review and reproduction

```bash
cd /home/ns_ubuntu/forge_ws
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/study_mounted_weld_recovery.py
.venv/bin/python scripts/preview_mounted_recovery.py --family vertical
.venv/bin/python scripts/preview_mounted_recovery.py --family overhang
PYTHONPATH=tests .venv/bin/python -m unittest test_static_hanging_weld test_passive_recovery test_mounted_recovery -v
```

**Space** pauses; **S** shows the stationary hang, **T** prep, and **W** the exact
original welding pose. Press the same key again to resume sequence view.
**1–5** selects 90/135/150/165/180 deg; **H** changes heading; **N** selects next
case; **R** restarts; **F** fits; **Tab** lists keys. Unresolved cases show an
explicitly labeled target-only view, without inventing a route.

Fourteen focused regressions passed, including static equilibrium and zero
starting velocity, exact phase joins, prep-to-original-weld geometry, independent
steel clearance, rejection of the old colliding target, and CAD/source integrity.
Full results: `build/simulation/mounted_recovery_v3/report.json`; compact tracked
evidence: [review JSON](measurements/mounted-recovery-review-2026-12-29.json).

## Superseded iterations

The v1 overhang pose intersected steel by 274.452 mm; its pass result remains
withdrawn. The strict compiled floor and independent mesh/plane check remain.
The v2 release simulation is retained as diagnostic evidence, but its fall and
oscillation frames are excluded from the requested static-start review.

## Latest local electronics CAD in the MJCF study


Source: local `FORGE2_CAD`, full air-cooled printed-option assembly dated Dec 9,
plus the later `PLA18_fixed` and `PLA18_M4_50mm_AF7p20` parts. Files were read
without saving changes. Shared carbon-plate and arm-platform coordinates align
the full assembly to the MJCF chassis body (+Z forward, +X left, +Y outward).

The versioned [clearance manifest](../src/robot_description/config/electronics_platform_20261229.json)
contains 20 sourced component envelopes, assembly/component SHA-256 identities,
registration anchors and the newer part bounds. It includes MC02/ENCOS/ESP32,
distribution boards, two converters and the printed supports/platform.

The local status explicitly says the 50 mm parts exist but full assembly mating
is unfinished. The overlay therefore conservatively includes the saved 35 mm
stack and a +15 mm outward upper-stack envelope, with **3 mm padding per side**.
Old locator bounds conservatively contain the revised locator; small support
width differences are within that padding. These lightweight assembly bounding
boxes are approximate, not exact triangulated as-built surfaces. Real cables,
connector protrusions, mounting tolerances and new shield thickness still need
review. Original legacy electronics geometry is retained conservatively.

The separate MJCF cache adds those boxes to the chassis as zero-added-mass
collision/visual geometry. This updates clearance without inventing electronics
inertia. Chassis inertia/adhesion must be revisited for a future free-base study;
fixed-base arm statics do not depend on added rigid chassis mass. Original
water/air source MJCF, measured 1.75 kg tool mass and production caches are intact.


## Remaining work

Review the static hanging branch and hose routing against the physical robot;
model the four unresolved contact-supported rests; expand static-start coverage
and physical inertia validation. Keep camera/seam, spark-protection and deferred
IMU mount/calibration work in their existing workspace TODOs. This study does not operate hardware or change
the existing Main Program's production standby.

## Clearance height and required space

All heights below are **perpendicular to the steel, positive outward**. They are
world-vertical height only in the upright floor setup. For a vertical wall they
are wall standoff; for ceiling mounting they are downward reach. Tilt 135/150/165°
means 45/60/75° past vertical toward upside down.

| Quantity | Value | Meaning |
| --- | ---: | --- |
| Prep wire-tip standoff | 32 mm | Target at (-460, 0, 32) mm in the steel frame |
| Weld wire-tip standoff | 2 mm | Original target at (-460, 0, 2) mm |
| Prep lift above weld | 30 mm | Outward displacement; not the robot's required free height |
| Recovery clearance threshold | 2 mm | Checked arm/environment clearance |
| Lowering/weave clearance threshold | 0.5 mm | Existing planner's near-weld clearance |
| Mechanical-stop minimum | 0.1 mm | Separate mechanical guard, not the steel clearance |
| Electronics envelope padding | 3 mm per side | Included in the approximate CAD component boxes |

The **whole robot's maximum outward extent** and current ten-second execution results are:

| Mount tilt | Heading | Maximum outward height | Minimum recovery arm/steel gap | Nominal preparation | Simulated completion |
| --- | --- | ---: | ---: | ---: | ---: |
| 90° | head up | 314.606 mm | 29.076 mm | 8.422 s | 9.14 s |
| 90° | left up | 314.606 mm | 29.207 mm | 8.423 s | 9.14 s |
| 90° | right up | 314.606 mm | 31.895 mm | 9.099 s | 9.60 s |
| 135° | head up | 607.595 mm | 31.896 mm | 8.422 s | 9.14 s |
| 135° | left up | 608.056 mm | 31.896 mm | 8.423 s | 9.14 s |
| 135° | right up | 607.300 mm | 31.896 mm | 8.422 s | 9.14 s |
| 150° | head up | 683.135 mm | 31.896 mm | 8.421 s | 9.14 s |
| 150° | left up | 683.481 mm | 31.896 mm | 8.421 s | 9.14 s |
| 150° | right up | 682.814 mm | 31.896 mm | 8.422 s | 9.14 s |
| 165° | head up | 725.098 mm | 31.896 mm | 8.422 s | 9.14 s |
| 165° | left up | 725.462 mm | 31.896 mm | 8.422 s | 9.14 s |
| 165° | right up | 724.741 mm | 31.896 mm | 8.422 s | 9.14 s |
| 180° | ceiling | 731.242 mm | 31.896 mm | 8.178 s | 8.74 s |

These extents include the arm, fixed chassis and conservative electronics
overlay. The fixed chassis/electronics reach 171.343 mm.
All paths finish at the common prep: the arm still extends **314.606 mm** outward
even though its wire tip is only 32 mm from steel. During the original weave the
robot extends **302.016 mm** outward. Lowering requires up to **314.606 mm**.

Across the 13 checked cases, reserve at least **732 mm of nominal geometric
space outward from the steel** to contain the modeled motions (731.242 mm
largest measured envelope, rounded upward). This is not a physical operating
clearance: hose loops, unmodeled connectors, proposed spark shields, deflection,
tracking error and installation uncertainty need additional measured allowance.
It also does not describe the lateral swept volume or certify clearance to
ship ribs, walls or other obstacles. Those must be modeled separately.

The smallest sampled arm-to-steel gap during recovery is **29.076 mm**. During
lowering and weave it is **1.8958 mm**, at the modeled wire geometry. The 2 mm
TCP target is a point location, so it differs from the nearest mesh surface.
The 2/0.5 mm thresholds are acceptance limits; they are not the observed gaps.

Current timing and clearance evidence is in
`docs/measurements/preparation-deadline-2026-12-29.json`. It uses freshly planned
Main paths at the required speed; the 90° right-up route is now an independently
timed, checked joint path instead of six stopped moves. Its maximum extent drops
from the historical 492.261 mm to 314.606 mm. The previous
`build/simulation/mounted_recovery_v3/clearance.json` and tracked
`docs/measurements/mounted-clearance-2026-12-29.json` remain original-study evidence.
Main also
stores `motion_clearance` in every mounted plan, recalculated for its actual
selected start/path. Samples include knots and bound raw-joint travel between
samples to 0.1°. These are sampled nominal-CAD values, not a continuous-motion
or physical-clearance guarantee.

Recompute the original-study clearance evidence (not the fresh Main timing
table above) without repeating the equilibrium search:

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/audit_mounted_clearance.py
```

## Main Program integration

The mounted study is now an opt-in input to **the primary Main 3 simulation and plan-only modes**. It supplies a stationary start and weld-aligned prep target.
Main reads fresh simulated feedback and calculates a new ordinary
`forge.weld_motion_plan` through its existing spawned planning worker. The saved
animation trajectory is not sent to the controller. The existing APG35F controller,
stage joins, PID tracking, stop handling and owner remain in use.

The selected CAD scene and calibration must match the report. Main enforces the
steel plane, a 30 mm prep lift, at least two seconds of final lowering and the
all-direction gravity torque envelope. Each generated plan includes the report
identity, selected mount, model identity and per-stage `motion_clearance` evidence.
Model/report changes or unresolved starts require a fresh review. Ordinary
launches retain their existing behavior.

For this ship/wall recovery work, use Main 3's simulated wall commissioning panel:

```bash
.venv/bin/python scripts/main_3.py --simulate --arm --profile weld \
  --mounted-recovery-report build/simulation/mounted_recovery_v3/report.json \
  --mount-case tilt_135_head_up
```

Use `scripts/main_program.py` or `scripts/main_3.py`; both run the primary app. Use `--plan-only --cycles 1 --output <new-file.json>` to produce
a plan without opening the panel. Other checked case names are in the report;
`ceiling` selects fully inverted. Head-down cases are rejected.

Both output selections start off. Select the simulated arm, Calculate path,
then explicitly **2 Start recovery**; the existing state machine performs recovery
and lowering and stops at Ready. **3 Start weave** is a separate action. The default simulated-welder mode additionally requires explicit E02 arming at Ready. Main's embedded
preview remains in chassis-local coordinates; the separate mounted review
windows show the actual wall/overhang orientation.

**Hardware execution of this new mounted mode is blocked.** Its seed poses are
model-derived rather than measured encoders; plans are marked `offline_only`
and physical output ports reject them. Live mounting-aware recovery still needs
measured start/contact state, cable/shield envelopes, physical inertia/torque
validation and restrained commissioning. No hardware was operated in this work.

## Primary Main application

Main 1/2 have been merged into Main 3 and archived. Use `main_program.py` or
`main_3.py`; both launch the same primary application. The mounted report,
strict geometry and per-stage clearance evidence remain supported.
Default simulation includes the Welding simulator tab; connect and explicitly
arm E02 at Ready before Start. Select `--welder off` for motion-only rehearsal.
See [the unified workflow](MAIN_PROGRAM.md).

## Required ten-second execution

Main's hard requirement covers initial hold → static-hang recovery → 32 mm raised
prep → settled original 2 mm weld-ready target. Planning and continuous welding
are separate. The table above uses the full shared planner, strict mounted CAD
geometry and controller with simulated shafts and a 20 ms virtual clock. The
worst case is 90° right up at 9.60 s; ceiling is 8.74 s. Independent real-clock
Main/Qt runs completed at 9.106 s (135° head up) and 9.533 s (90° right up), then
confirmed simulated arc, arm/chassis feed, and Pause with hold retained.

See the [primary speed/torque contract](MAIN_PROGRAM.md#required-preparation-time-at-most-10-seconds).
Faster motion uses the existing guarded speed/acceleration/torque limits and a
new checked overlapping-joint route, never a larger trip limit. Late execution
pauses with hold and is reported incomplete. The four previously blocked head-down
rests are unchanged. Actual hanging starts, cables, shields, inertia, drive torque
and loaded ten-second timing still require restrained physical qualification.

Embedded-preview validation: an initial animated run paused on UI heartbeat loss
at 0.46 s. Renderer pipe reads/writes now use one bounded background exchange;
Qt polling never waits for a partial image. The full animated Main/Qt workflow
then completed preparation in **9.179 s**, continued through simulated arc/feed,
and paused with arm hold. Two transport regression tests cover stalled send/receive,
bounded queueing, failure reporting and shutdown. The 150 ms UI heartbeat and
all motion protections remain unchanged. This is offline simulation evidence.

## Recalculate at the mounted weld pose

The wire mesh at the original welding pose is 1.896 mm from steel. That is a
positive gap accepted by the 0.5 mm near-weld policy. Previously, calculating
again incorrectly required the general 2 mm recovery gap and then reported an
unrelated A3 retreat failure. A missing accepted path also blanked Checked path.

Main now plans a bounded outward withdrawal to the 32 mm raised prep. The arm
retains 2 mm clearance; only wire-to-steel may use 0.5 mm while departing inside
a 25 mm lateral radius and 35 mm maximum TCP-height corridor. The complete path
is checked, its TCP must move outward, and the handoff restores 2 mm for all parts.
Planner, runtime, tracking projection and preview use this same guard. This is
restricted to the existing mounted offline workflow; physical operation remains
unsupported. The ten-second deadline and motor/cable/stop limits are unchanged.

If a plan is cleared/rejected, the view switches to **Current pose**, so valid
feedback still displays the robot. Checked path remains unavailable until planning
passes. Missing feedback is never replaced by a falsely labeled current pose.

Validation: 26 focused tests passed. Real Main/Qt with the embedded renderer and
simulated endpoints completed the initial recovery in **9.092 s** and, after
recalculation at the weld pose, withdrawal and return in **4.747 s**. The robot
remained visible during recalculation; simulated arc/feed and pause also passed.
Evidence: `docs/measurements/weld-recalculation-2026-12-29.json`.
