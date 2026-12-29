# FORGE Main Program — primary Main 3

Main 3 is the single maintained application. It combines Main 1's arm/chassis
planning and control, Main 2's simulated welding sequence, and Main 3's wall
commissioning, WASD arbitration, powered wheel hold and torque records.
Main 1 and Main 2 are archived; their old launch names redirect here.

## Open the primary application

```bash
bash scripts/main_program.sh --simulate
# Equivalent primary name:
bash scripts/main_3.sh --simulate
# Python and ROS entry points:
.venv/bin/python scripts/main_program.py --simulate
ros2 run controls main_program --simulate
```

Default: wall motion, simulated welder, both available motor subsystems but
both output selections OFF. The welder starts disconnected/disarmed. Offline
sessions use ROS domain 97. Nothing automatically moves.

The header shows the operating environment, safety link and requested signal
in separate blocks. Yellow indicates active motion or hold verification, red
indicates a fault or E-stop, and green indicates an inactive motion sequence.
The signal reflects the controller request. It does not confirm the physical
light or authorize motion. Without ROS or on link failure, the header replaces
the signal and link blocks with **Local stop only. Remote stop unavailable.**

`main_program` and `main_3` are the same application. `main_1.sh`, `main_2.sh`,
`main_2.py`, ROS `main_2`, and `control_weld` are compatibility aliases only.
Main 1 no longer adds hardware flags or invokes sudo. The Main 2 alias forces
the simulated welder and therefore cannot authorize physical motor motion.
Legacy `--main-2` selects that simulated workflow; `--main-3` is a no-op alias.

## Choose capabilities within Main 3

| Option | Behavior |
| --- | --- |
| `--motion-mode wall` | Default: crawl/arm/combined stages, WASD, wall Nm limits, all-direction gravity and wall telemetry |
| `--motion-mode standard` | Retains the former Main 1 arm/chassis workflow and commissioned bench profile within this application |
| `--welder simulated` | Default offline: E02 arming, E01 start, acknowledged simulated arc permission, services and injected faults |
| `--welder off` | Motion-only rehearsal; default with explicit hardware execution |
| `--arm` / `--chassis` | Make only the requested owners available; UI selections still start off |
| `--no-preview` | Omit the embedded renderer |
| `--audit` / `--plan-only` | Calculate offline without motion owners |

For the former motion-only workflow:

```bash
bash scripts/main_program.sh --simulate --motion-mode standard --welder off --profile weld
```

## Required preparation time: at most 10 seconds

All modes and gun selections now enforce **Start recovery → settled weld-ready
within 10 seconds**, including initial hold, recovery waypoints and final lowering.
The previous 5/30°/s presets and advisory goals are superseded. The default speed
request is 100°/s, capped per axis by the existing 68.7549°/s native guard. Maximum
acceleration remains 30°/s². Torque-aware retiming retains the 125%-rated budget,
80%-trip ceiling and half-reserve policy; budgets A1–A6 are
25/15/15/4.375/4.375/4.375 Nm. A gravity-plus-acceleration bound and remaining
margin are stored in each plan. These are provisional model values, not measured
torque or a new hardware torque-feedforward loop.

The planner uses a fully collision-checked independent-axis candidate when the
direct recovery is blocked, before trying the existing stopped routes. It does
not shorten a path by skipping geometry checks or settled arrival. Main recomputes
the full duration and torque bound when accepting a plan; a saved pass flag is
insufficient. `--prep-seconds` may request a stricter limit, never more than 10.
An explicit slower speed may make the plan unacceptable. `--plan-only` saves the
diagnostic plan and exits 2 when it misses this requirement.

The controller records elapsed wall time from Start recovery and pauses in arm
hold if it exceeds the deadline, stops feed and requires recalculation. It does
not automatically increase torque or retry. The dashboard shows nominal and
observed duration. Planning time is separate. `--cycles` sets the checked preview
block; normal welding repeats until Pause. `--single-pass` is only for an explicitly
requested finite run.

All 13 accepted mounted cases completed in 8.74–9.60 s in deterministic simulation.
Full Main/Qt runs with simulated motors measured 9.106 s (135° head up) and 9.533 s
(90° right up), including settled weld-ready and the arc/feed/pause sequence.
Physical loaded timing remains unqualified; four head-down starts remain blocked.
See [timing and torque evidence](measurements/preparation-deadline-2026-12-29.json).

## Combined wall and simulated-welder workflow

Under **Motion mode**, choose **Arm** to weave without automatic wheel feed or
**Combined** to add feed during the weave. **Crawl** shows wheel controls
instead. Selecting a mode clears the previous path. The blue action and the
message above the preview indicate the next step. Each action needs a click.

1. **Calculate path** checks the route from the current position. Review
   **Checked path** in the preview when available.
2. **Start recovery** moves the arm to the weld pose. Wait for Ready.
3. **Connect welder** connects the simulator with output off. Skip this
   step if it already shows Connected.
4. **Arm welder** requests E02. Wait for acknowledgement.
5. **Start weave** requests E01. Fresh acknowledged simulated arc permission
   and another check of the measured start precede the weave and any automatic feed.

**Pause / Hold** clears E01/E02, stops feed and retains the existing arm hold.
**X** latches software E-stop. **R** reconnects disarmed without replaying
motion. Closing removes motor torque.

If **Start weave** is unavailable, read the status above the preview. After a pause
during motion, recalculate and recover. If the checked Ready pose was retained
on focus loss, return focus and arm again. For an injected fault, scroll down to
**Welder simulator**, set **Simulated fault** to **None**, then use **Connect / reset**.
A reset alone never arms the welder. With `--welder off`, the sequence omits
the two simulator steps.

The desktop layout has three columns. The preview occupies at most one third
of the workspace on the left. The center holds the motion modes, sequence,
wheel controls, recipe and simulator service tests. The right column aligns
the four wheels and six arm motors by ID, actual value, target, torque and
temperature. Wheel values are shaft speeds in RPM. Arm values are raw angles
in degrees. Wheel torque is estimated from current. Cached angles are historical
and wheel RPM does not establish chassis travel. A dash marks an unavailable
reading or target.

Each motor group shows its operating state below its readings. **Details**
expands that group in place. Wheels show current, torque cap, sample age,
hold error and faults. Arm details show position error, motor response,
load history and profile limits. Hover an angle for full precision.
Welder details include command words and the event log.

Scroll each column independently. The operating status and stop controls
stay in place. **Diagnostics** shows recovery timing, motion settings, tool
geometry, session files and fault alerts. **Copy path** copies the full
file location. **Copy report** includes controller messages and retained
first-fault evidence. Both actions use the local clipboard only.
**Back to top** restores both columns without sending a command. On narrow
windows the preview sits above the other two columns. Desktop scheduling can
still cause protective pauses. Offline testing does not qualify physical timing.

Drag the divider beside the robot to resize the preview. Double-click the
grip to restore the default split. Main remembers separate splits for wide
and stacked windows during the session. Drag on the robot to
orbit, right-drag to pan or scroll to zoom. **Reset view** restores the camera.

WASD overrides chassis feed while weaving continues. Releasing keys stops the
chassis and does not restore automatic feed; use **Resume auto feed** explicitly.
Arc loss/fault invalidates held keys and pauses the arm and chassis. Clearing a
simulated failure does not restart motion. Changing wall stages cancels pending
arc requests. **Stop wheels + pause** also clears simulated welding and pauses
arm motion when the sequencer is enabled. Gas/wire services are blocked while
crawling or manually moving the chassis; they remain bounded and clear on release.

In standard motion mode, select **Arm**, **Wheels** or both under **Outputs**.
For a wheels-only pass use **Confirm pass** and **Start feed**.

## Mounted stationary-hang recovery and clearance

```bash
.venv/bin/python scripts/main_program.py --simulate --arm --profile weld \
  --mounted-recovery-report build/simulation/mounted_recovery_v3/report.json \
  --mount-case tilt_135_head_up
```

The selected stationary start and prep target go through fresh normal planning,
the same APG35F controller and the strict steel/CAD model. The embedded view uses
chassis coordinates; separate mounted review windows show world orientation.
Prep TCP is 32 mm and weld TCP 2 mm outward from steel. The largest checked
robot envelope is 731.242 mm outward, before physical cable/shield allowances.
See [per-case clearance and modeling scope](MOUNTED_RECOVERY.md).

Mounted study plans remain simulation/plan-only and `offline_only`; their synthetic
starts cannot drive hardware. Four head-down contact-supported rests remain open.

## Change welding guns

Choose **Standby**, then use **Disable arm
torque** if a hold remains. Once the selector unlocks, choose APG35F or APW503.
Standby stops feed and clears selections but preserves arm hold until explicitly
disabled. The current owner shuts down and saves its report before the new
session opens, disarmed, with no accepted path. Mounted report/case and other
tool-specific options stay with their gun and return when that gun is reselected.
The replacement model and preview may take several seconds to load.
See [gun selection details](WELDING_GUN_SELECTION.md).

## Hardware boundary

Hardware remains explicitly selected with `--execute`; no launcher elevates
automatically. Wall hardware requires `--supported`; chassis hardware additionally
requires `--mapping-confirmed`. ROS must be sourced on the deployment host after
any explicit elevation. Tool, calibration, startup, stop and single-owner checks
remain in force. Use the [wall commissioning guide](MAIN_3.md) for its existing
operator-run commands and field evidence.

**Actual welder output is not integrated.** Hardware uses `--welder off` and
rejects a simulated-welder permission source. The standalone physical V6/V7
welder tools and archived successful arc evidence are unchanged; merging the
application does not qualify them as an integrated physical welding system.

## Session evidence and storage recovery

All new sessions use `$XDG_STATE_HOME/forge/main3/<tool>/sessions/` or
`~/.local/state/forge/main3/<tool>/sessions/`. Explicit `--output` must name a new
report. Old build logs and main2 logs are retained untouched.

Startup log failures are recoverable before creating either motor owner. Use R
or Choose log folder; successful recovery starts disarmed with no accepted plan.
Existing reports are never overwritten, newer E-stops cancel pending recovery,
and storage failures during wall motion latch the existing fault path.
Reports record the selected motion/welder modes, accepted plan, arm/chassis
telemetry and simulated-welder events. Wall sessions export `<session>.motors.csv` and `<session>.torque-summary.json`; separate reports may share a directory without export collisions.

## Code ownership and archived versions

| Module | Responsibility |
| --- | --- |
| `controls.tools.runtime` / `main_entry` | One tool-aware startup path and compatibility spelling normalization |
| `controls.hardware.main_options` | Validated workflow options and presets; no motor owners |
| `controls.hardware.main_app` | Qt application and the existing single motion-owner thread |
| `controls.hardware.welding_bridge` | Simulated arc-permission handoff, cancellation and wall-motion coordination |
| `controls.hardware.main_panel` | Operator console, grouped motor readings and suggested actions |
| `controls.hardware.main_diagnostics` | Diagnostic summaries, arm limits and copyable reports |
| `controls.hardware.welder_panel` / `wall_panel` | Feature panels using queued commands and cached telemetry |
| `controls.hardware.wall_control` | Sole chassis-command arbitration and powered hold |
| `welding_machine.cell` | Existing simulated welding sequencer and feedback/acknowledgement rules |
| `controls.controller` / `controls.tools.planning` | Shared path planning, calibration, guards and APG35F routing |

The old numbered panel modules are import shims. The wall panel now removes its
application-wide keyboard filter during close, preventing stale callbacks into
a destroyed panel. Source snapshots and hashes are in the
[Main 1/2 archive](archive/main_1_main_2/2026-12-29/README.md).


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
