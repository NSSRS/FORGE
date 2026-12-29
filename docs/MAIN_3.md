# Main 3 — primary application and wall commissioning

Main 3 now includes the former Main 1 motion workflow and Main 2 simulated-welder
sequencing. Use the [primary guide](MAIN_PROGRAM.md) for capability selection,
combined arc/motion sequencing and archives. The commands and historical
wall-commissioning evidence below remain relevant. Actual arc output remains
disconnected; explicit hardware sessions use the motion-only welder mode.

Current preparation contract: **at most 10 seconds from Start recovery to settled
weld-ready** in all modes. Historical slow presets below are superseded by the
[primary timing/torque contract](MAIN_PROGRAM.md#required-preparation-time-at-most-10-seconds).
Field measurements below remain historical evidence, not qualification of this
new speed setting.

## Open the panel

From the workspace, simulation is the default and uses ROS domain 97:

```bash
bash scripts/main_3.sh --simulate
# Without the 3D renderer:
bash scripts/main_3.sh --simulate --no-preview
```

Python: `.venv/bin/python scripts/main_3.py --simulate`.
ROS entry point: `main_3`. The shell launcher never auto-elevates or implicitly
selects hardware. Both simulated and physical MAIN 3.0 default to the current
mounted calibration (`arm_calibration_chassis_20261218.json`) and the matching
selected-gun standby. The preview is in chassis-local coordinates; its floor
view is not a physical wall-pose or adhesion simulation.

The following is an operator-run commissioning command on the deployment host,
after the existing Jazzy safety checks and restrained unloaded checks pass:

For the Dec 25 **chassis-only crawl**, open only
the chassis owner with 12 Nm per wheel and 3 mm/s requested speed:

```bash
cd /home/forge2/forge_ws
sudo -E env \
  QT_QPA_PLATFORM_PLUGIN_PATH="$PWD/.venv/lib/python3.12/site-packages/PyQt5/Qt5/plugins/platforms" \
  bash scripts/main_3.sh --execute --chassis \
  --supported --mapping-confirmed --wheel-torque-nm 12 \
  --manual-speed-mm-s 3 --feed-mm-s 3
```

Select **Crawl**, then **Start crawl**, or hold W/S for forward/reverse.
Release the keys to stop the chassis and request powered hold; Space/Pause
pauses, X latches the software E-stop. Keep the confirmed fall-arrest restraint
in place. Powered hold is not a mechanical brake. This command opens no arm
owner and MAIN 3.0 does not connect the welder. Finish the standalone welder
session and keep other chassis owners/teleop closed before this transition.
The command keeps an explicit Qt plugin path. The original PyQt5 5.15.12
installation also crashed inside Qt resource loading; this path alone did not
fix it. Install the pinned GUI dependencies below (PyQt5 5.15.11). The startup
fix does not change motion parameters.

For a later combined arm/chassis session, the existing command remains:

```bash
sudo -E bash scripts/main_3.sh --execute --arm --chassis \
  --supported --mapping-confirmed --wheel-torque-nm 12
```

Do not run another motor owner or `/cmd_vel` teleop concurrently. The operator
has a fall-arrest rope; it must carry the system through torque loss. Host,
bridge and motor power loss can prevent any software reset or hold command.
No physical wall run, brake check, load measurement or arc test was performed
while preparing this software.

## Test sequence and controls

Select a **Motion mode**. With the simulated welder enabled, follow the
[combined sequence](MAIN_PROGRAM.md#combined-wall-and-simulated-welder-workflow)
to connect and arm explicitly before Start weave.

1. Select **Crawl**, then Start crawl, or hold WASD. Automatic
   crawl starts at 3 mm/s. Test stop/hold and feedback before adding arm motion.
2. Select **Arm**, Calculate path, Start recovery,
   then Start weave. Recovery includes the checked standby and approach.
   Existing arm hold remains powered on Pause. Selection invalidates the plan.
3. Select **Combined**, calculate a new combined plan, recover, then Start weave.
   The checked feed starts only during the weave state. Default requested feed
   is 3 mm/s; planner retiming can lower it. No catch-up motion is issued.

W/S command forward/reverse along the chassis; A/D command differential turn.
The arm continues its current weave during WASD takeover. Opposing keys cancel
that component; diagonal commands are jointly scaled to retain curvature.
Releasing WASD stops the chassis and attempts a fixed powered hold. It retains
manual authority: **Resume auto feed** is a separate deliberate action, valid
only during a combined weave. It resumes nominal feed from the present position,
not an old chassis position. Manual displacement changes the seam-relative path;
this is motion commissioning, not a closed-loop seam tracking controller.

With the welder off, **Stop wheels + hold** leaves the arm running. With the
simulator selected, **Stop wheels + pause** also clears simulated welding
and pauses the arm. **Space / Pause** pauses both
and retains healthy powered holds. **X** latches software E-stop. **R** saves
evidence and recovers the existing owners query-only; it remains disarmed.
Under **Wheels**, **Reset once and capture wheel hold** requests one reconnect followed
by a new stationary wheel-position capture. It never resumes the arm, a prior
path or an old wheel target. A newer E-stop, lost focus or expired heartbeat
prevents activation. Failure is latched; there is no automatic reset loop.

Focus loss and a 150 ms GUI heartbeat loss cancel manual/crawl intent. Old key
events cannot re-arm it. Return to the window and issue fresh input. Native
command watchdogs remain in force; telemetry reads do not renew them.

## Wheel limits and hold semantics

The exact four-wheel model remains EC-A4310-P2-36. MAIN 3.0 requires the Nm wall
profile, default 12 Nm per wheel; `--wheel-torque-nm` accepts 12–20 Nm. Limits are
converted using the existing measured 24 V stall-current curve and conservative
current quantization. Continuous above-rated duty is not qualified. Limits are
fixed for the owner lifetime; restart only with the load independently supported.

The 5 output-RPM ceiling and existing native current, temperature, speed and
watchdog guards remain. Main 3.0 adds a 1.5 RPM/s host ramp for normal targets.
Stop requests bypass that slow host ramp and use the existing bounded native
zero-speed command. This is not a measured physical stopping-time guarantee.
Manual defaults: 3 mm/s, 0.03 rad/s; CLI ceilings: 12 mm/s and 0.07 rad/s.

A hold request first commands zero speed. It requires four healthy cached
position/velocity/electrical observations no older than 250 ms and all wheel
speeds <=0.2 RPM continuously for 250 ms. It captures absolute targets once,
within the existing +/-720 degree bounds, then refreshes Mode 1 position
commands through MotorBus. It never wraps or rebases wheel position. Failure to
settle within 3 s or drift beyond 3 degrees latches a fault. The UI calls a
position stable only at <=0.5 degree error and <=0.2 RPM. This observation does
not confirm servo enable or mechanical brake engagement. Bridge PDO timestamps
do not independently prove CAN freshness.

### ENCOS manual findings

The private local `ENCOS+调试技术手册+V1.19EAP.pdf` was checked:

- Printed p.7 / PDF p.12: position mode takes output position, speed ceiling and
  current ceiling; power cycling resets the multi-turn count.
- Printed p.8 / PDF p.13: electrical braking modes differ from positional hold;
  the manual recommends speed control for braking.
- Printed p.16 / PDF p.21: communication timeout disables the controller; the
  configured timeout braking resistance falls approximately to zero at rest.
- Printed pp.28–29 / PDF pp.33–34 and printed p.42 / PDF p.47: a separate
  electromagnetic-brake command/feedback exists. This does not establish that
  the installed wheels have that option or that the current bridge exposes it.

MAIN 3.0 therefore reports `drive_enabled=null` and
`mechanical_brake_engaged=null`. It does not send unqualified brake commands,
alter CAN timeout, change zero points, or claim locking after power loss.
The local manual original stays outside this public repository. The public
[V3.10 manufacturer data book](https://teika-machine.co.jp/wp-content/uploads/2025/11/ENCOS%E5%85%B3%E8%8A%82%E6%A8%A1%E7%BB%84%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C-V3.10.pdf)
is the existing wheel torque-estimation source; it is not a brake qualification.

## Arm gravity and preserved guards

Main 3.0 forces `Settings.wall_gravity_envelope=true` throughout weave and
recovery planning. Three orthogonal gravity responses projected through the
closed D3 linkage bound each joint's static torque in every orientation,
including head-up vertical. The original model gravity is restored after each
calculation. This avoids assuming that the floor scene's gravity applies on the
wall. It is conservative provisional CAD analysis, not measured arm torque or
a full wall contact/adhesion model. Dynamic friction, Coriolis effects, cable
forces, wall clearance and chassis acceleration remain physically unqualified.

The existing half-reserve acceleration margin, selected rig torque trips,
fixed A4/A6 cable bounds, raw encoder branches and mechanical-stop checks remain.
An over-budget route is rejected; no limit is raised to make it pass. The new
setting partitions the existing plan cache. Main 1/2 are archived; wall and
standard motion are now modes in the primary Main 3 application.

## Evidence

Each run gets a new folder under `$XDG_STATE_HOME/forge/main3/<gun>/sessions/`
(default `~/.local/state/forge/main3/`). Sudo sessions use the effective user's
state directory. `--output` selects an explicit new report. Startup storage
failure is recoverable with R or Choose log folder before any owners are opened.
Runtime logging errors/dropped records latch a commissioning fault.

- `session.jsonl`: continuous cached samples, accepted plan, stage/authority,
  arm targets and feedback, four wheel setpoints/positions/speeds/current/
  estimated torque/temperature/errors/observation ages, hold drift, native bus
  diagnostics, cancellation, and before/after reset evidence and elapsed time.
- `session.json`: final owner reports and export paths. A power cut can prevent
  finalization; the incremental journal retains only records already flushed.
- `<session>.motors.csv`: one row per motor per sample, including stale values marked as
  such. Enable and brake status remain blank for wheels.
- `<session>.torque-summary.json`: stage/state/motor peak absolute, mean and RMS torque,
  valid/excluded sample counts, observation span and first fault. Statistics are
  sample-weighted. Simulation, stale feedback and unavailable torque are excluded.

Wheel torque is **current-curve estimated output torque**. Arm torque is
**driver-reported torque feedback**. Neither is a newly calibrated external
torque measurement. Actual loaded measurements require the operator's hardware
session. No zero idle welder feedback is substituted for panel A/V calibration;
the separate [welder linearization workflow](../src/welding_machine/LINEARIZATION.md)
remains the prerequisite for physical A/V commands, with arc ignition last.

## Offline verification

```bash
QT_QPA_PLATFORM=offscreen PYTHONPATH=tests .venv/bin/python -m unittest \
  test_main3_wall test_main3_panel.Main3PanelTests test_main3_gravity \
  test_welder_panel test_main_storage test_weld_panel test_weld_hardware \
  test_weld_chassis test_weld_safety test_weld_constraints test_tool_runtime -q
```

Tests exercise the actual arm state machine with simulated motors, Qt key
release/focus loss, single-owner dispatch, fresh stationary capture, fixed-target
drift, stale feedback, input epochs, no auto-resume, stop precedence, reset and
query-only R, export exclusions, and MuJoCo gravity rotations. Native fake-CAN
checks are documented in `tests/README.md`; deployment ROS/Jazzy checks and
restrained physical hold/stop tests remain required before a wall motion trial.

## Local verification result (2026-12-24)

- Main 3.0: 19 offline tests passed, including stop/close dispatch cancellation.
- Focused integration regressions: 326/327 passed. The remaining existing
  `MeasuredAlignmentTests.test_generated_files_match_preserved_measurement_sources`
  compares floating-point report values exactly. It also fails with untouched
  HEAD calibration code; maximum difference is 4.263256414560601e-14. Production
  calibration files were not changed to mask it.
- Native socket-free suites: ENCOS 3/3 and Damiao 4/4 passed.
- Current mounted calibration: actual-model audit and complete recovery/combined
  weave plan passed with the all-direction static gravity envelope.
- Real Qt interface launched with simulated owners, captured, and closed cleanly.
- Local runtime: WSL Ubuntu 22.04, Python 3.10, NumPy 2.2.6, SciPy 1.15.3,
  MuJoCo 3.13.0. The deployment requirements pin SciPy 1.16.2 on the newer target.
  This is not a replacement for the native Ubuntu 24.04/Jazzy build and safety
  checks. No physical motor, torque-load, brake, wall adhesion or arc test ran.

## Native deployment preparation (2026-12-25)

The `forge_ws` checkout initially had only welder dependencies and no ROS
overlay. Installed the repository's model requirements plus PyQt5/PyYAML and
host-matching setuptools, built the native drivers and 10 ROS Jazzy packages
up to `controls` and `bringup`. No motion-control logic was changed.

ENCOS CTests passed 3/3 and Damiao CTests 4/4. ROS imports and MAIN 3.0 help
now load. The installed pip Qt needed the explicit platform-plugin path shown
above; a minimal offscreen application confirmed it. The complete selected
60-test chassis/ROS/Qt/runtime suite then passed with simulated or socket-free
fake motors in isolated ROS domain 198. An earlier process crash is retained
as a failed run, not counted as verification. See the
[deployment record](measurements/main3-crawl-preparation-2026-12-25.json).

This prepares the operator's 12 Nm / 3 mm/s chassis-only command. It does not
establish physical crawl/hold/stopping performance, brake engagement or wall
adhesion. No live owner was started, restarted or used by the agent.


## Startup crash and terminal shutdown correction (2026-12-25)

The operator's native launch segfaulted before the motor-owner thread started.
Full-entry simulations and the saved core locate the crash in Qt's
`QResourceFileEngine::read`, reached while reading the embedded Qt configuration
from `QApplication`. An explicit platform-plugin path and early Qt imports did
not reliably fix it. Those are not the accepted fix.

Replaced PyQt5 5.15.12 with 5.15.11, retaining Qt 5.15.19 and SIP 12.20.2.
Install the recorded GUI dependencies with:

```bash
.venv/bin/python -m pip install -r src/controls/gui-requirements.txt
```

The same import/startup cases then passed. Complete simulated MAIN 3.0 runs
passed with xcb + embedded preview + normal close, xcb + Ctrl+C, and offscreen
+ normal close. Each report has no controller fault and a closed chassis owner.
The simulation harness used separate model/standby caches because the existing
sudo-created model cache is root-only; no model hashes, calibration or cache
contents were modified. Root/hardware launch itself was not executed by the agent.

SIGINT (Ctrl+C), SIGTERM and SIGHUP now inhibit output and cancel pending work,
then use the normal window/owner cleanup before joining the thread. Event-loop
exit/errors also join cleanup. Session reports include `shutdown_signal`; Ctrl+C
returns 130 after cleanup. Regression tests include SIGINT during simulated crawl
and an injected event-loop error. This is software cleanup evidence, not measured
physical stopping or a mechanical brake. Process termination ends powered hold;
independent fall protection remains necessary.


## First recorded native crawl (2026-12-25, 17:13 CST)

Session `20261225T091302.870513Z-a51d49ae` is physical (`simulated=false`),
chassis only, 12 Nm cap and 3 mm/s request. The operator ran Crawl for 14.261 s,
then Pause and finally Ctrl+C. Excluding the first acceleration second gives
659 samples per wheel: mean wheel-rim feedback W1/W2/W3/W4 =
2.9962/2.9987/3.0006/3.0019 mm/s. Encoder position changes corroborate about
3.000 mm/s. No independent chassis displacement/slip measurement is available;
instantaneous feedback spans 2.11–4.19 mm/s and no stability tolerance was set.

Current-derived torque means over valid mapped samples are
4.13/3.49/1.69/1.20 Nm; peaks 5.35/4.65/2.76/2.50 Nm. Coverage is
100/100/94.8/56.8 percent. Low-current W3/W4 samples are outside the existing
curve and remain unknown, not zero; their valid-only means are not full-window
means. The cap is not a torque measurement. Controller fault is null, dropped
records and failed exchanges are zero, WKC matches. Final owner is closed with
shutdown signal 2. Because Pause preceded Ctrl+C, this is not a physical
Ctrl+C-from-moving stop test. Mechanical braking remains unverified.

See `measurements/main3-crawl-2026-12-25-171302.json` for the analysis window,
statistics and original-file/archive hashes. The [published evidence archive](measurements/main3-crawl-2026-12-25-171302/) preserves
raw JSONL/JSON/CSV, the source snapshot, validation logs and reproduction steps. No motor commands were sent
during this offline review.

The focused startup/shutdown/runtime suite passed **26 tests**; exact output is
in the published evidence folder. Future work and limits are listed in its README.
## Mounted stationary-hang recovery (simulation)

The shared Main planner accepts `--mounted-recovery-report` and `--mount-case`
for the reviewed APG35F stationary-hang → prep → original-weld workflow.
See [mounted recovery, clearance heights and launch options](MOUNTED_RECOVERY.md#main-program-integration).
This opt-in mode is simulation/plan-only and rejects hardware execution.
