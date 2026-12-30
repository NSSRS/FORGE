# Workspace guidance

## Ten-second recovery requirement — December 29

The operator now requires Start recovery through settled weld-ready in at most
10 seconds, including initial powered hold, recovery and lowering. This supersedes
the historical 5/30 deg/s Main presets and advisory preparation goals below.
All Main modes/guns request 100 deg/s; existing native guards cap axes at 68.7549
deg/s, with at most 30 deg/s² and unchanged torque/cable/stop protections. The
existing 125%-rated/80%-trip torque budget and half-reserve acceleration policy
remain. Plans above the deadline or modeled torque budget are rejected. Runtime
overrun pauses in hold, stops feed and invalidates the plan; never raise limits or
truncate motion to claim success. Planning and continuous welding are outside
this deadline. A checked independent-axis candidate avoids the former slow
sequential side-mounted route. Thirteen accepted mounted cases passed simulation
in 8.74–9.60 s; two real-clock Main/Qt simulations completed in 9.106/9.533 s.
An embedded-preview Main run also passed in 9.179 s after moving renderer pipe
I/O off the Qt thread; one bounded frame exchange avoids partial-image UI stalls.
The 150 ms heartbeat stays unchanged. The initial heartbeat-paused run remains
recorded as incomplete. Four head-down contact-supported starts remain blocked. No physical timing/torque
qualification was performed. See `docs/MAIN_PROGRAM.md`, `docs/MOUNTED_RECOVERY.md`
and `docs/measurements/preparation-deadline-2026-12-29.json`.

Mounted weld-pose recalculation now uses a bounded outward wire withdrawal:
arm clearance stays 2 mm, wire-to-steel 0.5 mm only inside the checked near-weld
corridor, with full 2 mm handoff at raised prep. This remains offline-only.
An invalidated Checked path switches the preview to Current pose. Do not restore
the irrelevant A3 fallback message or blank the valid current robot on plan loss.
See `docs/measurements/weld-recalculation-2026-12-29.json`.

## Primary Main application — December 29 consolidation

The user explicitly requested merging Main 1/2 into Main 3 and archiving 1/2.
This supersedes the historical Main 1 auto-hardware/sudo defaults and separate
Main 2 domain/application instructions below. `main_program` and `main_3` now
open the same primary Main 3 application. Default is wall motion + simulated
welder, ROS domain 97 offline, all outputs initially off. `--motion-mode standard`
retains the former Main 1 workflow; `--welder off` selects motion-only operation.
Hardware is always explicit and cannot use simulated arc permission. Actual
welder integration remains separate; no hardware was operated in the merge.
Read `docs/MAIN_PROGRAM.md`. Archived sources/hashes are under
`docs/archive/main_1_main_2/2026-12-29/`. Old launch names are compatibility shims.
New code belongs in the feature modules `main_options`, `welding_bridge`,
`welder_panel`, and `wall_panel`; do not reintroduce parallel version branches.


## Camera/IMU mounting TODO — December 30

Connections are established. The operator subsequently selected the pla_7_2
arm-plate / main CF-tube area for a shared Gemini 338Le and HWT9052-H485 mount,
with a two-piece CNC clamp and plate connections restraining tube-axis rotation.
They will draw their own bracket; preserve the mounting-space PNG/SVG/XYZ
reference in `docs/design/camera_imu_mount/`. The prior bracket shape is not
selected for manufacture. Camera wiring is M12 Ethernet plus M8 power/sync,
with 5-7 mm cable OD; other plug/bend reservations remain provisional.
SEAM-02 / IMU-01 retain final geometry, physical mounting, measured extrinsics
and calibration as open work. Do not promote proposal coordinates to calibrated
TF or change sensor settings during publication. See `docs/IMU_SETUP.md`,
package TODOs and the central registry. Recovery remains active; saving the
reference does not start physical sensor work or spatter procurement.

## Language

Keep first-party code, comments, GUI text, logs and documentation in English.
The language used in a chat does not change the application or repository language.
Preserve original vendor filenames and quoted identifiers.

## Start here

Dec 25 native crawl is now recorded, not merely planned. Read
`docs/measurements/main3-crawl-2026-12-25-171302/README.md` and the adjacent
structured JSON. The operator's 17:13 chassis-only run requested 3 mm/s and
12 Nm, crawled 14.261 s, then Pause, then Ctrl+C. Mean wheel-rim speeds were
2.9962/2.9987/3.0006/3.0019 mm/s. Actual chassis displacement was not measured.
Current-derived torque means cover only mapped samples; W3/W4 coverage is
94.8/56.8 percent. Do not label them measured shaft torque or full-window
means. Raw logs, source snapshot, manifests and validation logs are published
in the evidence folder. No physical Ctrl+C-from-moving test was performed.


MAIN 3 startup correction (Dec 25): native PyQt5 5.15.12 crashed in Qt resource
configuration reads before the motor owner. The plugin path and import ordering
alone were insufficient. Use `src/controls/gui-requirements.txt`: PyQt5 5.15.11,
Qt 5.15.19, SIP 12.20.2. Full xcb/offscreen simulation startup, embedded preview,
normal close and Ctrl+C passed. `controls.tools.qt_runtime.run_window` inhibits
and joins the existing owner on SIGINT/SIGTERM/SIGHUP or event-loop exit/error.
See `docs/MAIN_3.md`. No hardware launch/stopping qualification was performed;
shutdown ends powered hold. Root-created model caches were preserved unchanged.


Dec 25 publication and continuation: read
`src/welding_machine/HANDOFF_2026-12-25.md` first. It joins today's Ready/fault
debugging, mode change, panel coefficients, first arc and V7 retry work.
The operator explicitly classifies V7 as EXPERIMENTAL. Preview/session plans
record `software_status=experimental`, `production_ready=false`; the console
banner also displays it. V6 is the preserved successful field baseline;
neither baseline constitutes production or independent-stop qualification.
The first operator chassis-only crawl is recorded above; further work is
listed in its evidence README. Welding integration remains separate.
The native Dec 25 deployment now has the local ROS Jazzy overlay, model/UI
dependencies and built drivers. Native CTests passed 3/3 ENCOS and 4/4 Damiao;
60 chassis/ROS/Qt/runtime tests passed during preparation. Subsequent startup
repair pinned PyQt5 5.15.11; 26 focused tests and three complete GUI simulations
passed. The plugin path alone was insufficient for the original Qt crash.
Read `docs/measurements/main3-crawl-preparation-2026-12-25.json`; this is not a
physical wall/hold qualification and no hardware owner was operated.

Experimental welder V7 (Dec 25): the operator explicitly requested five E01 attempts and
delegated the interpretation/timing. The current console allows one explicit
start sequence with at most FIVE TOTAL initial no-arc attempts, CLI default 5
(`--start-attempts 1` retains a single attempt). The selected launch keeps
15/15/15 s per-attempt command/arc/stop limits and `--retry-delay 1`.
After a no-arc timeout, send Ready only, verify full echo and 0.3 s inactive
feedback, then wait an additional 1 s with fresh healthy feedback before a
new E01 edge. Any observed A01 or nonzero raw current prevents further retries;
A01+A03 establishes the arc. Arc loss after establishment, Stop, fault,
I/O/ACK/echo error or stale refresh cancels remaining attempts permanently.
Fault clearing never restores retry eligibility. Preserve the V6 full active
frame and E02 continuity; never add E09/E10 to the welding frame. Maximum
configured E01 windows total 75 s, with stop-verification/gaps additional;
these are software deadlines, not physical duration guarantees. Per-attempt
timestamps/results are logged. All 228 offline welder tests (102 arc) passed;
V7 retries have NOT been physically tested. Do not operate or restart hardware.
This explicit request supersedes the historical single-attempt rule below;
the archived V6 successful baseline remains unchanged.

Welder successful arc baseline (Dec 25): read
`src/welding_machine/ARC_SUCCESS_2026-12-25.md` and its structured measurement.
The operator reports ignition succeeded after the wire contacted the workpiece;
previously it did not contact. V6 sessions 15:49:53 and 15:52:02 show A01+A03,
nonzero raw current, manual Stop and inactive feedback. The latest 15:52:02
session enters WELDING at +0.513 s and Stop is acknowledged at +2.092 s.
The intervening 15:51:34 session established an arc but ended arc_feedback_lost;
retain it as failed. 15:47:54 used the same V6 and had no arc. Do not attribute
success solely to the longer timers/full frame or relabel all tests successful.

Preserve the archived V6 `2026-12-25-arc-test-v6-cyclic-setpoints-15s`: first Start and every
active cycle send `[3,0,23847,32768]` for 200 A/0%, nominal 100 ms; selected
start/arc/stop-feedback limits are 15/15/15 s. Ready/Stop/reset/final clear
retain one-word writes. Stop releases E01 immediately; it does not wait for
the stop-feedback timeout. 206 offline tests (80 arc) passed before the
operator trials. Runtime code is archived unchanged; no agent hardware I/O.
User confirms N10=OFF, 2-step and current advance-wire C01=1.0 cm. P64 was
last read as 0.2 s; same-menu C03 remains unrecorded. R3 is percent correction,
not volts. Raw analog feedback remains uncalibrated; 16973 is not 16973 A.
First ignition is demonstrated. Stability/repeatability, the separate arc-loss
trial, physical A/V scaling, independent stop qualification and MAIN remain
pending. Do not resume the already completed first-ignition/point-fit task.


Welder arc tool (Dec 25): `scripts/welder_arc_test.py` and
`src/welding_machine/ARC_TEST.md` provide an operator-run bounded-start
DC/Cre/OFF controller. V5 removed the separate `prepare` command at
user request: `arm` writes the selected current/correction with E01 off,
checks the full echo and healthy dwell, then becomes ARMED. After at least
0.5 s, a separate explicit `start` sends E01. Arm has no time expiry, as
previously requested. Stop/fault disarms; V7 allows only the bounded initial
no-arc retries described above after an explicit operator start.

V5 also implements the user's explicit request for automatic Err31 AND
Err28 clearing. Both default on in the arc console; `clear [seconds]` is
available. Use E12+Ready=0x0802 only with E01/gas/wire off, A07 ready, inactive
output, valid ACK/full echo and code 28/31. Wait 0.5 s Ready, pulse about 1 s,
release E12, verify its echo and code-zero/configured-healthy feedback. At
most one automatic attempt per code in an uninterrupted episode allows
28 -> 31 -> 0; failed/oscillating faults do not loop. Two continuous healthy
seconds rearm eligibility. Stop cancels this episode, Quit disables reset,
and an arc fault must stop and observe inactive feedback before reset.
Reset invalidates arming and preserves any failed arc result. Err31 E12 was
previously observed working; Err28 E12 clearing is newly requested and NOT
hardware-verified. Do not label both as previously proven. The old E01-disabled
Ready console is unchanged and retains its Err31-only reset policy.

V4's gas/wire checks remain in the same owner using ready_console.ACTIONS,
its parser and auxiliary gate. Explicit 0x0102/0x0202 checks are available
only in healthy disarmed IDLE/DONE, with E01 off; stop/expiry/fault returns
to Ready. They cannot overlap arm/start/reset and never resume automatically.
200 offline welder tests passed for V5. No live owner was restarted and no
hardware was operated in this software update. Restart remains operator-owned.
MAIN/arm/chassis and the separate-mode calibration loader are unchanged.

Earlier V4/V5 history (superseded by the successful V6 baseline above):
8 mm steel, 1.2 mm wire (grade unrecorded), CO2, 200 A/0%, panel-confirmed
[23847,32768]. At that time the user increased the E01 window from 4 to 7 s
and arc-feedback timeout from 3 to 6 s; stop timeout was 3 s. The 15:04:33 V4 attempt was interrupted at about 5.96 s, without A01 or
current; A03 had already fallen at +0.823 s. Automatic wire feeding/arc was
still unresolved at that stage. The user reports previous gas/wire success and no wire
movement during the failed arc. A missing wire-speed feedback field does
not cause that failure. Those V4/V5 tools used single-word R0 cyclic writes, so
there is no comparative evidence for blaming their common frame size.

Requested P64 was 2 s but the operator read 0.2 s. This program does not
write/read P64; recipe-note text is not configuration. Advance-wire C01=0.1
and C03=8.0 were reported, interpreted as 1 mm and 8 m/min in that menu;
menu context and root cause are not independently established. Raw input
voltage 32899 gives an implausible value under the supplied 0.1 V table;
retain raw values and do not invent a scale. A06 normal-high is an explicit
commissioning selection, not vendor interlock validation. The engineer
accepted preloading for this test and requested setpoints at arc startup
for production; exact sequencing is unconfirmed. R3 is signed correction,
not volts. See STATUS.md and TODO.md for evidence and remaining work.

Welder Dec 25 handoff: read `src/welding_machine/COMMISSIONING_2026-12-25.md`.
The operator completed the planned no-arc panel sequence (19 synergic
observations) and selected **arc testing as the next stage**, not execution
in the documentation task. Active panel context is DC, N08=Cre, N11=OFF,
P02=DF/P46=DF; R3 is signed correction percent. Measured application mapping:
R2=round(A*119.23655237495701), 30..500 A; R3=round((percent+30)*1092.25),
-30..+30%, with positive half-up rounding. Endpoint command words and
independent targets, including 80 A/-5%, matched operator panel readings.
These are panel approximations, not actual arc-output accuracy. Keep the
separate-mode N11=ON fit historical. Original console logs still say N11=ON;
physical OFF readings were recorded separately against register echoes.
The current Ready console still disables E01 and its A/V loader does not
support this signed-percent report. The separate arc tool above now implements
signed-percent control and an operator-owned start/stop test; keep MAIN/gun_stop integration and
physical stop/fault qualification pending. Do not repeat completed panel
sampling as a prerequisite absent a changed setup or new discrepancy.

Welder Ready console v11 (Dec 25): keep E02 refreshing through A07=0,
all-zero feedback and Err28 while Modbus ACK/readback and timing remain valid.
These are Ready-only diagnostic states: cancel gas/wire and reject setpoint,
sample and reset requests. Err31 auto/manual reset requires A07 ready; losing
A07 or receiving Err28 cancels a pending pulse without automatic retry. Err28
is never reset automatically. Healthy feedback never resumes cancelled actions.
Unexpected output, range/other faults, I/O/echo/deadline failure and explicit
exit retain the existing clear/close path. E01 remains unavailable; MAIN is
unchanged. See `src/welding_machine/STATUS.md`. This is an offline-tested fix,
not evidence that the installed Err28 cause or physical stop is resolved.

MAIN 3.0 wall commissioning: read `docs/MAIN_3.md`. The user confirmed an
independent fall-arrest rope and head-up vertical wall orientation. WASD
overrides only chassis feed; the arm keeps weaving. Key release does not
resume automatic feed. R remains disarmed; the separate explicit reset/hold
action captures new stationary wheel targets once and never resumes the arm.
ENCOS V1.19EAP timeout braking has near-zero resistance at rest; electromagnetic
brake hardware/feedback is unconfirmed. Never claim power-off locking or add
blind reset loops. Current-derived wheel torque is estimated. MAIN 3.0 forces
the all-direction static gravity envelope and keeps existing motor/cable guards.
No physical wall test or actual arc integration was performed. Manual originals
remain in the separate local private archive, without a Git remote.


Separate-mode A/V tooling (Dec 24; historical test mode): read
`src/welding_machine/LINEARIZATION.md`.
The standalone Ready console v10 supports measured-profile `amps`, `volts`
and `set A V`; `scripts/calibrate_welder.py` fits/previews offline. No real
coefficients are bundled. Keep mode/setup/N08/N11, measured range, echo and
E01-disabled guards. Private manual originals live in the separate local
`forge_manuals` archive with no remote; never add them to this public tree.
Main Program and actual arc integration remain unchanged.


The operator calls the combined arm/chassis application the **Main Program**
(Dec 24). Use `scripts/main_program.sh` / `.py`, ROS executable `main_program`,
and `controls/hardware/main_app.py`. Old `control_weld` launchers and the
`weld_app` import remain compatibility aliases. See `docs/MAIN_PROGRAM.md`.

Main 2 is archived. Its simulated welding sequencer and recoverable per-user
storage now belong to primary Main 3: `docs/MAIN_PROGRAM.md`. Current offline
launches use domain 97 and `~/.local/state/forge/main3/`; old main2 logs remain
historical. E02 requires explicit arming at checked Ready, E01 requires Start
weave, and pause/focus loss/fault/E-stop clear both. Physical welder and E-stop
feedback remain unconfigured. Storage recovery stays disarmed and preserves
first-fault evidence; never use sudo/chown/chmod to hide a logging failure.
Use `tests/test_main_storage.py`, `test_welding_cell.py` and `test_welder_panel.py`.

An arm-only launch intentionally has no chassis owner; use `--arm --chassis`
and hardware `--mapping-confirmed` for selectable chassis feed. Both output
boxes start off. Do not restart a live owner while it carries a load.

Read `README.md`, then `docs/ARM_SESSION_HANDOFF.md` for current arm status and
the next session. Use `docs/ARM_LAYER_TODOS.md` and the owning package's `TODO.md`
for open work; remove completed tasks instead of appending incident histories.
Operator procedures belong in `docs/ARM_RIG_TEST.md`; architecture and ownership
are in `docs/ARM_BASE_LAYER.md` and `docs/SOURCE_LAYOUT.md`.

Current mounted rig (Dec 18): use `arm_calibration_chassis_20261218.json` and
its matching `arm_standby_chassis_20261218.json`. Welding now defaults to
`arm_rig_weld_125_percent.json` (Dec 23 operator request), with 125% rated torque
available on all six axes and trips 31.25/18.75/18.75/5.46875/5.46875/5.46875 Nm.
A1 requires MC02 capability 0x08000000. The operator deployed build 1629f1d3 /
0x0FFFFF8F on Dec 24; agent USB readback confirmed all six slots unconfigured
and disabled, no fault and zero CAN TX. Physical air-tool motion remains untested.
See docs/measurements/arm-weld-torque-deployment-2026-12-24.json.
Do not flash or operate hardware automatically.
Historical standard/gun-load profiles keep their original trips. See
`docs/DAMIAO_TORQUE_LIMITS.md`. A4's fixed center is now -184.26216599444936 degrees; historical maps
remain offline data. Supported A2 resting-stop recovery requires the explicit
`--a2-rest-recovery` flag and its independent bounded inward-only guard.
Use `scripts/main_program.sh` inside sudo for combined chassis hardware so ROS
is sourced after elevation. The default four-motor profile uses slots 0/1/3/4,
forward signs +,+,-,- for IDs 1-4 following the operator's direction correction,
and unchanged 5 RPM / 2 A limits. See `docs/WELD_MOTION.md` and the dated
`docs/measurements/assembled-weld-integration-2026-12-18.md` review.

Wall-drive preparation (Dec 23): read `docs/WALL_DRIVE_HANDOFF.md` first.
The operator confirmed EC-A4310-P2-36 on all four wheels and now requires
**Nm-based selection, default 12 Nm and selectable 12-20 Nm per wheel**.
Use `chassis_wall_test.yaml` and `scripts/prepare_wall_drive.py --torque-nm`;
the superseded amp-based candidate must not be used for new wall trials.
`motors/torque_limits.py` converts through the measured V3.10 stall curve
inside the owners; output torque remains estimated, not calibrated feedback.
Keep the 5 RPM cap, ROS-only 1.5 RPM/s ramp, watchdogs and cached JSONL logging.
The old commissioned profile remains available for rollback. No wall hardware
was operated; supply/regen capacity, loaded mass and overload duty are pending.
The local Humble safety-topic test fails identically on the old baseline;
the complete Jazzy safety checks must pass on the deployment host before motion.
Rollback tag `wall-drive-before-20261223` preserves the welding-arm changes;
`wall-drive-candidate-20261223` preserves the earlier amp-based preparation.

Welder communication is separate from arm motion. The Dec 24 supplied Megmeet
E01–E64 outgoing map and FC06/FC16 tester are in `src/welding_machine/`.
Use `scripts/write_welder.py` (preview unless --execute) and the retained
`scripts/read_welder.py`. Read `src/welding_machine/COMMANDS.md` and `RESEARCH.md`:
the operator now identifies Artsen EVO, subsequently specifying EVO500HP (R),
and supplied A01-A64 feedback. Read-only
TCP at 192.168.9.9:502 identified Anybus CompactCom 40 revision 1.16.01; unit 255
worked for FC03/04/43. The status reader has --decode-feedback; panel Err31
matched the fault byte. See src/welding_machine/STATUS.md. Exact variant,
command mapping/bit order, recipe/scaling and physical stop remain unqualified;
A28 is set and reserved in the supplied Modbus map, while the later full
Nova/Evo V1.0 manual defines DeviceNet A28 as feeder normal. This distinction
must remain explicit; do not silently use it as a Modbus readiness interlock. The operator's E02-only probe at
15:02 on Dec 24 acknowledged control 0x0002 then 0x0000 and verified E02 clear,
but Err31 persisted throughout (ready_not_confirmed). No E01 write occurred.
The operator then explicitly authorized agent E02 output at 15:44: control
0x0002 was sent with E01 off; at 2.027 s A06 cleared while fault-code changed
31 to 28. The probe stopped and confirmed control 0x0000; a later read
confirmed all command words zero. No E01 was sent. The report's
clear_unverified label comes from post-clear feedback validation, not a failed
clear acknowledgement/echo. See STATUS.md before interpreting this state.
The full Nova/Evo V1.0 manual now directly confirms Err31=robot host not ready,
Err28=external communication abnormal, and Ready reset initiates crater/end-weld
processing (printed pp.65-66 / PDF pp.75-76). The engineer requires continuous
E02 during the normal session. The standalone E01-disabled console is now maintained at
scripts/welder_ready_console.py and welding_machine.ready_console (initially v9;
current v11 as summarized above).
It has 68 offline tests, including portable per-user logging. The original
Dec 24 Codex output script remains a snapshot. Default logs use user state
under forge/welder; --report selects an explicit new report.
The operator's v5 --fault-active-level 0 session physically moved wire: both
wheel rotation and forward wire were confirmed. The supplied A06 effective
level is blank; its old hard-coded active-high interpretation was unqualified.
Keep raw A06 separate from the selected commissioning polarity. Manufacturer
polarity and the N06-to-A06 relationship remain unconfirmed. Services require
code zero, inactive configured fault input, prior E02 ACK/echo, A07 and inactive
output; v3's acceptance of raw code 28 is superseded. Do not use this auxiliary
policy for actual arc permission. Shared feedback and MAIN remain unchanged.
The operator's 16:53:36 v7 run first wrote E02 and still read code 31, then
clear 1 successfully changed feedback to code zero; E12 release echo matched.
The E12 ACK interval was 1.0275 s and the first zero-code sample arrived about
0.205 s after assertion. This validates that request, not a minimum pulse time.
The operator now explicitly requests automatic Err31 clearing. v8 defaults
--auto-clear-err31 on: one nominal 1 s E12 pulse per initial/runtime Err31
episode after 0.5 s Ready-only, release echo and feedback verification. Cancel
gas/wire first; never resume it automatically. A persistent episode is not
retried; eligibility rearms only after 2 continuous healthy seconds with E12
released. Other faults are not automatically cleared. Stop cancels this
episode's reset. --no-auto-clear-err31 disables automation; --no-startup-reset
is its compatibility alias and must be removed from the new auto command.
Keep --startup-mode dc for first-request FC16 0x0002 without preflight reads.
Manual clear [seconds] remains available. The operator's 17:03:25 v8 log
confirmed source=automatic, result=cleared, code zero and E12 release echo.
The operator owns physical tests. The initial separate-mode phase used
N08=Cre and N11=ON: register 2 controlled current and register 3 voltage.
The later Dec 25 active mode is Cre/OFF, with measured coefficients in the
commissioning handoff above. v9 added raw2/raw3, panel sample recording and
restore of initial R2/R3; E01 remains unavailable. CLI --n08 cre --n11 on
labels records only, without changing those settings. Setpoints persist
after exit; restore must be explicitly requested before exit. Use panel
setpoint readings, not zero idle feedback, for conversion measurements.
First-request ordering's preventive effect on Err31 remains unproven; a 200 ms
v6 pulse failed, whereas the v7 1 s manual request succeeded. P02/P46 were later confirmed DF on Dec 25; P05 readout and other interface
qualification remain open. MAIN's explicit re-arm policy is unchanged.
See src/welding_machine/STATUS.md for current evidence and prior investigations.
The manual scopes its A/E table to DeviceNet and does not resolve this module's
Modbus scaling, cyclic-write size or A06=0/code-28 interpretation.
Do not infer these from brand or
borrow the Artsen EtherNet/IP/gateway examples. Keep setpoints raw and leave the Main
Program gun_stop hook unconfigured until physical communication/stop is verified.

Calibration evidence (2026-11-13): all six motors are connected. The Nov 12 eight
reference readings remain in the dated reference JSON; the Nov 13 stationary
cycle and all six off-power return observations are recorded in
`docs/measurements/arm-return-checks-2026-11-13.json`. Do not repeat that same
round solely because manually returned angles differ slightly. CAL-01 still
needs broader encoder-branch coverage, independent model alignment and physical
qualification. The candidate map preserves the Nov 13 corrected A3 endpoint
labels (CW 72.77°, CCW 151.39°); arbitrary return-test poses are not anchors.

Keyboard remote control for both subsystems is
`bash scripts/remote_control.sh --supported` (normal user, one sudo prompt);
`--simulate --domain 95` is offline.
It opens the existing W/S/A/D terminal and manual arm window, with the original
manual gun-load profile and shared E-stop. See `docs/REMOTE_CONTROL.md`.
Close the Main Program with the arm supported before a hardware remote session.

Manual control is `bash scripts/control_arm.sh`, with no position capture UI.
Reference recording is separate (`scripts/record_arm_positions.py` / its shell
launcher). `scripts/calibrate_arm.py` is the reusable model-guided planner and
supported calibration UI: measured six-axis pose, explicit path start, bounded
waypoints, Space pause/hold, disabled hand-position constraint recording, and
model/mapping/equipment fingerprints for reruns. See `docs/ARM_MODEL_CALIBRATION.md`.
No new calibration was promoted to production and the agent did not access
hardware. Keep unknown fields null and production flags false. The saved A3
model initial pose overlaps its stop; it is not an automatic hardware target.

The Nov 12 saved reference session verifies firmware `d61f6d16`, capabilities `0xFFF8F`, but
ended with exit 2: final feedback was disabled on all six joints, while A2 speed
was -0.168498 rad/s and stationary-disable/mode-restoration checks failed.
Do not infer successful loaded shutdown from successful position capture. No
rest/restraint for torque loss has been confirmed; do not interrupt a powered
owner or flash/resume physical tests while the load depends on torque.

The operator performs hardware work themselves. Do offline preparation and give
commands; do not launch/stop/reset/flash a motor owner without new authorization.
Use `bash scripts/record_arm_positions.sh` for the eight-position workflow.
`--capture-mode bounds` is the optional longer two-ends-plus-initial sequence
for every joint. The older `--teach-file` requires disabled hand placement.
Capture UI results persist, with readiness reasons and explicit Next selection.

Coordinated tracking/jitter work resumed under SPEED-01 by operator request on
Nov 17; broader manual-jog investigation remains deferred. A2/A3 move smoothly by operator
report; A1/A4/A5/A6 were reported to jitter during travel while manual holds stayed steady.
The 5 deg/s smoothing trial did not fix travel jitter. The separate A5 fixed-hold
fault (HOLD-01) was resolved by operator confirmation on Nov 23. Holding-mode
jogging now defaults to 10 deg/s by explicit operator request;
non-holding/teaching remains 5 deg/s. All six measured-speed
trips remain 1.5 rad/s. Current protection, thermal endurance and physical stopping
remain unqualified. Do not increase reactive trips or claim jitter resolved.
The operator confirmed the earlier A1 undervoltage issue was fixed.

## Welding-gun selection (2026-12-07)

The arm mirror and main program default to APG35F air-cooled. Use
`--gun apw503_water` for the corrected 1.96 kg water-cooled model.
Read `docs/WELDING_GUN_SELECTION.md` before tool changes.
Keep the original water MJCF, calibration and v7 response intact for historical analysis.
The active water model uses a separate cache with scaled inertia and the CAD center of mass.
Air assets/data live under `src/robot_description/tool_profiles/apg35f_air/`,
and its adapters under `src/controls/controls/tools/`. Never edit the original
operator CAD sources; work with copies in the designated workspace.

The air mount direction and corrected STEP cap are applied together with TCP
and inertia. The operator measured the air tool at 1.75 kg on Dec 7; use that
total for its D6 body and all five air MJCF variants. The previous homogeneous
6061 CAD distribution is normalized to that total (factor 3.06002594845).
Part masses, center of mass and inertia remain estimates, not measurements.
The approved air demo uses seam X=-0.460 m and standby model angles
[0,20,-18,0,78,0] degrees. Convert through the selected unchanged mapping; do
not reuse a raw standby from another calibration or substitute it for feedback.

The previous 0.571891 kg air model reached 1.694460 Hz at 20 mm stroke and 6 mm
feed per cycle by allocating the existing torque reserve to path acceleration.
The six-cycle offline gun-load plans now reach 1.372 Hz for 1.75 kg air and
0.942 Hz for 1.96 kg water. The preview floor is advisory for the arm.
Planning uses 125% of rated torque capped at 80% of the applicable trip;
the Dec 23 welding profile raises A1's trip and aligns all six trips so this
cap permits the full 125% on every axis. Explicit older profiles remain bounded
by their selected trips.
Above-rated duty remains unqualified. Preserve the half-reserve margin,
speed/current trips and preparation limits. See `docs/WELDING_GUN_SELECTION.md`.
Reuse the existing planner/controller/optimizer.
Air tracking starts with explicitly unmeasured zero lag; never transplant the
water v7 response coefficients or rewrite old plan identities. Earlier full-path
and fake-shaft results belong to the old mass; no air-tool hardware was operated.
Saved native wall poses still overlap the longer gun and need separate posing.

## Water-cooled welding baseline (2026-11-24)

ACCURACY-01 measurement/review completed on Nov 26; remaining startup/stroke
improvements belong to deferred SPEED-01. See the dated accuracy review linked
from the handoff; the intact final JSON supplied evidence after live logging failed.
For future checks, use saved evidence to review cycle stroke and startup. Continuous arm-only tip
reporting allows one fixed lag. The separate same-time tool
orientation target is 0.5 deg with a 1.0 deg maximum. Runtime limits remain
3 degrees for tracking and 0.25 degree for arrival. The operator accepted
8.22 s preparation under the 10 s trial goal and retired the five-second goal.
Calculation latency remains separate. The accuracy analyzer reads saved data
without a transport. Planner caches reuse unchanged scene and weave inputs. Recovery is checked from each fresh measured start.

The operator requires the short A1 recovery direction. Hardware Calculate now
selects the nearest adjacent equivalent A1 target from fresh stationary feedback,
translating the session's A1 map, native bounds and preview together before
planning. After the Nov 24 reset, raw -181.511 degrees targets -174.692 degrees
(CCW +6.819 degrees), instead of the stale +185.308-degree target. Never wrap
feedback, change branches during execution or translate A2-A6/cable envelopes.
The saved calibration stays unchanged; simulation retains explicit branches.
Full model/path checks still apply. See
`docs/measurements/arm-a1-shortest-recovery-review-2026-11-24.json`.

PLAN-01 and BASE-04 were resolved by operator confirmation on Nov 23. Do not
carry their historical planning delays or CAN incidents forward as open tasks.
The Nov 23 accuracy/speed measurements are the earlier baseline; current v7
results and scheme are below. Independent tip measurements are optional for
the operator's ACCURACY-01 check. The dated evidence is indexed from
`docs/ARM_SESSION_HANDOFF.md`.

Use `docs/ARM_SESSION_HANDOFF.md` for current evidence and `docs/WELD_MOTION.md`
for architecture. Shared planning belongs in `src/controls/controls/controller/`;
`hardware/` and `simulation/` are siblings. Torque and both temperatures,
trends/peaks and cached ages are visible in the
main/manual panels. State/progress/fault/pause causes are distinct; diagnostics
are expandable. The fixed-reference holding software is corrected. HOLD-01 is
resolved by operator confirmation; do not carry the historical A5 hold fault
forward as an open blocker. See `docs/ARM_SESSION_HANDOFF.md#hold-01-resolution`.

The operator deployed MC02 `f78f6b0d`, capabilities `0x1FFFF8F`, and verified the
explicit `arm_rig_gun_a2_a6_load.json` profile: A2/A3 trips 30 Nm with TMAX 40;
A4-A6 trips 10 Nm with TMAX 12.5; A1 unchanged at 20/54 Nm. These are authorized
trial settings with no added overload timer, not qualified continuous ratings.
Standard profiles, drive gains and current settings remain unchanged. Both 80 C
trips, all 1.5 rad/s speed trips, the 3-degree tracking guard, 0.25-degree arrival
and freshness/lease/fault semantics remain. Do not raise other trips to hide lag.
Range setup is complete; do not repeat setup/flash for normal runs. Manual
`control_arm.sh` needs the same explicit `--plan` profile on this rig; baseline
profiles retain original ranges and must fail mismatched readback.

The Nov 19 review records two attempts: first, untouched A5 movement during a
fixed Ready hold and a 1.51648 rad/s speed trip; second, Ready in 12.53 s,
8.69 s fixed hold, 45.71 s welding and verified final disable/mode restoration.
Those incidents remain historical evidence. On Nov 23 the operator confirmed
the A5 holding issue no longer exists and closed HOLD-01. The Nov 23 session,
with the operator-confirmed 1.96 kg EE, reached Ready in 8.22 s and held fixed
targets for 25.19 s; A5's maximum error was 0.053 deg, with no recorded fault
and verified final disable/mode restoration. A1/A6 travel accuracy and
thermal/continuous-load qualification remain separate work.
The gun was attached during the earlier 12.0137 Nm A2 fault
although its raw journal is under `no-ee/`; preserve the load-context correction.
The operator removed gun-off/gun-on paired hold testing on Nov 26. Do not
propose or require gun removal for that comparison under LOAD-01 or PROTECT-01.
The operator deferred PROTECT-01 on Nov 26 and requested a leaner, merged work
list. Use the consolidated `docs/ARM_LAYER_TODOS.md`: BASE-05/DEPLOY-01 are
part of BASE-06, SUPPORT-01 is part of BASE-07, and duplicate COMMS entries
point to those owners. Do not reintroduce protection/thermal tests under another
ID or turn every unmeasured production boundary into a new bench TODO.
Completed checks stay closed; existing motor guards and qualification flags remain.
BASE-06 mode-2 atomic group targets are implemented and tested offline. The
operator flashed and verified `cd93f9b3` / `0x7FFFF8F` on Nov 26; it is preserved under
`build/dm_mc02/atomic-targets/`. Type 30 uses one complete frame and capability
`0x04000000`; group refreshes and weld trajectories select it automatically on
capable firmware. Agent USB readback verified the new identity, disabled and
unconfigured slots, no fault, zero CAN transmissions and a typed invalid-slot
rejection. The operator then completed 7.12 seconds of supported atomic group
holding: 2,142 samples, no recorded fault or CAN TX failure, verified final
disable/mode restoration. All 147 post-close active-configuration comparisons
matched the selected profile and session bounds. BASE-06, including merged
BASE-05/DEPLOY-01/COMMS-04, is complete; do not repeat it as an open task. Its
scope is supported stationary batch acceptance. The older `f78f6b0d` uses the reported legacy sequential
path. Do not retry/fall back after an uncertain atomic commit, or claim atomic
CAN transmission/physical qualification. See the handoff and deployment evidence.
The operator completed the selected BASE-07 stationary command-timeout/recovery
check on Nov 26 (`docs/measurements/arm-command-loss-review-2026-11-26.json`).
MC02 latched command expiry at 151 ms with 1 ms feedback age; all six motors
were confirmed disabled, explicit R recovery stayed disabled, and final close
verified disable/mode restoration. Do not repeat that check or expand it into
another fault campaign automatically. USB disconnection and moving stop latency
were not measured; 151 ms is command age at fault detection, not stop time.

The operator restored the physical v7 weld baseline on Nov 24 and deferred
further weld tuning. ENCOS motor-4 commissioning subsequently passed. The explicit
`--weld-response-profile src/controls/config/weld_response_gun_20261124.json`
now uses the exact version-1 profile from `20261124T101206.334308Z-lz462pcc`,
tracker version 7, periodic-blend startup and A1/A6 residual caps 0.20/0.05 deg.
Retain bounded three-harmonic amplitude/phase compensation, exact reference
increments, no stacked weld lead/PID, unchanged A2-A5/preparation, shared startup
reference and all guards. The archived profile covers only the recorded arm-only
setup with the historical scene and timing. Neither current gun can use it.
ILC remains deferred. The v8 profile is test data only.
See `docs/measurements/arm-weld-v7-baseline-2026-11-24.json` for the exact
parameters and reusable scheme. V7 steady matched-cycle tip RMS is 2.168 mm,
fitted lag 3.19 ms and orientation peak 0.759 deg. Whole-pass startup peak
1.095 deg and cycle stroke 15.723-19.611 mm remain known limits; operator
selection does not waive accuracy criteria or promote calibration.
The ENCOS four-motor bench uses IDs 1/2 on CAN1, IDs 3/4 on CAN2,
slots 0/1/3/4, with no motor omitted. The operator's Nov 24 report
`20261124T110254.496409Z.json` passed both signed 5 RPM legs and stop checks
for all four, without recorded faults or failed EtherCAT exchanges; the owner
closed normally. The subsequent four-motor viewer/keyboard session looked
normal to the operator. Identification and this bounded motion test are complete;
do not repeat setup or ID assignment. On Nov 25, the operator confirmed the
wheel locations, forward command signs and 1:1 gearing in the four-motor
profile, closing CHASSIS-02. The operator closed COMMS-01 on Nov 26 after
isolated reply loss and recovery passed for ID 1 on CAN1 and ID 3 on CAN2.
See `docs/measurements/encos-inventory-2026-11-26.json` for the host-side
evidence. Loaded stopping and host-loss qualification remain open.
The operator does all hardware work. Follow `docs/CAN2_BENCH.md` and
`docs/measurements/encos-four-motor-physical-review-2026-11-24.json`.

The default host PID tracker uses a bounded preparation clock: nominal speed
while tracking permits, soft slowing at 1 degree trailing error and a zero-speed request
at 2 degrees, with acceleration-bounded slew and the separate 3-degree trip.
Lead commands brake within both finite leg extrema and the 12-degree correction
envelope. Filtered derivative feedback and anti-windup remain. Welding retains
its nominal clock. `--tracker paced` omits PID lead. Settled
endpoints retain the original fixed target and checked speed allowance. A pause
during travel captures measured hold once and requires replanning; repeated
pauses do not recapture drift. Ready focus/heartbeat pauses retain the checked
plan and explicit Start welding action. Fault/disable/close remove torque.
Reset motor fault (R) saves evidence through the same owner and verifies disabled,
stationary feedback; success stays disabled with selections off and plan invalid.
Hold activation uses the owner's fixed fresh preload as its drift reference,
without recapturing feedback. The operator selected a 0.5-degree startup tolerance
on Nov 24, shared by planning/preload checks and fixed-target activation drift.
Recovery requires that checked-start tolerance and a continuous 0.2 s stationary dwell; the 2 s
activation deadline and fixed-target drift limit remain. Keep preload, planned
start and measured feedback distinct in diagnostics.

The operator requires welding to repeat until manual Pause / Hold, without a
cycle-count stop. `--cycles` sets only the checked preview block, even at 1.
Never include `--single-pass` in a normal launch command; use it only when the
operator explicitly requests a finite run. Preserve focus/heartbeat stops and
periodic cubic checks. Moving ticks use one cached feedback batch and
one target batch. Weld host lead/PID is omitted below 0.3 deg planned axis travel;
nominal targets remain unchanged. Measured Hz/travel uses cached feedback.
The command-sampling fix retained in v7 advances welding commands by exact sampled reference increments and
shapes only residual correction. Interval-average command rates use midpoint
spacing for acceleration checks on irregular ticks; existing ceilings remain.
Preparation retains its previous pursuit/braking. ILC is later future work under
ILC-01, after command timing and the loaded tracking baseline are qualified.

Primary Main 3 replaces the historical Main 1 quick launcher and Main 2
experiment. All aliases use the current offline defaults without automatic
sudo or hardware flags. The hard <=10 s preparation contract and guarded
100 deg/s request at the top of this file supersede old 5/30 deg/s presets.
Historical loaded-trial timing and command records remain evidence only;
planning latency is separate and guards cannot be bypassed to meet a deadline.

Hardware accepts fresh measured starting poses independently of saved pose
windows and simulator joint ranges. The plan records a session-local recovery
extent only as far as that measured start; no outward extension, wrapping or
saved calibration change is allowed. A4/A5/A6 cable envelopes and motor protections
remain. By operator request on Nov 24, hardware model spatial clearance is
advisory throughout planning, recovery, approach, welding and tracker correction.
Floor/self/environment contacts remain visible but must not block hardware
motion or force detours. Explicit mechanical stops and D3 closure still apply.
The measured angle extent ends before approach/welding. Simulation retains
strict pose and spatial checks except for the advisory `preview_floor` plane,
which supports the wheels and sets the seam reference. Physical qualification remains open.

The special A3 contact retreat permits up to 0.25 deg startup excess above 151.39 deg, with a separate
checked inward retreat to 149.39 deg at <=1 deg/s and <=5 deg/s². It requires
shallow separating contact at the reviewed stop pair and strict normal handoff;
other cable/branch/mechanical-stop checks remain. Raw readings are never wrapped or
clamped. Physical loaded retreat still needs qualification.

Historical offline studies use the independent A5 candidate with its matching
standby; mounted hardware uses the Dec 18 pair above. Production flags remain
false. Candidate gain magnitude is one because feedback is already geared.
A3 standby is raw 149.39 deg. Output switches gate commands independently without
counterpart compensation. Welding target remains 2 Hz / 12 mm/s. LOAD-01 and
FEEDBACK-01 follow the first qualified run; no gravity feedforward, Cartesian
correction or ESO is active. JSONL and the offline hold analyzer use cached owner
data without another owner or enabled-state register polling.

## Software E-stop (2026-12-03)

Keyboard/dashboard X and R use the shared software stop/reconnect path described
in `docs/EMERGENCY_STOP.md`. Recovery stays disarmed. Pocket SA/SD channel
assignments and the physical gun stop hook remain null by operator request;
do not guess them. ENCOS output shutdown is not verified torque-off, and lamp
wiring/output remains pending. Track remaining interfaces once under
SAFETY-01/WELDER-01/SIGNAL-01. This requested software work does not resume the
broader ROS-02 lifecycle, deferred hardware tests or protection campaigns.

## Source and verification

The operator deferred ROS-02 development and physical ROS integration on Nov 26
until another day. Do not start that work as an automatic follow-up to BASE-06.

- ENCOS is chassis: C11 driver/utilities in `src/encos_driver/`; shared Python
  APIs in `src/motors/`. Damiao is arm: DM-MC02 firmware in
  `src/damiao_firmware/`. Native Ubuntu 24.04 is the deployment target.
- Shared launch/config belongs in `src/bringup/`; reusable code belongs in the
  owning package; `scripts/` contains thin wrappers/build helpers. Follow
  `docs/SOURCE_LAYOUT.md`; do not add root-level implementations.
- Run the relevant checks in `tests/README.md`. Distinguish fake-motor, ROS/PTY,
  model and physical evidence. Generated reports/builds/logs stay ignored.
- Keep vendor contents unchanged. Use references indexed by `vendor/encos/README.md`
  when available; do not scan/extract `vendor/encos/_archive/` unless requested
  for the corresponding Windows, USB-CAN, bridge, IgH, demo/video or CAD work.
- ENCOS hardware context: `docs/ENCOS_WORKSPACE.md`, `docs/ENCOS_BRINGUP.md`,
  `docs/ENCOS_TEST_BENCH.md`, `docs/ROS2_MOTOR_CONTROL_STATUS.md`.

## Motor contracts

- One serial owner per controller and one radio reader. Telemetry consumes
  cached feedback; never add CAN register polling while enabled or let a
  telemetry read renew a motion lease. Preserve raw-shaft SI units and freshness.
- Preserve latched faults and explicit recovery. Keyboard **R** saves evidence,
  verifies disabled/stationary motors and recovers through the existing owner;
  success stays disarmed until fresh **E + arrow**. Never auto-reset/re-enable.
- Current rig: A2–A6 on CAN2, original IDs 2–6 and feedback IDs 18–22; A1's
  inventory route is CAN1/ID1/feedback17. Subsets retain physical slot numbers
  and never silently omit another missing motor. See `docs/ARM_MOTOR_IDS.md`.
- Manual travel removes startup-angle windows only when explicitly selected.
  Default release disables torque; nonselected joints stay disabled. The explicit
  keyboard `--hold-position` mode holds only the selected joint on release,
  Space and focus loss; D/close/fault disables. It requires firmware capability
  0x10000, locks selection while active and retains communication watchdogs.
  `--hold-all` instead requires capability 0x20000 and explicit H activation of
  every configured joint; selection preserves all holds and disarms jogging.
  D/close/fault still disables all. This implementation is not physically qualified.
  Mechanical support must carry all links on torque loss. Loaded holding remains
  physically unqualified; do not infer coordinated holding from this mode.
- Session zero, raw encoder position, model zero and calibrated physical limits
  are distinct. Keep unknown calibration null and production flags false until
  their documented acceptance criteria are measured.
- A4 cable travel is fixed at CW/CCW 270 degrees each from the operator-selected
  mounted initial raw angle -184.26216599444936 degrees (`arm_cable_limits.json`),
  giving [-454.26216599444936, +85.73783400555064] degrees. The previous
  +173.183435236-degree reference is retained in `arm_cable_limits_20261116.json`
  for offline historical replay only. Never rebase the active allowance at startup
  or wrap equivalent orientations across its bounds. A6 also
  has fixed CW/CCW 270-degree travel from raw +64.161048535 degrees
  (`arm_a6_cable_limits.json`), confirmed Nov 23; measured-start recovery cannot
  extend it. Manual, planned and native command bounds all retain this limit. A5's
  Nov 16 cable-constrained CW/CCW ends and independent straight pose are recorded
  in `docs/measurements/arm-a5-alignment-2026-11-16.json`; ends do not define model
  zero. The saved complete candidate is separate from the default mapping.
  On Nov 26 the operator confirmed matching wrist poses and direction in two
  off-straight snapshots; see `docs/measurements/arm-a5-pose-review-2026-11-26.json`.
  That visual subcheck is complete; quantitative alignment, cable margins and
  broader physical qualification remain open. No calibration anchors changed.
- Pocket policy and commissioning live in `docs/POCKET_ARM_CONTROL.md`. Preserve
  original input deadlines, SE priming, diagonal stop/resume and cancellation
  during enable. Its GUI consumes cached telemetry and requests stop; it must
  not acquire another motor/radio owner or publish competing `/cmd_vel`.

## Modeling

Read `docs/ONSHAPE_ARM_PREVIEW.md` before model edits. MuJoCo model and rendering code lives in
`src/simulation/simulation/`, coordinated motion in `src/controls/controls/`,
and shared assets in `src/robot_description/mujoco/`.
Preserve D3 closure and the 150 mm connection-center spacing; keep simulation
coordinates separate from hardware calibration. Run the relevant layout/model,
overview, color, magnetic, terrain and actuator checks. Never commit
`src/simulation/.env`, `src/robot_description/mujoco/config.json` or backups.
