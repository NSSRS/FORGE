# Arm cross-layer TODO registry

Updated 2026-12-30 on `nathan`. This is the consolidated work list.
[Current status and completed checks](ARM_SESSION_HANDOFF.md) live in the handoff;
procedures live in [ARM_RIG_TEST.md](ARM_RIG_TEST.md), and contracts in
[ARM_BASE_LAYER.md](ARM_BASE_LAYER.md). Package TODOs point here rather than
creating another acceptance list.

## Selected work — December 29

### RECOVERY-02 — vertical and inverted recovery position (active)

Owners: controls/controller, simulation and robot_description.

The operator selected this item first. Mount tilt is measured from upright:
90 degrees vertical, **135/150/165 degrees** for 45/60/75 past vertical,
and 180 degrees ceiling. Cover head-up, head-down and both side headings.
Implementation, evidence and commands: [mounted recovery study](MOUNTED_RECOVERY.md).
All six joints start in a stationary unpowered hanging configuration. The v3
review validates static hang -> weld-aligned prep -> the original APG35F weld pose.
Thirteen cases have checked paths; four head-down rests remain unresolved. The
v1 colliding target is withdrawn; v2 release oscillations are diagnostic only.
Primary Main 3 already supports opt-in mounted simulation through fresh shared
planning and the existing controller. All 13 accepted cases completed in
8.74–9.60 s in deterministic simulation; real-clock animated checks also passed.
The 10 s requirement, per-stage clearance, weld-pose withdrawal and current-pose
preview fallback are implemented. The maximum nominal outward envelope is
731.242 mm (reserve 732 mm before actual cable/shield/tracking allowances).
Physical starts, loaded timing and mounted hardware execution remain unqualified.

- [ ] Review static hanging branches and model contact-supported head-down rests.
  Keep the prep target connected to the original weld pose; retain exact phase
  joins, clearance and torque checks when adding further starts.

- [ ] Review the generated low-load candidate and routes against the actual
  mounted geometry, hose/cable bundle and support/restraint arrangement.
- [ ] Finish the latest 50 mm electronics-platform assembly mating. The current
  MJCF study uses sourced conservative CAD bounds, not an invented final assembly.
- [ ] Extend the selected scenario with measured starting poses and ship motion
  loads if required; evaluate failed routes without relaxing stops/cable limits.
- [ ] Measure physical hanging starts/contact states and validate departure,
  full swept space, actual inertia/torque and Start-to-settled-weld-ready <=10 s
  before enabling mounted hardware mode. Keep its synthetic starts offline-only.
- [ ] Improve disabled Start weave explanations and investigate remaining
  desktop control-timing pauses without weakening focus/heartbeat guards.
- [ ] Operator-qualify the selected powered recovery with independent support.
  This is not a passive power-off rest: loss of torque still requires restraint.

### SEAM-02 — depth-camera weld seam detection and mounting

Owners: seam_detection, stereo_cam, robot_description and controls.

The operator selected the pla_7_2 arm-plate / main CF tube area for a shared
Gemini 338Le camera and HWT9052-H485 IMU mount, then chose to draw the final
bracket themselves. The [mounting-space reference](design/camera_imu_mount/README.md)
preserves the proposed interface positions, PNG/SVG drawing and XYZ data.
The previous bracket shape is not selected for manufacture; its coordinates
are design references, not measured calibration.

- [ ] Complete the operator's shared bracket design using the reference:
  verify spare plate holes, two-piece tube clamp fit/preload, sensor support,
  screw engagement and tool access. Include M12 Ethernet and M8 power/sync
  plugs, 5-7 mm camera cables, the thinner IMU lead and strain relief.
- [ ] Model the final depth-camera mount, field of view and occlusion across
  welding/recovery poses; include spark protection and full cable routing.
  Recheck clearances, payload and the <=10 s preparation requirement with
  the new geometry; previous concept checks do not validate a redesign.
- [ ] Calibrate camera intrinsics/depth scale and camera-to-chassis or
  camera-to-tool extrinsics according to the measured mounting position; verify
  the TCP/seam transform with independent targets, timestamps and uncertainty.
- [ ] Add depth/point-cloud seam extraction, confidence/invalid-depth gating and
  recorded-scene tests for reflective metal, edges, gaps and arc interference.
- [ ] Publish observation-only seam pose/quality first; bounded motion correction
  remains coordinated with FEEDBACK-01 and sensor frames with CHASSIS-04.

### SPATTER-01 — protect electronics, wiring, motors and carbon structures

Owners: robot_description and mechanical/electrical integration.

- [ ] Use the latest local CAD electronics platform in the model and map direct
  spatter, trapped-particle and cable exposure for vertical/inverted mounting.
- [ ] Design overlapping removable shields/cloth covers, protected vents and
  cable sleeves with drainage, connector insulation and full joint travel.
- [ ] Size and source prototype parts, then check fit and retained cooling.
  Initial Taobao keywords and selection questions are in
  [the protection backlog](WELD_SPATTER_PROTECTION.md).

### IMU-01 — choose, record and calibrate the IMU mounting (deferred)

Owners: imu, robot_description and controls; coordinate sensor TF with CHASSIS-04.

IMU connections are already established. The subsequent design discussion
selected the shared pla_7_2 / CF-tube mounting area with the camera; the operator
will draw the final bracket using the saved [mounting-space reference](design/camera_imu_mount/README.md).
Exact installed position, final bracket, mounting and calibration remain
deferred. The proposed HWT9052-H485 pad position is not a measured extrinsic.
Existing acquisition evidence and interfaces are in [IMU setup](IMU_SETUP.md).

- [ ] Finalize the rigid IMU seat on the shared bracket coordinated with
  SEAM-02; review access, vibration, magnetic interference, cable routing
  and spark protection, then physically mount the sensor.
- [ ] Once mounted, record sensor/bracket identity, photos, mounting date, datum
  and chassis frame; measure XYZ offset and orientation/axis directions with
  units and uncertainty. Keep unmeasured extrinsics unset.
- [ ] Calibrate and independently verify the sensor-to-chassis orientation,
  stationary bias/gravity direction and tilt signs for upright, vertical,
  135/150/165-degree overhang and ceiling mounting. Review heading validity near
  steel/magnets separately; gravity alone cannot establish yaw or XYZ position.
- [ ] Version the measured mounting transform and matching CAD/TF description;
  replay recorded samples before using chassis tilt to validate a recovery
  scenario. Keep observation-only integration until that use is accepted.

IMU integration alone is not robot position localization. Existing connections
do not establish calibrated mounting, adhesion, or readiness for physical recovery.

These are the operator's four requested tasks. RECOVERY-02 remains active;
SEAM-02 has a saved mounting-space handoff with final design/integration open,
SPATTER-01 is queued, and IMU-01 physical mounting/calibration is deferred.
This does not restart deferred PROTECT-01 motor-current or thermal-endurance
commissioning.

## Remaining implementation and integration

These are work items, not a compulsory sequence of motor tests. Choose a test
for a concrete change, observed problem or missing result needed by the next
feature. Do not reopen completed captures, readbacks or motion checks because
a broader production qualification remains unmeasured.

### SAFETY-01 — software E-stop integration

Owners: teleop, motor APIs, ROS motor control, controls and bringup.

The [software path](EMERGENCY_STOP.md) is implemented and tested offline:
X requests a latched stop, R requests disarmed recovery, welding motion and
pending actions are cancelled, and E-stop requests red. The Dec 3 work does
not reopen BASE-06/BASE-07 or qualify physical stopping.

- [ ] Measure Pocket SA/SD channel assignments and both positions with the
  read-only `--safety-only` calibration. Keep the shipped safety fields null
  until measured; verify stop dominance, neutral/released-SE reconnect and
  a fresh SD edge. Existing SB/SC/SE mappings remain unchanged.
- [ ] Obtain the ENCOS model-specific torque-disable and recovery contract,
  then implement it through the existing owner with fake-protocol coverage.
  Current emergency shutdown sends zero speed and closes bridge outputs;
  it does not establish drive torque-off.
- [ ] Define peer registration/acknowledgement and startup/disconnect behavior
  before treating ROS stop delivery as a robot-wide safety authority. Current
  reliable live events require the same host/ROS domain and do not acknowledge
  every peer or substitute for the independent circuit in the
  [platform safety design](ROBOT_PLATFORM_ROADMAP.md#stop-and-estop-architecture).
- [ ] After the selected interfaces are available, perform an operator-chosen
  supported end-to-end check of stop, red indication, failed recovery and
  explicit reconnect with no resumed commands. Record its actual scope and
  timing; no hardware session is automatically scheduled by this TODO.

The blank physical gun stop interface belongs to **WELDER-01**, and lamp wiring
and output verification to **SIGNAL-01** below. Keep those tasks in their
canonical entries rather than duplicating them here.

### CAL-01 — motor-position initialization and physical calibration

Owner: robot description, motor APIs and the ROS coordinate adapter.

- [ ] Complete independent angle/encoder-branch validation and the versioned
  raw-to-model mapping needed by the next operating range or ROS integration.
  Use selected relevant poses and record any actual mismatch or new cable/tool
  constraint through the [calibration tool](ARM_MODEL_CALIBRATION.md).

The eight references, Nov 13 return round and Nov 26 A5 visual comparison are
recorded in the [handoff](ARM_SESSION_HANDOFF.md#calibration-and-evidence).
They are not requests for another capture round. Numeric angle accuracy and
unobserved branches remain unknown; retain the fixed cable references and
existing candidate/production status.
The Dec 18 mounted map incorporates the operator-selected A4 reference and its
fixed cable envelope; A1 retains Dec 16, and A2/A3/A5/A6 retain their parent-map
rows. Disabled captures and provisional fits do not automatically change that
map. See [mounted references](ARM_RIG_TEST.md#mounted-arm-references--2026-12-18).

### WELDER-01 — welding machine Modbus API

Owner: [`src/welding_machine/`](../src/welding_machine/TODO.md).

The [Main 3 simulated welder](MAIN_PROGRAM.md) implements the operator-approved E02
readiness/re-arm policy, E01 sequencing and stop interlocks using the existing
motion controller. Live integration remains part of the checks below.

- [ ] Confirm the installed Megmeet interface, addresses, scaling and incoming
  status map, then verify physical arc/trigger stop before connecting the
  `gun_stop=None` hook. The supplied outgoing E01–E64 map and standalone
  read/write tester are implemented with local TCP/RTU failure coverage.
  Physical arc-off/interlock commissioning remains separate; details stay in
  the owning package.

### SIGNAL-01 — arm signal-light wiring and testing

Owner: [teleop](../src/teleop/TODO.md).

The selected interface is the Haikui four-channel MOS module, **3.3V信号**,
Taobao item 724932566921 / SKU 6085986397086. Arduino and USB test code are
prepared; outputs remain `Reserved` until wiring is checked. The lamp is the
operator-confirmed **24 V DC** CL50S. See the [wiring guide](ARM_SIGNAL_LIGHT.md).

- [ ] Confirm the delivered module is the 3.3 V input version and its output
  topology matches the guide's unpowered continuity checks. Set H jumpers,
  wire D25/D32/D33 to IN1/IN2/IN3, and inspect the separate control/load supplies.
  The proposed low-side circuit uses lamp black at +24 V, with the white buzzer
  lead insulated and channel 4 unused. Record actual terminals and deviations.
- [ ] Enable `ActiveHigh3V3` and upload the standalone sketch on a dedicated
  light board, or integrate the header into the existing ER12 sketch. Preserve
  GPIO27/26 and radio CSV; do not replace the radio sketch with the light-only one.
- [ ] With the drives disabled, use the [quick USB test](ARM_SIGNAL_LIGHT.md#quick-usb-test-without-ros)
  to check steady green, flashing yellow, steady red, and red on loss of frames
  while the ESP32 stays powered. Then use the [ROS 2 bench procedure](ARM_SIGNAL_LIGHT.md#run-from-ros-2)
  to verify red on lost status, E-stop overriding healthy green/yellow updates,
  and failed reconnect returning peers to the stop latch. Check
  idle-to-motion indication during the next selected supported run.

### TOOL-01 — air-tool startup with measured mass

Owner: [robot description](../src/robot_description/TODO.md) and controls.

The APG35F tool now uses the operator's **1.75 kg physical measurement** in its
profile and all five air MJCF variants. COM, part allocations and inertia are
still estimates from the normalized CAD distribution.

Both guns pass the [offline check](WELDING_GUN_SELECTION.md#preview-floor-and-measured-mass-verification).

- [ ] Assess above-rated load duration and thermal duty before qualifying
  continuous use. No motor run is authorized by the offline check.

## Deferred integration, tests and tuning

### ROS-02 — production lifecycle and coordinated holding

**Broader production lifecycle deferred by the operator on Nov 26.** The
separately requested Dec 3 software E-stop work is tracked under SAFETY-01;
it does not select a physical ROS session or complete this lifecycle task.

Owner: `src/motor_control/`, motor APIs and bringup.

- [ ] Integrate configure, activate, stop, supported disable, fault recovery and
  explicit re-arm through one arm owner. Use current-angle preload and the
  coordinated target API; verify the lifecycle with ROS/fake-motor tests before
  an operator run in the chosen motor mode.

Reuse the completed [BASE-06 batch API](ARM_BASE_LAYER.md#base-06-atomic-group-targets), the
[recorded command-loss/recovery check](ARM_SESSION_HANDOFF.md#base-07-command-loss-check)
for its tested behavior and CAL-01 for coordinates. Do not duplicate those tests
in the ROS checklist.

### PROTECT-01 — current/protection verification

**Deferred by the operator on Nov 26.** No current, thermal-endurance or overload
session is selected. The [protection notes](MOTOR_PROTECTION_TODO.md) retain the
remaining units/scaling, independent measurement and operating-limit questions
for when this work is resumed. COMMS-06 is folded into this entry.
Existing trips and fault behavior remain unchanged; deferral is not qualification.

### SPEED-01 — faster commanded movement

**Weld tuning and broader manual-jog investigation remain deferred.** When
resumed, address the observed startup/stroke error or travel jitter using the
[selected v7 baseline](measurements/arm-weld-v7-baseline-2026-11-24.json) and
[latest measurement review](measurements/arm-weld-accuracy-review-2026-11-26.json).
Keep preparation separate, with the required ≤10 s Start-to-settled-weld-ready deadline. Confirm live logging on
the next otherwise-needed session after the serialization fix; do not schedule
a special motor run just for that check.

Mounted chassis welding feed was selected on Dec 18; remaining chassis work is in
[CHASSIS_MODEL_COMMS_TODOS.md](CHASSIS_MODEL_COMMS_TODOS.md).

## Future control features

These are development options, not extra acceptance tests for the current v7
workflow. A completed bench run does not automatically start these projects.

### LOAD-01 — weight compensation after the first arm welding run

Identify useful mass/COM/inertia data and a motor interface that accepts the
required feedforward before implementing gravity/load compensation. Mode 2
currently sends position and speed, not torque. Gun-off/gun-on paired hold
testing is excluded by operator request.

### FEEDBACK-01 — sensor feedback and bounded weld-tip correction

Calibrate tool/seam sensing and its timestamps, then evaluate bounded correction
against the saved baseline. External sensing is needed to observe base slip or
flex not represented by encoders. ESO is a possible later offline experiment,
not a required controller feature. Coordinate model data with LOAD-01 and
sensor frames with CHASSIS-04.

### ILC-01 — iterative learning for repeated welding (later future work)

**Deferred.** Revisit only for repeatable cycle errors after the selected
tracking baseline is understood. Evaluate offline first with explicit path/load
identity and bounded commands. No learning is active.

## Merged IDs

| Former duplicate | Canonical owner |
| --- | --- |
| BASE-05, DEPLOY-01, COMMS-04 | BASE-06: complete; [deployment and supported stationary group-hold evidence](measurements/arm-base06-deployment-2026-11-26.json) |
| SUPPORT-01, COMMS-03 | BASE-07: completed stationary command-loss/recovery check; scope and remaining unknowns are in the [handoff](ARM_SESSION_HANDOFF.md#base-07-command-loss-check) |
| COMMS-06 | PROTECT-01: deferred protection work |
| COMMS-05 | ROS-02 for arm lifecycle; CHASSIS-04 for chassis command arbitration |

These are merges, not claims of new hardware acceptance. Detailed implementation
contracts, measured evidence and unknown qualification fields remain in their
owning documents; none creates an additional automatic bench-test task.
