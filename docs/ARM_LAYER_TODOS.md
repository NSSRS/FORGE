# Arm cross-layer TODO registry

Updated 2026-12-03 on `nathan`. This is the consolidated work list.
[Current status and completed checks](ARM_SESSION_HANDOFF.md) live in the handoff;
procedures live in [ARM_RIG_TEST.md](ARM_RIG_TEST.md), and contracts in
[ARM_BASE_LAYER.md](ARM_BASE_LAYER.md). Package TODOs point here rather than
creating another acceptance list.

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

### WELDER-01 — welding machine Modbus API

Owner: [`src/welding_machine/`](../src/welding_machine/TODO.md).

- [ ] Confirm the machine/register map and physical arc/trigger stop interface;
  verify a documented status read, then implement the required status/command
  API and the prepared `gun_stop=None` hook. Keep it unconfigured until the
  operator supplies those details. Offline stop/failure coverage precedes
  separate physical arc-off/interlock commissioning; details stay in the
  owning package.

### SIGNAL-01 — arm signal-light wiring and testing

Owner: [teleop](../src/teleop/TODO.md).

- [ ] Identify the lamp's supply voltage, power and control terminals, input
  polarity and logic levels. Verify a compatible interface before wiring the
  lamp or enabling the ESP32 outputs. Record the actual connections in the
  [wiring guide](ARM_SIGNAL_LIGHT.md#wiring).
- [ ] With the drives disabled, use the [ROS 2 bench procedure](ARM_SIGNAL_LIGHT.md#run-from-ros-2)
  to check steady green, flashing yellow, steady red, and red on loss of status
  while the ESP32 stays powered. Verify E-stop overrides healthy green/yellow
  updates and failed reconnect returns peers to the stop latch. Check
  idle-to-motion indication during the next selected supported run.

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
Keep preparation separate, with the accepted 10 s goal. Confirm live logging on
the next otherwise-needed session after the serialization fix; do not schedule
a special motor run just for that check.

Chassis work is deferred until assembly; its own work list is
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
