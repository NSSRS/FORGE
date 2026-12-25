# Standalone DC synergic arc commissioning

**Status: EXPERIMENTAL.** V7's bounded retry sequence has offline tests only.
The preview and session plan explicitly record `software_status=experimental`
and `production_ready=false`; the console banner carries the same status.
Read [today's complete handoff](HANDOFF_2026-12-25.md) before continuing.

`scripts/welder_arc_test.py` is the operator-run arc test with bounded initial
no-arc retries (V7).
It is separate from the E01-disabled Ready console and from MAIN/arm/chassis.
The implementation is `arc_test.py`; measured A/percent conversion is in
`synergic.py`. Preview is the default and creates no transport.

Field result: the operator confirmed successful ignition after establishing
wire/workpiece contact. V6 sessions 15:49:53 and 15:52:02 show A01+A03 and
nonzero raw current followed by operator Stop and inactive feedback. Preserve
[the successful code and session baseline](ARC_SUCCESS_2026-12-25.md). The
15:51:34 arc-loss trial remains separately recorded; repeatability and output
scaling are not established by these short trials.

V7 implements the user's request for five E01 attempts, interpreted as
**five total attempts including the first**, under one explicit `start`.
CLI default is `--start-attempts 5 --retry-delay 1`; select
`--start-attempts 1` to keep single-attempt behavior. The library `ArcConfig`
retains a single-attempt default for existing callers; the CLI passes its
selection explicitly. This software change does not alter the archived V6
successful code or logs. V7's retry sequence has offline evidence only.

Each attempt keeps its own selected E01/arc timeout. If no arc is established
by the arc timeout, release E01 while retaining E02. Before another attempt,
require the Ready/full-recipe echo, healthy feedback and at least 0.3 s with
A01=A03=0 and raw V/I=0, then an additional 1 s E01-off delay. Recheck the
full echo and healthy inactive feedback before the next E01 edge. A03 dropping
alone does not trigger an immediate retry. E02 continues through all gaps.
The application does not add gas-test/inch-wire bits during ignition.

Any observed A01 or nonzero raw current inhibits further attempts, even if
complete arc-establishment feedback was absent. A01+A03 enters WELDING;
the current attempt then runs only until its original E01 deadline or Stop.
There is no restart after an established arc is lost. Stop/Quit, faults,
uncertain ACK, echo mismatch, stale communication, unexpected output while
waiting, or stop-verification failure cancels all remaining attempts.
Err28/31 clearing never restores the cancelled sequence. The fifth no-arc
timeout ends with `start_attempts_exhausted`; another `arm`/`start` in that
session is rejected.

The selected 15/15/15 s settings apply to EACH attempt. Up to five attempts
can therefore request 75 s cumulative E01-on windows, plus stopping checks
and retry gaps. These are best-effort software limits, not guaranteed
physical arc durations or manufacturer-approved retry timings. The operator
delegated the 1 s additional delay. `s` cancels the whole remaining sequence.
The 0.15 s I/O timeout and 0.5 s refresh guard have not been lengthened.

V6 implements the operator-requested longer trial and continuous setpoints.
The E01 command window and stop-feedback timeout now accept up to 15 s;
arc timeout is bounded by the E01 window. The selected launch uses
15/15/15 s. The first Start and every STARTING/WELDING refresh use one FC16
transaction for `[3, 0, current_raw, correction_raw]`, about every 100 ms.
For 200 A/0%, this is `[3, 0, 23847, 32768]`. Ready, Stop, reset and cleanup
retain their one-word control writes. Stop releases E01 immediately; its
15 s timeout only bounds waiting for inactive feedback. I/O timeouts and
refresh guards are unchanged. This is a requested command-delivery change,
not proof that the subsecond A03 dropout has been fixed.


V4 restores `gas [seconds]` / `wire [seconds]` in this same owner. It reuses
the existing Ready console's command parser, ACTIONS and auxiliary feedback
gate. Gas sends 0x0102 (default 2 s); wire sends 0x0202 (default 0.5 s), with
the existing 0.1..5 s duration bounds. E01 remains off throughout these
checks. Completion/Stop returns to Ready and keeps the selected recipe.
Use them only in healthy disarmed IDLE or DONE. They are rejected
while arming/armed/starting/welding/stopping/retry-wait/resetting, and arm/start is rejected
during a service; no command is queued. Faults cancel the service without
automatic resumption. A failed arc attempt stays failed after a service.
This restores a missing diagnostic path, not proof that automatic feed at
E01 start now works. The original Ready console is unchanged.

The software has offline verification and now operator-run arc-establishment
evidence. Physical stop latency, emergency stopping and communication-loss
behavior have not been independently qualified.
The operator reports an experienced person and an independent physical stop
are available. The selected trial is 8 mm steel, 1.2 mm wire (grade unrecorded),
CO2, 200 A / 0%. The original request was 2 s preflow and a nominal 2 s
welding allowance; P64 was subsequently reported as 0.2 s. The operator
confirmed panel 200/0 and R2/R3 [23847,32768]. The latest requested launch
uses a 15 s E01 window, 15 s arc timeout and 15 s stop-feedback timeout.
Actual arc duration is not guaranteed.
The earlier 80 A/-5% point remains a panel check, not the selected weld recipe.

The first accepted operator start produced gas but no observed sparks;
A01/current remained zero. See STATUS.md before another attempt. P64 was
subsequently read as 0.2 s, not the requested 2 s. **This program does not
write or read P64**; the supplied Modbus map provides no such address.
Record the actual P64 setting on the welder panel; the last reported value
is 0.2 s. N10=OFF and 2-step control were subsequently confirmed. In the
advance-wire page, current C01=1.0 cm was reported; C03 remains unconfirmed
in that same menu. These are operator reports, not automatic device reads.
Writing `preflow 2s` in `--recipe-note` changes no device parameter.

V3 adds feedback diagnostics only: status updates include transient A01/A03
and raw analog changes. A/V are conversions from the supplied table with
installed scaling explicitly unverified. Results retain nonzero voltage and
current separately; either raw channel makes nonzero-output evidence true,
without proving an arc. This fixes the earlier voltage-only omission.
The observed raw voltage 32899 must be reconciled with the installed firmware;
no replacement formula or extra physical command has been introduced.

V2 removes the 10 s arm expiry at the user's explicit request. A previous
start arrived about 99 s after arm and was rejected with action_sent=false.
The rejection did not consume a start attempt or transmit E01. V2 retains
the 0.5 s minimum arm/start separation, explicit Start, all fault/timing
guards and, at that version, one accepted attempt per process (V7 changes this
to one explicit bounded sequence). Existing running older processes
need an operator-controlled quit/restart; files are not hot-reloaded.

The user relays an engineer's instruction: preloading setpoints is acceptable
for this test, but normal welding should send the current/voltage commands
at arc startup. Production integration must bind the selected setpoints to
each explicit start; this test now preloads during `arm`.
V6 now sends the selected recipe with E01 in the first Start transaction
and every active refresh, as explicitly requested by the operator. No
vendor requirement for a combined transaction or minimum setup delay has
been established. In the current synergic mode the second command is signed
correction percent, not independently selected volts. MAIN integration is
still separate from this standalone implementation.

## Automatic Err28/Err31 clear (V5)

Both default on; `--no-auto-clear-err31` / `--no-auto-clear-err28` disable
individual codes. `clear [seconds]` is an explicit retry, default 1 s,
bounded to 0.1..2 s. It never clears a different fault code.

Clearing requires disarmed E01-off, no gas/wire service or output feedback,
A07 ready, valid ACK/full echo, and code 28 or 31. Keep E02 throughout, wait
0.5 s Ready, pulse E12 about 1 s, release it, verify its readback, and wait
up to 2 s for zero code with configured healthy feedback. Success is feedback
evidence, not physical arc isolation. A07 loss, another fault, Stop or Quit
cancels clearing; unexpected output or I/O/echo failure takes the cleanup path.

Each code gets at most one automatic attempt in a continuous episode. This
allows 28 -> 31 -> 0 but does not loop on persistent/alternating faults.
Eligibility rearms after 2 s continuously healthy feedback with E12 off.
Stop suppresses this episode; Quit suppresses all later resets in this session.
An active arc fault first stops and observes inactive feedback. Its failed
trial remains failed; reset never resumes arc, gas, wire or arming.

Err31 E12 had prior physical evidence. Err28 E12 is a user-requested new
attempt whose hardware effectiveness remains unverified. Failure stays visible;
a manual clear can be requested rather than an automatic retry loop.
The original E01-disabled Ready console is unchanged.

## Source interpretation

The two private files were reread on December 25; originals and extraction
artifacts stay outside this repository. See [MANUALS.md](MANUALS.md).

| Source locator | Meaning used here |
| --- | --- |
| DOCX configuration, rendered pp.1-2 | P02=DF, P05=ON, N00=Fne; zero-based 16-bit registers |
| XLSX `机器人下发轮询帧` B2:E3 | E01 start and E02 Ready are active at 1 |
| Same sheet B8:E12 | Gas test, inch wire, retract, reset and touch are separate service commands |
| Same sheet F19:F20 | Cre selects current; synergic R3 is an unsigned quantity offset into -30..+30% |
| XLSX `焊机轮询回复帧` B2:E7 | A01 arc and A03 welding active at 1; A06/A07 active-level cells are blank |
| Same sheet B9:C16, F15:F16 | Fault code, A32 range flag, voltage in 0.1 V, current in 1 A |

The DOCX's example IP 192.168.0.2 and device/manufacturer ID 90 do not replace
the installed endpoint already exercised at 192.168.9.9:502, unit 255.
The nominal ranges in F19 do not establish an affine map from raw 0 to 30 A
and raw 65535 to 500 A. Use the measured DC/Cre/OFF coefficient and checked
endpoints from [the measurement record](COMMISSIONING_2026-12-25.md).

A06 active-low is an explicit operator-selected interpretation of observed
normal raw=1, not a manufacturer-certified interlock. A07=1 is the observed
communication-ready convention. Check installed N05/N06 inversion settings
with the engineer; this tool expects A01/A03 inactive at zero. It never uses
reserved A28 as a readiness gate. All raw words remain in the journal.

## Control and stop policy

1. First Modbus request: FC16 writes **only R0=0x0002** (E02 on, E01 off),
   followed by FC03 full-image verification. Existing R1/R2/R3 remain intact.
2. Refresh Ready at a nominal 100 ms period and read FC03/FC04 at the explicit
   addresses. Err28/31 automatically receive a bounded E12 attempt as described
   below. A07 loss prevents reset; other faults are not reset automatically.
3. `arm` requires healthy inactive IDLE for 0.5 s and reserved R1=0. It writes
   the selected R2/R3 pair with E01 off, enters ARMING, checks the full echo
   and a fresh 0.5 s healthy dwell, then enters ARMED. The separate `prepare`
   command has been removed. The selected values are fixed for the trial
   and retransmitted with every active control frame.
4. Confirm the panel A/% matches the recipe after ARMED, then wait at least
   0.5 s before explicit `start`. There is no arm expiry. Stop/fault cancels
   ARMING or ARMED; healthy recovery never rearms. No command is queued.
5. A separate `start` writes **[0x0003, 0, current_raw, correction_raw]**
   in one FC16 request and repeats this complete image each active cycle.
   E09/E10/E12 remain off
   during the arc attempt; E09/E10 are available only as the separate checks above.
   The welder owns gas preflow, starting wire feed/output and end sequencing.
   The application must not combine gas-test and inch-wire bits to weld.
6. A01=1 and A03=1 change STARTING to WELDING. Raw and table-scaled A/V are
   recorded separately; installed analog scaling remains unverified.
   The start timeout begins before the first E01 transmission, including
   preflow. An ACK/echo alone never counts as arc establishment.
7. `stop`/`s`, or the elapsed E01 window, writes **R0=0x0002** before status
   polling. Ready continues throughout stopping, RETRY_WAIT and DONE.
   Explicit Stop cancels the entire remaining sequence. Only a no-arc timeout
   satisfying the V7 retry rules above may progress through STOPPING ->
   RETRY_WAIT -> STARTING; at most five total attempts are allowed.
8. DONE requires A07=1, A01=A03=0 and raw input V/I=0 continuously for at least
   0.3 s after the stop request. These are device-reported observations, not
   an independently measured physical stop. `confirm-off` records the
   operator's separate observation. Wait for the configured gas postflow to
   finish before `quit`; DONE does not measure gas flow.
9. A06 fault, nonzero code, A07 loss or A32 while active cancels E01, latches
   the failure and waits for inactive feedback. Only after that may an eligible
   Err28/31 be reset; welding never resumes automatically. Loss of
   established A01/A03 also ends the attempt. Failure during the stop is kept
   in the result even if output later becomes inactive.
10. Transport/ACK/echo failure, >0.5 s refresh gap, unexpected idle output or
    stop-verification timeout terminates the session. Cleanup attempts one
    distinct **R0=0** write and echo check, retaining recipe registers. No
    uncertain start or failed cleanup is retried. Use the independent physical
    stop immediately if output persists or its state is uncertain.

`quit`, EOF, Ctrl+C, SIGTERM and SIGHUP request a normal stop, then release
Ready on exit. A second interrupt takes the fatal cleanup path. Dropping E02
on final exit can produce Err31; that is different from normal Stop, which
retains E02. Raw values and panel settings are retained after exit.

Durations are software deadlines, **not guaranteed physical arc durations**.
Network requests, scheduling, logging stalls, process death and computer power
loss can prevent or delay a stop. The 0.1..15 s start-command range is an
application commissioning limit, not a safe weld duration for every material.
No physical stop is claimed from the module echo, nor is this a safety-rated
controller. Do not test failure modes by deliberately disconnecting a live arc.

## Operator procedure

### Before connecting this tool

- Select a sacrificial coupon, appropriate wire/gas/process settings and a
  bounded trial with the on-site welding practitioner. Arrange a fixed torch
  and proper work-return connection, welding PPE/shielding, ventilation and
  a clear work area. This is real welding, not a free-air test.
- Confirm the independent stop is understood and accessible without the NUC
  or network. Keep MAIN and motion controllers out of this standalone test.
- Finish and close the previous Ready console and all other welder writers.
  The new tool's local lock excludes another copy of this tool only; it cannot
  exclude a PLC, another computer or the legacy writer. Echo checks do not
  prove exclusive ownership if another writer happens to send the same words.
- Check DC, N08=Cre, N11=OFF (synergic), P02=DF, P05=ON and the installed
  Modbus protocol setting N00=Fne. Preserve confirmed P46=DF. Record N05/N06
  and have the engineer reconcile them with the required feedback levels.
  The program does not read or change these panel menu settings.
- Have the engineer select preflow, arc timeout, E01 command window and stop
  timeout together. The preflow is part of the E01 window; a command too short
  to outlast preflow may never establish an arc. Do not blindly increase a
  timer after a failed test.

### Preview without hardware

The following values are **software demonstration inputs only**, deliberately
without `--execute`. They do not prescribe an arc test recipe:

```bash
cd /home/forge2/forge_ws
.venv/bin/python scripts/welder_arc_test.py \
  --host 192.168.9.9 --tcp-port 502 --unit 255 \
  --control-address 0 --feedback-address 0 --fault-active-level 0 \
  --setup-id evo500hpr-dc-synergic-setup1 \
  --amps 80 --trim-percent -5 --start-seconds 2 --arc-timeout 1 \
  --start-attempts 5 --retry-delay 1
```

Expected: `network_access: false`, raw R2/R3 `[9539,27306]`, normal control
pattern `[2,3,2]` for each attempt, `start_retry.total_attempts: 5`, exit
word 0. This prints a plan without connecting.

### Start an operator session only after selecting the recipe

Supply the following shell variables from the actual on-site selection:
`WELDER_TEST_AMPS`, `WELDER_TEST_TRIM`, `WELDER_TEST_WINDOW`,
`WELDER_TEST_ARC_TIMEOUT`, `WELDER_TEST_STOP_TIMEOUT`, `WELDER_TEST_RECIPE`.
The recipe note records material/thickness, wire grade/diameter, gas and
process identification. Missing variables abort the command before execution.

```bash
cd /home/forge2/forge_ws
.venv/bin/python scripts/welder_arc_test.py \
  --host 192.168.9.9 --tcp-port 502 --unit 255 \
  --control-address 0 --feedback-address 0 --fault-active-level 0 \
  --setup-id evo500hpr-dc-synergic-setup1 \
  --amps "${WELDER_TEST_AMPS:?Set the selected test current}" \
  --trim-percent "${WELDER_TEST_TRIM:?Set the signed correction}" \
  --start-seconds "${WELDER_TEST_WINDOW:?Set the E01 command window}" \
  --arc-timeout "${WELDER_TEST_ARC_TIMEOUT:?Set the arc feedback timeout}" \
  --stop-timeout "${WELDER_TEST_STOP_TIMEOUT:?Set the stop verification timeout}" \
  --start-attempts 5 --retry-delay 1 \
  --recipe-note "${WELDER_TEST_RECIPE:?Record material, thickness, wire and gas}" \
  --setup-confirmed --independent-stop-ready --execute
```

After launch:

1. E01 stays off. Keep this process running while resolving panel alarms.
   `status` should show A07=1, code=0, configured A06 inactive, A01=A03=0 and
   actual A/V=0. Any unexpected arc/output requires the physical stop.
2. With the work area ready, enter `arm`. It writes the recipe and performs
   readback verification. Wait for ARMING -> ARMED, then compare panel A/%
   with the selected recipe. This is a recipe check, not another calibration.
3. Wait at least 0.5 s after ARMED and enter `start` only when ready to weld.
   Do not paste arm/start together or add start to the launch command.
4. Observe STARTING and `attempt=N/5`, then WELDING if the arc is established.
   A no-arc timeout can enter STOPPING -> RETRY_WAIT -> STARTING automatically
   within the same explicit sequence. Each attempt's timer includes preflow.
   `stop` followed by Enter cancels all further attempts; the independent stop is
   the direct means of stopping output if software is ineffective.
5. Wait for STOPPING then DONE. Confirm the arc actually ended and wire
   behavior is normal; enter `confirm-off`. The command records an observation,
   not sensor validation. Allow normal postflow to finish, then `quit`.
6. Save the printed JSONL path. Before any new trial, review fault code,
   actual arc/current/voltage, stop response and the physical observation.
   Do not start another process to recover an uncertain live output state.

## Evidence and verification

Default journals: `$XDG_STATE_HOME/forge/welder/`, or
`~/.local/state/forge/welder/welder-arc-session-*.jsonl`. They record the
operator's recipe and menu confirmation, setpoint profile, each write attempt
and ACK, full echo, raw/decoded feedback, state transitions and shutdown.
V7 adds `start_command_ack` attempt number/deadline, `attempt_finished`
timestamps/peak raw feedback/stop reason, `retry_scheduled`,
`retry_wait_started`, `retry_cancelled` and the final `attempts` list.
Individual no-arc attempts remain recorded even if a later attempt succeeds.
Existing reports are never overwritten. A journal failure aborts output;
cleanup does not depend on a successful log write.

Distinguish these fields: `arc_feedback_observed`,
`nonzero_output_feedback_observed`, `inactive_feedback_observed`,
`operator_reported_arc_off`. `physical_arc_off_verified` remains false because
this tool has no independent arc-isolation measurement. Read `failure` even
if a later stop is acknowledged. Software exit 0 alone is not a passed weld.

Offline tests use fake feedback, a fake clock, signal/terminal simulation and
a loopback Modbus server. Run the relevant regression set from the repo root:

V7 passed 228 tests, including 102 arc tests. Retry cases cover exactly five
attempts/no sixth, success on attempts 1/2/5, per-attempt 15 s windows,
complete active frames, fresh Ready/inactive gaps, Stop/signals/EOF at retry
wait, all fault gates, late arc/current, arc loss, missing ACK, echo mismatch,
stop timeout, and no automatic resumption after fault clearing.

```bash
PYTHONPATH=tests .venv/bin/python -m unittest \
  test_welder_arc_test test_welding_machine test_welder_commands \
  test_welder_feedback test_welder_ready_probe test_welder_ready_console \
  test_welder_linearization -q
```

Physical start/stop behavior, firmware-specific feedback polarity and loss of
host/network response remain on-site qualification items in [TODO.md](TODO.md).
