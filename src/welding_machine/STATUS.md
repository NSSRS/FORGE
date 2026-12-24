# Artsen EVO feedback and commissioning status

The operator supplied the A01-A64 feedback table on 2026-12-24 and identified
an Artsen EVO power source, subsequently specifying the model as
`EVO500HP (R)`. Welder firmware, complete feeder wiring and the
current recipe remain unconfirmed. The operator confirms
the torch is fixed and there is an independent way to disconnect welder power;
these are operator reports, not a measured stop-time qualification.

## Current v10: measured panel-setpoint conversion

The standalone Ready console now accepts `amps A`, `volts V` and `set A V`
with a matching measured profile. `scripts/calibrate_welder.py` fits
independent affine curves from stable operator panel samples and previews
the inverse mapping offline. Residual, monotonicity, cross-coupling,
context, quantization and measured-range checks reject unsuitable data.
A pair uses one FC16; Ready/Err31, echo/no-retry and shutdown semantics
remain intact. E01 is unavailable. No physical samples or installed-machine
coefficients were supplied for this change; physical panel agreement and
actual welding output remain unverified. Main Program is unchanged.
See [LINEARIZATION.md](LINEARIZATION.md) and [manual references](MANUALS.md).
All four original sources are kept in a separate local private archive,
without a GitHub remote, as requested by the operator.

## Read-only feedback command

```bash
cd /home/forge2/forge2_ws
.venv/bin/python scripts/read_welder.py tcp \
  --host 192.168.9.9 --tcp-port 502 --unit 255 \
  --table input-registers --address 0 --count 4 --timeout 2 \
  --decode-feedback
```

This sends FC04 only. It does not clear faults, set E02, start an arc or launch
MAIN. The generic raw reader is unchanged unless `--decode-feedback` is used.
Decoding requires exactly four register words. Failed reads return an error,
never fabricated all-zero feedback. The decoder is in `feedback.py`; the
actual source still needs to be matched to the installed application map.

## Supplied A-map

A01 is interpreted as bit 0 of register 0; A17 is bit 0 of register 1.

| Register | Bits | Meaning |
| --- | --- | --- |
| 0 | 0 | A01 arc established |
| 0 | 2 | A03 welding |
| 0 | 5 | A06 power-source fault |
| 0 | 6 | A07 communication ready |
| 0 | 8-15 | A09-A16 fault code, raw byte |
| 1 | 8 | A25 touch success |
| 1 | 15 | A32 setpoint out of range |
| 2 | 0-15 | Measured voltage, raw word / 10 V |
| 3 | 0-15 | Measured current, raw word in A |

Other bits remain visible under `reserved_bits`. Incoming voltage/current
units are explicit in the supplied table; outgoing setpoint scaling remains
unconfirmed. Communication-ready A07 is different from outgoing robot-ready
E02. Reported inactive/zero-current feedback does not verify electrical isolation.
The decoder deliberately provides no `ready_for_start` decision or fault reset.

## Observed physical reads, 2026-12-24

- NUC: `192.168.9.10/24`, USB NIC `enxec1ac3124226`.
- Welder interface: `192.168.9.9:502`, MAC `18:c3:f4:ee:62:19`.
- One FC43/14 request using unit 255 returned `HMS Industrial Networks`,
  `Anybus CompactCom 40 Ethernet Modbus-TCP`, revision `1.16.01`.
- Static HTTP metadata exposes ADI 1 `ABP_UINT16_WRITE` and ADI 2
  `ABP_UINT16_READ`, datatype=4 and numelements=37. A later JSON data read
  returns 37 bytes per ADI, not 37 UINT16 values; the names alone were
  misleading. Generic metadata does not establish welding field meanings.
- At 14:45:35 Asia/Shanghai, FC03 address 0/count 4 returned `[0,0,0,0]`.
  The candidate E01/E02 and service flags were all off. These zeros are the
  network command image, not proof of the front-panel recipe settings.
- FC04 address 0/count 4 returned `[0x1F60,0x0900,0,0]`.
  With the supplied A-map: communication ready and fault are set, fault code
  is 31, arc/welding are not set, voltage/current are zero. The operator
  independently confirmed front-panel `Err31`. This validates that fault-code
  observation, not every field or physical stop behavior.
- Register 1 also contains bit 11 (A28), in addition to A25. The original
  supplied Modbus table calls it reserved. The subsequently supplied Nova/Evo
  V1.0 manual defines DeviceNet A28 as feeder normal (printed p.64/PDF p.74).
  This is a candidate interpretation, not a qualified Modbus feeder interlock;
  the decoder retains the raw bit and the original supplied-map semantics.
- FC03 address `0x1003`/count 2 returned `[1000,0]`: module process-active
  timeout is 1000 ms and idle mode is off. Module timeout behavior is not proof
  that welding energy is removed within 1000 ms. No watchdog settings changed.
- Until the explicitly authorized 15:44 test below, the agent sent only physical
  reads. At 15:02 Asia/Shanghai the operator
  ran the E02 probe: control writes 0x0002 then 0x0000 were acknowledged,
  E02 readback matched during the nominal two-second hold, and final E02 clear
  was verified. All feedback samples remained [0x1F60,0x0900,0,0]; result was
  ready_not_confirmed. Registers 1-3 were unchanged. No E01/E12 write or MAIN
  launch was performed. Evidence: e02-ready-20261224-150245.json in the
  Dec 24 Codex outputs directory.

## Operator-run E02-only handshake

The operator explicitly requested E02-only commissioning with E01 kept off.
`scripts/check_welder_ready.py` is a standalone probe, preview-only unless
`--execute` is supplied. It does not launch MAIN or any motion owner.
Keep other welder command writers closed while running the probe.

```bash
cd /home/forge2/forge2_ws
.venv/bin/python scripts/check_welder_ready.py \
  --host 192.168.9.9 --tcp-port 502 --unit 255 \
  --control-address 0 --feedback-address 0 \
  --seconds 2 --timeout 0.3 --execute \
  --report "/home/forge2/Documents/Codex/2026-12-24/p/outputs/e02-ready-$(date +%Y%m%d-%H%M%S).json"
```

The probe requires initial E01/E02 and every service/reserved control bit off,
with a known mode. It preserves that mode and never writes registers 1-3.
With an initial zero control word, the only writes are FC16 address 0/count 1:
`0x0002` (E02) followed by `0x0000` (clear). Every outgoing word has E01 off;
there is no fault-reset, gas, wire, touch or setpoint write.

It accepts the observed Err31 or fault-free feedback for this specific test.
It rejects reported arc/welding, nonzero voltage/current, absent communication
ready, out-of-range setpoints, other faults, or inconsistent fault flags/codes.
While E02 is asserted it polls command readback and FC04 feedback. The existing
undocumented A28 bit remains visible in samples; it is not treated as readiness.
`ready_observed` means a fault-free, communication-ready sample was observed
while E02 read back correctly. It does not qualify physical welding readiness.
Err31 may return after E02 is cleared; this is recorded separately.

The nominal hold is two seconds, capped by the CLI at five. Network calls and
cleanup can extend elapsed time. Normal completion, Ctrl+C, SIGTERM and failed
enable acknowledgements attempt E02 clear, with no enable replay. Clear requires
an acknowledged write, matching control readback, unchanged registers 1-3 and
inactive feedback. An unsuccessful clear produces `clear_unverified`: use the
independent welder power disconnect and investigate before another test.
SIGKILL, process/host failure or a broken connection can prevent cleanup; the
module's process timeout is not a validated physical stop. The report is
reserved before I/O and existing report files are never overwritten.

Validation: 35 welder tests passed on 2026-12-24, including exact loopback TCP
frames, mode preservation, refusal checks, lost enable acknowledgement,
interruption and clear failure. The operator's earlier physical result is recorded above. The later explicitly
authorized agent E02 test and its feedback change are recorded below.

## Authorized E02 test at 15:44, 2026-12-24

After the operator explicitly requested that E02 be sent, the agent ran the
existing ready probe for a requested five seconds, retaining E01 and all other
action bits at zero. Initial control words were [0,0,0,0]. The FC16 control
write 0x0002 was acknowledged and the polling loop verified E02 command echo.
The maximum interval between recorded feedback samples was 0.102 seconds.

At 2.027 seconds, input words changed from [0x1F60,0x0900,0,0] to
[0x1C40,0x0900,0,0]: A06 power-source fault cleared, A07 remained set, and the
fault-code field changed from 31 to 28. A01/A03 stayed clear and reported
voltage/current remained zero. This is an observed feedback change, not a
qualified interpretation of whether code 28 is an active or retained alarm.
The earlier two-second observation window did not capture this later change.

The strict feedback validator aborted at that point instead of continuing to
five seconds. It sent 0x0000, received acknowledgement, and read [0,0,0,0]
back. A separate read at 15:44:50 again confirmed all four command words zero;
feedback was still [0x1C40,0x0900,0,0]. No E01, E09, E10 or E12 was sent by the
agent. Do not start new actions based solely on A06 clearing.

Evidence in the Dec 24 Codex outputs directory:
- e02-ready-20261224-154413-live.json
- e02-followup-20261224-154450-736613.json

The probe labels this report clear_unverified because its post-clear feedback
validator rejects a nonzero fault-code field even with A06 clear. The clear
write and control echo themselves succeeded (e02_clear_readback=true). This
reporting limitation must be distinguished from a failed clear transaction;
do not remove feedback checks or silently declare readiness to fix the label.

## Err31 and remaining arc-test prerequisites

The operator subsequently supplied the Nova/Evo V1.0 manual. Its printed
p.66 (PDF p.76), table 8-1, directly defines Err31 as robot host not ready,
Err28 as external communication abnormal, and Err27 as external communication
disconnected. This supersedes the earlier related-series Plus/Pro reference.
Err31 is not an arc-establishment failure. A06=0 with code 28 is still not
explained by the manual; do not silently classify the code as historical or
infer physical welding readiness merely because A06 cleared. See the
E01-disabled auxiliary-test policy correction below.

Before a real arc command, confirm the EVO variant/interface map, the feeder
and welding-circuit connections, mode, N08/N11, and the intended recipe. Verify
the E02 handshake with E01 off under the manufacturer's commissioning procedure,
then qualify active output and stop behavior with the operator's independent
power isolation available. A software hold delay and clear-write acknowledgement
are not guaranteed physical arc duration or electrical isolation. MAIN 2.0
remains simulated and the physical MAIN gun-stop hook remains unconfigured.

References:
- [HMS CompactCom 40 Modbus-TCP guide](https://hmsnetworks.blob.core.windows.net/nlw/docs/default-source/products/anybus/manuals-and-guides---manuals/hms-scm-1202-027.pdf), register map and process timeout.
- [Artsen Plus/Pro manual, related-series Err31 reference](https://www.megmeet-welding.com/uploadfiles/2025/03/Artsen%20Plus%E3%80%81Pro%E7%B3%BB%E5%88%97%E8%B6%85%E4%BD%8E%E9%A3%9E%E6%BA%85%E6%B0%94%E4%BF%9D%E7%84%8A%E6%8E%A5%E7%94%B5%E6%BA%90%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C_V1.5.3.pdf#page=89).


## Full manual and continuous Ready policy, 2026-12-24

Source: operator-provided
`/home/forge2/Downloads/Artsen Nova Evo系列焊接电源用户手册_V1.0.pdf`
(89 PDF pages). Body PDF pages are printed page + 10. The manual was read
through and relevant panel, timing, interface, fault and circuit diagrams
were visually checked. No machine settings or firmware were changed.

The operator reports that the supplier engineer requires E02 to remain high
during normal operation. Manual printed p.65/PDF p.75 says resetting robot
Ready first enters crater/end-weld processing; it does not specify an immediate
physical stop. Auxiliary actions must return to E02-only within the same
normal Ready session. Disarm/fault/exit still clears command flags; never
keep Ready asserted solely to hide faults or restart automatically.

The operator's earlier gas and wire tests used 0x0100 and 0x0200 without E02
and had no reported physical response despite command ACK/echo. The generic
writer also sleeps without cyclic requests during its hold. These factors
must be separated from a successful persistent control session. The old
two-second E02 probe is a bounded diagnostic, not a continuous controller.

A standalone operator tool is prepared in the Dec 24 Codex outputs directory:
`welder_ready_console.py`, with `test_welder_ready_console.py` (15 offline
tests passed). It cyclically writes E02, provides mutually exclusive nominal
2 s gas / 0.5 s wire requests, and returns to E02-only between actions. It has
no E01/E12 or setpoint command. Preview is the default; live execution requires
an operator terminal and --execute. The first version required both A06=0
and code=0 for services; that undocumented extra code check rejected the
operator's gas request and is corrected in v3 below. Active non-31 faults
still end the session. It
detects changed command images, misses over 0.5 s and uncertain writes, then
attempts a separate clear without replaying enable. Clear ACK/readback and
fault-byte interpretation are reported separately. Approximate 100 ms cycles
are a test choice, not a vendor-specified Modbus period. The original console subsequently ran an operator-owned E02-only session
at 16:03:57: 421 acknowledged writes over 43.1 s, max gap 0.104 s, unchanged
0x1C40/0x0900/0/0 feedback, no service requests, and successful exit clear/echo.
See welder-ready-session-20261224-160357-034537.jsonl in the Codex outputs.
The newer named service commands below are still only offline-tested.
Request durations do not prove actuator timing.

The manual identifies these useful optional panel checks:
- P46: robot capability DF/OFF (printed p.42/PDF p.52).
- P05: robot communication activation (pp.33-34/PDF pp.43-44).
- P02: F/N/DF, with a warning that default Evo supports F only (p.32/PDF p.42);
  Evo requires a custom robot version (p.57/PDF p.67).
- P30/P32/P34: display/controller/adapter firmware (pp.37-38/PDF pp.47-48).

The operator declined these panel checks for now. Leave them as later
diagnostics, not a new prerequisite to the E01-off continuous Ready test.

Section 7.4 explicitly scopes the application map to DeviceNet (p.63/PDF p.73).
Its 12-byte master output / 13-byte slave input sizes are not a Modbus block
length. N00 lists no explicit Modbus profile; N01/N02/N04 are not TCP IP/unit
settings. N06 inverts welder-ready output, not outgoing robot-ready E02.
N08 selects current/wire speed; N10 selects who controls the welding mode;
N11 selects separate/synergic voltage. The raw Modbus setpoint conversion,
partial-write requirements and cycle limit still need the installed module's
documentation. Do not apply analog 0-10 V curves as a UINT16 conversion.

Printed p.17/PDF p.27 describes the panel gas button as 30-second timed
operation, stopped by another press. It does not define the Modbus E09
edge/level behavior. Printed p.72/PDF p.82 locates motor/gas-valve connections
on the feeder side. No physical actuator success can be inferred from ACKs.
MAIN 2.0 remains simulated, with its explicit arming/restart policy intact.


## Named gas/wire requests with Ready retained

The operator requested revised independent gas and wire commands after the
43-second Ready test. The same standalone console now accepts `gas 2.5` and
`wire 2.5`, each with an explicit 0.1-5 s request duration. `stop` returns to
Ready-only; `quit` clears flags and exits. Existing g/w/s/q/x shortcuts remain.
Duplicate requests do not extend a running action or produce a new service
success event. `service_write_ack` distinguishes an acknowledged auxiliary
write from `command_rejected` with action_sent=false. Neither verifies physical
flow or motion. The first revision kept a code=0 service gate; it rejected
the operator's explicit gas request despite A06=0/A07=1. The v3 correction
below supersedes that extra gate. No E12 reset or E01 command was added.

Nineteen offline tests passed for this revision. No live commands were sent
by the agent while preparing it; gas/wire physical response remains unverified.


## v3 auxiliary-test correction after the rejected gas request

The operator's console output showed gas 2.5 rejected before any service write
at A06=0, A07=1, raw code 28. Requiring the raw fault byte to equal zero was an
agent-added condition not established by the supplied manual. The E01-disabled
console now uses the supplied A06 fault indication independently of that byte:
explicit operator gas/wire requests require prior E02 ACK/echo, A06=0, A07=1,
A32=0, no reported arc/welding, zero reported voltage/current and fresh matching
command readback. The nonzero code stays visible and logged, with no claim that
it is historical or that communication/welding readiness is fully qualified.
This is limited to the bounded auxiliary tester; it does not authorize E01 or
relax the arc probe or MAIN 2.0 arming policy. Active non-31 faults abort/clear;
active Err31 allows Ready only and cancels auxiliary action. Uncertain writes,
timeouts and competing-writer checks are unchanged. No automatic fault reset.

Version 2026-12-24-service-flags-v3 passed 22 offline tests, including the exact
0x1C40/0x0900/0/0 feedback, gas 0x0102 and wire 0x0202 returning to Ready 0x0002,
active-Err28 transition during wire, lost service ACK and quiet terminal output.
Only status changes or an explicit status command print status; cyclic logging
and I/O continue. The existing operator process was not stopped by the agent;
it must be exited and restarted by the operator to load the update. No v3
physical service command has been executed by the agent.


## v4: fault flag asserted without a specific code

The operator's 16:22:12 v3 session recorded 111 E02 ACKs over 11.221 s,
then at 11.322 s feedback changed from [0x1F60,0x0900,0,0] to
[0x0060,0x0900,0,0]. A06 remained asserted while the code became zero.
The old script raised Power-source fault 0 and cleared E02. Exit ACK/echo
succeeded. Evidence: welder-ready-session-20261224-162212-196258.jsonl in
the Dec 24 Codex outputs. The manual does not establish this combination's
timing or meaning; do not assert it is a benign transition or a cleared fault.

Version 2026-12-24-feedback-state-v4 classifies it as fault_flag_no_code and
continues E02-only diagnostic refresh. Gas/wire are immediately cancelled or
rejected while A06 is asserted. When A06 clears, cancelled/rejected actions
are not resumed or queued: an explicit new operator command is required.
Active Err31 likewise allows Ready-only. Active other nonzero faults, lost
A07, out-of-range status, any arc/welding/nonzero output, lost communication
or stale/changed commands still stop the session and attempt a clear. No E01
or E12 action was added, and no generic fault-ignore option exists.

State changes are logged as feedback_condition, and runtime failures now
include a session_error event. The terminal says E02 command=1 (ACK), replacing
E02 held; a command ACK/echo is not welder acceptance of robot Ready.
Twenty-six offline tests passed, including replay of the complete captured
feedback sequence, fault-without-code during wire, no automatic restart,
and active-fault/output/communication guards. The agent did not run v4 on
hardware. The underlying Err31/mapping and lack of physical gas response
remain unresolved; this correction fixes the console's state handling.


## Current v5/v6 commissioning state: wire response and initial Err31 recovery

This section supersedes the v3/v4 auxiliary gates above. The supplied A06 table
does not give an effective level. The console's former hard-coded active-high
interpretation was not qualified. N06 describes welder-ready output inversion,
but its relationship to this installed Modbus A06 remains unconfirmed.

The operator reported that pressing panel Clear after starting Ready changes
Err31 to a numeric display (reported as 10-30). Feedback changes from
[0x1F60,0x0900,0,0] to [0x0060,0x0900,0,0]. The latter stayed stable for more
than 114 seconds in the 16:28:18 session, with E02 continuously acknowledged.
At 16:27:23, read-only HTTP also showed ADI 2 beginning 02 00 while FC03 read
0x0002: the value is visible at the application-data interface, not only in a
write ACK. That alone does not prove how the main welder consumes the field.

The v5 auxiliary console adds explicit --fault-active-level 0|1. The operator
uses 0 for the observed normal-high setup; raw A06 and configured interpretation
are both recorded. This is a commissioning configuration, not vendor-qualified
fault polarity or an arc interlock. Nonzero codes cannot be hidden by polarity:
31 permits Ready-only recovery, other nonzero codes end the session. Services
require code zero, inactive configured fault input, A07, inactive output,
no range error and fresh prior E02 ACK/echo. This replaces v3's allowance for
raw code 28. The shared feedback decoder and MAIN are unchanged.

Session welder-ready-session-20261224-163526-295771.jsonl contains 3363 ACKs,
gas words 0x0102 and wire words 0x0202 returning to Ready 0x0002; exit cleared
and read back all command words zero. The operator explicitly confirmed both
wire-wheel rotation and forward wire movement after the wire test. This is
physical E10 evidence, not E01, arc-off, recipe or loss-of-communication proof.

The repeated startup pattern is consistent with a latched robot-not-ready
alarm: previous exit clears E02, the next initial read already contains 31,
and reasserting E02 alone does not clear it. Manual printed p.26/PDF p.36
describes panel Clear; the supplied Modbus map and manual p.64/PDF p.74 define
E12 as power-source fault reset. Earlier console versions never sent E12.
The first-principles cause inside the installed firmware is not independently
traced, and remote reset behavior still requires a physical test.

Version 2026-12-24-startup-err31-reset-v6 of the standalone console adds one
startup-only E12 attempt when the initial feedback code is exactly 31:

1. Hold E02 with ACK and fresh matching command echo for at least 0.5 s.
2. Assert E12 while retaining E02 (mode-zero word 0x0802), nominally 0.2 s.
3. Release E12 back to E02-only; verify release echo and code zero with inactive
   configured fault input. Wait up to 2 s for that feedback, keeping E02.

These are selected test timings, not vendor-specified minima. No E01 or service
bit can coexist with reset. Requests during recovery are rejected, not queued.
No automatic retry occurs on uncleared feedback or lost ACK. Later Err31 never
triggers another automatic reset. Stop cancels pending recovery and retains
Ready; quit/error still attempts all flags off. Other faults, active output,
communication errors and stale/conflicting echoes retain their existing guards.
--no-startup-reset preserves manual Clear behavior. A normal initial code zero
causes no E12 write. MAIN's explicit arming/restart rules are unchanged.

Artifacts remain in /home/forge2/Documents/Codex/2026-12-24/p/outputs:
welder_ready_console.py and test_welder_ready_console.py. Forty-three offline
tests pass, covering reset ordering, both polarities, all modes, recipe
preservation, release echo, failure without retry, later faults, Stop, lost ACK,
stale I/O and no queued services. No v6 physical write was executed by the agent.
Next operator test: launch with --fault-active-level 0 --execute, leave panel
Clear untouched initially and inspect startup_reset_result. Only result=cleared
confirms this attempt observed the expected feedback after E12 release.


## v6 physical E12 result and v7 first-request ordering

The operator ran v6 at 16:46:14 Asia/Shanghai. Evidence is
welder-ready-session-20261224-164614-820675.jsonl in the same Codex outputs.
The initial feedback was 0x1F60/0x0900/0/0. The first Ready ACK occurred about
1.27 ms after the first recorded feedback sample (not a measured TCP-connect
latency). At write 6, 0x0802 was acknowledged; at write 8 it was released to
0x0002. The measured interval between those ACKs was 0.205699 s. Release echo
matched, but code 31 remained through the checked 80.73-second log segment.
The attempt reported not_cleared. Thus a 200 ms E12 request was sent and did
not clear this observed alarm; its ACK does not establish application action.

The engineer's instruction, relayed by the operator, is to send E02 immediately
on startup and use a clear-error command if necessary. Only the existence of
clear-error was confirmed; no different address, bit or required pulse time was
provided. The supplied table identifies E12 as fault reset.

Code inspection found v6 actually reads before its first write: FC03/FC04
in open(), followed by another FC03/FC04 in the first tick. Anybus documents
that receiving a Modbus request moves the module from WAIT_PROCESS to
PROCESS_ACTIVE. This makes first-read activation before Ready a testable
hypothesis, not a proven welder-firmware cause. Reference:
https://www.manualslib.com/manual/1329132/Anybus-Compactcom-40-Modbus-Tcp.html?page=52
Existing latched alarms may also persist independently of the new startup order.

Version 2026-12-24-ready-first-v7 adds --startup-mode dc|pulse|job|intermittent.
With that explicit mode, the FIRST Modbus request is FC16 writing the single
control word with E02 set and all action/reset flags off. There is no prior
read, discovery or zero write. The explicit dc selection matches the currently
observed zero mode; recipe registers are never written. Subsequent readback
establishes the recipe baseline and verifies Ready. Without an explicit startup
mode, legacy read-before-Ready remains available to discover and preserve mode.
Ready-first operation requires exclusive operator ownership: it cannot inspect
the old command word before its first write. A failed initial ACK/readback
attempts clearing without replaying Ready; cleanup handles a missing baseline.

v7 also adds clear [seconds] (reset is an alias), default 1 s, range 0.1-2 s,
only when code 31 is currently reported. This is an explicit operator E12
attempt within the existing Ready session, not a retry loop or a generic fault
bypass. It requires prior Ready ACK/echo and no active service; no E01/service
bit coexists with E12. Duplicate requests do not extend a pulse. The same
release echo and feedback verification apply; an unsuccessful attempt remains
Ready-only and never retries unless the operator explicitly requests another.
One second is a selected experiment, not a manufacturer timing specification.

Recommended next test adds --startup-mode dc --no-startup-reset to the existing
--fault-active-level 0 --execute command. Observe Ready-first behavior before
requesting clear 1 in the same console if code 31 persists. Do not press panel
Clear during this comparison, since that would confound the E12 result.
No agent hardware writes or process interruptions occurred. Fifty-three offline
tests pass, including first-I/O order, all explicit modes, failed first ACK and
readback, manual clear timing, preserved Ready, no queued service and no auto
retry. Neither this ordering change nor the 1 s E12 experiment is physically
validated yet. MAIN and the shared feedback decoder are unchanged.


## Current v8: operator-confirmed E12 clear, automatic Err31 handling

The operator confirmed that v7 worked and explicitly requested automatic
clearing when Err31 is read. The 16:53:36 session provides the corresponding
evidence: welder-ready-session-20261224-165336-298529.jsonl. Its first Modbus
request was Ready (FC16 0x0002), verified by echo; the first feedback still
contained code 31. A subsequent operator clear 1 request held E12+E02 for
1.027545 s between ACKs. Code zero was first sampled 0.205057 s after the
assertion ACK, while E12 was still high. E12 release echo matched, and the
console reported result=cleared with raw feedback [0x0060,0x0900,0,0]. The
operator's confirmation and feedback establish that this specific request
worked; they do not establish a manufacturer minimum pulse width or prove
why v6's shorter request failed. Ready-first alone did not clear the existing
alarm in this run; its preventive effect on a fresh startup remains unproven.

Version 2026-12-24-auto-err31-v8 uses the confirmed nominal 1 s E12 request for
automatic handling of code 31, both at startup and during this E01-disabled
auxiliary session. Default --auto-clear-err31 is on. --startup-mode dc still
ensures the first Modbus request is E02 with the explicit current mode.

One continuous Err31 episode gets one automatic attempt. On detection,
gas/wire is cancelled, E02-only is kept for at least 0.5 s, E12 is pulsed for
1 s, then released and verified. The same I/O, inactive-output, A07 and range
checks remain; other fault codes are never automatically cleared. A persistent
31 after the attempt is held for diagnosis without a retry loop. Automatic
eligibility resets only after 2 continuous seconds of code zero, inactive
configured A06 fault input and E12 released, so a later new Err31 can receive
one new attempt. Short zero-code samples do not rearm. The 2 s filter is a
software policy, not a vendor timing requirement. Interrupted/rejected service
requests never replay after clearing. Stop cancels the current episode's
automatic attempt and keeps Ready; quit/error still attempts all flags off.

Manual clear [seconds] remains available, with 0.1-2 s limits. To turn off the
automatic behavior use --no-auto-clear-err31; --no-startup-reset is retained as
an alias, so remove that old flag from the operator command when enabling auto.
The on alias --startup-reset now also means automatic episode handling.

Fifty-eight offline tests pass, including initial and runtime Err31, service
cancellation before reset, the full 1 s pulse, sustained healthy rearming,
short clear/fault-bit samples, no repeated reset for a persistent alarm, Stop,
CLI defaults/aliases, lost ACK, output checks and no service replay. The agent
did not restart the operator's running v7 process or send hardware commands.
The v8 automatic integration awaits the operator's next run; the underlying
manual 1 s clear sequence has physical feedback and operator confirmation.
MAIN/shared decoder policies are unchanged, and this is not an arc interlock.


## Current v9: raw setpoint commissioning, no arc

The operator's 17:03:25 v8 log
welder-ready-session-20261224-170325-268887.jsonl confirms the automatic Err31
sequence succeeded: source=automatic, result=cleared, feedback [96,2304,0,0],
E12 release echo matched and E02 retained. Shutdown subsequently acknowledged
and echoed cleared command flags. This resolves the pending first automatic
run above; repeatability and communication-loss behavior remain open.

The operator now reports N08=Cre and N11=ON. The supplied Nova/Evo manual,
printed pp.51-52 / PDF pp.61-62, identifies these as current command and
separate voltage command. Their raw Modbus scaling is still unknown. The
engineer, via the operator, asks for setpoint/panel comparison before arc.

Version 2026-12-24-raw-setpoints-v9 extends the existing standalone console:
raw2 WORD / raw3 WORD write only the selected outgoing register; restore
writes the opening R2/R3 snapshot. Each request refreshes Ready first, checks
the full command image on the next cycle, and logs ACK separately from echo.
No conversion, automatic sweep or E01 command is introduced. R1 and the other
setpoint are preserved. Setpoint work requires an inactive service/reset state
and the existing healthy-feedback checks; JOB mode rejects undefined R2/R3.
Lost ACK or mismatched echo is not retried. Exit clears flags but retains the
latest setpoints; control clear and recipe match are reported separately.

sample LEFT RIGHT records operator-observed stable panel readings alongside
the verified raw pair and operator-reported N08/N11. --n08/--n11 only label
records, never change menu settings. Incoming actual voltage/current may be
zero without arc and must not be used as panel setpoint measurements.

Sixty-six offline tests pass, including selective/nonzero-base writes, mode
and other-word preservation, restore, lost ACK, mismatched echo, invalid
input, active-service/fault/JOB rejection and panel sample provenance. The
updated CLI preview passed without network access. No hardware command was
sent by the agent. Physical raw-to-panel samples and any resulting conversion
remain pending; MAIN and the shared feedback decoder are unchanged.


## Repository packaging for the nathan branch

The v9 console and its tests now live in welding_machine.ready_console,
scripts/welder_ready_console.py and tests/test_welder_ready_console.py. The
checkout-relative launcher removes the old hard-coded workspace import.
Logs default to per-user state under forge/welder rather than beside source;
an explicit --report remains available. The recorded replay fixture includes
every timestamp/raw feedback sample needed by the regression test. Original
Codex outputs remain local snapshots. No hardware process was restarted.
