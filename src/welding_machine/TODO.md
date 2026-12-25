# Welding machine open work

The Dec 25 panel-coefficient measurements and first arc establishment are
complete for the recorded Cre/OFF setup. Preserve the successful V6 baseline
in [ARC_SUCCESS_2026-12-25.md](ARC_SUCCESS_2026-12-25.md);
see [the handoff](COMMISSIONING_2026-12-25.md). Do not list that completed
sampling sequence or the confirmed wire-feed motion as unfinished work.
The tasks below are preparation/qualification, not an instruction to send E01.

- **WELDER-RETRY-01:** qualify the requested V7 bounded initial-ignition
  sequence on site. Software is implemented and 228 offline tests pass;
  up to five total attempts, per-attempt 15/15/15 s limits, Ready retained,
  full echo plus 0.3 s inactive feedback and an additional 1 s before retry.
  Any A01/nonzero raw current, established-arc loss, Stop, fault or I/O/echo
  error prevents further automatic attempts. Preserve the separate V6
  successful archive; do not label V7 retry behavior physically validated.
- **WELDER-ARC-STABILITY-01:** qualify repeatability and investigate the separate
  15:51:34 `arc_feedback_lost` trial. First ignition is complete: 15:49:53 and
  15:52:02 show A01+A03, nonzero raw current, manual Stop and inactive feedback.
  The user attributes earlier no-arc behavior to wire not contacting the
  workpiece, then reports success after contact. Preserve V6 at 200 A/0%,
  cyclic `[3,0,23847,32768]` and 15/15/15 s deadlines; these short successful
  trials did not exercise the full 15 s window. Do not repeat first ignition
  or independent inch-wire checks as though they were never achieved. Record
  remaining same-page C03/wire grade only when needed for reproducible recipes.
- **WELDER-01:** finish installed firmware/interface, wiring and command-map
  qualification. TCP identity, unit-255 reads, continuous E02 behavior and
  the panel measurements are recorded in [STATUS.md](STATUS.md). P02/P46=DF
  are confirmed; P05 readout and remaining firmware details are not. Confirm
  E01/start/stop semantics for the installed interface, plus repeatability
  and loss-of-communication behavior. Panel Clear resolved the operator's
  Err28 episode; its underlying cause is not proven. E12's roughly one-second
  Err31 reset succeeded, but reset repeatability and minimum timing remain
  separate questions. See [research](RESEARCH.md) and [commands](COMMANDS.md).
- **WELDER-FEEDBACK-01:** qualify actual arc/fault/stop feedback and independent
  physical stopping for the proposed arc owner. Reconcile Modbus A28 (reserved
  in the supplied map) with the DeviceNet manual's feeder-normal description.
  Confirm A06 effective level/N06 relationship and raw fault-code validity.
  The console's observed normal-high A06 and its auxiliary Ready policy are
  not a qualified arc-permission interlock; ACK/readback do not prove arc-off.
  Reconcile input voltage encoding with the installed firmware: the first
  start's raw 32899 converts to an implausible 3289.9 V under the supplied
  table. Do not substitute the outgoing setpoint coefficient or guess a scale.
- **WELDER-START-SETPOINT-01:** implement production setpoint delivery at each
  explicit arc startup, per the engineer's instruction relayed by the user.
  The standalone V6/V7 sends setpoints with E01 on every active cycle at
  the user's request. Qualify that behavior before production integration.
  In Cre/OFF, R3 is signed correction, not volts.
- **WELDER-INTEGRATION-01:** connect `WeldController.gun_stop` only through a
  physically qualified gun owner after the preceding checks. Keep the Main
  Program's `gun_stop=None` until then. Arm/chassis motion integration remains
  separate from standalone arc commissioning.
