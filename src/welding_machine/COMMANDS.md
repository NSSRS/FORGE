# Welder command-register test

**Dec 25 current context:** the operator now uses DC, N08=Cre, N11=OFF.
The completed panel-coefficient results and debugging history are in
[COMMISSIONING_2026-12-25.md](COMMISSIONING_2026-12-25.md). R3 is signed
correction percent in this mode. Raw commands were measured and an offline
preview was saved; the existing A/V loader and `volts` / `set A V` do not
become percent commands. Use truthful N11=OFF metadata on a future session.
The Ready console remains E01-disabled. The separate
[`scripts/welder_arc_test.py` procedure](ARC_TEST.md) now supplies measured
signed-percent conversion and explicit arm/start/stop. V7 defaults to at most
five total initial no-arc attempts (`--start-attempts 5 --retry-delay 1`),
without restarting after arc loss, Stop or faults. V6 arc establishment
is recorded in [the successful baseline](ARC_SUCCESS_2026-12-25.md). Do not use the generic one-shot writer below
as a substitute for the cyclic arc commissioning owner.

The implementation is in `src/welding_machine/`: `client.py` owns RTU/TCP,
`registers.py` encodes the operator's December 24 E01–E64 table, and
`write_cli.py` provides a standalone commissioning command. The thin entry is
`scripts/write_welder.py`. The existing `scripts/read_welder.py` remains read-only.

The original two tables duplicated the outgoing map. The operator later
identified Artsen EVO and supplied the incoming A01-A64 table; read-only TCP
identification and feedback have now been observed. See [current evidence and
feedback decoding](STATUS.md). The complete installed command mapping,
recipe and physical stop behavior still require verification. The Dec 25
panel mapping is measured only for its recorded Cre/OFF setup.
See [manufacturer research and connection identification](RESEARCH.md).

## Implemented layout

This profile interprets E01 as bit 0 (the least-significant bit). That convention
and the address must be checked against the installed interface. The caller
always supplies `--address`, the actual zero-based PDU offset of send register 0.
An offset in a gateway's process image need not equal its Modbus address.

| Send register | Field | Encoding |
| --- | --- | --- |
| 0 | E01 weld start | bit 0, mask `0x0001` |
| 0 | E02 robot ready | bit 1, mask `0x0002` |
| 0 | E03–E05 working mode | bits 2–4: `dc=0`, `pulse=1`, `job=2`, `intermittent=3` |
| 0 | E09 gas test | bit 8, `0x0100` |
| 0 | E10 inch wire forward | bit 9, `0x0200` |
| 0 | E11 retract wire | bit 10, `0x0400` |
| 0 | E12 power-source fault reset | bit 11, `0x0800` |
| 0 | E13 touch-sense enable | bit 12, `0x1000` |
| 0 | E06–E08, E14–E16 | reserved, written zero |
| 1 | Normal/monitor mode | reserved, written zero when sending a full normal block |
| 1 | JOB mode | JOB 0–30 in the low byte; high byte zero |
| 2 | Current / wire-feed setpoint | explicit raw unsigned 16-bit word |
| 3 | Voltage / voltage-correction setpoint | explicit raw unsigned 16-bit word |

The supplied table describes N08=Cre as 30–500 A and N08=Spd as 12–280 in
0.1 m/min units. It describes N11 separate voltage as 120–450 in 0.1 V units,
and synergic correction as 0–60 shifted to -30..+30%. It also says the input is
0–65535. **These descriptions do not settle whether the interface uses literal
engineering-unit words or full-range scaling.** No physical conversion or
clamping is silently applied by the generic raw writer. The Dec 25 measured
Cre/OFF application mapping is documented separately; it is not inferred
from these ambiguous table descriptions. N08/N11 must be checked at the welder; this map
does not define registers for changing those menu settings.

Supplying neither raw setpoint writes only register 0. Supplying both writes
registers 0–3, including reserved register 1 as zero. `--mode job --job N`
writes only registers 0–1; JOB mode rejects raw setpoints because its registers
2/3 were not defined. `--mode job` alone can clear/control register 0 without
changing the selected JOB. Unknown modes, invalid values, conflicting wire
directions and address overflow are rejected before I/O.

## Preview first

These commands open no serial/network connection:

```bash
cd /home/forge2/forge2_ws
.venv/bin/python scripts/write_welder.py preview \
  --address 0 --mode dc --primary-raw 30 --secondary-raw 120
.venv/bin/python scripts/write_welder.py preview \
  --address 0 --mode job --job 7
```

They produce `[0, 0, 30, 120]` and `[8, 7]`, respectively. Address 0 and these
values are encoding examples, not verified settings for the installed machine.
Even with `rtu` or `tcp`, omitting `--execute` prints a preview without creating
a client. Add `--report PATH` to save JSON to a new file. Existing files are
never overwritten, and an unwritable report prevents sending.

## Physical communication test

First identify the actual welder and communication box. Use their settings for
the variables below; no factory defaults are assumed. Commission with arc
inhibited using the machine's documented procedure. Start with the read-only
probe at a documented readable address, then an all-command-flags-off write.
The selected mode is still written, so use the intended current mode.

For Modbus RTU:

```bash
.venv/bin/python scripts/write_welder.py rtu \
  --port "$WELDER_SERIAL_PORT" --baudrate "$WELDER_BAUD" \
  --parity "$WELDER_PARITY" --stopbits "$WELDER_STOP_BITS" \
  --unit "$WELDER_UNIT" --address "$WELDER_TX_BASE" --mode "$WELDER_MODE" \
  --execute --report "$WELDER_REPORT"
```

For native Modbus TCP or a protocol-converting gateway:

```bash
.venv/bin/python scripts/write_welder.py tcp \
  --host "$WELDER_HOST" --tcp-port "$WELDER_TCP_PORT" \
  --unit "$WELDER_UNIT" --address "$WELDER_TX_BASE" --mode "$WELDER_MODE" \
  --execute --report "$WELDER_REPORT"
```

Use one client per serial bus. Do not point this at the MC02, radio or IMU port.
EtherNet/IP, raw serial-over-IP and the vendor ACRN UART relay are not Modbus TCP.
The first all-flags-off write does not change setpoint/JOB registers. JSON
`result: acknowledged` means a valid protocol acknowledgement, not proof of
welder readiness, arc state or physical stop.

Default writes use FC16 (write multiple holding registers), even for one word.
If the interface documents FC06 for register 0, explicitly add
`--single-register`. It is rejected for multiword images. There is no automatic
function fallback or write retry. The client validates response unit, function,
address and echoed value/count. A Modbus device exception is reported separately
from an uncertain write whose acknowledgement was lost or malformed.

If the command image is documented as readable, add `--readback` to compare it
with FC03. This reads the **send registers**, not incoming arc/fault feedback.
Self-clearing commands, clamping or an unsupported read can cause a mismatch;
the report retains the values. A failed or mismatched readback exits nonzero.

## Optional action tests

After the map and connection are confirmed, flags are explicit: `--gas-test`,
`--wire-forward`, `--wire-reverse`, `--fault-reset`, `--touch-sense`,
`--robot-ready`, `--weld-start`. The tester requires `--robot-ready` for start
and `--hold-seconds` (greater than zero, at most 60) for any action bit.
For example, preview a half-second gas command and its clear request:

```bash
.venv/bin/python scripts/write_welder.py preview \
  --address 0 --mode dc --gas-test --hold-seconds 0.5
```

The tester sends once, waits after acknowledgement, then requests all action
and robot-ready flags cleared while retaining the selected mode. It also
attempts that distinct clear request on Ctrl+C or an uncertain initial write;
it never replays an uncertain start. The clear attempt and its failure are
recorded. A transport timeout can extend the interval, and loss of power/link
can prevent clearing. This is not a hardware stop or a bounded physical arc
duration. No keepalive frequency, reset pulse duration or connection-loss stop
behavior has been inferred from the table. `--robot-ready` alone is a persistent
one-shot setting; send a control word with no flags to clear it.

This standalone client is not connected to Main Program motion or its
`gun_stop` hook. That hook remains visibly unconfigured until physical stop,
feedback and interlock behavior are established.

## Python API and offline checks

```python
from welding_machine import ControlWord, SendImage, WorkMode

image = SendImage(ControlWord(WorkMode.JOB), job=7)
words = image.words  # (8, 7), no connection
# With an explicitly configured existing WelderClient:
# client.write_registers(confirmed_base_address, words)
```

One synchronous client owns its connection; serialize its calls. Closing a
generic client closes the transport and does not clear device registers.

```bash
PYTHONPATH=tests .venv/bin/python -m unittest \
  test_welding_machine test_welder_commands -v
```

The tests cover each bit/mode, reserved fields, JOB, raw bounds, exact TCP/RTU
frames, CRC errors, write echo validation, device errors, no retries, preview
isolation, report protection, optional readback and clear attempts on success,
interruption and failure. They use loopback TCP and pseudo-terminals only.


## Standalone continuous-Ready setpoint commissioning (v9)

The current v11 console keeps E02 refreshing during A07=0/all-zero feedback
or Err28, provided transport acknowledgements, command echo and timing remain
valid. It stays in Ready-only diagnosis and blocks gas/wire, setpoints, samples
and reset until the required feedback is available. It does not reset Err28.
Err31 automatic clear additionally requires A07 ready. Cancelled actions never
resume automatically. Keep the console open while observing the panel; normal
exit clears E02. See [current status](STATUS.md#current-v11-continuous-ready-during-communication-diagnosis).

This raw commissioning workflow remains supported in v11. Version 10 added
offers [measured A/V linearization](LINEARIZATION.md) using an explicit
calibration profile. E01 remains unavailable in this console.


This operator-run console remains separate from MAIN and exposes no E01
command. It retains v8 automatic Err31 recovery. The following is the
historical separate-mode N08=Cre / N11=ON example, not the active synergic
configuration. Do not restart a live owner just to follow this example:

```bash
.venv/bin/python scripts/welder_ready_console.py \
  --host 192.168.9.9 --tcp-port 502 --unit 255 \
  --control-address 0 --feedback-address 0 \
  --fault-active-level 0 --startup-mode dc \
  --auto-clear-err31 --n08 cre --n11 on --execute
```

The following small-raw discovery sequence is retained as the historical
separate-mode procedure; the Dec 25 measured setup does not need it repeated.
Return the panel to the current/voltage setpoint display, with A/V indicators.
After Ready and any automatic Err31 clear, enter raw2 100. Wait for
setpoint_verified and a stable panel reading; record both displayed numbers.
Then enter raw3 240 and record both again. These are raw test words, not an
assertion of 100 A / 24.0 V. More points will be chosen from the observations.
Use sample LEFT RIGHT with the actual panel numbers to save each pair in the
session JSONL. Do not enter example or inferred numbers as measurements.

raw2/raw3 accept decimal or 0x hex unsigned 16-bit words. Only the selected
register is written. restore returns both setpoints to their opening values.
Exit clears control flags but does not restore setpoints; use restore before
exit if restoration is wanted. setpoint_verified confirms a register echo,
not a physical output or a matching panel display. This is setpoint encoding
measurement without arc, not calibrated welding-output validation.


The maintained implementation is ready_console.py in this package; the script
is a checkout-relative launcher. Run it from the repository root. Default
session logs use $XDG_STATE_HOME/forge/welder, or ~/.local/state/forge/welder
when XDG_STATE_HOME is absent or relative. --report PATH selects an explicit
new report. Logs stay outside the source checkout. The original Dec 24 Codex
output script remains an operator snapshot, not the repository entry point.
