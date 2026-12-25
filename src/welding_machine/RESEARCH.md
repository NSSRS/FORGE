# Megmeet connection research — 2026-12-24

**Dec 25 update:** the operator completed no-arc panel measurements in DC,
Cre/OFF synergic mode. See the
[debugging and coefficient handoff](COMMISSIONING_2026-12-25.md) for measured
ranges, coefficients and evidence. Earlier claims of unmeasured scaling or
deferred P46 below describe the prior investigation. The next task is arc
testing preparation; actual arc output and stop behavior remain unqualified.

The operator identified the power-source family as Megmeet Artsen EVO and
supplied outgoing E01-E64 and incoming A01-A64 tables. Physical read-only
identification established HMS Anybus CompactCom 40 Ethernet Modbus-TCP,
revision 1.16.01, at 192.168.9.9:502. Unit 255 worked for FC43/14, FC03 and FC04.
The fault byte decoded as 31 and the operator confirmed panel Err31. See
[the detailed evidence and limitations](STATUS.md). The operator subsequently
specified EVO500HP(R) and supplied the Nova/Evo V1.0 full manual. Welder
firmware, current recipe, wiring and full installed application mapping remain
unconfirmed. The earlier archive describes generic libmodbus transport source.

## Operator-supplied full manual

`Artsen Nova Evo系列焊接电源用户手册_V1.0.pdf` directly confirms Err31 (robot
host not ready), Err28 (external communication abnormal) and Err27 (external
communication disconnected): printed p.66/PDF p.76. Its p.65/PDF p.75 says
resetting robot Ready first initiates crater/end-weld processing. The supplier
engineer's continuous-Ready requirement is recorded in STATUS.md.

Evo requires a custom robot version (p.57/PDF p.67); P46 queries support, P05
activates robot communication, and P02's standard Evo restriction must not be
ignored. These checks were initially deferred; the operator confirmed
P02=DF and P46=DF on Dec 25, while P05 readout remains unrecorded. The manual's A28
feeder-normal definition belongs to its explicitly DeviceNet-scoped table;
the installed Modbus map, units and cyclic-write requirements remain separate.
N06 is welder-ready output inversion, not outgoing E02 polarity. See STATUS.md
for the page references and the prepared, offline-tested E01-disabled console.

## Latest commissioning interpretation

The supplied A06 row does not specify the effective level. Panel Clear with
E02 held changed code 31 to zero while A06 stayed high; the operator reported
numeric panel values and then confirmed physical forward wire under the v5
console's explicit --fault-active-level 0 configuration. This does not establish
N06 mapping, general fault semantics or permission to start an arc.

Manual p.26/PDF p.36 describes panel Clear, and E12 is fault reset in the
operator's Modbus map as well as the manual's DeviceNet table. The repeated
exit/E02-off -> next-start Err31 -> manual Clear sequence supports investigating
a latched startup alarm. The v6 console prepares a single E12 pulse after stable
Ready, with release echo and code-zero verification. The operator's v6
0.206 s E12 attempt did not clear 31. The engineer then emphasized Ready as the
first command: v7 supports an explicit --startup-mode for a write-first order
and a separate operator clear command. Anybus's Modbus-request activation makes
the old read-first order a hypothesis to test; it is not a proven root cause.
The v7 16:53:36 operator run subsequently confirmed successful clear 1:
the E12 ACK interval was 1.0275 s, code zero was sampled during the pulse,
and release echo matched. Ready-first alone had left the existing code 31.
The operator requested v8 automatic Err31 handling using this successful
sequence. No minimum pulse time or root cause of the failed short pulse can
be inferred from these two runs. See STATUS.md for timing and policy limits.

## What the public documents establish

- Megmeet offers several robot communication options, including RS-485, CAN
  families and EtherNet/IP. The brand and an RJ45-shaped connector therefore
  do not by themselves identify a Modbus TCP endpoint. See
  [Megmeet robot interfaces](https://www.megmeet-welding.com/products/robotic-welding-machines).
- Megmeet's Artsen Plus/Pro Kawasaki **EtherNet/IP** guide, page 24, uses
  full-range 0–65535 conversions, with 0–550 A, 10–50 V and -30..+30 correction
  endpoints. Its mode enumeration also differs from the supplied table.
  This proves that literal units cannot be assumed from the brand; those
  equations and menu presets are not adopted for the user's unidentified
  Modbus interface. See [manufacturer guide](https://www.megmeet-welding.com/uploadfiles/2022/03/20220303115128294.pdf).
- FAIRINO's Megmeet integration example uses a Modbus TCP gateway and control
  addresses 900–908 with feedback at 920–928. It explicitly makes the mapping
  model/gateway dependent. These are example addresses, not defaults for FORGE.
  See [gateway integration](https://support.fairino.us/portal/en/kb/articles/integrating-fairino-cobot-with-megmeet).

The public material alone does **not** establish installation settings.
The physical TCP read observations above establish only the tested endpoint,
unit and read functions; they do not verify command actions, outgoing scaling
or physical output shutdown on communication loss. Unrelated Megmeet PLC, temperature-controller and
WepeX microwave-supply settings must not be borrowed for this welder.

## Identify the actual connection

Record or photograph the welding power source's model plate and the separate
communication module/box label, connector labels and its wiring. Also record
its communication menu/configuration and the selected N08/N11 values.
Use the [official manuals directory](https://www.megmeet-welding.com/welding-materials-download/inter-robot-communication)
for the matching interface, or obtain its exact Modbus map from the supplier.

For a documented RTU/RS-485 interface the path is:
`FORGE host -> isolated USB/RS-485 adapter -> documented welder RS-485 pins`.
The host's serial settings must match the configured device. The local adapter
can be listed without opening it:

```bash
.venv/bin/python -m serial.tools.list_ports -v
```

For documented Modbus TCP the path is:
`FORGE host Ethernet -> welder TCP module or protocol-converting gateway`.
Use the configured IP/port and required unit ID. Port 502 is the usual Modbus
TCP port, not evidence that this machine has that interface. EtherNet/IP is a
different protocol; a generic Ethernet cable cannot convert it.

First compare a documented read with the welder display while the arc is
inhibited. Then test the matching all-command-flags-off write. Confirm the
command bit order and raw setpoint interpretation against the panel before
action commands. Record acknowledgement, raw readback, physical observation
and communication-loss behavior separately. The duplicate outgoing table
does not supply arc-stable, fault, ready or actual-current feedback addresses.

Standard request/response mechanics and serialization are implemented through
the existing [PyModbus client](https://pymodbus.readthedocs.io/en/v3.16.2/source/client.html).
The tested environment uses PyModbus 3.16.3 within the existing `~=3.16.2` pin.


## Dec 24 setpoint measurement scope

The four supplied sources are indexed in [MANUALS.md](MANUALS.md) and
archived privately outside the public checkout. V10 now implements the
measured affine fitting and inverse conversion in [LINEARIZATION.md](LINEARIZATION.md);
the remaining installed-machine measurement scope below is unchanged.


The operator confirms N08=Cre and N11=ON (manual printed pp.51-52), so the
outgoing raw R2/R3 represent current/separate voltage commands. This identifies
the quantities, not their numeric encoding. The supplier's report of a
non-1:1 panel mapping motivates measurements; it does not specify coefficients.
Use stable panel setpoint readings at multiple raw values, vary one axis at
a time and check for clamping/quantization before fitting an affine mapping.
No-arc incoming R2/R3 report actual output, commonly zero, and are not the
required panel setpoint observations. Analog 0-10 V curves from the manual
must not be silently substituted for this installed Modbus mapping.
