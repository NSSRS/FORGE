# Welding machine open work

The simulated MAIN 2.0 lifecycle and interface are implemented; see
[the workflow](../../docs/MAIN_2.md). Remaining work below concerns the actual
machine, its feedback adapter and independent stop behavior.

- **WELDER-01:** qualify the installed EVO500HP(R) firmware/interface, wiring
  and full command mapping. TCP identity, unit-255 reads, E02 ACK/echo and the
  31-to-28 feedback transition are recorded in [STATUS.md](STATUS.md). The
  operator confirmed wire-wheel rotation and forward movement in the v5
  continuous-Ready session; do not repeat that as an unresolved test. Qualify
  remaining outputs and repeatability/loss-of-communication behavior. v7's
  manual clear 1 succeeded with operator confirmation and code-zero feedback.
  v8's first automatic clear succeeded in the 17:03:25 operator log. Qualify
  repeatability and confirm reset timing before broader integration.
  First-request Ready did not clear an existing 31 by itself; its preventive
  effect remains unproven. Panel P46/P05 checks remain deferred.
  Verify command PDU base, E01 bit order and write behavior with the installed
  interface documentation. See [research](RESEARCH.md) and [command test](COMMANDS.md).
- Measure registers 2/3 scaling with the retained raw2/raw3/sample commands.
  N08=Cre and N11=ON are operator-confirmed. The v10 fitting/conversion
  software is implemented; collect actual panel samples, create the
  setup-specific profile and verify independent intermediate A/V targets
  using [LINEARIZATION.md](LINEARIZATION.md). No machine coefficients
  or physical output qualification are supplied by offline tests. The
  supplied incoming A01-A64 map is decoded read-only. Reconcile A28: the
  supplied Modbus table reserves it, whereas the full manual's DeviceNet table
  calls it feeder normal. Qualify the installed meaning before using it as an
  interlock; qualify A06 effective level/N06 relationship and raw fault-code
  validity. The console normal-high choice is observational, not a vendor
  confirmation or MAIN interlock qualification.
  Keep raw words until the conversion is established. Do not borrow settings
  from an unrelated Megmeet PLC, EtherNet/IP module or gateway.
- Record the operator's read, all-flags-off write and subsequent command tests,
  including acknowledgement versus physical observation. Establish reset/hold
  timing and stop/communication-loss behavior before arc/interlock integration.
- Connect the existing `WeldController.gun_stop` hook through the verified gun
  owner only after those checks. Keep `gun_stop=None` in the Main Program until
  then. Do not treat a write acknowledgement or command echo as physical arc-off.
