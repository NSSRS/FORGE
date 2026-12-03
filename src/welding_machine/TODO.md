# Welding machine open work

- **WELDER-01:** obtain the exact machine model, firmware, connector pinout,
  transport settings, unit ID and register-map revision. Use the
  [bring-up procedure](README.md) to verify a documented status point against
  the machine panel and record the observed raw and scaled values.
- Under **WELDER-01**, connect the prepared `WeldController.gun_stop` hook to
  the verified arc/trigger stop interface. Keep `gun_stop=None` until the
  operator supplies the make/model and relay/trigger/Modbus details; do not
  infer pins, register addresses or process names. Define bounded, idempotent
  stop/failure handling through the existing gun owner.
- Add named status fields and commands once their units, word order, permitted
  values and readback are documented. Test command and stop failures against a
  simulated endpoint before separate physical arc-off, interlock and
  communication-loss commissioning. Motion cancellation is already implemented
  by [the software E-stop](../../docs/EMERGENCY_STOP.md).
