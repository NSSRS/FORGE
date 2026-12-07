# Teleoperation: open work

- [**SAFETY-01**](../../docs/ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration): measure the blank SA/SD safety channels and verify operator input/reconnect behavior.

Use the [consolidated registry](../../docs/ARM_LAYER_TODOS.md).

- **ROS-02 (deferred by the operator on Nov 26):** connect teleoperation to the production lifecycle and shared
  BASE-07 stop/recovery behavior.
- **SPEED-01:** broader manual-jog investigation is deferred; the selected
  holding/teaching speeds are already implemented.
- [**SIGNAL-01**](../../docs/ARM_LAYER_TODOS.md#signal-01--arm-signal-light-wiring-and-testing)
  tracks the selected 3.3 V Haikui MOS module: output-terminal checks, H-trigger
  wiring, operator sketch upload and physical RGB/timeout verification. The
  standalone USB test is prepared; buzzer control remains unassigned.

Preserve fresh intent, input deadlines, cancellation during enable, recovery
staying disarmed and the existing release/hold behavior. GUI telemetry must not
create another owner or command heartbeat.
