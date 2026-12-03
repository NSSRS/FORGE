# ROS motor control: cross-layer arm/motor TODOs

Start with [cross-layer registry](../../docs/ARM_LAYER_TODOS.md) and
[base API contract](../../docs/ARM_BASE_LAYER.md). Relevant stable IDs: **SAFETY-01, ROS-02, CAL-01**.

[**SAFETY-01**](../../docs/ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration)
tracks shared safety delivery/startup and the remaining motor-disable interfaces.
The Dec 3 ROS stop/reconnect handlers are implemented and tested offline.
**The broader ROS-02 production lifecycle remains deferred from Nov 26.**

Cached telemetry for both Damiao and ENCOS is implemented; see
[ROS topics, ages and diagnostics](../../docs/MOTOR_TELEMETRY.md).
Current ROS MIT mode is not validated by the position-velocity bench.

Update the central entries with implementation/test evidence; do not duplicate
independent completion status here. Hardware acceptance is separate from unit tests.

The single-joint position port and keyboard pipeline now exist; see
[ARM_POSITION_JOG.md](../../docs/ARM_POSITION_JOG.md). Preserve its explicit
per-selection authorization, key-release stop and fault behavior when adding new adapters.
