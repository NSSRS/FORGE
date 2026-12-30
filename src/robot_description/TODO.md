# Robot description and calibration: open work

Use the [consolidated registry](../../docs/ARM_LAYER_TODOS.md) for status and
[current handoff](../../docs/ARM_SESSION_HANDOFF.md) for measured evidence.

- **CAL-01:** finish independent angle/branch validation and the versioned map
  required by the next operating range or ROS coordinate adapter.
- **LOAD-01 / FEEDBACK-01:** future mass/inertia and sensor-frame work when those
  features are selected, not another current motor-test sequence.

Separate APW503/APG35F tool profiles, corrected air mounting/cap/TCP and the
approved floor demonstration are implemented; see the [package guide](README.md).
The air mass is measured at 1.75 kg; its mass distribution and inertia remain
CAD-based estimates. [**TOOL-01**](../../docs/ARM_LAYER_TODOS.md#tool-01--air-tool-startup-with-measured-mass)
tracks offline feasibility and above-rated duty. Saved native wall poses still
overlap the longer gun and need separate posing before dynamic use.

The reference captures, return round and A5 visual comparison are already
recorded. Only investigate a new discrepancy or needed range; do not repeat
those rounds. Support/stop evidence belongs to BASE-07, deployment identity to
BASE-06. Existing unknown fields and production flags remain unchanged.

## December 29 selected work

See the [central TODO registry](../../docs/ARM_LAYER_TODOS.md) for status and acceptance.

- RECOVERY-02 / SPATTER-01: latest electronics CAD clearance overlay; finish 50 mm support assembly registration before physical qualification.
- SEAM-02: final shared camera/IMU bracket at pla_7_2 and the main CF tube;
  [mounting-space drawing and coordinates](../../docs/design/camera_imu_mount/README.md)
  are saved for the operator's design. Recheck actual plugs, cables, screws,
  swept clearance and payload before updating the production model.
- IMU-01: final rigid seat, physical installation and measured sensor-to-chassis
  mount/TF remain deferred; connections exist and the shared mounting area
  is selected. Proposal coordinates must not become calibrated TF.
