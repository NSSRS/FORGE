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
tracks the observed simulated startup wire/floor contact and required reruns;
see the measured-mass review in the package guide. Saved native wall poses still
overlap the longer gun and need separate posing before dynamic use.

The reference captures, return round and A5 visual comparison are already
recorded. Only investigate a new discrepancy or needed range; do not repeat
those rounds. Support/stop evidence belongs to BASE-07, deployment identity to
BASE-06. Existing unknown fields and production flags remain unchanged.
