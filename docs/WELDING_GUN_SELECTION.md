# Welding-gun selection

The existing weld panel has a **Welding gun** dropdown in both simulated and
physical-control sessions. The default remains **APW503 - water cooled**.
Select **APG35F - air cooled** for the corrected D6 bracket, STEP cap and new gun.
The selection shows the assembly mass, its source and tool center point (TCP).

```bash
# Existing water-cooled behavior and tuning remain the default.
.venv/bin/python scripts/control_weld.py --simulate --arm

# Start directly with the air-cooled profile; this opens no physical motors.
.venv/bin/python scripts/control_weld.py --simulate --arm --gun apg35f_air
```

The same dropdown is present when the panel is launched with the existing
explicit hardware arguments. `--gun` does not enable outputs, select hardware,
or replace the existing support/mapping requirements. No hardware was operated
to implement or test these changes.

## Switching sessions

Turn both outputs off and disable any retained arm hold before changing guns.
The selector waits for a fresh disabled, idle owner status with no queued command
or pending planning. Selection closes the current panel through its existing
shutdown path, waits for the owner thread and report, then starts a fresh process.
An unsuccessful shutdown does not start the replacement session.

The new panel starts with outputs off and no accepted plan. Geometry, caches,
planner workers and embedded preview all load the selected model before their
modules initialize. The user-supplied response-profile, optimization-solution and
starting-pose arguments stay with their gun during switching, including
`--demo-initial` and `--start-report`. An explicit report filename is
not reused. Air-cooled sessions use `build/weld/apg35f_air/sessions/` by default;
the old water-cooled report locations remain unchanged.

## Independent tool data

| Data | APW503 water cooled | APG35F air cooled |
| --- | --- | --- |
| Profile ID | `apw503_water` | `apg35f_air` |
| Bracket | Original `arm_d6_1` | Corrected `arm_d6_2` and STEP cap |
| TCP in D6, mm | `(0, -0.542140, -188.342140)` | `(-0.050000, -0.530411, -223.164004)` |
| Wire direction in D6 | `(0, -1, -1) / sqrt(2)` | `(0, -1, -1) / sqrt(2)` |
| Tool mass | Original MJCF retained | **1.75 kg**, operator physical measurement, 2026-12-07 |
| Measured response compensation | Existing explicit v7 profile retained | None; water-cooled compensation is rejected |
| Initial PID lag estimates | Original measured defaults retained | Six zero estimates, explicitly unmeasured |

The operator's measured **1.75 kg** is the total mass assigned to the selected
D6 tool body, containing all seven APG35F replacement solids. It replaces the
0.571891 kg estimate from homogeneous 6061 aluminum at 2700 kg/m3. Individual
part masses and the inertia tensor are scaled by **3.06002594845**, preserving
the existing CAD mass distribution and center of mass. Only the total mass is
measured; the part allocations, center of mass and tensor remain estimates.
The source properties are in `profile.json` and `model/tool_geometry.json`;
all five air MJCF variants use mass 1.75 kg and the same scaled tensor.

The bracket's native 42 mm flat flange face seats at D6 Z=0; the
27 mm face with enlarged bolt openings faces outward at D6 Z=-15 mm. Bracket,
cap, gun, TCP and inertia use the same corrected rigid transform.

The original `src/robot_description/mujoco/` remains byte-identical to the
water-cooled baseline. New data is outside that directory under
`src/robot_description/tool_profiles/apg35f_air/`. A complete air model is built
in `build/simulation/tool-models/` in a source checkout. Installed use defaults
to the XDG cache. Cache names include hashes of the selected model and profile;
modified cache files are rejected and changed source data creates a new cache.

The existing planner and motor state machine are reused. Water-cooled planning,
measured calibration, response JSON and TCP constants retain their original
behavior. The shared panel and planner contain small selection/routing additions.
Air-specific geometry and plan
validation live in `controls/tools/air_cooled.py` and `controls/tools/planning.py`.
`controls/tools/tracking.py` supplies a separate air tracking class: it starts
with zero lag estimates and uses the existing bounded adaptation during
preparation. Generic PID settings and guards are unchanged. The old measured
water-cooled lag values are rejected for the air controller.
Air plans carry tool/profile/model identity; the air controller rejects old-tool
plans, changed geometry and unmeasured response compensation.

The air default standby follows an explicitly selected `--mapping`: the same
authored model angles are converted with the existing calibration code into a
separate, identity-bound cache under `build/weld/apg35f_air/standby/`. Neither the
mapping nor its bounds are edited. An explicit `--initial-pose` remains unchanged
and must match the selected mapping. The archived physical v7 mapping was also
checked offline with this air pose; it gives A5 raw +23.514058 degrees for model
78 degrees. Physical startup still uses fresh measured feedback.

## Current mass verification

With the measured 1.75 kg mass, the existing air floor-scene initialization
rejects a wire/floor contact during its one-second simulated settling phase:
`Arm contact between preview_floor and collision_d6_gun_wire`. Offline planning
therefore stops before calculating an effective weld rate. The lighter CAD
model passes that same startup check. This is a simulation result, not a
physical collision observation. See the
[measured-mass review](measurements/air-cooled-tool-mass-review-2026-12-07.json).

The previous 1.694460 Hz result and fake-shaft replay below belong to the
superseded 0.571891 kg model. They do not validate the measured-mass model.
The mass update does not change gains, collision checks, torque budgets,
calibration, standby geometry or hardware qualification.

## Approved air-cooled demonstration geometry

The air profile has its own floor seam at **X=-0.460 m, Y=0**, moved 20 mm
outward from the water-cooled demonstration. Its model-angle standby is
**A1-A6 = (0, 20, -18, 0, 78, 0) degrees**, placing the tip 74.4 mm above the
floor. These model angles are converted through the unchanged encoder mapping;
they are not raw shaft commands. Physical sessions still start from measured
feedback, never from an assumed demonstration pose.

For the previous 0.571891 kg model, at the default 5 degrees/s preparation speed,
the checked preparation took 7.149 s including home and minimum settling. The full home, approach and
six-cycle weave passed both strict simulation and physical-controller planning
policies. The latter plan was also rechecked with strict geometry offline.
The actual air controller with simulated shafts reached ready in 7.22 s,
continued through a complete repeated-weld block and held its target on pause.
Minimum planned wire-tip floor clearance was approximately 2.0 mm.

Requested weave settings are 20 mm full width, 2 Hz and 12 mm/s. The air-only
allocation described below produced **1.694460 Hz and 10.166761 mm/s** with the
previous 0.571891 kg model. The panel and plan report the effective rates.
No joint limits, encoder calibration,
torque budgets, speed/current trips or collision policy were changed. This is
offline validation; air-tool dynamics and tracking remain unmeasured on hardware.

## Comparison with the previous controller

The [Dec 7 offline review](measurements/air-cooled-tool-review-2026-12-07.json)
records the previous 0.571891 kg model identity, matched comparison and
verification scope; its numerical results are retained as historical evidence.

The archived physical v7 plan used 1.729910 Hz. Re-running the unchanged water
planner reproduces 1.729907 Hz. Both use the same 20 mm stroke, dwell waveform,
planner, native mode-2 controller and 2% retiming margin. The previous v7 response
compensation improves measured tracking; it is not the source of that nominal
frequency and cannot be transferred to a different gun without new measurements.

The first air result, 0.819737 Hz, came from the legacy acceleration allocation.
That allocation gives all six axes acceleration in fixed rated-speed proportions.
The new payload estimate loads A5 more heavily, reducing a common allocation even
though A5 moves little in the actual weave. The old MJCF modeled the tool as
0.197009 kg; the physical v7 record's 1.96 kg payload was separate response
metadata. The earlier air model's 0.571891 kg homogeneous-aluminum estimate has
now been replaced by the operator's 1.75 kg measurement.

`controls/tools/air_dynamics.py` keeps the same sampled absolute reduced-inertia
matrix and reserves half of the same remaining static torque. It allocates the
six-axis acceleration box in proportion to the requested path's exact peak
accelerations, with a 1 degree/s2 positive allocation weight floor. Every row
still satisfies `M_abs @ radians(acceleration_caps) <= (torque_budget - bias)/2`.
The runtime constrains the total shaped commands, including PID correction, to
this box. Preparation retains its original allocation and limits. Water-cooled
planning returns the original allocation unchanged.

With the previous CAD mass, full plans passed under both strict simulation and
physical-control policies, including the archived v7 mapping. PID fake-shaft replay also passed at fixed and
irregular tick intervals, through continuous repeat and Pause. The existing
CMA-ES engine and historical numerical seeds were rechecked; none beat the new
default air path. Historical solution fingerprints were not rewritten.

The old water-cooled seam and standby are unchanged. The separate air defaults
address the kinematic bound and clearance issues caused by applying those
water-cooled defaults to the longer tool; simulated settling with the updated
mass is the current blocker described above.

The saved wall poses also need adjustment for this longer gun: flat-wall wire
overlap is 10.485 mm; curved/bumpy overlap reaches 12.632 mm. Static inspection
does not qualify those poses for dynamics.

CLI model selection is also available for the standalone weave, accuracy
analysis, optimization and saved-plan rendering entry points:

```bash
.venv/bin/python scripts/preview_weave.py --gun apg35f_air --help
.venv/bin/python scripts/analyze_weld_accuracy.py --gun apg35f_air --help
.venv/bin/python scripts/optimize_weld.py --gun apg35f_air --help
.venv/bin/python scripts/render_weld.py --gun apg35f_air --help
.venv/bin/python scripts/control_weld.py --gun apg35f_air --audit --arm --profile weld
```

The last command is an offline audit of the selected model and standby.
Historical water-cooled results remain associated with their old model
fingerprint; changing a gun selection never qualifies old compensation for the
new gun.
