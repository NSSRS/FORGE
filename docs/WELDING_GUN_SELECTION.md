# Welding-gun selection

The main program defaults to **APG35F - air cooled** in simulation and physical
control. The arm mirror and weld command-line tools use the same selection.
Choose **APW503 - water cooled** in the dropdown or pass `--gun apw503_water`
for the corrected 1.96 kg water model. Recalculate any old water plans.
The selection shows the assembly mass, its source and tool center point (TCP).

```bash
# Air-cooled default, simulated motors only.
.venv/bin/python scripts/main_program.py --simulate --arm

# Original water-cooled tool, simulated motors only.
.venv/bin/python scripts/main_program.py --simulate --arm --gun apw503_water
```

The same dropdown is present when the panel is launched with the existing
explicit hardware arguments. `--gun` does not enable outputs, select hardware,
or replace the existing support/mapping requirements. No hardware was operated
to implement or test these changes.

## Switching sessions

In Main 3 wall mode, choose **Standby / deselect outputs** in **Wall motion**.
This stops feed, clears queued WASD intent, deselects both outputs and invalidates
the plan. It preserves any retained arm hold; use **Disable arm torque** explicitly
before changing guns. In standard mode, turn both output checkboxes off and
disable any retained arm hold. The dropdown hint identifies these controls.
The selector waits for a fresh disabled, idle owner status with no queued command
or pending planning. Selection closes the current panel through its existing
shutdown path, waits for the owner thread and report, then starts a fresh process.
An unsuccessful shutdown does not start the replacement session.

The new panel starts with outputs off and no accepted plan. Geometry, caches,
planner workers and embedded preview all load the selected model before their
modules initialize. The user-supplied response-profile, optimization-solution and
starting-pose arguments stay with their gun during switching, including
`--demo-initial` and `--start-report`. The mounted-recovery report and mount case
also stay with their gun: APW503 opens its own ordinary session; returning to
APG35F restores the selected mounted case. No air-only mounted model or saved
plan is applied to the water-cooled tool. An explicit report filename is not
reused. All new sessions use per-user `forge/main3/<tool>/sessions/` state storage.
The dropdown commits a user selection, not a programmatic index update.
Loading the replacement model and preview can take several seconds.

Exports use the journal name (`<session>.motors.csv` and `<session>.torque-summary.json`), so different reports in one directory do not collide. Existing exports remain unchanged; exporting the same session twice still refuses overwrite.

## Independent tool data

| Data | APW503 water cooled | APG35F air cooled |
| --- | --- | --- |
| Profile ID | `apw503_water` | `apg35f_air` |
| Bracket | Original `arm_d6_1` | Corrected `arm_d6_2` and STEP cap |
| TCP in D6, mm | `(0, -0.542140, -188.342140)` | `(-0.050000, -0.530411, -223.164004)` |
| Wire direction in D6 | `(0, -1, -1) / sqrt(2)` | `(0, -1, -1) / sqrt(2)` |
| Recorded physical load | Approximately **1.96 kg** for the v7 end effector | **1.75 kg** measured assembly, 2026-12-07 |
| D6 mass in the active model | **1.96 kg** | **1.75 kg** |
| Measured response compensation | Archived v7 applies only to the old scene and timing | None |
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

The water profile assigns the operator-reported **1.96 kg** to the entire D6
assembly in all five model variants. It scales the CAD inertia tensor by
`1.96 / 0.197009` about the original CAD center of mass. The center and tensor
are estimates. The original 0.197009 kg MJCF in `src/robot_description/mujoco/`
is preserved for archival analysis. The new model has a different identity and
rejects the old v7 response. For offline analysis of an original v7 journal,
set `FORGE_MODEL_DIR="$PWD/src/robot_description/mujoco"` for the analysis
command only and omit `--gun`.

Each selected model is built in `build/simulation/tool-models/` in a source checkout. Installed use defaults
to the XDG cache. Cache names include hashes of the selected model and profile;
modified cache files are rejected and changed source data creates a new cache.

Both tools use the existing planner and motor state machine. The water TCP,
measured calibration and archived response JSON are unchanged.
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

## Preview floor and measured-mass verification

The weld scene uses `preview_floor` for wheel support, the seam and the 2 mm
tip target. The plane applies no force to the arm or tool. The kinematic preview
still reports floor clearance as advisory for both guns. These warnings do not
reject a path or force a detour. Simulation still enforces other arm collisions.
Mechanical stops, D3 closure, joint and cable bounds and motor limits still apply.
The synthetic plane does not establish real workpiece clearance.

The 1.75 kg APG35F now passes the settling step that stopped the
[Dec 7 run](measurements/air-cooled-tool-mass-review-2026-12-07.json).
To reproduce the current offline planning check, run

```bash
.venv/bin/python scripts/main_program.py --plan-only --arm --profile weld --cycles 6
.venv/bin/python scripts/main_program.py --gun apw503_water --plan-only --arm --profile weld --cycles 6
```

Both the default simulation mapping and the Dec 18 mounted mapping pass the
six-cycle offline plan with the gun-load rig. The 20 mm stroke and 6 mm feed
per cycle are preserved. Results are rounded and all torques are model estimates.

| Gun | A2 max static | A5 max static | Effective rate | Feed |
| --- | ---: | ---: | ---: | ---: |
| APG35F air | 8.14 N·m | 2.62 N·m | 1.372 Hz | 8.23 mm/s |
| APW503 water | 8.44 N·m | 2.16 N·m | 0.942 Hz | 5.65 mm/s |

Both plans pass the static checks. Acceleration limits reduce the requested
2 Hz rate. With the standard rig selected explicitly, the same six-cycle
simulation reaches 0.509 Hz for air and 0.396 Hz for water.

The results above used the historical gun-load profile, with A1–A6 budgets
16, 15, 15, 4.375, 4.375 and 4.375 N·m. On Dec 23 the operator requested the
full 125% of rated torque for every welding motor. Both offline and hardware
now default to `arm_rig_weld_125_percent.json`: 25, 15, 15, 4.375, 4.375 and
4.375 N·m. Its reactive trips are each budget divided by 0.8, preserving the
20% headroom without clipping A1. The A1 extension requires updated MC02
firmware; see [limits and compatibility](DAMIAO_TORQUE_LIMITS.md#welding-at-125-of-rated-torque-2026-12-23).
Explicit older profiles retain their lower trips: the standard rig still gives
16, 9.6, 9.6, 2.8, 2.8 and 2.8 N·m. Speed limits and the half-reserve
acceleration rule are unchanged. The planner does not evaluate above-rated
duration or thermal duty. The earlier plan results keep their original scope.

The previous 1.694460 Hz result and fake-shaft replay below belong to the
superseded 0.571891 kg model. They do not validate the measured-mass model.
Gains, calibration and standby geometry are unchanged.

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

The archived physical v7 plan used 1.729910 Hz. The historical water
planner reproduced 1.729907 Hz. Both used the same 20 mm stroke, dwell waveform,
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
water-cooled defaults to the longer tool. The new rates above are offline estimates.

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
.venv/bin/python scripts/main_program.py --gun apg35f_air --audit --arm --profile weld
```

The last command is an offline audit of the selected model and standby.
Historical water-cooled results remain associated with their old model
fingerprint; changing a gun selection never qualifies old compensation for the
new gun.
