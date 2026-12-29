# Simulation and planning: cross-layer arm/motor TODOs

Start with [cross-layer registry](../../docs/ARM_LAYER_TODOS.md) and
[base API contract](../../docs/ARM_BASE_LAYER.md). Relevant stable IDs: **CAL-01, LOAD-01, FEEDBACK-01**.

The simulation-only [single-joint collision study](../../docs/ARM_COLLISION_STUDY.md)
implements candidate range scans and MuJoCo playback. The weld
planner now checks sampled combined poses and complete paths; its checked-plan
renderer is in `simulation/weld_animation.py`. Physical clearance, calibrated
limits and loaded dynamics remain unqualified. Follow LOAD-01 for model mass/
inertia identification and FEEDBACK-01 for sensor-frame validation. The D3 rod
assembly uses the operator-confirmed 150 mm between connection centers; see the
[model guide](../../docs/ONSHAPE_ARM_PREVIEW.md#joint-coordinates-and-defaults).

Keep trajectory/collision policy above transport; simulation coordinates are not calibrated hardware coordinates.

Update the central entries with implementation/test evidence; do not duplicate
independent completion status here. Hardware acceptance is separate from unit tests.

For selected integration work, follow the
[consolidated registry](../../docs/ARM_LAYER_TODOS.md). LOAD-01 and FEEDBACK-01
are future features, not automatic follow-up tests after a successful weld.
Keep session jog bounds, sampled model intervals and calibrated physical
limits distinct; coordinated gravity holding remains a separate controller.

## December 29 selected work

See the [central TODO registry](../../docs/ARM_LAYER_TODOS.md) for status and acceptance.

- RECOVERY-02: static hanging start -> weld-aligned prep -> original welding pose; refine four unresolved head-down rests (active).
## RECOVERY-02 Main integration follow-up

Primary Main 3 simulation now uses the checked mounted model, stationary start,
weld-aligned prep and fresh standard planning/controller path. Clearance and
maximum outward height are recorded per stage; see [mounted recovery](../../docs/MOUNTED_RECOVERY.md).

- [ ] Measure physical hanging starts/contact states and validate departures before enabling mounted hardware mode.
- [ ] Resolve the four head-down contact-supported rests.
- [ ] Include actual hose/connector/spark-shield envelopes, tracking tolerance and nearby ship structure in clearance checks.
- [ ] Validate inertia, torque and hold behavior through restrained commissioning.
