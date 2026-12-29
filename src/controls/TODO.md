# Controls open work

- [**SAFETY-01**](../../docs/ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration): complete shared stop integration; the blank physical gun hook belongs to WELDER-01.

Status and acceptance scope live in the [consolidated registry](../../docs/ARM_LAYER_TODOS.md).
Implementation and reproduction live in [WELD_MOTION.md](../../docs/WELD_MOTION.md).
The Dec 7 [air/water gun selection](../../docs/WELDING_GUN_SELECTION.md) is
implemented and checked offline; it does not reopen deferred physical tuning.

- **ROS-02 (deferred by the operator on Nov 26):** integrate the production lifecycle using the atomic target API;
  reuse the coordinated owner's existing stop/recovery tests. Weld trajectory
  dispatch already selects the atomic API when firmware supports it.
- **CAL-01:** integrate the reviewed mapping for the next required operating
  range; investigate concrete model/physical discrepancies.
- **SPEED-01:** weld tuning and broader manual-jog investigation are deferred.
  Preserve v7; use the existing measurement review if this work resumes.
- **LOAD-01 / FEEDBACK-01 / ILC-01:** future control features, not current bench
  acceptance requirements. Gun-off/gun-on comparison is removed; ILC is deferred.

PROTECT-01 is deferred. Hardware evidence and production flags keep their
recorded scope. Shared planning belongs in `controller/`; `hardware/` and
`simulation/` remain siblings. Output switches do not enable compensation.

## December 29 selected work

See the [central TODO registry](../../docs/ARM_LAYER_TODOS.md) for status and acceptance.

- RECOVERY-02: static hanging start -> weld-aligned prep -> original welding pose; refine four unresolved head-down rests (active).
- SEAM-02: future observation-to-motion integration; detection/mount calibration first.
## RECOVERY-02 Main integration follow-up

Primary Main 3 simulation now uses the checked mounted model, stationary start,
weld-aligned prep and fresh standard planning/controller path. Clearance and
maximum outward height are recorded per stage; see [mounted recovery](../../docs/MOUNTED_RECOVERY.md).

- [ ] Measure physical hanging starts/contact states and validate departures before enabling mounted hardware mode.
- [ ] Resolve the four head-down contact-supported rests.
- [ ] Include actual hose/connector/spark-shield envelopes, tracking tolerance and nearby ship structure in clearance checks.
- [ ] Validate inertia, torque, hold behavior and measured Start-to-settled-weld-ready time ≤10 seconds through restrained commissioning; include actual hoses/shields and keep the configured drive limits.
- [ ] Explain disabled Start weave requirements directly in the UI and investigate
  remaining desktop control-timing pauses without weakening existing guards.

IMU mount selection/calibration is deferred under IMU-01; controls must not infer
an unmeasured mount transform or use raw sensor RPY as calibrated chassis tilt.
