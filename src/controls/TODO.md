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
