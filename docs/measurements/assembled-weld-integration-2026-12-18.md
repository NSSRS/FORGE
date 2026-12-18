# Mounted arm and chassis welding — December 18, 2026

This review records the assembled-rig changes following `nathan` commit
`653785a`. Use the [current launch procedure](../WELD_MOTION.md#driving-the-installed-chassis-during-welding)
and [mounted-arm references](../ARM_RIG_TEST.md#mounted-arm-references--2026-12-18).
This is motion control; the application does not energize the welding arc.

## Mounted references and recovery

The disabled reference guide records two stationary eight-sample windows per
capture, with explicit operator placement and separate read/capture actions.
It does not write encoder zeros or automatically apply provisional fits. The
independent A2 retake and offline standby review preserve their observation-only
scope. A 1° reading indication is distinct from command limits; cable bounds
and motion checks remain strict.

The mounted hardware map is `arm_calibration_chassis_20261218.json`, paired with
`arm_standby_chassis_20261218.json` for APW503. A1 retains its Dec 16 reference.
The A2/A3/A5/A6 rows retain the parent map; new disabled captures are not
automatically promoted into motor targets or calibration. The operator-selected
A4 reference is **−184.26216599444936° raw**, with fixed
±270° cable travel. The previous November A4 policy is archived separately for
offline playback; hardware rejects stale maps before opening the arm owner.
Neither startup feedback nor encoder wrapping moves the cable center.

The lifted/supported arm was reported resting at A2's clockwise stop. The
explicit `--a2-rest-recovery` policy checks the mounted map, a bounded starting
angle and at most **1.5 mm modeled overlap** at the reviewed stop pair. It moves
only A2 inward toward **−139.731343° raw**, at at most **1°/s and 5°/s²**, while
the other five joints retain their fixed targets. Other stop contacts, D3
closure, cable bounds and held-joint drift checks still apply. Normal checks
must pass before standby/approach. Recovery also has a bounded intermediate
joint-hold search; every edge and the joined path are rechecked.

The operator's 18:18 session recorded held-joint drift, followed later by
feedback aging during synchronous geometry calculations. The available evidence
did not establish a Motor 3 drive fault. Hardware runtime now checks explicit
mechanical constraints without repeating advisory scene work; complete scene
warnings remain in planning and preview. Dispatch rejection records include
individual ages and calculation timing. The **80 ms cutoff is unchanged**.
The [timing review](arm-a2-recovery-timing-review-2026-12-18.json) retains the
original session, benchmark and fake-route evidence, including its limitations.

## Chassis feed and launch

The weld panel previously defaulted to legacy chassis routing. It now selects
`chassis_four_motor_bench.yaml`: IDs **1/2 on CAN1**, **3/4 on CAN2**, slots
**0/1/3/4**, interface `enp86s0`, 1:1 external gearing and **5 RPM / 2 A** limits.
Hardware weld profiles must specify slots explicitly. No motor IDs, drive gains
or current limits were changed.

Both output switches start off. Chassis selection leaves wheels inactive
through arm recovery, approach and Ready. Explicit Start welding begins
straight feed at the accepted plan's rate and continues until Pause. The
existing common timing scale also scales chassis feed. Pause/focus/heartbeat
stop requests zero wheel speed; faults stop both outputs, and reconnect stays
disarmed with the previous plan discarded. Cached wheel RPM, observation ages,
targets, current/temperature and bridge fault evidence are logged without
additional CAN polling. Bridge observation time does not prove CAN freshness
or ground travel.

The operator reported that the initial feed drove backward and requested
reversal. The four-motor profile now uses **+,+,−,−** for IDs 1–4. At nominal
12 mm/s, targets are **+2.865,+2.865,−2.865,−2.865 RPM**; magnitude, routing and
limits are unchanged. Panels load the profile on startup, so the change
requires a restart. CAD/simulation coordinate signs and historical records
remain in their original scope.

The first sudo command lost ROS's Python path and failed with
`No module named 'rclpy'` before opening motor owners. The new
`scripts/control_weld.sh` sources ROS after elevation, selects the workspace
virtualenv and forwards explicit arguments unchanged. Its `--check-environment`
mode performs imports only. No safety-link check was bypassed and no new ROS
installation was needed.

## Verification and limits

Earlier checks are recorded separately: 171 recovery/timing tests, 150 chassis
integration tests, seven launcher tests and 33 direction-update tests. These
overlap and must not be added as a count of unique cases.

The publication check passed **272 tests across 19 modules**, recorded in the adjacent
[`assembled-weld-verification-2026-12-18.json`](assembled-weld-verification-2026-12-18.json).
Each listed module runs in its own process against the final source, with Qt
offscreen, the socket-free native ENCOS test library and ROS domain 197 for
simulated topic tests. The launcher also passed a real ROS import check with
`PYTHONPATH` and `LD_LIBRARY_PATH` removed before startup. All agent checks use
offline geometry, recorded observations, fake motors or explicitly simulated
ROS drivers; no physical motor owner was launched, reset or flashed.

The operator supplied the physical rest/backward-travel observations. The
agent did not measure loaded traction, stopping distance, post-reversal travel
or independent tip accuracy. Qualification flags remain false. November v7
response data apply to the previous arm-only mounting. Broader Pocket/sensor,
ROS lifecycle and deferred protection tests were not reopened by this work.
