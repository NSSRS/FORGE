"""Explicit initial -> approach -> ready -> weld state machine; no implicit owners."""

from dataclasses import dataclass
from collections import deque
from copy import deepcopy
import math
import time
from pathlib import Path

import numpy as np

from controls.controller.weld_plan import (
    JointPath,
    finite_vector,
    positive,
    speed_report,
    Settings,
)
from controls.controller.limits import motor_constraints
from motors.arm_travel import a4_cable_bounds, a6_cable_bounds, check_cable
from controls.controller.recovery import RECOVERY_CLEARANCE_MM, START_TOLERANCE_DEG
from controls.controller.preparation import PreparationClock, preparation_requirement
from controls.controller.tracking import PositionTracker
from controls.controller.weld_response import WeldResponse
from controls.controller.motion_feedback import MotionFrequency
from controls.controller.endpoint_recovery import (
    retreat_policy, retreat_path, ALLOWANCE_DEG, SPEED_DEG_S, ACCEL_DEG_S2,
)


class TrajectoryPaused(RuntimeError):
    """The existing owner completed a measured hold after intent cancellation."""


@dataclass
class Feedback:
    """Six physical slots in order; angles/rates in degrees, cached ages in ms."""

    raw_deg: np.ndarray
    velocity_deg_s: np.ndarray
    age_ms: np.ndarray
    telemetry: list | None = None

    def validate(self, stationary=False):
        self.raw_deg = finite_vector(self.raw_deg, "feedback position")
        self.velocity_deg_s = finite_vector(self.velocity_deg_s, "feedback velocity")
        self.age_ms = finite_vector(self.age_ms, "feedback age")
        if np.any(self.age_ms < 0) or np.any(self.age_ms >= 80):
            raise RuntimeError("Arm feedback is missing or stale")
        if stationary and max(abs(self.velocity_deg_s)) > math.degrees(0.03):
            raise ValueError("Wait for all six joints to become stationary")
        return self


class WeldController:
    """Single-thread execution over raw output-shaft degree trajectories.

    The owner thread calls ``tick`` at the configured period. Adapters convert
    to bus SI units; the GUI and planner never access transports. Arrival latches
    a fixed endpoint hold, while faults and interrupted travel retain explicit
    stop/recovery semantics. Model and fake-drive checks are not load acceptance.
    """

    ACTIVE = ("verifying_hold", "endpoint_recovery", "initial", "approach", "welding")

    def __init__(
        self, arm=None, chassis=None, *, clock=time.monotonic, pose_check=None,
        allow_optimized_preparation=False, continuous_weld=False,
        tracking_settings=None, endpoint_check=None, intent_pause_cause=None,
        recovery_check=None, weld_response_profile=None, gun_stop=None,
        allow_a2_rest_recovery=False,
        preparation_deadline_s=None,
        surface_departure_check=None,
    ):
        self.arm, self.chassis, self.clock = arm, chassis, clock
        self.surface_departure_check = surface_departure_check
        if preparation_deadline_s is not None:
            positive(preparation_deadline_s, "preparation deadline")
        self.preparation_deadline_s = preparation_deadline_s
        self.active_preparation_deadline_s = None
        self.preparation_started_at = None
        self.preparation_completed_s = None
        self.gun_stop = gun_stop  # Physical output requires a commissioned adapter.
        self.pose_check = pose_check
        self.endpoint_check = endpoint_check
        self.recovery_check = recovery_check
        self.allow_a2_rest_recovery = allow_a2_rest_recovery
        self.measured_start = None
        self.endpoint_policy = None
        self.endpoint_active = False
        self.endpoint_progress = None
        self.allow_optimized_preparation = allow_optimized_preparation
        self.continuous_weld = continuous_weld
        self.tracker = PositionTracker(tracking_settings) if tracking_settings is not None else None
        if weld_response_profile is not None and (
            self.tracker is None or not continuous_weld or tracking_settings.weld_a1_shaper_only
        ):
            raise ValueError("Weld response requires continuous PID shaping without the A1 isolation switch")
        self.weld_response_profile = deepcopy(weld_response_profile)
        self.weld_response = None
        self.tracking_projection_scale = 1.0
        self.motion_frequency = MotionFrequency()
        self.weld_travel_deg = None
        self.weld_correction_mask = None
        self.a4_bounds = a4_cable_bounds()
        self.a6_bounds = a6_cable_bounds()
        self.arm_on = False
        self.chassis_on = False
        self.arm_holding = False
        self.state = "idle"
        self.message = "Select outputs, calculate a checked path, then start recovery."
        self.plan = None
        self.paths = {}
        self.started = None
        self.settled = None
        self.last_tick = None
        self.last_feedback = None
        self.events = []
        self.fault = None
        self.estopped = False
        self.last_accepted_plan = None
        self.trace = deque(maxlen=30000)
        self.trace_dropped = 0
        self.tracking_deg = 3.0
        self.arrival_deg = 0.25
        self.max_gap_s = 0.10
        self.recovery_stops = []
        self.recovery_index = 0
        self.preparation = {}
        self.last_observation = None
        self.hold_deviated = False
        self.hold_reference = None
        self.pause_cause = None
        self.intent_pause_cause = intent_pause_cause

    def check_pose(self, raw, *, recovery=False, measured=False):
        check_cable(float(raw[3]), self.a4_bounds, 4)
        check_cable(float(raw[5]), self.a6_bounds, 6)
        if self.pose_check is None:
            raise ValueError(
                "A model clearance guard is required before arm activation"
            )
        if self.endpoint_active:
            if not recovery or self.endpoint_check is None:
                raise ValueError("Endpoint retreat requires its checked inward-only guard")
            self.endpoint_check(raw, self.endpoint_policy)
        elif recovery and self.plan and self.plan.get('recovery', {}).get('surface_departure'):
            self.surface_departure_check(raw)
        elif recovery and self.measured_start is not None:
            self.recovery_check(raw, self.measured_start, clearance_mm=RECOVERY_CLEARANCE_MM,
                                measured=measured)
        else:
            self.pose_check(raw, clearance_mm=RECOVERY_CLEARANCE_MM if recovery else 0.5)

    def startup_path(self):
        return self.paths.get("endpoint_recovery", self.paths.get("home"))

    def joint_goal(self):
        """Current stage endpoint for display; never a new motor command."""
        if not self.arm_on or not self.paths:
            return None
        if self.state == "verifying_hold":
            raw, label = self.hold_reference, "Hold preload"
        elif self.state == "endpoint_recovery" or (
                self.state == "planned" and "endpoint_recovery" in self.paths):
            raw, label = self.paths["endpoint_recovery"].positions[-1], f"A{retreat_policy(self.endpoint_policy).joint} inward backoff"
        elif self.state in ("planned", "initial"):
            index = self.recovery_index if self.state == "initial" else 0
            raw = self.paths["home"].sample(self.recovery_stops[index])[0]
            label = "Recovery waypoint"
        elif self.state in ("approach", "ready"):
            raw, label = self.paths["approach"].positions[-1], "Weld start"
        elif self.state in ("welding", "complete"):
            raw, label = self.paths["weld"].positions[-1], "Weld end"
        else:
            return None
        return dict(label=label, raw_deg=raw.tolist())

    def project_tracking_target(self, reference, target, *, recovery, dt):
        """Limit virtual position lead to model-valid targets before shaping."""
        clearance = RECOVERY_CLEARANCE_MM if recovery else 1.8
        def check(raw):
            check_cable(float(raw[3]), self.a4_bounds, 4)
            check_cable(float(raw[5]), self.a6_bounds, 6)
            if recovery and self.plan and self.plan.get('recovery', {}).get('surface_departure'):
                self.surface_departure_check(raw)
            elif recovery and self.measured_start is not None:
                self.recovery_check(raw, self.measured_start, clearance_mm=clearance)
            else:
                self.pose_check(raw, clearance_mm=clearance)
        # Retain the constrained gain and recover it slowly. Searching again
        # from full gain every tick both chatters at the boundary and consumes
        # the motor owner's feedback-age budget with redundant model checks.
        scale = min(1.0, self.tracking_projection_scale + 0.1 * dt)
        for _ in range(2):
            candidate = reference + scale * (target - reference)
            try:
                check(candidate)
                self.tracking_projection_scale = scale
                return candidate
            except ValueError:
                scale *= 0.5
        # Extra correction headroom is not a stricter nominal path requirement.
        self.check_pose(reference, recovery=recovery)
        self.tracking_projection_scale = 0.0
        return reference.copy()

    def observe_endpoint_hold(self, now):
        """Record fresh cached feedback against the fixed goal after arrival.

        Native poll continues refreshing the same endpoint. Observation must
        never recapture a sagged pose as a new target or issue gain/torque writes.
        """
        goal = self.joint_goal()
        actual = self.feedback()
        error = np.asarray(goal["raw_deg"]) - actual.raw_deg
        self.last_observation = dict(
            time_s=now,
            stage=self.state,
            target_raw_deg=goal["raw_deg"],
            measured_raw_deg=actual.raw_deg.tolist(),
            measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
            tracking_error_deg=error.tolist(),
            age_ms=actual.age_ms.tolist(),
            arrival_tolerance_deg=self.arrival_deg,
        )
        deviated = bool(np.max(abs(error)) > self.arrival_deg)
        if deviated != self.hold_deviated:
            self.hold_deviated = deviated
            self.event(
                "hold_deviation" if deviated else "hold_recovered",
                target_raw_deg=goal["raw_deg"],
                error_deg=error.tolist(),
                arrival_tolerance_deg=self.arrival_deg,
            )

    def event(self, kind, **data):
        if kind in ("selection", "plan_loaded", "recovery_requested", "weld_started", "motor_reset_completed"):
            self.pause_cause = None
        self.events.append(
            dict(event=kind, time_s=self.clock(), state=self.state, **data)
        )

    def feedback(self, stationary=False):
        if self.arm is None:
            raise ValueError("No arm owner is connected")
        read = (
            getattr(self.arm, "read_stationary", self.arm.read)
            if stationary and not self.arm_holding
            else self.arm.read
        )
        self.last_feedback = read().validate(stationary)
        return self.last_feedback

    def select(self, arm, chassis):
        if self.estopped:
            raise ValueError("E-stop is latched; reconnect before selecting outputs")
        if self.fault:
            raise RuntimeError("Fault is latched; use Reset motor fault before selecting outputs")
        if type(arm) is not bool or type(chassis) is not bool:
            raise ValueError("Participation switches must be booleans")
        if arm and self.arm is None or chassis and self.chassis is None:
            raise ValueError("Connect the selected hardware owner first")
        self.pause(preserve_ready=False, cause="output_selection")
        if self.fault:
            raise RuntimeError("Stop failed; no component may be enabled")
        if arm and not self.arm_holding:
            self.feedback(stationary=True)
        self.arm_on, self.chassis_on = arm, chassis
        self.state = "idle"
        self.plan = None
        self.event("selection", arm=arm, chassis=chassis)
        self.message = "Selection does not enable motors. Calculate a fresh path; an existing hold is retained."

    def load_plan(self, plan):
        if self.estopped or self.fault or self.state in self.ACTIVE:
            raise ValueError("Pause before accepting a plan")
        if plan.get("schema") != "forge.weld_motion_plan" or plan.get("version") != 1:
            raise ValueError("Unsupported weld plan")
        physical_output = any(
            enabled and not getattr(port, "offline", False)
            for enabled, port in (
                (self.arm_on, self.arm),
                (self.chassis_on, self.chassis),
            )
        )
        # Archived offline plans use the matching, fixed historical bounds.
        # A live output always uses the mounted rig's policy.
        plan_a4 = a4_cable_bounds()
        if self.arm_on and plan.get("mapping"):
            from motors.arm_calibration import CalibrationMap
            mapped = CalibrationMap(plan["mapping"])
            if physical_output:
                mapped.require_current_a4()
            else:
                plan_a4 = mapped.a4_bounds
        if plan.get("offline_only") and physical_output:
            raise ValueError("Experimental preparation plan is offline-only")
        if (
            "preparation_search" in plan
            and physical_output
            and not self.allow_optimized_preparation
        ):
            raise ValueError("Optimized staging requires --optimize-preparation for hardware")
        plan = deepcopy(plan)
        if (plan["arm_enabled"], plan["chassis_enabled"]) != (
            self.arm_on,
            self.chassis_on,
        ):
            raise ValueError("Participation changed during planning")
        if not (self.arm_on or self.chassis_on):
            raise ValueError("Select at least one component")
        feed = plan["feed_m_s"]
        if not math.isfinite(feed) or not 0 <= feed <= 0.012:
            raise ValueError("Invalid chassis feed")
        paths = {}
        preparation = {}
        measured_start = plan.get("measured_start")
        if measured_start is not None:
            from controls.controller.measured_start import MeasuredStart
            start = MeasuredStart.from_document(measured_start)
            if (self.recovery_check is None
                    or not callable(getattr(self.arm, "configure_start_recovery", None))):
                raise ValueError("Measured hardware start requires its recovery guard and owner")
            if (start.mapping_fingerprint != plan.get("mapping_fingerprint")
                    or max(abs(np.asarray(start.raw) - finite_vector(plan["current_raw_deg"], "start"))) > 1e-9):
                raise ValueError("Measured hardware start does not match the checked plan")
        if self.arm_on:
            settings = Settings(
                max_speed_deg_s=plan["max_speed_deg_s"],
                max_accel_deg_s2=plan["max_accel_deg_s2"],
                limit_profile=plan.get("limit_profile", "debug"),
            )
            hard = motor_constraints(
                Path(__file__).resolve().parents[4],
                settings.max_speed_deg_s,
                profile=settings.limit_profile,
            )
            hard = np.array([r["deployment_deg_s"] for r in hard["joints"]])
            paths = {
                n: JointPath.from_document(plan[n])
                for n in ("home", "approach", "weld")
            }
            endpoint = plan.get("endpoint_recovery")
            if endpoint is not None:
                policy = retreat_policy(endpoint["policy"])
                if policy.joint == 2 and not self.allow_a2_rest_recovery:
                    raise ValueError("A2 resting recovery requires explicit authorization")
                path = JointPath.from_document(endpoint["path"])
                policy.check_path(path)
                if self.endpoint_check is None or not callable(getattr(self.arm, "configure_endpoint", None)):
                    raise ValueError("Endpoint recovery guard/owner support is required")
                if (np.max(abs(path.positions[0] - plan["current_raw_deg"])) > 1e-8
                        or np.max(abs(path.positions[-1] - paths["home"].positions[0])) > 1e-8):
                    raise ValueError("Discontinuous endpoint recovery stage")
                speed = positive(endpoint["speed_deg_s"], "Endpoint retreat speed")
                accel = positive(endpoint["acceleration_deg_s2"], "Endpoint retreat acceleration")
                if (speed > min(SPEED_DEG_S, settings.max_speed_deg_s, min(hard))
                        or accel > min(ACCEL_DEG_S2, settings.max_accel_deg_s2)
                        or max(path.peaks()[0]) > speed + 1e-8
                        or max(path.peaks()[1]) >= accel):
                    raise ValueError("Invalid endpoint retreat speed/acceleration limits")
                paths["endpoint_recovery"] = path
            if self.continuous_weld and paths["weld"].interpolation != "periodic_cubic":
                raise ValueError("Continuous welding requires a checked periodic weld path")
            for name, path in paths.items():
                cable_bounds = [(-math.inf, math.inf)] * 6
                cable_bounds[3], cable_bounds[5] = plan_a4, self.a6_bounds
                path.check_raw_bounds(cable_bounds)
                if name == "endpoint_recovery":
                    continue  # Its independent 1 deg/s / 5 deg/s² envelope is checked above.
                envelope = plan.get("stage_limits", {}).get(name, {})
                ceilings = finite_vector(
                    envelope.get(
                        "speed_deg_s",
                        plan.get(
                            "raw_speed_limits_deg_s", [settings.max_speed_deg_s] * 6
                        ),
                    ),
                    "axis speed limits",
                )
                acceleration = finite_vector(
                    envelope.get(
                        "acceleration_deg_s2", [settings.max_accel_deg_s2] * 6
                    ),
                    "axis acceleration limits",
                )
                cap = (
                    hard
                    if name == "weld"
                    else np.minimum(hard, settings.max_speed_deg_s)
                )
                if (
                    np.any(ceilings <= 0)
                    or np.any(ceilings > cap + 1e-9)
                    or np.any(acceleration <= 0)
                ):
                    raise ValueError("Invalid per-axis speed limits")
                acceleration_cap = (
                    finite_vector(
                        plan["optimization"]["dynamics"]["raw_acceleration_deg_s2"],
                        "model acceleration limits",
                    )
                    if name == "weld" and settings.limit_profile == "weld"
                    else settings.max_accel_deg_s2
                )
                if np.any(acceleration > np.asarray(acceleration_cap) + 1e-9):
                    raise ValueError(
                        "Initial/approach acceleration exceeds debug policy"
                    )
                if not speed_report(path, settings, ceilings, acceleration)[
                    "within_limits"
                ]:
                    raise ValueError(
                        "Path exceeds motor-specific speed or acceleration limits"
                    )
                if np.any(path.peaks()[0] > ceilings + 1e-6):
                    raise ValueError("Path exceeds motor-specific speed limits")
                if name in ("home", "approach"):
                    preparation[name] = PreparationClock(path, acceleration)
            for a, b in (("home", "approach"), ("approach", "weld")):
                if max(abs(paths[a].positions[-1] - paths[b].positions[0])) > 1e-6:
                    raise ValueError("Discontinuous stage boundary")
            recovery = plan.get("recovery", {})
            if recovery.get('surface_departure') is not None:
                from controls.controller.weld_departure import POLICY
                if (recovery['surface_departure'] != POLICY or endpoint is not None
                        or measured_start is not None or not plan.get('mounted_recovery')
                        or not plan.get('offline_only') or not getattr(self.arm, 'offline', False)
                        or self.surface_departure_check is None):
                    raise ValueError('Weld withdrawal requires its bounded mounted-simulation guard')
            if (
                recovery.get("version") != 1
                or recovery.get("clearance_mm") != RECOVERY_CLEARANCE_MM
            ):
                raise ValueError(
                    "Recalculate with the checked startup/recovery planner"
                )
            stops = np.asarray(recovery.get("waypoint_times_s", []), dtype=float)
            home = paths["home"]
            if (
                stops.ndim != 1
                or not 1 <= len(stops) <= 6
                or not np.all(np.isfinite(stops))
                or stops[0] <= 0
                or np.any(np.diff(stops) <= 0)
                or abs(stops[-1] - home.duration) > 1e-8
            ):
                raise ValueError("Invalid recovery waypoint times")
            for index, t in enumerate(stops):
                knot = float(home.times[np.argmin(abs(home.times - t))])
                if (
                    abs(knot - t) > 1e-8
                    or max(abs(home.sample(knot)[1])) > 0.001
                ):
                    raise ValueError(
                        "Recovery waypoints must be stationary trajectory knots"
                    )
                # Retiming can round a stop one ULP beyond the path endpoint.
                # Use the exact checked knot for finite PID position intervals.
                stops[index] = knot
            if stops[0] <= 0 or np.any(np.diff(stops) <= 0):
                raise ValueError("Recovery waypoints must be distinct positive knots")
            if (
                max(
                    abs(
                        home.positions[0]
                        - (paths["endpoint_recovery"].positions[-1] if endpoint is not None
                           else finite_vector(plan["current_raw_deg"], "planned start"))
                    )
                )
                > 1e-8
            ):
                raise ValueError("Recovery does not start at the checked measured pose")
            if (
                max(
                    abs(
                        home.positions[-1]
                        - finite_vector(plan["initial_raw_deg"], "planned standby")
                    )
                )
                > 1e-8
            ):
                raise ValueError("Recovery does not end at standby")
            if (
                max(abs(finite_vector(plan["current_raw_deg"], "planned start")
                        - self.feedback(stationary=True).raw_deg))
                > START_TOLERANCE_DEG
            ):
                raise ValueError("Arm moved since calculation; calculate again")
            self.recovery_stops = stops.tolist()
        else:
            positive(plan["duration_s"], "duration")
        response = None
        if self.weld_response_profile is None and (plan.get("weld_response") or plan.get("weld_entry")):
            raise ValueError("The checked plan requires its selected weld response profile")
        if self.weld_response_profile is not None:
            if not self.arm_on or self.chassis_on:
                raise ValueError("The provisional weld response requires arm output alone")
            response = WeldResponse(self.weld_response_profile, paths["weld"], plan)
            # All expensive geometry checks belong to the planning process;
            # blocking this owner here could expire a powered holding lease.
            if plan.get("weld_response") != dict(response.document(), geometry_checked=True):
                raise ValueError("Recalculate with the selected weld response profile")
            if plan.get("weld_entry") != response.entry.document():
                raise ValueError("Weld startup stroke does not match the response profile")
        deadline = self.preparation_deadline_s
        if deadline is None:
            deadline = plan.get("preparation_requirement", {}).get("deadline_s")
        if self.arm_on and deadline is not None:
            requirement = preparation_requirement(plan, deadline)
            torque = requirement.get("torque_control")
            if torque is not None and not torque["within_budget"]:
                raise ValueError("Preparation exceeds its model torque budget; recalculate within joint limits")
            if not requirement["passes"]:
                raise ValueError(f"Recovery requires {requirement['nominal_total_s']:.2f} s; "
                                 f"the requirement is ≤{deadline:g} s. Replan within the joint speed/torque limits.")
            plan["preparation_requirement"] = requirement
        self.active_preparation_deadline_s = deadline if self.arm_on else None
        self.preparation_started_at = None
        self.preparation_completed_s = None
        self.a4_bounds = plan_a4
        self.weld_response = response
        self.plan = plan
        self.paths = paths
        self.measured_start = measured_start
        self.endpoint_policy = None if plan.get("endpoint_recovery") is None else plan["endpoint_recovery"]["policy"]
        self.endpoint_active = False
        self.preparation = preparation
        self.weld_travel_deg = None
        self.weld_correction_mask = None
        if self.arm_on:
            low, high = paths["weld"].position_bounds()
            self.weld_travel_deg = (high - low).tolist()
            if self.tracker is not None:
                self.weld_correction_mask = (
                    high - low >= self.tracker.settings.minimum_weld_travel_deg
                )
                if self.tracker.settings.weld_a1_shaper_only:
                    self.weld_correction_mask[0] = False
                if response is not None:
                    self.weld_correction_mask[:] = False
        self.state = "planned"
        self.last_accepted_plan = plan
        self.hold_deviated = False
        next_step = (
            "Start recovery to verify hold, reach standby, then approach weld start."
        )
        self.message = "Plan ready. " + next_step
        if self.arm_on:
            order = plan["recovery"].get("joint_order")
            route = (
                " -> ".join(f"A{i}" for i in order)
                if order
                else "direct coordinated move"
            )
            if plan["recovery"].get("route") == "checked intermediate recovery":
                route = "three stages with an intermediate joint hold"
            self.message = (
                f"Plan ready: recovery {route}; {len(self.recovery_stops)} waypoint(s). "
                + next_step
            )
        self.event("plan_loaded")
        if plan.get("start_pose_warnings"):
            self.event("measured_start_warning", warnings=plan["start_pose_warnings"])
            self.message += " Measured start has model collision warnings; inspect the preview."
        if self.endpoint_policy is not None:
            policy = retreat_policy(self.endpoint_policy)
            q = policy.start[policy.axis]
            self.message = (f"Plan ready: A{policy.joint} endpoint recovery {q:.4f}° → {policy.goal[policy.axis]:.4f}° "
                            "at ≤1°/s; other joints hold. Inspect preview, then Start recovery.")
            self.event("endpoint_recovery_planned", **plan["endpoint_recovery"])

    def refresh_endpoint_start(self, actual):
        """Recheck and rebuild the retreat from fresh feedback, without motion."""
        previous = retreat_policy(self.endpoint_policy)
        previous.check_raw(actual)
        policy = type(previous)(tuple(actual), previous.mapping_fingerprint)
        self.endpoint_check(actual, policy.document())
        self.pose_check(policy.goal, clearance_mm=RECOVERY_CLEARANCE_MM)
        limits = self.plan["endpoint_recovery"]
        self.paths["endpoint_recovery"] = retreat_path(
            policy,
            speed=limits["speed_deg_s"],
            acceleration=limits["acceleration_deg_s2"],
        )
        self.endpoint_policy = policy.document()

    def go_initial(self):
        if self.fault or self.state != "planned" or self.plan is None:
            raise ValueError("Calculate and inspect a fresh plan first")
        if self.arm_on:
            requested_at = self.clock()
            actual = self.feedback(stationary=True).raw_deg
            if max(abs(actual - self.startup_path().positions[0])) > (
                    ALLOWANCE_DEG if self.endpoint_policy is not None else START_TOLERANCE_DEG):
                raise ValueError("Start position changed; calculate again")
            if self.endpoint_policy is not None:
                # Fresh hold preload is the actual start; never command back
                # outward to an older reading. Other joints keep this fixed pose.
                self.refresh_endpoint_start(actual)
                self.endpoint_active = True
                self.endpoint_progress = retreat_policy(self.endpoint_policy).progress(actual)
            if hasattr(self.arm, "configure_start_recovery"):
                self.arm.configure_start_recovery(self.measured_start)
            if hasattr(self.arm, "configure_endpoint"):
                self.arm.configure_endpoint(self.endpoint_policy if self.endpoint_active else None)
            self.check_pose(actual, recovery=True, measured=True)
            if not self.arm_holding:
                try:
                    self.arm.hold(
                        self.startup_path().positions[0],
                        lambda raw: self.check_pose(raw, recovery=True, measured=True),
                    )
                    self.arm_holding = True
                except Exception as exc:
                    self.fail(exc)
                    return
            # The owner captures a fresh stationary pose at enable. Keep that
            # exact fixed target as the activation reference, not the older
            # planning sample. Never recapture it while waiting for settling.
            self.hold_reference = finite_vector(self.arm.held_target(), "fixed hold target").copy()
            self.event("hold_reference", target_raw_deg=self.hold_reference.tolist(),
                       planned_start_raw_deg=self.startup_path().positions[0].tolist())
            self.recovery_index = 0
            if self.tracker is not None:
                self.tracker.reset(self.startup_path().positions[0], reset_model=True)
                self.tracking_projection_scale = 1.0
            for clock in self.preparation.values():
                clock.reset()
            self.preparation_started_at = requested_at
            self.preparation_completed_s = None
            self.state = "verifying_hold"
        else:
            self.state = "ready"
        self.started = self.clock()
        self.last_tick = self.started
        self.settled = None
        self.event("recovery_requested")
        self.message = (
            "Verifying stationary current-position hold before recovery motion."
            if self.arm_on
            else "Chassis-only pass ready; arm is not commanded."
        )

    def tick_endpoint(self, now):
        """No PID lead or multi-joint staging during the exceptional retreat."""
        actual = self.feedback()
        self.check_pose(actual.raw_deg, recovery=True)
        policy = retreat_policy(self.endpoint_policy)
        self.endpoint_progress = max(self.endpoint_progress, policy.progress(actual.raw_deg))
        if policy.progress(actual.raw_deg) < self.endpoint_progress - ALLOWANCE_DEG:
            raise ValueError(f"A{policy.joint} moved outward during inward recovery")
        path = self.paths["endpoint_recovery"]
        elapsed = min(now - self.started, path.duration)
        desired, rate = path.sample(elapsed)
        error = desired - actual.raw_deg
        if max(abs(error)) > self.tracking_deg:
            self.pause("Endpoint recovery tracking error; hold retained; recalculate.")
            return
        if now - self.started > path.duration + 10:
            self.pause("Endpoint recovery arrival timeout; hold retained; recalculate.")
            return
        self.check_pose(desired, recovery=True)
        speed = np.full(6, self.plan["endpoint_recovery"]["speed_deg_s"])
        self.last_observation = dict(time_s=now, stage=self.state,
            measured_raw_deg=actual.raw_deg.tolist(), measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
            target_raw_deg=desired.tolist(), age_ms=actual.age_ms.tolist())
        row = dict(time_s=now, stage=self.state, elapsed_s=now-self.started,
                   path_elapsed_s=elapsed, path_clock_scale=1.0, weld_repeat_index=0,
                   requested_raw_deg=desired.tolist(),
                   command_raw_deg=desired.tolist(), requested_rate_deg_s=rate.tolist(),
                   measured_raw_deg=actual.raw_deg.tolist(), measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
                   tracking_error_deg=error.tolist(), speed_limit_deg_s=speed.tolist(),
                   age_ms=actual.age_ms.tolist(), tracker=None, dispatch_state="requested")
        if len(self.trace) == self.trace.maxlen:
            self.trace_dropped += 1
        self.trace.append(row)
        try:
            self.arm.command(desired, speed)
            row["dispatch_state"] = "sent"
        except Exception:
            row["dispatch_state"] = "incomplete"
            raise
        arrived = (elapsed >= path.duration and max(abs(error)) <= self.arrival_deg
                   and max(abs(actual.velocity_deg_s)) < math.degrees(.03))
        self.settled = (now if self.settled is None else self.settled) if arrived else None
        if self.settled is not None and now - self.settled >= .2:
            # The special allowance ends before any normal preparation command.
            self.pose_check(actual.raw_deg, clearance_mm=RECOVERY_CLEARANCE_MM)
            self.pose_check(desired, clearance_mm=RECOVERY_CLEARANCE_MM)
            self.arm.configure_endpoint(None)
            self.endpoint_active = False
            self.event("endpoint_recovery_completed", duration_s=now-self.started,
                       measured_raw_deg=actual.raw_deg.tolist(), target_raw_deg=desired.tolist())
            self.state = "initial"
            self.started, self.settled = now, None
            self.preparation["home"].reset()
            if self.tracker is not None:
                self.tracker.reset(desired)
            self.message = "Endpoint backoff settled; normal limits restored; following checked recovery."

    def validate_weld_start(self):
        """Check the measured start without enabling the arc or starting motion."""
        if self.fault or self.state != "ready":
            raise ValueError("Reach the weld start before starting welding motion")
        if self.arm_on:
            if not self.arm_holding:
                raise ValueError("Arm hold is not active; calculate a new approach")
            actual = self.feedback(stationary=True).raw_deg
            if (
                max(
                    abs(
                        actual
                        - self.paths["weld"].positions[0]
                    )
                )
                > self.arrival_deg
            ):
                raise ValueError("Arm left the weld start; wait for the hold to settle or calculate a new approach")
            self.check_pose(actual)

    def start_weld(self):
        self.validate_weld_start()
        if self.arm_on and self.tracker is not None:
            self.tracker.reset(self.paths["weld"].positions[0])
            self.tracking_projection_scale = 1.0
        self.state = "welding"
        self.motion_frequency.reset()
        self.started = self.clock()
        self.last_tick = self.started
        self.settled = None
        self.event(
            "weld_started", continuous=self.continuous_weld,
            repeat_duration_s=(
                self.paths["weld"].duration if self.arm_on else self.plan["duration_s"]
            ),
        )
        self.message = (
            "Welding motion repeats until Pause / Hold."
            if self.continuous_weld else "Welding motion active; one planned pass."
        )

    def pause(self, reason=None, *, preserve_ready=True, cause=None):
        if self.estopped:
            return
        # Attempt both actions even when one transport fails.
        keep_ready = bool(
            preserve_ready and self.state == "ready" and self.plan is not None
            and not self.fault and (not self.arm_on or self.arm_holding)
        )
        errors = []
        if self.chassis is not None:
            try:
                self.chassis.stop()
            except Exception as exc:
                errors.append(str(exc))
        if self.arm_holding:
            try:
                self.arm.pause()
            except Exception as exc:
                errors.append(str(exc))
        if not keep_ready:
            self.plan = None
            self.paths = {}
        self.started = None
        self.settled = None
        if self.state != "fault" and not keep_ready:
            self.state = "paused"
        self.message = (
            "Ready: preparation retained; holding at the weld start. Press Start welding motion when ready."
            if keep_ready else
            "Paused: chassis zero, "
            + ("arm holding. " if self.arm_holding else "arm not enabled. ")
            + "Recalculate before restarting."
        )
        if reason:
            self.message = reason
        self.pause_cause = cause or ("motion_guard" if reason else "operator_input")
        self.event("pause", reason=reason, cause=self.pause_cause, ready_preserved=keep_ready)
        if errors:
            self.fail(RuntimeError("; ".join(errors)))

    @property
    def signal_light(self):
        """Owner state for the existing light bridge; E-stop always wins."""
        if self.estopped or self.fault:
            return "R"
        return "Y" if self.state in self.ACTIVE else "G"

    def emergency_stop(self):
        """Latch first, invalidate motion, and attempt every owned stop output.

        This stops welding motion. Actual arc-off requires a commissioned
        output interface; MAIN 2.0 currently supplies only a simulated hook.
        """
        self.estopped = True
        self.arm_on = self.chassis_on = self.arm_holding = False
        self.plan, self.paths, self.preparation = None, {}, {}
        self.started = self.settled = self.last_tick = None
        self.state = "estopped"
        self.pause_cause = "emergency_stop"
        errors = []
        if self.gun_stop is not None:
            try:
                self.gun_stop()
            except Exception as exc:
                errors.append("Welding gun stop: " + str(exc))
        for port, operation in ((self.arm, "disable"), (self.chassis, "emergency_stop")):
            if port is not None:
                try:
                    getattr(port, operation)()
                except Exception as exc:
                    errors.append(str(exc))
        if errors and self.fault is None:
            self.fault = "; ".join(errors)
        self.message = "E-stop latched: welding motion cancelled; reconnect with R before new commands."
        if errors:
            self.message += " Stop errors: " + "; ".join(errors)
        self.event("emergency_stop", cleanup_errors=errors, gun_stop_configured=self.gun_stop is not None)

    def reconnect(self, report_path):
        """Explicit recovery; check all owners, clear no latch on a failed check."""
        if not self.estopped:
            return self.reset_motor_fault(report_path)
        self.event("reconnect_requested", report_path=str(report_path))
        errors = []
        if self.gun_stop is not None:
            try:
                self.gun_stop()
            except Exception as exc:
                errors.append("Welding gun stop: " + str(exc))
        for port, operation, arguments in (
            (self.arm, "recover", (report_path,)),
            (self.chassis, "reconnect", ()),
        ):
            if port is not None:
                try:
                    getattr(port, operation)(*arguments)
                    if port is self.arm:
                        self.feedback(stationary=True)
                    else:
                        port.check()
                except Exception as exc:
                    errors.append(str(exc))
        if errors:
            # A partially recovered group remains stopped and cannot accept motion.
            self.emergency_stop()
            self.message += " Reconnect failed: " + "; ".join(errors)
            self.event("reconnect_failed", errors=errors)
            raise RuntimeError("; ".join(errors))
        self.estopped = False
        self.fault = None
        self.arm_on = self.chassis_on = self.arm_holding = False
        self.plan, self.paths, self.preparation = None, {}, {}
        self.started = self.settled = self.last_tick = None
        self.last_observation = None
        self.recovery_stops = []
        self.recovery_index = 0
        self.hold_deviated = False
        self.endpoint_policy = self.measured_start = None
        self.endpoint_active = False
        self.endpoint_progress = None
        self.state = "idle"
        self.message = "Reconnect verified. Outputs remain disarmed; select outputs and calculate a fresh path."
        self.event("reconnect_completed", outputs_armed=False)

    def disable_arm(self):
        self.pause(preserve_ready=False, cause="disable")
        try:
            if self.arm is not None:
                self.arm.disable()
        finally:
            self.arm_on = False
            self.arm_holding = False
        self.event("arm_disabled")

    def reset_motor_fault(self, report_path):
        """Explicit recovery through the connected owner; never resume a plan."""
        if not self.fault or self.arm is None:
            raise ValueError("No connected arm fault to reset")
        if self.arm_holding or self.state in self.ACTIVE:
            raise ValueError("Disable motion before resetting a motor fault")
        previous = self.fault
        self.event("motor_reset_requested", fault=previous, report_path=str(report_path))
        self.state = "resetting"
        try:
            if self.chassis is not None:
                self.chassis.stop()
                self.chassis.check()
            self.arm.recover(report_path)
            self.feedback(stationary=True)
        except Exception as exc:
            self.state = "fault"
            self.message = f"FAULT: {previous}; motor reset failed: {exc}"
            self.event("motor_reset_failed", error=str(exc), original_fault=previous)
            raise
        self.fault = None
        self.arm_on = self.chassis_on = self.arm_holding = False
        self.plan, self.paths, self.preparation = None, {}, {}
        self.started = self.settled = self.last_tick = None
        self.last_observation = None
        self.recovery_stops = []
        self.recovery_index = 0
        self.hold_deviated = False
        self.endpoint_policy = None
        self.measured_start = None
        self.endpoint_active = False
        self.endpoint_progress = None
        self.state = "idle"
        self.message = "Motor fault reset verified. Motors remain disabled; select outputs and calculate a fresh path."
        self.event("motor_reset_completed", original_fault=previous, motors_enabled=False)

    def fail(self, error):
        primary = self.fault is None
        if primary:
            self.fault = str(error)
        self.state = "fault"
        self.plan = None
        self.paths = {}
        cleanup = []
        for port in (self.chassis, self.arm):
            if port is not None:
                try:
                    port.stop() if port is self.chassis else port.disable()
                except Exception as exc:
                    cleanup.append(str(exc))
        self.arm_holding = False
        self.arm_on = False
        self.chassis_on = False
        self.message = "FAULT: " + self.fault
        self.event(
            "fault" if primary else "secondary_fault",
            error=str(error),
            primary_fault=self.fault,
            cleanup_errors=cleanup,
        )

    def tick(self, *, dispatch_chassis=True):
        if self.estopped or self.fault:
            return
        now = self.clock()
        try:
            dt = 0.0 if self.last_tick is None else now - self.last_tick
            if self.state in self.ACTIVE and self.last_tick is not None:
                if not 0 <= dt <= self.max_gap_s + 1e-9:
                    self.pause(
                        "Control timing gap: paused without catching up missed motion."
                    )
                    self.last_tick = now
                    return
                dt = min(dt, self.max_gap_s)  # Ignore floating-point boundary noise.
            self.last_tick = now
            if self.arm_holding:
                if self.state in ("endpoint_recovery", "initial", "approach", "welding"):
                    getattr(self.arm, "begin_cycle", self.arm.poll)()
                else:
                    self.arm.poll()
            if self.chassis is not None:
                self.chassis.check()
                # Once commanded, the native ENCOS owner also leases zero targets.
                # Refresh only zero while idle/paused; never a previous feed value.
                if dispatch_chassis and self.state != "welding":
                    self.chassis.stop()
            if self.state not in self.ACTIVE:
                if (
                    self.arm_on
                    and self.arm_holding
                    and self.state in ("ready", "complete")
                ):
                    self.observe_endpoint_hold(now)
                return
            elapsed = now - self.started
            if (self.state != "welding" and self.active_preparation_deadline_s is not None
                    and self.preparation_started_at is not None
                    and now - self.preparation_started_at > self.active_preparation_deadline_s):
                measured = now - self.preparation_started_at
                self.event("preparation_deadline_exceeded", elapsed_s=measured,
                           deadline_s=self.active_preparation_deadline_s)
                self.pause(f"Preparation exceeded {self.active_preparation_deadline_s:g} s "
                           f"({measured:.2f} s observed); weld-ready was not reached. Holding; recalculate.",
                           preserve_ready=False, cause="preparation_deadline")
                return
            if not self.arm_on:
                if self.state == "welding" and (
                    self.continuous_weld or elapsed < self.plan["duration_s"]
                ):
                    if dispatch_chassis and self.chassis_on:
                        self.chassis.velocity(self.plan["feed_m_s"])
                else:
                    if dispatch_chassis and self.chassis is not None:
                        self.chassis.stop()
                    self.state = "complete"
                    self.event("completed")
                return
            if self.state == "endpoint_recovery":
                self.tick_endpoint(now)
                return
            if self.state == "verifying_hold":
                actual = self.feedback()
                self.last_observation = dict(
                    time_s=now, stage=self.state,
                    measured_raw_deg=actual.raw_deg.tolist(),
                    measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
                    age_ms=actual.age_ms.tolist(),
                )
                self.check_pose(actual.raw_deg, recovery=True, measured=True)
                hold_error = actual.raw_deg - self.hold_reference
                start_error = actual.raw_deg - self.startup_path().positions[0]
                if max(abs(hold_error)) > START_TOLERANCE_DEG:
                    axis = int(np.argmax(abs(hold_error)))
                    self.pause(
                        f"Hold activation drift A{axis+1}: {hold_error[axis]:+.3f} deg from fixed target "
                        f"(limit {START_TOLERANCE_DEG:.3f}); inspect and recalculate recovery."
                    )
                    return
                # A small enable transient can cross the old plan tolerance
                # while staying close to the fresh hold target. Wait for it;
                # do not start any path until the configured start tolerance and
                # continuous stationary dwell both pass. The 2 s deadline stays.
                stationary = (max(abs(actual.velocity_deg_s)) < math.degrees(0.03)
                              and max(abs(start_error)) <= START_TOLERANCE_DEG)
                self.settled = (
                    (now if self.settled is None else self.settled)
                    if stationary
                    else None
                )
                if self.settled is not None and now - self.settled >= 0.2:
                    if self.endpoint_active:
                        # Use the settled encoder pose for the first retreat
                        # target, including any quantization change at enable.
                        self.refresh_endpoint_start(actual.raw_deg)
                        self.endpoint_progress = max(self.endpoint_progress, retreat_policy(self.endpoint_policy).progress(actual.raw_deg))
                        self.arm.configure_endpoint(self.endpoint_policy)
                    self.state = "endpoint_recovery" if self.endpoint_active else "initial"
                    self.started, self.settled = now, None
                    self.event("hold_verified", raw_deg=actual.raw_deg.tolist())
                    self.message = (f"Hold verified; retreating A{retreat_policy(self.endpoint_policy).joint} inward at ≤1°/s." if self.endpoint_active
                                    else "Hold verified; following checked recovery waypoints to standby.")
                    if self.endpoint_active:
                        self.event("endpoint_recovery_started", policy=self.endpoint_policy)
                elif elapsed > 2.0:
                    axis = int(np.argmax(abs(start_error)))
                    self.pause(
                        f"Hold did not settle at the checked start: A{axis+1} offset "
                        f"{start_error[axis]:+.3f} deg (limit {START_TOLERANCE_DEG:.3f}); "
                        "no recovery motion started. Recalculate."
                    )
                return
            key = {"initial": "home", "approach": "approach", "welding": "weld"}[
                self.state
            ]
            path = self.paths[key]
            offset = (
                self.recovery_stops[self.recovery_index - 1]
                if key == "home" and self.recovery_index
                else 0
            )
            end = (
                self.recovery_stops[self.recovery_index]
                if key == "home"
                else path.duration
            )
            duration = end - offset
            looping = key == "weld" and self.continuous_weld
            actual = self.feedback()
            if key == "weld":
                self.motion_frequency.update(self.clock(), actual.raw_deg, actual.age_ms)
            self.last_observation = dict(
                time_s=now,
                stage=self.state,
                measured_raw_deg=actual.raw_deg.tolist(),
                measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
                age_ms=actual.age_ms.tolist(),
            )
            self.check_pose(actual.raw_deg, recovery=key == "home", measured=True)
            preparation = self.preparation.get(key)
            if preparation is not None:
                # PID lead cannot make a loaded shaft follow an infeasible
                # clock. Retain nominal speed while tracking is healthy and
                # brake the shared reference before lag reaches the hard trip.
                desired, rate = preparation.advance(dt, actual.raw_deg, offset, end)
                path_elapsed = preparation.elapsed
            else:
                # The checked periodic cubic closes position, velocity and
                # acceleration. Repeat its phase without a dwell or new enable.
                path_elapsed = elapsed % duration if looping else min(elapsed, duration)
                desired, rate = path.sample(path_elapsed)
                if key == "weld" and self.weld_response is not None:
                    desired, rate = self.weld_response.reference(elapsed)
            error = desired - actual.raw_deg
            if max(abs(error)) > self.tracking_deg:
                axis = int(np.argmax(abs(error)))
                self.pause(
                    f"Tracking error A{axis+1}: {error[axis]:+.3f} deg; paused both components; inspect and replan."
                )
                return
            envelope = self.plan.get("stage_limits", {}).get(key, {})
            ceiling = np.broadcast_to(
                np.asarray(
                    envelope.get(
                        "speed_deg_s",
                        self.plan.get(
                            "raw_speed_limits_deg_s", self.plan["max_speed_deg_s"]
                        ),
                    ),
                    dtype=float,
                ),
                (6,),
            )
            # Mode 2 velocity is a ceiling, not velocity feedforward. Keep the
            # checked allowance through motion and endpoint holding; shrinking
            # it with reference velocity/error throttles the drive near arrival.
            speed = (
                np.minimum(ceiling, self.plan["max_speed_deg_s"])
                if preparation is not None else ceiling.copy()
            )
            timeout = (
                preparation.timeout_reason(
                    now, actual.raw_deg, desired, at_end=path_elapsed >= duration
                )
                if preparation is not None
                else (
                    "Arrival timeout; no next stage started."
                    if not looping and elapsed > duration + 10
                    else None
                )
            )
            if timeout:
                self.event(
                    (
                        "preparation_incomplete"
                        if preparation is not None
                        else "arrival_timeout"
                    ),
                    path_elapsed_s=path_elapsed,
                    path_duration_s=duration,
                    measured_raw_deg=actual.raw_deg.tolist(),
                    target_raw_deg=path.sample(end)[0].tolist(),
                    reason=timeout,
                )
                self.pause(timeout)
                return
            command = desired
            tracker_data = None
            if self.tracker is not None:
                acceleration = np.broadcast_to(np.asarray(envelope.get(
                    "acceleration_deg_s2", self.plan["max_accel_deg_s2"]
                ), dtype=float), (6,))
                feedforward, response_trace = None, None
                if key == "weld" and self.weld_response is not None:
                    feedforward, response_trace = self.weld_response.sample(
                        elapsed, desired, actual.raw_deg,
                    )
                command = self.tracker.step(
                    desired, rate, actual.raw_deg, actual.velocity_deg_s,
                    dt, speed, acceleration,
                    endpoint=not looping and path_elapsed >= duration,
                    remaining_s=None if looping else max(0, duration - path_elapsed),
                    adapt=preparation is not None,
                    position_bounds=None if preparation is None else preparation.position_bounds,
                    correction_mask=self.weld_correction_mask if key == "weld" else None,
                    sampled_reference=key == "weld",
                    feedforward_reference=feedforward,
                    project=lambda reference, target: self.project_tracking_target(
                        reference, target, recovery=key == "home", dt=dt),
                )
                if max(abs(command - desired)) > self.tracker.settings.max_correction_deg + 1e-9:
                    self.pause("Tracking correction bound reached; hold retained; recalculate.")
                    return
                # A virtual position lead is not the measured physical path.
                # Check both the actual shaft pose (above) and the final shaped
                # target, including raw/cable bounds, before each dispatch.
                try:
                    self.check_pose(command, recovery=key == "home")
                except ValueError as exc:
                    self.pause(f"Tracking correction blocked: {exc}; hold retained; recalculate.")
                    return
                tracker_data = self.tracker.last
                if response_trace is not None:
                    tracker_data["weld_response"] = response_trace
                tracker_data["clearance_correction_scale"] = self.tracking_projection_scale
            if len(self.trace) == self.trace.maxlen:
                self.trace_dropped += 1
            self.trace.append(
                dict(
                    time_s=now,
                    stage=self.state,
                    elapsed_s=elapsed,
                    path_elapsed_s=path_elapsed,
                    weld_repeat_index=int(elapsed // duration) if looping else 0,
                    path_clock_scale=1.0 if preparation is None else preparation.scale,
                    tracking_error_deg=error.tolist(),
                    requested_raw_deg=desired.tolist(),
                    command_raw_deg=command.tolist(),
                    tracker=tracker_data,
                    measured_raw_deg=actual.raw_deg.tolist(),
                    requested_rate_deg_s=rate.tolist(),
                    measured_velocity_deg_s=actual.velocity_deg_s.tolist(),
                    speed_limit_deg_s=speed.tolist(),
                    age_ms=actual.age_ms.tolist(),
                    dispatch_state="requested",
                )
            )
            try:
                self.arm.command(command, speed)
                self.trace[-1]["dispatch_state"] = "sent"
            except Exception:
                self.trace[-1]["dispatch_state"] = "incomplete"
                raise
            if dispatch_chassis:
                if self.state == "welding" and self.chassis_on and (
                    looping or elapsed < path.duration
                ):
                    self.chassis.velocity(self.plan["feed_m_s"])
                elif self.chassis is not None:
                    self.chassis.stop()
            if not looping and path_elapsed >= duration:
                stationary = max(abs(actual.velocity_deg_s)) < math.degrees(0.03)
                arrived = max(abs(error)) <= self.arrival_deg and stationary
                if self.tracker is not None:
                    arrived = arrived and self.tracker.at_endpoint(desired)
                self.settled = (
                    (now if self.settled is None else self.settled) if arrived else None
                )
                if self.settled is not None and now - self.settled >= 0.2:
                    if self.state == "initial":
                        self.event(
                            "recovery_waypoint_arrived",
                            waypoint=self.recovery_index + 1,
                        )
                        self.recovery_index += 1
                        self.started = now
                        self.settled = None
                        preparation.reset()
                        if self.tracker is not None:
                            self.tracker.reset(desired)
                        if self.recovery_index == len(self.recovery_stops):
                            if self.plan.get('recovery', {}).get('surface_departure'):
                                self.pose_check(actual.raw_deg, clearance_mm=RECOVERY_CLEARANCE_MM)
                                self.pose_check(desired, clearance_mm=RECOVERY_CLEARANCE_MM)
                            if self.measured_start is not None:
                                self.pose_check(actual.raw_deg, clearance_mm=RECOVERY_CLEARANCE_MM)
                                self.pose_check(desired, clearance_mm=RECOVERY_CLEARANCE_MM)
                                self.arm.configure_start_recovery(None)
                                self.measured_start = None
                                self.event("measured_start_recovery_completed")
                            self.state = "approach"
                            self.message = "Standby reached; moving to weld start."
                        else:
                            self.message = "Recovery waypoint settled; continuing the checked route."
                    elif self.state == "approach":
                        self.arm.finish_trajectory()
                        self.state = "ready"
                        self.preparation_completed_s = now - self.preparation_started_at if self.preparation_started_at is not None else None
                        self.event("preparation_completed", elapsed_s=self.preparation_completed_s,
                                   deadline_s=self.active_preparation_deadline_s)
                        self.message = "Weld start reached; all six motors holding. Press Start welding motion."
                    else:
                        self.arm.finish_trajectory()
                        self.state = "complete"
                        self.message = "Pass complete; chassis stopped, arm holding."
                    self.event(
                        "stage_arrived",
                        from_stage=key,
                        target_raw_deg=desired.tolist(),
                        measured_raw_deg=actual.raw_deg.tolist(),
                        error_deg=error.tolist(),
                        speed_limit_deg_s=speed.tolist(),
                        arrival_tolerance_deg=self.arrival_deg,
                    )
        except TrajectoryPaused as exc:
            self.pause(str(exc), cause=self.intent_pause_cause() if self.intent_pause_cause else "intent_cancelled")
        except Exception as exc:
            self.fail(exc)

    def close(self):
        errors = []
        self.pause(preserve_ready=False, cause="close")
        for port in (self.chassis, self.arm):
            if port is not None:
                try:
                    port.close()
                except Exception as exc:
                    errors.append(str(exc))
        self.arm_holding = False
        if errors:
            self.fail(RuntimeError("; ".join(errors)))


def chassis_only_plan(settings):
    return dict(
        schema="forge.weld_motion_plan",
        version=1,
        arm_enabled=False,
        chassis_enabled=True,
        duration_s=settings.cycles / settings.hz * settings.time_scale,
        feed_m_s=settings.feed_m_s / settings.time_scale,
        effective_hz=settings.hz / settings.time_scale,
        hardware_qualified=False,
    )
