"""FORGE Main Program for arm and chassis control. Default is simulation; hardware is explicit."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from datetime import datetime, timezone
import json
import multiprocessing
import os
from pathlib import Path
import queue
import sys
import threading
import time

from motors.arm_calibration import CalibrationMap, digest
from motors.safety import SafetyLink
from controls.controller.calibration import select_a1_encoder_branch, nearest_a1_recovery_branch
from controls.controller.limits import WELD_RIG, arm_torque_trips
from controls.tools.tracking import tracking_settings as selected_tracking_settings
from controls.tools.session_paths import main_output_path
from .main_options import main_features
from .welding_bridge import WelderMotionBridge
from controls.controller.weld_plan import (
    Settings,
    WeldGeometry,
    initial_from_model,
    audit,
)
from .weld_control import WeldController
from controls.tools.planning import build_plan, controller_class, selected_tool_identity
from .weld_recording import SessionJournal, cached_arm_evidence, cached_chassis_evidence
from .weld_dashboard import controller_presentation, state_summary, feedback_live_expected, chassis_summary


def read_start_report(path, mapping):
    """Load historical disabled feedback for offline reproduction, never hardware."""
    from controls.controller.weld_plan import finite_vector

    report = json.loads(Path(path).read_text())
    rows = report.get("feedback", [])
    if report.get("passed") is not True or len(rows) != 6:
        raise ValueError("Start report must be a passed six-axis disabled diagnostic")
    if sorted(row.get("joint", 0) for row in rows) != list(range(1, 7)):
        raise ValueError("Start report must contain each joint A1-A6 exactly once")
    if any(row.get("enabled") is not False or row.get("status") != 0 for row in rows):
        raise ValueError("Start report contains enabled or faulted motors")
    raw = finite_vector(
        [row["raw_position_deg"] for row in sorted(rows, key=lambda row: row["joint"])],
        "recorded start",
    ).tolist()
    mapping.pose({str(i): q for i, q in enumerate(raw, 1)})
    return raw


def make_window(args, mapping, initial, settings, root):
    from PyQt5 import QtCore, QtGui, QtWidgets
    from .weld_ports import ArmOwner, SimulatedArm, ChassisOwner
    from teleop.arm_telemetry_widgets import TelemetryPanel, AXIS_COLORS

    features = main_features(args)
    simulated_welder, wall_mode = features.simulated_welder, features.wall
    mounted = getattr(args, "mounted_recovery_context", None)
    if mounted and args.execute:
        raise ValueError("Mounted study integration is simulation-only")
    if wall_mode:
        from dataclasses import replace
        settings = replace(settings, wall_gravity_envelope=True)
        from .wall_control import KeyboardIntent, WallCoordinator, WallChassisOwner
        from .wall_recording import arm_telemetry, export_session
    session_output_path = main_output_path
    a1_trial = getattr(args, "weld_a1_shaper_only", False)
    tracker_settings = (
        selected_tracking_settings(weld_a1_shaper_only=a1_trial)
        if getattr(args, "tracker", "pid") == "pid" else None
    )
    tracker_document = None if tracker_settings is None else tracker_settings.document()
    response_profile = getattr(args, "weld_response_document", None)
    if response_profile is not None:
        tracker_document["weld_response_profile"] = response_profile

    class OwnerThread(QtCore.QThread):
        status = QtCore.pyqtSignal(object)
        preview_plan = QtCore.pyqtSignal(object)
        preview_mapping = QtCore.pyqtSignal(object, object)

        def __init__(self):
            super().__init__()
            self.commands = queue.Queue(maxsize=16)
            self.command_revision = 0
            self.cancel = threading.Event()
            self.cancel_cause = "operator_input"
            self.finish = threading.Event()
            self.foreground = threading.Event()
            self.focus_stop = threading.Event()
            self.focus_generation = 0
            self.heartbeat = time.monotonic()
            self.heartbeat_expired = False
            self.resetting = threading.Event()
            self.estop_gate = threading.Event()
            self.estop_pending = threading.Event()
            self.estop_generation = 0
            self.safety_lock = threading.Lock()
            self.safety = None
            self.safety_available = False
            self.controller = None
            self.wall = None
            self.wall_keys = KeyboardIntent() if wall_mode else None
            self.wall_hold_after_reset = False
            self.welder = None
            if simulated_welder:
                from welding_machine.cell import WeldingCell
                self.welder = WeldingCell()
            self.welding = WelderMotionBridge(self.welder)
            self.mapping, self.initial = mapping, list(initial)
            self.pending = None
            self.planning_started = None
            self.request = None
            self.report = None
            self.failed = False
            self.worker_error = None
            self.journal = None
            self.storage_fault = None
            self.storage_request = None
            self.storage_wake = threading.Event()
            self.storage_opening = False
            self.storage_history = []
            self.recorded_events = 0
            self.recorded_plan = None
            self.executor = ProcessPoolExecutor(
                max_workers=1, mp_context=multiprocessing.get_context("spawn")
            )

        def send(self, action, *values, remote=False):
            if wall_mode:
                if action == "wall_reset_hold":
                    self.wall_hold_after_reset = True
                    action = "reset"
                if action in ("pause", "disable", "select", "reset", "estop", "wall_stage", "wall_hold", "calculate", "initial"):
                    self.wall_keys.clear()
                if action == "estop":
                    self.wall_hold_after_reset = False
            if self.welder is not None:
                if action in ("welder_arm", "welder_service", "weld"):
                    values = (*values, self.welder.command_token())
                if action == "estop":
                    self.welder.stop("Software E-stop", estop=True)
                elif action in ("pause", "disable", "select", "reset", "calculate", "initial",
                                "welder_release", "welder_disarm", "wall_stage", "wall_crawl", "wall_hold", "wall_reset_hold"):
                    self.welder.stop(action)
                if action in ("welder_release", "welder_disarm"):
                    # A release must invalidate a press still waiting in the queue.
                    while True:
                        try:
                            self.commands.get_nowait()
                        except queue.Empty:
                            break
                    return
            if action == "estop":
                # Set cancellation before any ROS work or queue operations.
                # The motor owner alone performs stop/recovery transport calls.
                with self.safety_lock:
                    self.estop_generation += 1
                    self.estop_gate.set()
                    self.estop_pending.set()
                    if self.storage_fault is not None:
                        self.storage_request = None
                        if not self.storage_opening:
                            self.resetting.clear()
                if self.storage_fault is not None:
                    self.storage_status()
                    self.storage_wake.set()
                self.cancel.set()
                self.cancel_cause = "emergency_stop"
                while True:
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break
                if not remote and self.safety is not None:
                    self.safety.estop()
                return
            if self.storage_fault is not None:
                self.wall_hold_after_reset = False
                if action in ("reset", "recover_storage"):
                    with self.safety_lock:
                        if self.resetting.is_set() or self.finish.is_set():
                            return
                        directory = values[0] if action == "recover_storage" else None
                        self.storage_request = (self.estop_generation, directory)
                        self.resetting.set()
                    self.storage_status()
                    self.storage_wake.set()
                return  # No stale selections/service commands survive startup failure.
            if action == "recover_storage":
                return
            if action == "reset" and (self.controller is None or not (
                self.controller.estopped or self.controller.fault
            )):
                self.wall_hold_after_reset = False
                return  # Another panel's R must not interrupt healthy welding.
            if self.estop_gate.is_set() and action != "reset":
                return
            if self.resetting.is_set():
                return  # Recovery owns the transport; require fresh input afterward.
            if action == "reset" and not remote and self.safety is not None:
                try:
                    self.safety.reconnect()
                except RuntimeError:
                    # The shared link records the reason for the status panel.
                    # Keep local inhibition when remote reconnect cannot be sent.
                    self.send("estop", remote=True)
                # Connected links deliver this request once through ROS; the
                # offline link invokes the same receive callback synchronously.
                return
            if action == "reset":
                with self.safety_lock:
                    values = ((self.estop_generation, self.wall_hold_after_reset) if wall_mode
                              else (self.estop_generation,))
                    self.wall_hold_after_reset = False
            if action in ("pause", "disable", "select", "reset", "wall_stage"):
                self.cancel_cause = {"select": "output_selection", "pause": "operator_input"}.get(action, action)
                self.cancel.set()
                while True:
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break
            self.command_revision += 1
            revision = self.command_revision
            try:
                self.commands.put_nowait((action, values, self.focus_generation, revision))
            except queue.Full:
                self.cancel_cause = "queue_full"
                self.cancel.set()
                return None
            return revision

        def set_foreground(self, active):
            if active:
                self.foreground.set()
            else:
                self.foreground.clear()
                if wall_mode:
                    self.wall_keys.clear()
                if self.welder is not None:
                    self.welder.stop("Window focus lost; explicitly re-arm")
                self.focus_generation += 1
                # Latch even a brief loss until the owner handles it. This also
                # interrupts an enable already in progress, before another tick.
                self.focus_stop.set()

        def motion_allowed(self):
            return (
                self.foreground.is_set()
                and not self.focus_stop.is_set()
                and not self.cancel.is_set()
                and not self.estop_gate.is_set()
                and not self.finish.is_set()
                and time.monotonic() - self.heartbeat < 0.15
            )

        def pause_for_focus_loss(self):
            if self.foreground.is_set() and not self.focus_stop.is_set():
                return
            newly_lost = self.focus_stop.is_set()
            self.focus_stop.clear()
            c = self.controller
            if c.state in c.ACTIVE or (c.state == "ready" and newly_lost):
                c.pause(cause="focus_loss")
                c.message = "Window focus lost. " + c.message

        def intent_pause_cause(self):
            """Label cancellation during dispatch without changing stop behavior."""
            if self.focus_stop.is_set() or not self.foreground.is_set():
                return "focus_loss"
            if time.monotonic() - self.heartbeat >= .15:
                return "ui_heartbeat"
            if self.finish.is_set():
                return "close"
            return self.cancel_cause if self.cancel.is_set() else "intent_cancelled"

        def reset_motor_fault(self, estop_generation, hold_after=False):
            c = self.controller
            with self.safety_lock:
                # A reset already dequeued by this thread must not acknowledge
                # an E-stop that arrived after the reset was requested.
                if estop_generation != self.estop_generation:
                    return
                self.resetting.set()
            try:
                if not c.estopped and (not c.fault or (c.arm is None and not wall_mode)):
                    raise ValueError("No E-stop or connected arm fault to reset")
                self.clear_planning()
                self.record_evidence("before_motor_reset")
                self.status.emit(dict(
                    state="resetting", message="Saving fault evidence and verifying disabled, stationary motors…",
                    pending=False, arm_on=False, chassis_on=False, raw_deg=None,
                ))
                journal = getattr(args, "journal_path", None)
                evidence = (
                    Path(journal).with_suffix(".json") if journal else
                    root / "build" / "weld" / f"reset-{time.time_ns()}.json"
                )
                if args.execute and not self.safety.connected:
                    raise ValueError(self.safety.error or "Safety link unavailable; reconnect is inhibited")
                reset_started = time.monotonic()
                if wall_mode and c.fault and not c.estopped:
                    c.emergency_stop()  # Close the faulted wheel bridge before query-only reconnect.
                c.reconnect(evidence)
                with self.safety_lock:
                    interrupted = self.estop_generation != estop_generation
                    if not interrupted:
                        self.estop_gate.clear()
                        if self.welder is not None:
                            self.welder.connect()
                if interrupted:
                    # A new stop arrived during recovery; it wins over reset.
                    c.emergency_stop()
                elif wall_mode:
                    self.wall.interrupt()
                    eligible = (hold_after and c.chassis is not None and self.foreground.is_set()
                                and not self.focus_stop.is_set() and not self.finish.is_set()
                                and time.monotonic() - self.heartbeat < .15)
                    if eligible:
                        c.chassis.request_hold()
                        c.message = "Reset verified; capturing a NEW stationary wheel hold. Arm stays disarmed."
                    c.event("wall_reset_completed", elapsed_s=time.monotonic() - reset_started,
                            wheel_hold_requested=bool(eligible), arm_enabled=False)
            except Exception:
                # A peer may already have completed its independent recovery.
                # Re-latch all participants when any owned recovery fails.
                self.safety.estop()
                raise
            finally:
                while True:
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break
                self.cancel.clear()
                self.resetting.clear()
                self.record_evidence("after_motor_reset")

        def sync_welder(self):
            self.welding.sync(self.controller, self.motion_allowed(), self.wall, self.journal)

        def handle_emergency(self):
            if self.estop_pending.is_set():
                self.estop_pending.clear()
                self.clear_planning()
                self.safety.publish_light("R")
                self.controller.emergency_stop()
                self.cancel.clear()

        def clear_planning(self):
            if self.pending is not None:
                self.pending.cancel()
            self.pending = None
            self.planning_started = None
            self.request = None

        def record_evidence(self, kind="sample"):
            c = self.controller
            if self.journal is None or c is None:
                return
            if c.last_accepted_plan is not self.recorded_plan:
                self.recorded_plan = c.last_accepted_plan
                self.journal.record(dict(kind="accepted_plan", plan=self.recorded_plan))
            events = c.events[self.recorded_events :]
            self.recorded_events = len(c.events)
            if (
                kind == "sample"
                and not wall_mode
                and not events
                and not c.arm_holding
                and c.state not in c.ACTIVE
            ):
                return
            self.journal.record(
                dict(
                    kind=kind,
                    time_s=time.monotonic(),
                    state=c.state,
                    message=c.message,
                    events=events,
                    fault=c.fault,
                    pause_cause=c.pause_cause,
                    observation=c.last_observation,
                    measured_motion=c.motion_frequency.result if c.state == "welding" else None,
                    last_command=None if not c.trace else c.trace[-1],
                    arm=cached_arm_evidence(c.arm),
                    chassis=cached_chassis_evidence(c.chassis),
                    **(dict(wall=self.wall.snapshot(), wall_arm=arm_telemetry(c.arm))
                       if self.wall is not None else {}),
                    dropped_records=self.journal.dropped,
                )
            )

        def storage_status(self):
            """A startup storage fault is recoverable even without a controller."""
            with self.safety_lock:
                stopped = self.estop_gate.is_set()
                recovering = self.resetting.is_set()
                error = self.storage_fault
            self.status.emit(dict(
                state="estopped" if stopped else "resetting" if recovering else "fault",
                message=str(error),
                fault=error, storage_fault=error, storage_recovery=True,
                reset_available=not recovering, pending=False,
                arm_on=False, chassis_on=False, holding=False, raw_deg=None,
                feed_m_s=0, safety_available=self.safety_available,
                safety_error=None if self.safety is None else self.safety.error,
                signal_light="R", welder=None if self.welder is None else self.welder.snapshot(),
                journal_error=error, journal_path=str(getattr(args, "journal_path", "")),
            ))

        def open_journal(self):
            """Wait for explicit storage recovery; never restart a motor owner.

            This runs before construction of either motion owner. New E-stops
            invalidate in-flight recovery and all queued motion is discarded.
            """
            recovery_generation = None
            while not self.finish.is_set():
                with self.safety_lock:
                    self.storage_opening = True
                try:
                    report_path = Path(getattr(args, "output", None) or
                                       Path(args.journal_path).with_suffix(".json"))
                    if report_path.exists():
                        raise FileExistsError(f"Existing report is protected: {report_path}")
                    journal = SessionJournal(args.journal_path)
                    with self.safety_lock:
                        interrupted = (self.finish.is_set() or
                            recovery_generation is not None and recovery_generation != self.estop_generation)
                        if not interrupted:
                            self.storage_opening = False
                            self.journal = journal
                            self.storage_fault = None
                            self.storage_request = None
                            self.resetting.clear()
                            if recovery_generation is not None:
                                self.estop_gate.clear()
                                self.estop_pending.clear()
                                self.cancel.clear()
                                self.storage_history.append(dict(
                                    event="storage_recovered", path=str(args.journal_path),
                                    outputs_armed=False,
                                ))
                                while True:
                                    try:
                                        self.commands.get_nowait()
                                    except queue.Empty:
                                        break
                    if not interrupted:
                        return True
                    journal.close()
                    if self.finish.is_set():
                        return False
                    error = "A new E-stop interrupted storage recovery; press R again when ready."
                except OSError as exc:
                    error = str(exc)
                    self.storage_history.append(dict(
                        event="storage_failed", path=str(args.journal_path),
                        error=error, errno=exc.errno,
                    ))
                with self.safety_lock:
                    self.storage_opening = False
                    self.storage_fault = error
                    self.storage_request = None
                    self.resetting.clear()
                self.storage_status()
                # A finite wait keeps Close responsive. There is no timed retry.
                while not self.finish.is_set():
                    self.storage_wake.wait(.05)
                    self.storage_wake.clear()
                    with self.safety_lock:
                        request = self.storage_request
                        self.storage_request = None
                        if request is None or request[0] != self.estop_generation:
                            continue
                        recovery_generation, directory = request
                        self.resetting.set()
                    args.output = session_output_path(directory=directory)
                    args.journal_path = args.output.with_suffix(".jsonl")
                    self.storage_history.append(dict(
                        event="storage_retry_requested", path=str(args.journal_path),
                    ))
                    self.storage_status()
                    print(f"Recovery journal: {args.journal_path}", flush=True)
                    break
            self.failed = True
            self.worker_error = "Session storage was not recovered: " + str(self.storage_fault)
            return False


        def run(self):
            arm = chassis = None
            c = None
            try:
                if self.welder is not None:
                    self.welder.start()
                self.safety = SafetyLink(
                    lambda: self.send("estop", remote=True),
                    lambda: self.send("reset", remote=True),
                    required=bool(args.execute),
                )
                self.safety_available = self.safety.start()
                if getattr(args, "journal_path", None):
                    if not self.open_journal():
                        return
                    self.journal.record(
                        dict(
                            kind="session",
                            schema="forge.weld_motion_journal",
                            version=1,
                            simulated=not args.execute,
                            measured_hardware_start=bool(args.execute and args.arm),
                            a2_rest_recovery_requested=getattr(args, "a2_rest_recovery", False),
                            runtime_geometry_policy=("explicit mechanical guards; advisory scene in preview"
                                                     if args.execute else "full scene"),
                            spatial_clearance_policy="advisory" if args.execute else "enforced",
                            preview_floor_policy="strict" if mounted else "advisory",
                            mounted_recovery=mounted,
                            a1_recovery_policy="nearest adjacent equivalent target from fresh stationary feedback" if args.execute else "explicit simulation branch",
                            continuous_weld=not getattr(args, "single_pass", False),
                            settings=asdict(settings),
                            tracker=tracker_document,
                            display_axis_colors={f"A{i+1}": color for i, color in enumerate(AXIS_COLORS)},
                            mapping=mapping.document,
                            initial_raw_deg=list(initial),
                            created_utc=datetime.now(timezone.utc).isoformat(),
                        )
                    )
                if self.journal is not None:
                    for event in self.storage_history:
                        self.journal.record(dict(kind="session_storage", **event))
                # Load the model before opening hardware. This guard uses only
                # cached six-axis feedback and never acquires a transport owner.
                geometry_class = WeldGeometry
                if mounted:
                    from controls.controller.mounted_geometry import MountedGeometry
                    geometry_class = MountedGeometry
                geometry = (geometry_class(mapping, enforce_spatial_clearance=not args.execute,
                                         runtime_guards=bool(args.execute))
                            if args.arm else None)
                if args.arm:
                    if args.execute:
                        from motors.arm_bench import read_arm_plan

                        plan, joints = read_arm_plan(args.arm_profile)
                        if tuple(joints) != tuple(range(1, 7)):
                            raise ValueError("All six arm joints are required")
                        if (settings.torque_trips_nm is not None
                                and arm_torque_trips(plan) != settings.torque_trips_nm):
                            raise ValueError("Arm torque trips changed since startup; reopen the panel")
                        plan.update(
                            fixture_confirmed=True,
                            fixture_mode="supported",
                            supported_confirmed=True,
                        )
                        if self.journal is not None:
                            self.journal.record(dict(
                                kind="arm_configuration", profile=plan,
                                profile_source=str(args.arm_profile),
                            ))
                        from controls.controller.limits import motor_constraints

                        ceilings = motor_constraints(
                            root,
                            settings.max_speed_deg_s,
                            profile=settings.limit_profile,
                            torque_trips_nm=settings.torque_trips_nm,
                        )
                        arm = ArmOwner(
                            plan,
                            mapping.document,
                            port=args.port,
                            max_speed_deg_s=max(
                                row["deployment_deg_s"] for row in ceilings["joints"]
                            ),
                            motion_allowed=self.motion_allowed,
                        )
                    else:
                        start = getattr(args, "start_raw_deg", None)
                        if start is None:
                            from controls.tools.context import current_tool_id
                            start = (
                                list(self.initial)
                                if current_tool_id() == "apg35f_air" and not getattr(args, "demo_initial", False)
                                else list(mapping.simulation_pose().values())
                            )
                        arm = SimulatedArm(start)
                if args.chassis:
                    import yaml

                    chassis_config = yaml.safe_load(args.chassis_profile.read_text())
                    if wall_mode and getattr(args, "wheel_torque_nm", None) is not None:
                        chassis_config["motor_driver"]["ros__parameters"]["max_torque_nm"] = args.wheel_torque_nm
                    if self.journal is not None:
                        self.journal.record(dict(
                            kind="chassis_configuration", profile=chassis_config,
                            profile_source=str(args.chassis_profile),
                        ))
                    chassis = (WallChassisOwner if wall_mode else ChassisOwner)(
                        chassis_config,
                        simulate=not args.execute,
                        execute=args.execute,
                        mapping_confirmed=args.mapping_confirmed,
                    )
                c = self.controller = controller_class()(
                    arm,
                    chassis,
                    pose_check=None if geometry is None else geometry.check,
                    endpoint_check=None if geometry is None else geometry.check_endpoint,
                    recovery_check=(geometry.check_recovery if geometry is not None and args.execute else None),
                    allow_a2_rest_recovery=getattr(args, "a2_rest_recovery", False),
                    allow_optimized_preparation=settings.optimize_preparation,
                    continuous_weld=not getattr(args, "single_pass", False),
                    tracking_settings=tracker_settings,
                    weld_response_profile=response_profile,
                    intent_pause_cause=self.intent_pause_cause,
                    gun_stop=(None if self.welder is None else self.welder.stop),
                    preparation_deadline_s=settings.preparation_deadline_s,
                    surface_departure_check=getattr(geometry, 'check_weld_departure', None),
                )
                if wall_mode:
                    self.wall = WallCoordinator(c, self.wall_keys,
                        speed=getattr(args, "manual_speed_mm_s", 3.0) / 1000,
                        yaw=getattr(args, "manual_yaw_rad_s", .03))
                    if chassis is not None:
                        chassis.output_inhibited = lambda: self.estop_gate.is_set() or self.finish.is_set()
                if getattr(arm, "fault", None):
                    c.fail(RuntimeError(arm.fault))
                last_display = 0.0
                displayed_plan = None
                command_revision = 0
                while not self.finish.is_set():
                    tick_start = time.monotonic()
                    if args.execute and self.safety.error and not self.estop_gate.is_set():
                        self.send("estop", remote=True)
                    self.handle_emergency()
                    expired = tick_start - self.heartbeat > 0.15
                    newly_expired = expired and not self.heartbeat_expired
                    self.heartbeat_expired = expired
                    if newly_expired:
                        self.focus_generation += 1
                        if wall_mode:
                            self.wall_keys.clear()
                    if self.cancel.is_set() or newly_expired:
                        interrupted_planning = self.pending is not None
                        self.clear_planning()
                        if (
                            interrupted_planning
                            or c.state in c.ACTIVE
                            or c.state in ("planned", "ready")
                        ):
                            c.pause(cause="ui_heartbeat" if newly_expired else self.cancel_cause)
                            if tick_start - self.heartbeat > 0.15:
                                c.message = (
                                    "UI heartbeat lost; planning/motion cancelled. "
                                    + c.message
                                )
                        self.cancel.clear()
                    self.pause_for_focus_loss()
                    try:
                        action, values, focus_generation, command_revision = self.commands.get_nowait()
                    except queue.Empty:
                        action = None
                    try:
                        if action in ("initial", "weld", "welder_arm", "welder_service", "wall_stage", "wall_crawl", "wall_resume", "wall_hold") and (
                            focus_generation != self.focus_generation
                            or not self.motion_allowed()
                        ):
                            raise ValueError(
                                "Window focus changed; return to the panel and explicitly start again."
                            )
                        if self.welder is not None:
                            self.sync_welder()
                        if action == "welder_connect" and self.welder is not None:
                            if c.state in c.ACTIVE or c.estopped:
                                raise ValueError("Pause motion or use the main E-stop reset before reconnecting")
                            self.welder.connect()
                        elif action == "welder_arm" and self.welder is not None:
                            c.validate_weld_start()
                            self.welder.arm(*values)
                        elif action == "welder_recipe" and self.welder is not None:
                            self.welder.configure(*values)
                        elif action == "welder_service" and self.welder is not None:
                            self.welder.service_start(*values)
                        elif action == "welder_inject" and self.welder is not None:
                            self.welder.inject(*values)
                        elif action == "wall_stage" and wall_mode:
                            self.clear_planning()
                            self.wall.stage_select(*values)
                        elif action == "wall_crawl" and wall_mode:
                            self.wall.start_crawl()
                        elif action == "wall_resume" and wall_mode:
                            self.wall.resume_auto()
                        elif action == "wall_hold" and wall_mode:
                            self.wall.interrupt()
                            if simulated_welder:
                                c.pause(cause="chassis_hold")
                            if chassis is not None:
                                chassis.request_hold()
                        elif action == "select":
                            self.clear_planning()
                            c.select(*values)
                        elif action == "pause":
                            self.clear_planning()
                            c.pause(cause="operator_input")
                        elif action == "disable":
                            self.clear_planning()
                            c.disable_arm()
                        elif action == "reset":
                            self.reset_motor_fault(*values)
                        elif action == "calculate":
                            self.clear_planning()
                            if geometry is not None:
                                geometry.reset_runtime_validation()
                            c.pause(preserve_ready=False, cause="recalculate")
                            if c.arm_on or c.chassis_on:
                                raw = (
                                    c.feedback(stationary=True).raw_deg.tolist()
                                    if c.arm_on
                                    else list(self.initial)
                                )
                                if args.execute and c.arm_on:
                                    selected, target, decision = nearest_a1_recovery_branch(
                                        self.mapping, raw, self.initial
                                    )
                                    if decision is not None:
                                        if c.arm_holding:
                                            from controls.controller.recovery import START_TOLERANCE_DEG
                                            if max(abs(q - held) for q, held in zip(raw, arm.held_target())) > START_TOLERANCE_DEG:
                                                raise RuntimeError("Raw feedback changed relative to the fixed hold; disable before A1 branch selection")
                                        # Planning is paused and feedback is stationary.
                                        # Targets, native bounds and the model switch
                                        # together; raw feedback/hold targets never move.
                                        arm.configure_mapping(selected.document)
                                        geometry.mapping = selected
                                        self.mapping, self.initial = selected, target
                                        c.event("a1_recovery_branch_selected", **decision)
                                        if self.journal is not None:
                                            self.journal.record(dict(
                                                kind="mapping_selected", mapping=selected.document,
                                                initial_raw_deg=target, decision=decision,
                                            ))
                                        self.preview_mapping.emit(selected.document, target)
                                self.request = dict(
                                    mapping=self.mapping.document,
                                    current_raw_deg=raw,
                                    initial_raw_deg=list(self.initial),
                                    settings=asdict(settings),
                                    arm_enabled=c.arm_on,
                                    chassis_enabled=c.chassis_on,
                                    measured_hardware_start=bool(args.execute and c.arm_on),
                                    allow_a2_rest_recovery=bool(c.arm_on and getattr(args, "a2_rest_recovery", False)),
                                )
                                if getattr(args, "scene_fingerprint", None):
                                    self.request["scene_fingerprint"] = (
                                        args.scene_fingerprint
                                    )
                                if mounted:
                                    self.request["mounted_recovery"] = mounted
                                if response_profile is not None:
                                    self.request["weld_response_profile"] = response_profile
                                self.pending = self.executor.submit(
                                    build_plan, self.request
                                )
                                self.planning_started = time.monotonic()
                                c.message = "Checking recovery, approach and weave; no new hold is enabled during planning."
                            else:
                                raise ValueError("Select arm and/or chassis first")
                        elif action == "initial":
                            if geometry is not None:
                                geometry.reset_runtime_validation()
                            c.go_initial()
                        elif action == "weld":
                            if self.welder is None:
                                c.start_weld()
                                if wall_mode:
                                    self.wall.start_weave()
                            else:
                                self.welding.request_start(c, self.motion_allowed(), self.wall, *values)
                        if self.pending is not None and self.pending.done():
                            future, self.pending = self.pending, None
                            self.planning_started = None
                            result = future.result()
                            if result["request_fingerprint"] != digest(self.request):
                                raise ValueError("Stale planning result")
                            c.load_plan(result)
                    except ValueError as exc:
                        c.message = (
                            f"FAULT: {c.fault}; motor reset failed: {exc}"
                            if action == "reset" and c.fault else "Blocked: " + str(exc)
                        )
                        c.event(
                            "action_blocked",
                            action=action or "planning_result",
                            error=str(exc),
                            planning_start_raw_deg=(
                                None if self.request is None
                                else self.request.get("current_raw_deg")
                            ),
                        )
                    except Exception as exc:
                        c.fail(exc)
                        if action == "reset":
                            c.message += f"; motor reset failed: {exc}"
                    self.handle_emergency()
                    if self.cancel.is_set():
                        self.clear_planning()
                        c.pause(cause=self.cancel_cause)
                        self.cancel.clear()
                    self.pause_for_focus_loss()
                    try:
                        self.sync_welder()
                    except Exception as exc:
                        c.fail(exc)
                    if wall_mode:
                        if self.journal is not None and (self.journal.error or self.journal.dropped):
                            c.fail(RuntimeError("Wall evidence logging failed or dropped records; pause and inspect storage"))
                        self.wall.tick(self.motion_allowed() and self.welding.allows_wall_motion())
                    else:
                        c.tick()
                    if self.welder is not None:
                        self.welding.update_motion(c, self.motion_allowed(), self.wall)
                    self.record_evidence()
                    if c.plan is not displayed_plan:
                        displayed_plan = c.plan
                        self.preview_plan.emit(displayed_plan)
                    if tick_start - last_display > 0.1:
                        self.safety.publish_light(c.signal_light)
                        rows = c.last_feedback
                        if arm is not None:
                            try:
                                rows = arm.display_feedback()
                            except (ValueError, RuntimeError):
                                rows = None
                        self.status.emit(
                            dict(
                                joint_goal=c.joint_goal(),
                                hold_observation=(
                                    c.last_observation
                                    if c.state in ("ready", "complete")
                                    else None
                                ),
                                state=c.state,
                                welder=None if self.welder is None else self.welder.snapshot(),
                                **controller_presentation(c, tick_start),
                                captured_at=time.monotonic(),
                                telemetry=None if rows is None else rows.telemetry,
                                fault=c.fault,
                                fault_evidence=cached_arm_evidence(arm) if c.fault else None,
                                chassis_feedback=cached_chassis_evidence(chassis),
                                wall=None if self.wall is None else self.wall.snapshot(),
                                journal_path=str(getattr(args, "journal_path", "")),
                                message=c.message,
                                arm_on=c.arm_on,
                                chassis_on=c.chassis_on,
                                command_revision=command_revision,
                                holding=c.arm_holding,
                                measured_motion=c.motion_frequency.result if c.state == "welding" else None,
                                planned_travel_deg=c.weld_travel_deg if c.plan is not None else None,
                                reset_available=c.estopped or (c.fault is not None and (arm is not None or wall_mode)),
                                safety_available=self.safety_available,
                                safety_error=self.safety.error,
                                signal_light=c.signal_light,
                                journal_error=(
                                    None if self.journal is None else self.journal.error
                                ),
                                journal_dropped=(
                                    0 if self.journal is None else self.journal.dropped
                                ),
                                raw_deg=None if rows is None else rows.raw_deg.tolist(),
                                feedback_age_ms=(
                                    None if rows is None else float(max(rows.age_ms))
                                ),
                                pending=self.pending is not None,
                                planning_elapsed_s=(
                                    None
                                    if self.planning_started is None
                                    else max(
                                        0.0, time.monotonic() - self.planning_started
                                    )
                                ),
                                tracking=(
                                    dict(c.trace[-1])
                                    if c.trace and c.trace[-1]["stage"] == c.state
                                    else None
                                ),
                                feed_m_s=0 if chassis is None else chassis.last_feed,
                                chassis_motion=None if chassis is None else chassis.simulated_motion(),
                                timing=(
                                    None
                                    if c.plan is None
                                    else {
                                        key: c.plan.get(key)
                                        for key in ("effective_hz", "feed_m_s")
                                    }
                                ),
                                preparation_timing=(
                                    None
                                    if c.last_accepted_plan is None
                                    else c.last_accepted_plan.get("preparation_timing")
                                ),
                            )
                        )
                        last_display = tick_start
                    self.finish.wait(
                        max(
                            0.0,
                            settings.control_period_s - (time.monotonic() - tick_start),
                        )
                    )
            except Exception as exc:
                self.failed = True
                self.worker_error = str(exc)
                if self.journal is not None:
                    self.journal.record(dict(kind="worker_error", error=str(exc)))
                self.status.emit(
                    dict(
                        state="fault",
                        message=str(exc),
                        arm_on=False,
                        chassis_on=False,
                        holding=False,
                        raw_deg=None,
                        pending=False,
                        feed_m_s=0,
                    )
                )
            finally:
                self.clear_planning()
                if self.welder is not None:
                    self.welder.stop("Owner closing")
                if c is not None:
                    self.record_evidence("before_close")
                    c.close()
                    self.record_evidence("after_close")
                    self.failed = self.failed or c.fault is not None
                else:
                    for port in (chassis, arm):
                        if port:
                            try:
                                port.close()
                            except Exception:
                                self.failed = True
                if self.welder is not None:
                    self.welder.close()
                self.report = dict(
                    main_version="3.0 unified", motion_mode=features.motion_mode, welder_mode=features.welder,
                    storage_recovery=list(self.storage_history),
                    welder=None if self.welder is None else self.welder.snapshot(),
                    schema="forge.weld_motion_session",
                    version=1,
                    created_utc=datetime.now(timezone.utc).isoformat(),
                    simulated=not args.execute,
                    continuous_weld=not getattr(args, "single_pass", False),
                    start_report=str(getattr(args, "start_report", None) or "") or None,
                    settings=asdict(settings),
                    tracker=tracker_document,
                    mapping_fingerprint=self.mapping.fingerprint,
                    encoder_branch_selection=self.mapping.document.get("encoder_branch_selection"),
                    initial_raw_deg=list(self.initial),
                    events=[] if c is None else c.events,
                    accepted_plan=None if c is None else c.last_accepted_plan,
                    trajectory_trace=[] if c is None else list(c.trace),
                    trace_dropped=0 if c is None else c.trace_dropped,
                    arm_session=getattr(getattr(arm, "port", None), "report", None),
                    chassis_session=cached_chassis_evidence(chassis),
                    fault=(
                        self.worker_error if c is None else c.fault or self.worker_error
                    ),
                    hardware_qualified=False,
                )
                if self.journal is not None:
                    self.journal.record(
                        dict(
                            kind="session_end",
                            fault=self.report["fault"],
                            arm_session=self.report["arm_session"],
                            chassis_session=self.report["chassis_session"],
                            dropped_records=self.journal.dropped,
                        )
                    )
                    self.journal.close()
                    self.report["journal"] = dict(
                        path=str(self.journal.path),
                        dropped_records=self.journal.dropped,
                        error=self.journal.error,
                    )
                if wall_mode and self.journal is not None:
                    try:
                        self.report["wall_exports"] = export_session(self.journal.path)
                    except Exception as exc:
                        self.report["wall_export_error"] = str(exc)
                        self.failed = True
                if self.safety is not None:
                    self.safety.publish_light("R")
                    self.safety.close()
                self.executor.shutdown(wait=False, cancel_futures=True)

    class Window(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.worker = OwnerThread()
            self.last_state = "idle"
            self.last_status = None
            self.selection_revision = 0
            self.first_fault = None
            self.next_telemetry_paint = 0
            self.closing = False
            self.ui_scale = None
            self.ui_screen = None
            self.screen_tracking = False
            self.state_severity = None
            self.setWindowTitle("FORGE MAIN 3.0 · Unified control" + " · " + ("Supported hardware" if args.execute else "Offline simulation"))
            from .main_panel import (Console, HeaderStatus, MotorReadings, PreviewSplitter, RunPanel,
                                     button, label, mode_button, preview_column)
            from controls.tools.selection import add_gun_selector

            self.setObjectName("mainWindow")
            layout = QtWidgets.QVBoxLayout(self)
            self.top_bar = bar = QtWidgets.QWidget()
            bar.setObjectName("topBar")
            header = QtWidgets.QHBoxLayout(bar)
            header.setContentsMargins(16, 10, 16, 10)
            header.setSpacing(16)
            self.main_title = QtWidgets.QLabel("FORGE")
            self.main_title.setObjectName("mainTitle")
            header.addWidget(self.main_title)
            self.header_status = HeaderStatus(args.execute)
            header.addLayout(self.header_status)
            header.addStretch()
            self.gun_selector = add_gun_selector(self, header)
            # The selector keeps the change hint on its tooltip. The report keeps full metadata.
            self.gun_selector.hint.hide()
            self.gun_selector.details.hide()
            layout.addWidget(bar)

            status = QtWidgets.QHBoxLayout()
            status.setSpacing(14)
            self.state_label = label("Starting")
            self.state_label.setObjectName("weldState")
            status.addWidget(self.state_label)
            self.next_action = label("Waiting for controller feedback.")
            status.addWidget(self.next_action, 1)
            self.output_label = label()
            self.output_label.setWordWrap(False)
            self.output_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            status.addWidget(self.output_label)
            self.to_controls = button("Back to top", self.scroll_to_top)
            self.to_controls.setObjectName("jump")
            self.to_controls.hide()
            status.addWidget(self.to_controls)
            layout.addLayout(status)
            self.storage_controls = QtWidgets.QWidget()
            storage_row = QtWidgets.QHBoxLayout(self.storage_controls)
            storage_row.setContentsMargins(0, 0, 0, 0)
            storage_row.addWidget(label("R retries with your user log folder. You can also choose another writable folder."), 1)
            self.storage_folder_button = QtWidgets.QPushButton("Choose log folder…")
            self.storage_folder_button.clicked.connect(self.choose_log_folder)
            storage_row.addWidget(self.storage_folder_button)
            self.storage_controls.hide()
            layout.addWidget(self.storage_controls)
            self.welder_banner = label("Welder disconnected" if simulated_welder else "Motion only", "caption")
            self.welder_banner.setWordWrap(False)
            self.welder_banner.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            status.insertWidget(2, self.welder_banner)
            self.arm = mode_button("Arm", "arm", "Select arm recovery and weave. Selection alone does not start motion.")
            self.chassis = mode_button("Wheels", "crawl", "Select planned wheel feed.")
            for item in (self.arm, self.chassis):
                item.setParent(self)
                item.clicked.connect(self.selection)
                if wall_mode:
                    item.hide()
            self.availability_label = label("", "warning")
            self.update_output_availability("idle")
            # Plain-text report fields stay out of the operator view.
            self.report_fields = QtWidgets.QWidget(self)
            self.report_fields.hide()
            self.chassis_feedback = QtWidgets.QLabel("Chassis feedback unavailable", self.report_fields)
            self.chassis_feedback.setWordWrap(True)
            if not args.chassis:
                self.chassis_feedback.hide()
            self.chassis_feedback.setToolTip(
                "Signed output-shaft RPM and age of each cached bridge observation. "
                "Bridge observation times do not prove CAN freshness or chassis travel."
            )
            self.timing_label = label("No accepted path")
            self.preparation_label = QtWidgets.QLabel(self.report_fields)
            self.buttons = {}
            for action, text in (("calculate", "Calculate path"), ("initial", "Start recovery"),
                                 ("weld", "Start weave"), ("pause", "Pause / Hold  [Space]"),
                                 ("disable", "Disable arm torque"), ("reset", "Reset  [R]"),
                                 ("estop", "E-STOP  [X]")):
                item = button(text, lambda checked=False, a=action: self.worker.send(a))
                item.setObjectName(action)
                self.buttons[action] = item
            self.estop_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("X"), self)
            self.estop_shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
            self.estop_shortcut.setAutoRepeat(False)
            self.estop_shortcut.activated.connect(lambda: self.worker.send("estop"))
            self.buttons["reset"].setEnabled(False)
            self.buttons["reset"].setToolTip("Save first-fault evidence and verify disabled, stationary motors through the existing owner. Success stays disabled.")
            self.planning_progress = QtWidgets.QProgressBar()
            self.planning_progress.setRange(0, 0)
            self.planning_progress.setTextVisible(False)
            self.planning_progress.hide()
            self.motion_progress = QtWidgets.QProgressBar()
            self.motion_progress.setRange(0, 1000)
            self.motion_progress.hide()
            self.content = content = PreviewSplitter()
            self.preview = None
            if not getattr(args, "no_preview", False):
                from simulation.weld_preview import make_preview
                self.preview = make_preview(mapping, initial, simulated=not args.execute, parent=self)
                self.preview.setObjectName("robotPreview")
                self.preview.setAccessibleName("Robot preview")
                self.preview.setTitle("")
                content.addWidget(preview_column(self.preview, self.timing_label))
                self.worker.preview_plan.connect(self.preview.set_plan)
                self.worker.preview_mapping.connect(self.preview.set_mapping)
            self.console = Console()
            self.monitor = Console()
            self.monitor.resized.connect(self.arrange_traces)
            self.console.setAccessibleName("Operating controls")
            self.monitor.setAccessibleName("Motor and welder status")
            for column in (self.console, self.monitor):
                column.verticalScrollBar().valueChanged.connect(self.update_top_button)
            self.wall_panel = None
            if wall_mode:
                from .wall_panel import WallPanel
                self.wall_panel = WallPanel(self.worker, self, arm=args.arm, chassis=args.chassis,
                    simulated_welder=simulated_welder,
                    mounting_label=(f"Mounted simulation at {mounted['tilt_deg']:g}° tilt and "
                                    f"{mounted['heading_deg']:g}° heading" if mounted else None))
            self.welder_panel = None
            if simulated_welder:
                from .welder_panel import WeldingPanel
                self.welder_panel = WeldingPanel(self.worker.send)
            self.run_panel = RunPanel(self, settings.preparation_target_s,
                                      single_pass=getattr(args, "single_pass", False))
            self.console.add(self.run_panel)
            if self.wall_panel is not None:
                if args.chassis:
                    self.console.add(self.wall_panel.wheels)
                else:
                    self.wall_panel.hide()
            self.motors = MotorReadings(arm=args.arm, chassis=args.chassis, simulated=not args.execute)
            self.monitor.add(self.motors)
            self.motors.setObjectName("motorReadings")
            if self.welder_panel is not None:
                self.console.add(self.welder_panel.recipe)
                self.console.add(self.welder_panel)
                self.monitor.add(self.welder_panel.feedback)
            if self.wall_panel is not None and args.chassis:
                self.motors.wheel_detail.layout().addWidget(self.wall_panel)
                self.wheel_table = self.wall_panel.table
            elif args.chassis:
                from .wall_panel import WheelTable
                self.wheel_table = WheelTable()
                self.motors.wheel_detail.layout().addWidget(self.wheel_table)
                self.motors.wheel_detail.layout().addWidget(label(
                    "Shaft RPM does not measure chassis travel. Age is the electrical sample age.", "caption"))
            from .main_diagnostics import Diagnostics, arm_limits, section
            self.arm_extension = self.motors.arm_detail if args.arm else QtWidgets.QWidget(self.report_fields)
            if not args.arm:
                QtWidgets.QVBoxLayout(self.arm_extension)
            extra = self.arm_extension.layout()
            telemetry_page = QtWidgets.QWidget()
            telemetry_layout = QtWidgets.QVBoxLayout(telemetry_page)
            telemetry_layout.setContentsMargins(0, 0, 0, 0)
            section(telemetry_layout, "Load and temperature")
            self.telemetry_empty = label("No samples yet.", "caption")
            telemetry_layout.addWidget(self.telemetry_empty)
            legend = QtWidgets.QLabel("30 s history   ·   Motor in orange   ·   MOS in purple")
            legend.setToolTip("Fresh-only peaks: current stage / recovery run. Hover a card for temperature peaks.")
            legend.setWordWrap(True)
            legend.setProperty("weldTextRole", "caption")
            telemetry_layout.addWidget(legend)
            self.telemetry = TelemetryPanel()
            self.telemetry.hide()
            legend.hide()
            self.telemetry_legend = legend
            telemetry_layout.addWidget(self.telemetry, 1)
            self.arm_motion = motion_page = QtWidgets.QWidget()
            motion_layout = QtWidgets.QVBoxLayout(motion_page)
            motion_layout.setContentsMargins(0, 0, 0, 0)
            section(motion_layout, "Position error and response")
            self.tracking_summary = label("", "caption")
            motion_layout.addWidget(self.tracking_summary)
            self.residuals = QtWidgets.QWidget()
            residual_grid = QtWidgets.QGridLayout(self.residuals)
            residual_grid.setContentsMargins(0, 0, 0, 0)
            self.to_goal = []
            for axis in range(6):
                remaining = label()
                remaining.setAlignment(QtCore.Qt.AlignCenter)
                remaining.setObjectName("motorEven")
                self.to_goal.append(remaining)
                residual_grid.addWidget(remaining, axis // 3, axis % 3)
            motion_layout.addWidget(self.residuals)
            self.frequency_group = QtWidgets.QGroupBox("Motor response")
            frequency_layout = QtWidgets.QVBoxLayout(self.frequency_group)
            frequency_grid = QtWidgets.QGridLayout()
            self.frequency_values, self.frequency_details = [], []
            for i, color in enumerate(AXIS_COLORS):
                card = QtWidgets.QWidget()
                box = QtWidgets.QVBoxLayout(card)
                box.setContentsMargins(3, 3, 3, 3)
                axis = QtWidgets.QLabel(f"A{i+1}")
                axis.setStyleSheet(f"color: {color}; font-weight: 700")
                reading = QtWidgets.QLabel("—")
                reading.setProperty("weldTextRole", "reading")
                detail = QtWidgets.QLabel("Waiting for welding")
                detail.setWordWrap(True)
                for widget in (axis, reading, detail):
                    box.addWidget(widget)
                frequency_grid.addWidget(card, i // 3, i % 3)
                self.frequency_values.append(reading)
                self.frequency_details.append(detail)
            frequency_layout.addLayout(frequency_grid)
            self.requested_frequency = label("", "caption")
            frequency_layout.addWidget(self.requested_frequency)
            self.frequency_status = QtWidgets.QLabel()
            self.frequency_status.setWordWrap(True)
            frequency_layout.addWidget(self.frequency_status)
            self.table = QtWidgets.QTableWidget(6, 6)
            self.table.setHorizontalHeaderLabels(["Axis", "Actual\nraw (°)", "Goal\nraw (°)",
                                                  "To goal\n(°)", "Rate\n(Hz)", "Travel\n(° p-p)"])
            self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
            self.table.verticalHeader().hide()
            self.table.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.Fixed)
            for axis in range(6):
                for column in range(6):
                    item = QtWidgets.QTableWidgetItem(f"A{axis+1}" if column == 0 else "—")
                    item.setTextAlignment(QtCore.Qt.AlignCenter)
                    if column == 0:
                        item.setForeground(QtGui.QColor(AXIS_COLORS[axis]))
                    self.table.setItem(axis, column, item)
            self.table.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
            motion_layout.addWidget(self.table)
            motion_layout.addWidget(self.frequency_group)
            extra.addWidget(motion_page)
            extra.addWidget(telemetry_page)
            deck = QtWidgets.QWidget()
            self.columns = QtWidgets.QHBoxLayout(deck)
            self.columns.setContentsMargins(0, 0, 0, 0)
            self.columns.addWidget(self.console, 52)
            self.columns.addWidget(self.monitor, 48)
            content.addWidget(deck)
            layout.addWidget(content, 1)
            # The diagnostics card uses named fields. Full source messages are copied on request.
            self.controller_label = QtWidgets.QLabel(
                "periodic response feedforward" if response_profile is not None
                else "PID + velocity feedforward" if tracker_settings is not None
                else "Feedback-paced")
            if a1_trial:
                self.controller_label.setText("PID with A1 weld correction off")
            self.weld_run_label = QtWidgets.QLabel(f"Welding: one planned pass ({settings.cycles} cycles), then hold." if getattr(args, "single_pass", False) else "Welding: continuous until Pause / Hold.")
            self.preparation_route_label = QtWidgets.QLabel("Route: " + ("optimized staging" if settings.optimize_preparation else "saved standby") + f" · request {settings.max_speed_deg_s:g}°/s · lift {settings.approach_lift_m*1000:g} mm · final lowering minimum {settings.lowering_min_s:g} s")
            if mounted:
                self.preparation_route_label.setText(
                    f"Mounted simulation: {mounted['tilt_deg']:g}° / heading {mounted['heading_deg']:g}° · "
                    "stationary hang → prep → weld. TCP standoff: prep 32 mm, weld 2 mm; "
                    "minimum modeled clearance: recovery 2 mm, approach/weave 0.5 mm. "
                    "Distances are along the steel normal; preview uses the chassis frame.")
            self.weld_run_label.setParent(self.report_fields)
            self.preparation_route_label.setParent(self.report_fields)
            self.tracking_label = QtWidgets.QLabel(self.report_fields)
            self.message_detail = QtWidgets.QLabel(self.report_fields)
            self.fault_detail = QtWidgets.QLabel(self.report_fields)
            self.journal_label = QtWidgets.QLabel(self.report_fields)
            document = {}
            profile = getattr(args, "arm_profile", None)
            profile_text = f"Arm profile: {profile or 'simulation'}\nTorque trip = reactive guard; TMAX = feedback encoding range; neither is a continuous rating. Temperature trips: motor / MOS 80 °C."
            if profile and profile.exists():
                document = json.loads(profile.read_text())
                ratings = document.get("torque_policy", {}).get("rated_reference_nm", {})
                profile_text += "\n" + " | ".join(f"{motor['unit']}: trip {motor['torque_trip_nm']:g} Nm, TMAX {motor['ranges']['tmax']:g} Nm, rated {ratings.get(motor['unit'], 'unknown')} Nm" for motor in document["motors"])
            branch = mapping.document.get("encoder_branch_selection")
            if branch:
                profile_text += f"\nInitial A1 branch: {branch['turns']:+d} turn. Hardware recalculation selects the nearest equivalent A1 target."
            self.profile_text = profile_text
            if args.arm:
                arm_limits(extra, document, branch)
            self.details = Diagnostics(self, settings, profile=profile, journal=getattr(args, "journal_path", None),
                                       mounted=mounted, single_pass=getattr(args, "single_pass", False))
            self.details_toggle = button("Diagnostics", lambda: self.monitor.jump_to(self.details))
            self.monitor.add(self.details)
            self.monitor.sections.addStretch()
            self.console.sections.addStretch()
            self.evidence_warning = QtWidgets.QLabel()
            self.evidence_warning.setWordWrap(True)
            self.evidence_warning.setStyleSheet("color: #a52c35")
            self.evidence_warning.hide()
            layout.addWidget(self.evidence_warning)
            self.footer = QtWidgets.QGridLayout()
            self.footer.addWidget(self.details_toggle, 0, 0)
            notice = "Simulated arc only. Physical E-stop unconfigured." if simulated_welder else "Motion only. No welder output."
            if wall_mode and args.chassis:
                notice += " Powered hold is not a brake."
            self.notice = label(notice, "caption")
            self.footer.addWidget(self.notice, 0, 1)
            self.footer.setColumnStretch(1, 1)
            self.narrow_footer = False
            if self.welder_panel is not None:
                self.footer.addWidget(self.welder_panel.buttons["welder_disarm"], 0, 2)
            for column, key in enumerate(("disable", "reset", "pause", "estop"), 3):
                self.footer.addWidget(self.buttons[key], 0, column)
            layout.addLayout(self.footer)
            self.show_motor_frequency(dict(state="idle", arm_on=False))
            self.worker.status.connect(self.show_status)
            self.pause_shortcuts = []
            for key in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
                shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), self)
                shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
                shortcut.setAutoRepeat(False)
                shortcut.activated.connect(lambda: self.worker.send("pause"))
                self.pause_shortcuts.append(shortcut)
            self.reset_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("R"), self)
            self.reset_shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
            self.reset_shortcut.setAutoRepeat(False)
            self.reset_shortcut.activated.connect(self.buttons["reset"].click)
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.heartbeat)
            self.timer.start(30)
            self.fit_to_screen(self.screen())
            self.worker.start()

        def showEvent(self, event):
            super().showEvent(event)
            if not self.screen_tracking:
                handle = self.windowHandle()
                handle.screenChanged.connect(self.fit_to_screen)
                self.fit_to_screen(handle.screen())
                self.screen_tracking = True

        def fit_to_screen(self, screen):
            if screen is None:
                return
            if screen is not self.ui_screen:
                if self.ui_screen is not None:
                    try:
                        self.ui_screen.availableGeometryChanged.disconnect(self.apply_work_area)
                    except (TypeError, RuntimeError):
                        pass  # The previous display was removed.
                self.ui_screen = screen
                screen.availableGeometryChanged.connect(self.apply_work_area)
            self.apply_work_area(screen.availableGeometry())
            if self.preview is not None:
                self.preview.picture.fit_frame()

        def apply_work_area(self, available):
            # Qt supplies logical pixels. An unscaled 4K desktop still needs
            # larger controls, while a desktop already scaled by Qt needs less.
            scale = max(1.0, min(2.0, available.width() / 1920, available.height() / 1050))
            old_scale = self.ui_scale
            if scale != old_scale:
                self.ui_scale = scale
                self.apply_display_scale(scale)
            if not (self.isMaximized() or self.isFullScreen()):
                default = QtCore.QSize(1440, 900) if self.preview is not None else QtCore.QSize(1280, 800)
                desired = default * scale if old_scale is None else self.size() * (scale / old_scale)
                target = desired.boundedTo(available.size() * 0.94)
                self.arrange_content(target.width())
                # Child layouts can still carry the previous display's minimum size.
                self.gun_selector.layout().activate()
                self.top_bar.layout().activate()
                self.layout().invalidate()
                self.layout().activate()
                self.resize(target)
                if old_scale is None:
                    self.move(available.center() - self.rect().center())
            self.arrange_content()

        def apply_display_scale(self, scale):
            font = self.font()
            font.setPointSizeF(10 * scale)
            self.setFont(font)
            from .main_panel import stylesheet
            self.setStyleSheet(stylesheet(scale))
            self.header_status.setSpacing(round(8 * scale))
            self.main_title.setMinimumWidth(self.main_title.fontMetrics().horizontalAdvance("FORGE"))
            pad = round(12 * scale)
            self.layout().setContentsMargins(pad, pad, pad, pad)
            self.layout().setSpacing(round(10 * scale))
            self.state_label.setMinimumHeight(round(40 * scale))
            self.state_label.setMaximumWidth(round(420 * scale))
            self.output_label.setMaximumWidth(round(260 * scale))
            for item in self.findChildren(QtWidgets.QToolButton, "modeChoice"):
                item.setIconSize(QtCore.QSize(round(32 * scale), round(24 * scale)))
            self.planning_progress.setFixedHeight(round(5 * scale))
            self.motion_progress.setFixedHeight(max(round(19 * scale), self.fontMetrics().height() + 4))
            self.table.setColumnWidth(0, round(44 * scale))
            self.table.setColumnHidden(1, True)
            self.table.setColumnHidden(2, True)
            if self.welder_panel is not None:
                self.welder_panel.log.setFixedHeight(round(108 * scale))
            for table in self.findChildren(QtWidgets.QTableWidget):
                table.verticalHeader().setDefaultSectionSize(round(29 * scale))
                table.setFixedHeight(table.horizontalHeader().sizeHint().height()
                                     + table.verticalHeader().length() + 4)
            self.columns.setSpacing(round(10 * scale))
            for column in (self.console, self.monitor):
                column.sections.setSpacing(round(8 * scale))
            self.motors.layout().setContentsMargins(pad * 2 // 3, 0, pad * 2 // 3, pad // 2)
            for section in (self.run_panel, self.wall_panel.wheels if self.wall_panel else None,
                            self.welder_panel.recipe if self.welder_panel else None):
                if section is not None:
                    section.layout().setContentsMargins(pad, pad // 2, pad, pad // 2)
            self.telemetry.set_display_scale(scale)
            self.trace_columns = 0
            self.arrange_traces(self.monitor.viewport().width())

        def arrange_traces(self, width):
            grid = self.telemetry.layout()
            sample = self.telemetry.cards[0]["frame"].minimumSizeHint().width()
            count = max(1, min(3, (width - 18) // max(1, sample + grid.spacing())))
            if self.trace_columns == count:
                return
            self.trace_columns = count
            for i in range(3):
                grid.setColumnStretch(i, int(i < count))
            for i, card in enumerate(self.telemetry.cards):
                grid.addWidget(card["frame"], i // count, i % count)

        def update_top_button(self):
            self.to_controls.setVisible(any(column.verticalScrollBar().value()
                                            for column in (self.console, self.monitor)))

        def scroll_to_top(self):
            for column in (self.console, self.monitor):
                column.verticalScrollBar().setValue(0)

        def resizeEvent(self, event):
            super().resizeEvent(event)
            self.arrange_content()

        def arrange_content(self, width=None):
            if self.ui_scale is None:
                return
            width = self.width() if width is None else width
            # Keep both status blocks legible when the preview stacks on narrow displays.
            wide = width >= 1120 * self.ui_scale
            self.main_title.setText("FORGE   /   Main 3.0" if wide else "FORGE")
            narrow = width < 1200 * self.ui_scale
            if narrow != self.narrow_footer:
                self.narrow_footer = narrow
                self.footer.removeWidget(self.notice)
                if narrow:
                    self.footer.addWidget(self.notice, 1, 0, 1, 7)
                else:
                    self.footer.addWidget(self.notice, 0, 1)
            if self.preview is None:
                return
            self.content.arrange(wide, self.ui_scale)

        def choose_log_folder(self):
            if self.worker.storage_fault is None or self.worker.resetting.is_set():
                return
            directory = QtWidgets.QFileDialog.getExistingDirectory(
                self, "Choose a writable Main 3.0 log folder", str(Path.home()))
            if directory:
                self.worker.send("recover_storage", directory)

        def selection(self):
            revision = self.worker.send("select", self.arm.isChecked(), self.chassis.isChecked())
            if revision is not None:
                self.selection_revision = revision
                self.update_calculate()

        def update_calculate(self):
            value = self.last_status or {}
            selected = self.arm.isChecked() or (not wall_mode and self.chassis.isChecked())
            self.buttons["calculate"].setEnabled(
                selected and not value.get("pending")
                and self.last_state not in WeldController.ACTIVE
                and self.last_state not in ("fault", "resetting", "estopped")
            )

        def heartbeat(self):
            self.worker.heartbeat = time.monotonic()
            if self.wall_panel is not None:
                self.wall_panel.heartbeat()
            if self.last_status is not None and time.monotonic() >= self.next_telemetry_paint:
                self.refresh_telemetry()
            if self.closing and not self.worker.isRunning():
                self.close()

        def refresh_telemetry(self):
            value = self.last_status
            readings = self.telemetry.update_samples(
                value.get("telemetry"), captured_at=value["captured_at"],
                stage=value["state"], run=value.get("run_id"),
                stale=value["state"] in ("fault", "resetting", "estopped"),
                live_expected=feedback_live_expected(value),
            )
            self.motors.update_arm(value, readings)
            # Keep history visible through stale intervals once samples have arrived.
            if self.telemetry.isHidden() and value.get("telemetry"):
                self.telemetry_empty.hide()
                self.telemetry_legend.show()
                self.telemetry.show()
            self.next_telemetry_paint = time.monotonic() + .1

        def update_output_availability(self, state):
            locked = state in ("fault", "resetting", "estopped")
            self.arm.setEnabled(args.arm and not locked)
            self.chassis.setEnabled(args.chassis and not locked)
            if not args.chassis:
                notice = "Arm-only session. Wheel controls are unavailable."
                self.chassis.setToolTip("Launch with --arm --chassis. Hardware also requires --mapping-confirmed.")
            elif not args.arm:
                notice = "Chassis-only session. Arm controls are unavailable."
            else:
                notice = ""
            self.availability_label.setText(notice)
            self.availability_label.setVisible(bool(notice))

        def show_status(self, value):
            from .main_panel import guidance, wheel_observations
            value = dict(value)
            if value.get("feedback_age_ms") is not None and value["feedback_age_ms"] >= 0xffffffff:
                # A retained numeric encoder field is not a measured pose when
                # any joint lacks valid feedback. Keep raw evidence in the journal.
                value["raw_deg"] = None
            value.setdefault("captured_at", time.monotonic())
            self.last_status = value
            observations = list(wheel_observations(value.get("chassis_feedback") or {}))
            self.motors.update_wheels(observations, value.get("chassis_feedback") or {})
            if args.chassis:
                self.wheel_table.update_rows(observations)
            if self.wall_panel is not None:
                self.wall_panel.update_status(value)
            self.last_state = value["state"]
            if self.welder_panel is not None:
                welder_value = value.get("welder")
                self.welder_panel.update_status(welder_value, value["state"])
                phase = (welder_value or {}).get("state", "unavailable")
                name = {"ready": "armed", "starting": "starting arc", "welding": "arc on",
                        "estopped": "E-stop"}.get(phase, phase)
                self.welder_banner.setText(f"Simulated welder {name}")
            self.refresh_telemetry()
            preparation = value.get("preparation_timing")
            if preparation:
                measured = value.get("preparation_elapsed_s")
                self.preparation_label.setText(
                    f"Preparation · {'measured —' if measured is None else f'measured {measured:.2f} s'}"
                    f" / nominal {preparation['nominal_total_s']:.2f} s / requirement ≤{preparation['target_s']:.2f} s"
                    + (" · requirement exceeded" if not preparation["nominal_meets_target"] else "")
                )
            else:
                self.preparation_label.setText(f"Preparation requirement ≤{settings.preparation_target_s:g} s · No accepted timing")
            if value.get("journal_error") or value.get("journal_dropped"):
                self.journal_label.setText(
                    f"Evidence incomplete: {value.get('journal_error') or ''}; "
                    f"dropped records: {value.get('journal_dropped', 0)}"
                )
                self.evidence_warning.setText(self.journal_label.text())
                self.evidence_warning.show()
            elif getattr(args, "journal_path", None):
                self.journal_label.setText(f"Live evidence: {args.journal_path}")
                self.evidence_warning.hide()
            planning = value["pending"]
            self.planning_progress.setVisible(planning)
            title, action, severity = state_summary(value)
            cell = value.get("welder") or {}
            if (severity in ("normal", "paused") and not value.get("storage_recovery")
                    and (cell.get("fault") or cell.get("estopped"))):
                title, severity = title + "   /   Welder stopped", "interlock"
            colors = {"normal": ("#e8f3ee", "#215844"), "planning": ("#eaf0fd", "#294e91"),
                      "paused": ("#fff2cf", "#79560b"), "warning": ("#fff2cf", "#79560b"),
                      "interlock": ("#fbe8e9", "#a12535"),
                      "blocked": ("#fff0e0", "#8c4a14"), "fault": ("#fbe8e9", "#a12535")}
            if severity != self.state_severity:
                background, foreground = colors[severity]
                self.state_label.setStyleSheet(
                    f"background: {background}; color: {foreground}; padding: 8px; border-radius: 5px;"
                )
                self.state_severity = severity
            if severity in ("fault", "blocked") and value["state"] != "estopped":
                message = value["message"]
                title += "   " + (message if len(message) <= 130 else message[:127] + "…")
            wall = value.get("wall") or {}
            source = wall.get("authority", "stopped")
            if severity == "normal" and wall.get("stage") == "crawl":
                title = {"crawl": "Crawling", "wasd": "Manual control"}.get(source, "Crawl ready")
            elif severity == "normal" and value["state"] == "ready" and not value["arm_on"]:
                title = "Pass ready"
            elif severity == "normal" and value["state"] == "welding":
                title = "Weaving" if value["arm_on"] else "Feeding"
            elif severity == "normal" and value["state"] == "idle" and wall.get("stage") == "standby":
                title = "Standby"
            self.state_label.setWordWrap(len(title) > 32)
            self.state_label.setText(title)
            self.state_label.setToolTip(cell.get("reason", "") if severity == "interlock" else value["message"])
            step, action = guidance(value, action, severity, simulated=simulated_welder,
                                    preview=self.preview is not None)
            if wall.get("stage") == "standby" and severity == "normal":
                if not args.arm:
                    action = "Choose Crawl to drive the wheels."
                elif not args.chassis:
                    action = "Choose Arm to prepare a weave."
            self.next_action.setText(action)
            self.message_detail.setText(value["message"])
            fault_evidence = value.get("fault_evidence") or {}
            if value["state"] == "fault" and self.first_fault is None:
                self.first_fault = dict(message=value.get("fault") or value["message"],
                                        evidence=dict(arm=fault_evidence, chassis=value.get("chassis_feedback")))
            if self.first_fault is not None:
                self.fault_detail.setText("First fault (retained): " + str(self.first_fault["message"]) + "\n"
                                          + json.dumps(self.first_fault["evidence"], ensure_ascii=True, sort_keys=True))
            hold = "Arm hold on" if value.get("holding") else "Arm hold off"
            if value["arm_on"] and value["state"] in ("initial", "approach", "endpoint_recovery", "welding"):
                hold = "Arm in motion"
            if wall:
                wheels = {"stopped": "no feed", "wasd": "manual", "auto": "auto feed",
                          "crawl": "crawl"}.get(source, source)
                if (value.get("chassis_feedback") or {}).get("wall_mode") == "position_hold":
                    wheels += " / hold"
            else:
                wheels = "selected" if value["chassis_on"] else "off"
            self.output_label.setText("\n".join(filter(None, (
                hold if args.arm else "", f"Wheels {wheels}" if args.chassis else ""))))
            self.chassis_feedback.setText(chassis_summary(value.get("chassis_feedback")))
            progress = value.get("stage_progress")
            self.motion_progress.setVisible(progress is not None and not planning)
            if progress is not None:
                self.motion_progress.setValue(round(progress * 1000))
                elapsed, nominal = value.get("stage_elapsed_s"), value.get("stage_nominal_s")
                self.motion_progress.setFormat(
                    f"{'Weave block' if value['state'] == 'welding' else 'Path'} {progress*100:.0f}%"
                    + (f"     {'Run' if value['state'] == 'welding' else 'Leg'} {elapsed:.1f} s"
                       if elapsed is not None else "")
                )
                self.motion_progress.setToolTip("" if nominal is None else f"Nominal duration {nominal:.2f} s")
            timing = value.get("timing")
            if planning:
                self.timing_label.setText(
                    f"Calculation: {value.get('planning_elapsed_s') or 0:.1f} s · separate from motion time"
                )
            elif timing and timing.get("effective_hz") is not None:
                self.timing_label.setText(
                    f"Planned {timing['effective_hz']:.3f} Hz · {timing['feed_m_s']*1000:.2f} mm/s"
                )
            else:
                self.timing_label.setText(
                    "No accepted path"
                )
            tracking = value.get("tracking")
            if tracking:
                errors = tracking["tracking_error_deg"]
                largest = max(range(6), key=lambda i: abs(errors[i]))
                tracker = tracking.get("tracker") or {}
                correction_scale = tracker.get("clearance_correction_scale")
                clearance_note = ""
                if tracker.get("projected"):
                    if correction_scale is None:
                        clearance_note = " | PID correction constrained by clearance"
                    elif correction_scale < 1 - 1e-6:
                        clearance_note = (
                            f" | Clearance admits {100 * correction_scale:.0f}% of PID correction"
                        )
                self.tracking_label.setText(
                    f"Path rate: {tracking['path_clock_scale']*100:.0f}% | "
                    f"Intermediate reference error: A{largest+1} {errors[largest]:+.3f}° | "
                    f"A1 error: {errors[0]:+.3f}°; speed allowance: {tracking['speed_limit_deg_s'][0]:.2f}°/s"
                    + clearance_note
                )
            elif (
                value.get("hold_observation")
                and "tracking_error_deg" in value["hold_observation"]
            ):
                hold = value["hold_observation"]
                errors = hold["tracking_error_deg"]
                largest = max(range(6), key=lambda i: abs(errors[i]))
                self.tracking_label.setText(
                    f"Holding final target | Largest error: A{largest+1} {errors[largest]:+.3f}° | "
                    f"Arrival tolerance: {hold['arrival_tolerance_deg']:.2f}°"
                    + (
                        " | HOLD DRIFT"
                        if max(abs(e) for e in errors) > hold["arrival_tolerance_deg"]
                        else ""
                    )
                )
            else:
                self.tracking_label.clear()
            precision = ""
            if tracking:
                precision = (f"Path rate  {tracking['path_clock_scale']*100:.0f}%   "
                             f"A1  {errors[0]:+.3f}°   Limit  {tracking['speed_limit_deg_s'][0]:.2f}°/s")
                if clearance_note:
                    precision += "\n" + clearance_note.lstrip(" |")
            elif value.get("hold_observation") and "tracking_error_deg" in value["hold_observation"]:
                precision = f"Hold tolerance  {value['hold_observation']['arrival_tolerance_deg']:.2f}°"
                if "HOLD DRIFT" in self.tracking_label.text():
                    precision += "   HOLD DRIFT"
            self.tracking_summary.setText(precision)
            self.tracking_summary.setVisible(bool(precision))
            self.details.update_status(value, severity)
            # Older status snapshots can arrive between clicks on the two outputs.
            if (value.get("command_revision", 0) >= self.selection_revision
                    or value["state"] in ("fault", "resetting", "estopped")):
                self.selection_revision = 0
                self.arm.setChecked(value["arm_on"])
                self.chassis.setChecked(value["chassis_on"])
            if "safety_available" in value:
                self.header_status.update_status(value)
            self.buttons["initial"].setEnabled(value["state"] == "planned")
            self.buttons["weld"].setEnabled(value["state"] == "ready" and (
                not simulated_welder or (value.get("welder") or {}).get("state") == "ready"))
            self.buttons["reset"].setEnabled(bool(value.get("reset_available")))
            storage = bool(value.get("storage_recovery"))
            self.storage_controls.setVisible(storage)
            self.run_panel.setEnabled(not storage)
            if self.welder_panel is not None:
                self.welder_panel.buttons["welder_disarm"].setEnabled(not storage)
                self.welder_panel.setEnabled(not storage)
                self.welder_panel.recipe.setEnabled(not storage and bool(cell))
            if self.wall_panel is not None:
                self.wall_panel.setEnabled(not storage)
                self.wall_panel.wheels.setEnabled(not storage)
            self.storage_folder_button.setEnabled(storage and bool(value.get("reset_available")))
            self.buttons["reset"].setText("Recover session  [R]" if storage else "Reset  [R]")
            self.buttons["reset"].setToolTip(
                "Retry logging in your user data folder. Startup stays disarmed."
                if storage else "Save fault evidence and reconnect. Outputs stay disarmed.")
            self.update_calculate()
            self.update_output_availability(value["state"])
            self.run_panel.update_status(value, step, self.timing_label.text())
            goal = value.get("joint_goal")
            motion = value.get("measured_motion") if value["state"] == "welding" else None
            self.show_motor_frequency(value)
            self.arm_motion.setVisible(bool(goal or motion or precision))
            # Angles stay in the motor grid. Only show extra measurements here.
            live_response = value["state"] == "welding" and value.get("arm_on", False)
            self.residuals.setVisible(bool(goal) and not live_response)
            self.table.setVisible(live_response)
            self.frequency_group.setVisible(live_response)
            self.table.horizontalHeaderItem(2).setText(
                f"{goal['label']}\nraw (°)" if goal else "Goal\nraw (°)"
            )
            for i in range(6):
                measured = motion[i] if motion else {}
                hz = measured.get("hz")
                travel = measured.get("peak_to_peak_deg")
                self.table.item(i, 4).setText(
                    f"{hz:.3f}" if hz is not None else measured.get("status", "—")
                )
                self.table.item(i, 4).setToolTip(measured.get("status", ""))
                self.table.item(i, 5).setText(f"{travel:.3f}" if travel is not None else "—")
                self.table.item(i, 2).setText(
                    f"{goal['raw_deg'][i]:+.4f}" if goal else "—"
                )
            if value["raw_deg"] is not None:
                for i, angle in enumerate(value["raw_deg"]):
                    self.table.item(i, 1).setText(f"{angle:+.4f}")
                    remaining = f"{goal['raw_deg'][i]-angle:+.4f}" if goal else "—"
                    self.table.item(i, 3).setText("0.0000" if remaining in ("-0.0000", "+0.0000") else remaining)
            else:
                for i in range(6):
                    for column in (1, 3):
                        self.table.item(i, column).setText("—")
            for i, cells in enumerate(self.motors.arm):
                cells[1].setToolTip("Raw angle   " + self.table.item(i, 1).text() + "°")
                cells[2].setToolTip("Stage target   " + self.table.item(i, 2).text() + "°")
                delta = self.table.item(i, 3).text()
                self.to_goal[i].setText(f"A{i+1}   {delta}°" if delta != "—" else f"A{i+1}   —")
            if self.preview is not None:
                self.preview.set_pose(
                    value["raw_deg"], value.get("feedback_age_ms"),
                    chassis_motion=value.get("chassis_motion"),
                )

        def show_motor_frequency(self, value):
            """Render cached measurements only; never infer actual Hz from the plan."""
            planned = (value.get("timing") or {}).get("effective_hz")
            planned_text = f"{planned:.3f} Hz" if planned is not None else "—"
            self.frequency_group.setTitle(
                ("Measured Hz" if args.execute else "Simulated Hz")
                + f"   /   Planned weave: {planned_text}"
            )
            self.requested_frequency.setText(f"Requested weave {settings.hz/settings.time_scale:.3f} Hz")
            live = value["state"] == "welding" and value.get("arm_on", False)
            motion = value.get("measured_motion") if live else None
            if live:
                status = "Encoder pattern frequency; travel is shown separately. A two-cycle response repeats every other weave cycle. Updates every 0.5 s."
            elif value["state"] == "paused":
                status = "Paused — live frequency measurement stopped."
            else:
                status = "Frequency is measured while the arm performs welding motion."
            self.frequency_status.setText(status)
            for i, (reading, detail) in enumerate(zip(self.frequency_values, self.frequency_details)):
                measured = motion[i] if motion else {}
                hz = measured.get("hz")
                reading.setText(f"{hz:.3f} Hz" if hz is not None else "—")
                if hz is not None:
                    if planned and 0.45 <= hz / planned <= 0.55:
                        text = "Two-cycle response"
                    else:
                        text = f"Pattern rate: {100*hz/planned:.0f}% of weave" if planned else "Measured from feedback"
                elif not live:
                    text = "Paused" if value["state"] == "paused" else "Waiting for welding"
                else:
                    text = {
                        "insufficient motion": "Too little motion",
                        "stale": "Stale feedback",
                        "irregular / collecting": "Collecting / irregular",
                    }.get(measured.get("status"), "Collecting cycles…")
                travel = measured.get("peak_to_peak_deg")
                planned_travel = value.get("planned_travel_deg")
                if travel is not None:
                    text += f"\nTravel: {travel:.3f}°"
                    if planned_travel is not None:
                        text += f" / {planned_travel[i]:.3f}° planned"
                detail.setText(text)
                reading.setToolTip(
                    "Measured repeating-pattern frequency from shaft feedback. "
                    "An alternating response can repeat over two planned cycles."
                )

        def keyPressEvent(self, event):
            if event.key() in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape):
                self.worker.send("pause")
                event.accept()
            elif event.key() == QtCore.Qt.Key_X:
                if not event.isAutoRepeat():
                    self.worker.send("estop")
                event.accept()
            elif event.key() == QtCore.Qt.Key_R:
                if not event.isAutoRepeat() and self.buttons["reset"].isEnabled():
                    self.worker.send("reset")
                event.accept()
            else:
                super().keyPressEvent(event)

        def changeEvent(self, event):
            if event.type() == QtCore.QEvent.ActivationChange:
                self.worker.set_foreground(self.isActiveWindow())
            super().changeEvent(event)

        def closeEvent(self, event):
            if self.worker.isRunning():
                self.closing = True
                if self.worker.welder is not None:
                    self.worker.welder.stop("Window closing")
                self.worker.cancel.set()
                self.worker.finish.set()
                self.state_label.setText(
                    "Stopping the chassis and confirming arm torque is disabled…"
                )
                event.ignore()
            else:
                self.timer.stop()
                if self.wall_panel is not None:
                    self.wall_panel.detach()
                if self.preview is not None:
                    self.preview.shutdown()
                event.accept()

    return Window()


def main(argv=None):
    from robot_description.paths import model_directory

    root = Path(__file__).resolve().parents[4]
    from .main_options import parse_main_options
    args = parse_main_options(argv, root)
    features = main_features(args)
    output = args.output
    try:
        from motors.arm_calibration import CHASSIS_MAPPING, CHASSIS_STANDBY
        config = root / "src/robot_description/config"
        if args.arm_profile is None:
            args.arm_profile = config / WELD_RIG
        if args.mapping is None:
            args.mapping = config / (CHASSIS_MAPPING if features.wall or args.mounted_recovery_report or (args.execute and args.arm) else "arm_calibration_measured.json")
        if args.initial_pose is None:
            args.initial_pose = config / (CHASSIS_STANDBY if args.mapping.name == CHASSIS_MAPPING else "arm_initial_measured.json")
        from controls.tools.context import uses_tool_profile, current_tool_id
        validate_tool = uses_tool_profile(current_tool_id()) or (args.execute and args.arm)
        tool_identity = selected_tool_identity() if validate_tool else None
        if (tool_identity is not None and args.weld_response_document is not None
                and args.weld_response_document.get("scene_fingerprint") != tool_identity["scene_fingerprint"]):
            raise ValueError("Response profile belongs to a different model. "
                             "The archived v7 response cannot be applied to the corrected gun mass.")
        if output is not None and (args.audit or args.plan_only) and output.exists():
            raise ValueError("Output already exists; omit --output to save a new session automatically")
        mapping = CalibrationMap(json.loads(args.mapping.read_text()))
        if args.execute and args.arm:
            mapping.require_current_a4()
        pose = json.loads(args.initial_pose.read_text())
        if pose.get("mapping_fingerprint", mapping.fingerprint) != mapping.fingerprint:
            raise ValueError(
                "Initial pose was derived for a different mapping; regenerate or use a reviewed matching file"
            )
        # Validate the source pair before translating either coordinate system.
        # Targets, planning, preview and hardware all receive the same session map.
        mapping = select_a1_encoder_branch(mapping, args.a1_encoder_turns)
        args.start_raw_deg = (
            read_start_report(args.start_report, mapping) if args.start_report else None
        )
        initial = initial_from_model(pose, mapping)
        if args.demo_initial:
            initial = list(mapping.simulation_pose().values())
        settings = Settings(
            wall_gravity_envelope=features.wall,
            hz=args.hz,
            amplitude_m=args.amplitude_mm / 1000,
            feed_m_s=args.feed_mm_s / 1000,
            cycles=args.cycles,
            time_scale=args.time_scale,
            max_speed_deg_s=args.max_speed_deg_s,
            auto_retime=not args.strict_timing,
            lock_base_yaw=args.lock_base_yaw,
            limit_profile=args.profile,
            torque_trips_nm=arm_torque_trips(json.loads(args.arm_profile.read_text())),
            search_solution=(
                json.loads(args.solution.read_text()) if args.solution else None
            ),
            preparation_target_s=args.prep_seconds,
            preparation_deadline_s=args.prep_seconds,
            optimize_preparation=args.optimize_preparation,
            approach_lift_m=args.approach_lift_mm / 1000,
            lowering_min_s=args.lowering_seconds,
            preparation_planner=args.preparation_planner,
        )
        from controls.tools.mounted_session import apply_main_options
        initial, settings = apply_main_options(args, mapping, settings, initial)
        if output is None:
            output = main_output_path()
        if args.audit:
            result = audit(
                dict(
                    mapping=mapping.document,
                    initial_raw_deg=initial,
                    settings=asdict(settings),
                )
            )
            print(json.dumps(result, indent=2, ensure_ascii=False))
            exit_code = (
                0
                if not result["initial_issues"]
                and not result.get("weld_issue")
                and result.get("speed_report", {}).get("within_limits")
                else 2
            )
        elif args.plan_only:
            result = build_plan(
                dict(
                    mapping=mapping.document,
                    current_raw_deg=(
                        args.start_raw_deg
                        if args.start_raw_deg is not None
                        else initial
                    ),
                    initial_raw_deg=initial,
                    settings=asdict(settings),
                    arm_enabled=args.arm,
                    chassis_enabled=args.chassis,
                    **({"mounted_recovery": args.mounted_recovery_context}
                       if getattr(args, "mounted_recovery_context", None) else {}),
                )
            )
            print(
                json.dumps(
                    dict(
                        initial_raw_deg=result["initial_raw_deg"],
                        preparation_timing=result["preparation_timing"],
                        preparation_requirement=result.get("preparation_requirement"),
                        weld_start_check=result["weld_start_check"],
                        effective_hz=result["effective_hz"],
                        feed_mm_s=result["feed_m_s"] * 1000,
                        optimization=result["optimization"],
                    ),
                    indent=2,
                )
            )
            exit_code = 0 if result.get("preparation_requirement", {}).get("passes", True) else 2
        else:
            from simulation.arm_calibration import scene_fingerprint

            args.scene_fingerprint = scene_fingerprint(model_directory() / "robot.xml")
            from PyQt5 import QtCore, QtGui, QtWidgets

            app = QtWidgets.QApplication.instance()
            if app is None:
                QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling)
                QtGui.QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
                    QtCore.Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
                )
                app = QtWidgets.QApplication([sys.argv[0]])
            args.output = output
            args.journal_path = output.with_suffix(".jsonl")
            print(f"Live journal: {args.journal_path}", flush=True)
            window = make_window(args, mapping, initial, settings, root)
            from controls.tools.qt_runtime import run_window
            shutdown_signal = run_window(app, window)
            result = window.worker.report
            result["shutdown_signal"] = shutdown_signal
            output = Path(args.output)  # Storage recovery may select a fresh report location.
            exit_code = (128 + shutdown_signal if shutdown_signal is not None
                         else 2 if window.worker.failed else 0)
        result["application"] = dict(name="FORGE MAIN 3", primary=True,
                                     motion_mode=features.motion_mode, welder=features.welder)
        if tool_identity is not None:
            result["welding_gun"] = tool_identity
        result.setdefault("encoder_branch_selection", mapping.document.get("encoder_branch_selection"))
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x") as stream:
            json.dump(result, stream, indent=2, allow_nan=False, ensure_ascii=False)
        print(f"Report: {output}")
        return exit_code
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
