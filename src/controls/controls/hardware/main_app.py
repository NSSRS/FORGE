"""FORGE Main Program for arm and chassis control. Default is simulation; hardware is explicit."""

import argparse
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
from controls.controller.limits import MAX_PREPARATION_SPEED_DEG_S, WELD_RIG, arm_torque_trips
from controls.tools.tracking import tracking_settings as selected_tracking_settings
from controls.tools.session_paths import main2_output_path, main3_output_path
from controls.controller.weld_plan import (
    Settings,
    WeldGeometry,
    initial_from_model,
    audit,
)
from .weld_control import WeldController
from controls.tools.planning import build_plan, controller_class, selected_tool_identity
from .weld_recording import SessionJournal, cached_arm_evidence, cached_chassis_evidence, new_session_report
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

    main2 = getattr(args, "main_2", False)
    main3 = getattr(args, "main_3", False)
    if main3:
        from dataclasses import replace
        settings = replace(settings, wall_gravity_envelope=True)
        from .wall_control import KeyboardIntent, WallCoordinator, WallChassisOwner
        from .wall_recording import arm_telemetry, export_session
    session_output_path = main3_output_path if main3 else main2_output_path
    if main2 and args.execute:
        raise ValueError("MAIN 2.0 is simulation-only until the physical welder interfaces are commissioned")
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
            self.wall_keys = KeyboardIntent() if main3 else None
            self.wall_hold_after_reset = False
            self.welder = None
            self.weld_pending = False
            self.welder_event_id = 0
            if main2:
                from welding_machine.cell import WeldingCell
                self.welder = WeldingCell()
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
            if main3:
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
                                "welder_release", "welder_disarm"):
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
                    values = ((self.estop_generation, self.wall_hold_after_reset) if main3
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
                if main3:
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
                if not c.estopped and (not c.fault or (c.arm is None and not main3)):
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
                if main3 and c.fault and not c.estopped:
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
                elif main3:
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
            if self.welder is None:
                return
            c = self.controller
            self.welder.update_motion(c.state, allowed=self.motion_allowed(), fault=bool(c.fault))
            value = self.welder.snapshot()
            if self.weld_pending:
                if value["state"] not in ("starting", "welding") or not self.motion_allowed() or c.state != "ready":
                    self.weld_pending = False
                    self.welder.stop("Weld start cancelled; explicitly re-arm")
                elif value["motion_permitted"]:
                    self.weld_pending = False
                    try:
                        c.start_weld()  # Revalidate the measured start after arc confirmation.
                    except Exception:
                        self.welder.stop("Motion start rejected; welding disarmed")
                        raise
            if c.state == "welding" and not value["motion_permitted"]:
                self.welder.stop("Welder permission lost; welding motion paused")
                c.pause(reason="Welder permission lost: " + value["reason"], cause="welder_interlock")
            if self.journal is not None:
                for event in value["events"]:
                    if event["id"] > self.welder_event_id:
                        self.journal.record(dict(kind="welder", simulated=True, **event))
                        self.welder_event_id = event["id"]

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
                and not main3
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
                    if main2 or main3:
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
                    if not (main2 or main3):
                        raise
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
                            preview_floor_policy="advisory",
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
                geometry = (WeldGeometry(mapping, enforce_spatial_clearance=not args.execute,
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
                    if main3 and getattr(args, "wheel_torque_nm", None) is not None:
                        chassis_config["motor_driver"]["ros__parameters"]["max_torque_nm"] = args.wheel_torque_nm
                    if self.journal is not None:
                        self.journal.record(dict(
                            kind="chassis_configuration", profile=chassis_config,
                            profile_source=str(args.chassis_profile),
                        ))
                    chassis = (WallChassisOwner if main3 else ChassisOwner)(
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
                )
                if main3:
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
                        if main3:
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
                        elif action == "wall_stage" and main3:
                            self.clear_planning()
                            self.wall.stage_select(*values)
                        elif action == "wall_crawl" and main3:
                            self.wall.start_crawl()
                        elif action == "wall_resume" and main3:
                            self.wall.resume_auto()
                        elif action == "wall_hold" and main3:
                            self.wall.interrupt()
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
                                if main3:
                                    self.wall.start_weave()
                            else:
                                c.validate_weld_start()
                                self.welder.start_weld(*values)
                                self.weld_pending = True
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
                    if main3:
                        if self.journal is not None and (self.journal.error or self.journal.dropped):
                            c.fail(RuntimeError("Wall evidence logging failed or dropped records; pause and inspect storage"))
                        self.wall.tick(self.motion_allowed())
                    else:
                        c.tick()
                    if self.welder is not None:
                        self.welder.update_motion(c.state, allowed=self.motion_allowed(), fault=bool(c.fault))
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
                                reset_available=c.estopped or (c.fault is not None and (arm is not None or main3)),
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
                    main_version="3.0 wall commissioning" if main3 else "2.0 experimental" if main2 else "1",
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
                if main3 and self.journal is not None:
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
            self.setWindowTitle(("FORGE MAIN 3.0 · Wall commissioning" if main3 else "FORGE MAIN 2.0 · Experimental" if main2 else "FORGE Main Program") + " · " + ("Supported hardware" if args.execute else "Offline simulation"))
            layout = QtWidgets.QVBoxLayout(self)
            header = QtWidgets.QHBoxLayout()
            title = QtWidgets.QLabel("FORGE  /  MAIN 3.0" if main3 else "FORGE  /  MAIN 2.0" if main2 else "FORGE  /  MAIN PROGRAM")
            title.setObjectName("mainTitle")
            header.addWidget(title)
            header.addStretch()
            header.addWidget(QtWidgets.QLabel("SUPPORTED HARDWARE" if args.execute else "OFFLINE SIMULATION"))
            layout.addLayout(header)
            self.state_label = QtWidgets.QLabel("Initializing the control thread…")
            self.state_label.setWordWrap(True)
            self.state_label.setTextFormat(QtCore.Qt.PlainText)
            self.state_label.setObjectName("weldState")
            layout.addWidget(self.state_label)
            self.safety_label = QtWidgets.QLabel("Safety link initializing; X stops locally, R reconnects disarmed.")
            self.safety_label.setWordWrap(True)
            layout.addWidget(self.safety_label)
            self.welder_banner = QtWidgets.QLabel("WELDER SIMULATED · E01 OFF · E02 OFF · Physical E-stop/feedback unconfigured" if main2 else "Welding gun stop: unconfigured (awaiting interface documentation).")
            self.welder_banner.setWordWrap(True)
            layout.addWidget(self.welder_banner)
            self.storage_controls = None
            if main2 or main3:
                self.storage_controls = QtWidgets.QWidget()
                storage_row = QtWidgets.QHBoxLayout(self.storage_controls)
                storage_row.setContentsMargins(0, 0, 0, 0)
                label = QtWidgets.QLabel("R retries with your user log folder. You can also choose another writable folder.")
                label.setWordWrap(True)
                storage_row.addWidget(label, 1)
                self.storage_folder_button = QtWidgets.QPushButton("Choose log folder…")
                self.storage_folder_button.clicked.connect(self.choose_log_folder)
                storage_row.addWidget(self.storage_folder_button)
                self.storage_controls.hide()
                layout.addWidget(self.storage_controls)
            self.next_action = QtWidgets.QLabel()
            self.next_action.setWordWrap(True)
            self.output_label = QtWidgets.QLabel("Arm output OFF · Chassis output OFF · Arm hold inactive")
            self.output_label.setWordWrap(True)
            self.output_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            summary = QtWidgets.QHBoxLayout()
            summary.addWidget(self.next_action, 1)
            summary.addWidget(self.output_label, 1)
            layout.addLayout(summary)
            from controls.tools.selection import add_gun_selector
            self.gun_selector = add_gun_selector(self, layout)
            controls = QtWidgets.QHBoxLayout()
            self.arm = QtWidgets.QCheckBox("Arm output")
            self.arm.setToolTip("Selection does not enable motors. Changing outputs keeps an existing hold and invalidates the plan.")
            self.chassis = QtWidgets.QCheckBox("Chassis feed")
            self.chassis.setToolTip("Drive forward at the planned feed rate during welding.")
            for widget in (self.arm, self.chassis):
                controls.addWidget(widget)
                widget.clicked.connect(self.selection)
            controls.addStretch()
            self.buttons = {}
            for label, action in (("1  Calculate path", "calculate"), ("2  Start recovery", "initial"), ("3  Start welding", "weld")):
                button = QtWidgets.QPushButton(label)
                button.setFocusPolicy(QtCore.Qt.NoFocus)
                button.clicked.connect(lambda checked=False, a=action: self.worker.send(a))
                controls.addWidget(button)
                self.buttons[action] = button
            layout.addLayout(controls)
            self.availability_label = QtWidgets.QLabel()
            self.availability_label.setWordWrap(True)
            layout.addWidget(self.availability_label)
            self.update_output_availability("idle")
            self.chassis_feedback = QtWidgets.QLabel("Chassis feedback unavailable")
            self.chassis_feedback.setWordWrap(True)
            self.chassis_feedback.setVisible(args.chassis)
            self.chassis_feedback.setToolTip(
                "Signed output-shaft RPM and age of each cached bridge observation. "
                "Bridge observation times do not prove CAN freshness or chassis travel."
            )
            layout.addWidget(self.chassis_feedback)
            stop_row = QtWidgets.QHBoxLayout()
            self.timing_label = QtWidgets.QLabel("No accepted path")
            self.timing_label.setWordWrap(True)
            stop_row.addWidget(self.timing_label, 1)
            for label, action in (("Pause / Hold  [Space]", "pause"), ("Disable arm torque", "disable"), ("Reconnect / Reset  [R]", "reset"), ("E-STOP  [X]", "estop")):
                button = QtWidgets.QPushButton(label)
                button.setFocusPolicy(QtCore.Qt.NoFocus)
                button.clicked.connect(lambda checked=False, a=action: self.worker.send(a))
                stop_row.addWidget(button)
                self.buttons[action] = button
            self.buttons["estop"].setStyleSheet("background: #bd1721; color: white; font-weight: 700")
            self.estop_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("X"), self)
            self.estop_shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut)
            self.estop_shortcut.setAutoRepeat(False)
            self.estop_shortcut.activated.connect(lambda: self.worker.send("estop"))
            self.buttons["pause"].setStyleSheet("background: #fff0c2; color: #674a00; font-weight: 600")
            self.buttons["disable"].setStyleSheet("color: #a52c35; border-color: #d7a3a8")
            self.buttons["initial"].setToolTip("Verify current-position hold, recover to standby, then move to the weld start.")
            self.buttons["reset"].setEnabled(False)
            self.buttons["reset"].setToolTip("Save first-fault evidence and verify disabled, stationary motors through the existing owner. Success stays disabled.")
            layout.addLayout(stop_row)
            self.planning_progress = QtWidgets.QProgressBar()
            self.planning_progress.setRange(0, 0)
            self.planning_progress.setTextVisible(False)
            self.planning_progress.hide()
            layout.addWidget(self.planning_progress)
            self.motion_progress = QtWidgets.QProgressBar()
            self.motion_progress.setRange(0, 1000)
            self.motion_progress.hide()
            layout.addWidget(self.motion_progress)
            self.preparation_label = QtWidgets.QLabel(f"Preparation goal {settings.preparation_target_s:g} s · No measured run yet")
            layout.addWidget(self.preparation_label)
            self.content = content = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
            self.preview = None
            if not getattr(args, "no_preview", False):
                from simulation.weld_preview import make_preview
                self.preview = make_preview(mapping, initial, simulated=not args.execute, parent=self)
                preview_scroll = QtWidgets.QScrollArea()
                preview_scroll.setWidgetResizable(True)
                preview_scroll.setWidget(self.preview)
                content.addWidget(preview_scroll)
                self.worker.preview_plan.connect(self.preview.set_plan)
                self.worker.preview_mapping.connect(self.preview.set_mapping)
            self.tabs = QtWidgets.QTabWidget()
            self.wall_panel = None
            if main3:
                from .main3_panel import WallPanel
                self.wall_panel = WallPanel(self.worker, self)
                wall_scroll = QtWidgets.QScrollArea()
                wall_scroll.setWidgetResizable(True)
                wall_scroll.setWidget(self.wall_panel)
                self.tabs.addTab(wall_scroll, "Wall tests / MAIN 3.0")
                self.arm.hide()
                self.chassis.hide()
                self.buttons["weld"].setText("3  Start weave")
                self.welder_banner.setText("MOTION REHEARSAL · Actual arc output is not connected · Head-up vertical wall")
            self.welder_panel = None
            if main2:
                from .main2_panel import WeldingPanel
                self.welder_panel = WeldingPanel(self.worker.send)
                welder_scroll = QtWidgets.QScrollArea()
                welder_scroll.setWidgetResizable(True)
                welder_scroll.setWidget(self.welder_panel)
                self.tabs.addTab(welder_scroll, "Welding / MAIN 2.0")
            telemetry_page = QtWidgets.QWidget()
            telemetry_layout = QtWidgets.QVBoxLayout(telemetry_page)
            legend = QtWidgets.QLabel("30 s trends · Torque: axis color · Temperature: motor orange / MOS purple")
            legend.setToolTip("Fresh-only peaks: current stage / recovery run. Hover a card for temperature peaks.")
            legend.setWordWrap(True)
            legend.setProperty("weldTextRole", "caption")
            telemetry_layout.addWidget(legend)
            self.telemetry = TelemetryPanel()
            telemetry_layout.addWidget(self.telemetry, 1)
            telemetry_scroll = QtWidgets.QScrollArea()
            telemetry_scroll.setWidgetResizable(True)
            telemetry_scroll.setWidget(telemetry_page)
            self.tabs.addTab(telemetry_scroll, "Load && temperature")
            motion_page = QtWidgets.QWidget()
            motion_layout = QtWidgets.QVBoxLayout(motion_page)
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
            self.frequency_status = QtWidgets.QLabel()
            self.frequency_status.setWordWrap(True)
            frequency_layout.addWidget(self.frequency_status)
            self.table = QtWidgets.QTableWidget(6, 6)
            self.table.setHorizontalHeaderLabels(["Motor", "Measured raw\nangle (°)", "Stage goal raw\nangle (°)", "Remaining to\nstage goal (°)", "Measured Hz", "Travel\n(° p-p)"])
            self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
            self.table.verticalHeader().hide()
            self.table.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.Fixed)
            for axis in range(6):
                for column in range(6):
                    item = QtWidgets.QTableWidgetItem(f"A{axis+1}" if column == 0 else "—")
                    if column == 0:
                        item.setForeground(QtGui.QColor(AXIS_COLORS[axis]))
                    self.table.setItem(axis, column, item)
            motion_layout.addWidget(self.table, 1)
            self.frequency_toggle = QtWidgets.QToolButton()
            self.frequency_toggle.setText("Frequency && travel details")
            self.frequency_toggle.setCheckable(True)
            self.frequency_toggle.setArrowType(QtCore.Qt.RightArrow)
            self.frequency_toggle.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
            self.frequency_toggle.toggled.connect(self.frequency_group.setVisible)
            self.frequency_toggle.toggled.connect(lambda checked: self.frequency_toggle.setArrowType(QtCore.Qt.DownArrow if checked else QtCore.Qt.RightArrow))
            motion_layout.addWidget(self.frequency_toggle)
            motion_layout.addWidget(self.frequency_group)
            self.frequency_group.hide()
            motion_scroll = QtWidgets.QScrollArea()
            motion_scroll.setWidgetResizable(True)
            motion_scroll.setWidget(motion_page)
            self.tabs.addTab(motion_scroll, "Targets && response")
            content.addWidget(self.tabs)
            content.setChildrenCollapsible(False)
            if self.preview is not None:
                content.setStretchFactor(0, 2)
                content.setStretchFactor(1, 3)
            layout.addWidget(content, 1)
            self.details_toggle = QtWidgets.QToolButton()
            self.details_toggle.setText("Diagnostics && evidence")
            self.details_toggle.setCheckable(True)
            self.details_toggle.setArrowType(QtCore.Qt.RightArrow)
            self.details_toggle.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
            layout.addWidget(self.details_toggle)
            self.details = QtWidgets.QScrollArea()
            self.details.setWidgetResizable(True)
            detail_body = QtWidgets.QWidget()
            detail_layout = QtWidgets.QVBoxLayout(detail_body)
            self.controller_label = QtWidgets.QLabel(
                "Tracker: periodic response feedforward" if response_profile is not None
                else "Tracker: PID + velocity feedforward" if tracker_settings is not None
                else "Tracker: feedback-paced")
            if a1_trial:
                self.controller_label.setText("Tracker: PID with A1 weld correction off")
            self.weld_run_label = QtWidgets.QLabel(f"Welding: one planned pass ({settings.cycles} cycles), then hold." if getattr(args, "single_pass", False) else "Welding: continuous until Pause / Hold.")
            self.preparation_route_label = QtWidgets.QLabel("Route: " + ("optimized staging" if settings.optimize_preparation else "saved standby") + f" · request {settings.max_speed_deg_s:g}°/s · lift {settings.approach_lift_m*1000:g} mm · final lowering minimum {settings.lowering_min_s:g} s")
            self.tracking_label = QtWidgets.QLabel()
            self.message_detail = QtWidgets.QLabel()
            self.fault_detail = QtWidgets.QLabel()
            self.journal_label = QtWidgets.QLabel()
            for widget in (self.controller_label, self.weld_run_label, self.preparation_route_label, self.tracking_label, self.message_detail, self.fault_detail, self.journal_label):
                widget.setWordWrap(True)
                widget.setTextFormat(QtCore.Qt.PlainText)
                widget.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
                detail_layout.addWidget(widget)
            profile = getattr(args, "arm_profile", None)
            profile_text = f"Arm profile: {profile or 'simulation'}\nTorque trip = reactive guard; TMAX = feedback encoding range; neither is a continuous rating. Temperature trips: motor / MOS 80 °C."
            if profile and profile.exists():
                document = json.loads(profile.read_text())
                ratings = document.get("torque_policy", {}).get("rated_reference_nm", {})
                profile_text += "\n" + " | ".join(f"{motor['unit']}: trip {motor['torque_trip_nm']:g} Nm, TMAX {motor['ranges']['tmax']:g} Nm, rated {ratings.get(motor['unit'], 'unknown')} Nm" for motor in document["motors"])
            branch = mapping.document.get("encoder_branch_selection")
            if branch:
                profile_text += f"\nInitial A1 branch: {branch['turns']:+d} turn. Hardware recalculation selects the nearest equivalent A1 target."
            profile_label = QtWidgets.QLabel(profile_text)
            profile_label.setWordWrap(True)
            detail_layout.addWidget(profile_label)
            self.details.setWidget(detail_body)
            self.details.hide()
            self.details_toggle.toggled.connect(self.toggle_details)
            layout.addWidget(self.details)
            self.evidence_warning = QtWidgets.QLabel()
            self.evidence_warning.setWordWrap(True)
            self.evidence_warning.setStyleSheet("color: #a52c35")
            self.evidence_warning.hide()
            layout.addWidget(self.evidence_warning)
            note = QtWidgets.QLabel(("Simulated welding · Pause clears E01/E02 and retains arm hold · X latches stop" if main2 else "Motion only · Pause retains arm hold · Disable / fault / close removes torque"))
            note.setProperty("weldTextRole", "caption")
            note.setWordWrap(True)
            layout.addWidget(note)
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
                desired = (QtCore.QSize(1280, 800) * scale if old_scale is None
                           else self.size() * (scale / old_scale))
                target = desired.boundedTo(available.size() * 0.94)
                self.arrange_content(target.width())
                self.layout().activate()
                self.resize(target)
                if old_scale is None:
                    self.move(available.center() - self.rect().center())
            self.arrange_content()

        def apply_display_scale(self, scale):
            font = self.font()
            font.setPointSizeF(10 * scale)
            self.setFont(font)
            pad = round(7 * scale)
            self.setStyleSheet(f"""
                QWidget {{ color: #172b46; font-size: {10 * scale:.2f}pt; }}
                QCheckBox::indicator {{ width: {round(13 * scale)}px; height: {round(13 * scale)}px; }}
                QPushButton {{ padding: {pad}px {round(10 * scale)}px; border: 1px solid #bccbdc; border-radius: 5px; background: #f8fafc; }}
                QPushButton:disabled {{ color: #8b99aa; background: #f1f5f9; }}
                QPushButton:hover:enabled {{ background: #e6eef9; }}
                QGroupBox {{ font-weight: 600; }}
                QTabWidget::pane {{ border: 1px solid #d8e1ec; background: #f8fafc; }}
                QTabBar::tab {{ padding: {pad}px {2 * pad}px; }}
                QLabel#mainTitle, QLabel#weldState {{ font-size: {13 * scale:.2f}pt; font-weight: 700; }}
                QLabel[weldTextRole="caption"] {{ color: #526176; font-size: {8.5 * scale:.2f}pt; }}
                QLabel[weldTextRole="reading"] {{ font-size: {13.5 * scale:.2f}pt; font-weight: 600; }}
            """)
            self.layout().setContentsMargins(round(12 * scale), round(10 * scale),
                                             round(12 * scale), round(8 * scale))
            self.layout().setSpacing(pad)
            self.state_label.setMinimumHeight(round(40 * scale))
            self.planning_progress.setFixedHeight(round(5 * scale))
            self.motion_progress.setFixedHeight(max(round(19 * scale), self.fontMetrics().height() + 4))
            self.table.verticalHeader().setDefaultSectionSize(round(26 * scale))
            self.table.setColumnWidth(0, round(48 * scale))
            self.details.setMaximumHeight(round(165 * scale))
            self.telemetry.set_display_scale(scale)

        def resizeEvent(self, event):
            super().resizeEvent(event)
            self.arrange_content()

        def arrange_content(self, width=None):
            if self.ui_scale is None or self.preview is None:
                return
            width = self.width() if width is None else width
            wide = width >= 1120 * self.ui_scale
            orientation = QtCore.Qt.Horizontal if wide else QtCore.Qt.Vertical
            if self.content.orientation() != orientation:
                self.content.setOrientation(orientation)
                space = self.content.width() if wide else self.content.height()
                self.content.setSizes([round(space * 0.43), round(space * 0.57)])

        def toggle_details(self, expanded):
            self.details.setVisible(expanded)
            self.details_toggle.setArrowType(QtCore.Qt.DownArrow if expanded else QtCore.Qt.RightArrow)

        def choose_log_folder(self):
            if self.worker.storage_fault is None or self.worker.resetting.is_set():
                return
            directory = QtWidgets.QFileDialog.getExistingDirectory(
                self, "Choose a writable MAIN 2.0 log folder", str(Path.home()))
            if directory:
                self.worker.send("recover_storage", directory)

        def selection(self):
            revision = self.worker.send("select", self.arm.isChecked(), self.chassis.isChecked())
            if revision is not None:
                self.selection_revision = revision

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
            self.telemetry.update_samples(
                value.get("telemetry"), captured_at=value["captured_at"],
                stage=value["state"], run=value.get("run_id"),
                stale=value["state"] in ("fault", "resetting", "estopped"),
                live_expected=feedback_live_expected(value),
            )
            self.next_telemetry_paint = time.monotonic() + .1

        def update_output_availability(self, state):
            locked = state in ("fault", "resetting", "estopped")
            self.arm.setEnabled(args.arm and not locked)
            self.chassis.setEnabled(args.chassis and not locked)
            if not args.chassis:
                notice = "Arm-only session: chassis feed is unavailable. Reopen the Main Program with arm and chassis enabled."
                self.chassis.setToolTip("Launch with --arm --chassis; hardware also requires --mapping-confirmed.")
            elif not args.arm:
                notice = "Chassis-only session: arm output is unavailable. Reopen the Main Program with arm enabled to use it."
            else:
                notice = ""
                self.chassis.setToolTip("Drive at the planned feed rate after Start welding. Selecting this box does not start motion.")
            if locked:
                notice = f"Output selection unavailable while {state}. Reconnect / Reset stays disarmed."
            self.availability_label.setText(notice)
            self.availability_label.setVisible(bool(notice))

        def show_status(self, value):
            value = dict(value)
            if value.get("feedback_age_ms") is not None and value["feedback_age_ms"] >= 0xffffffff:
                # A retained numeric encoder field is not a measured pose when
                # any joint lacks valid feedback. Keep raw evidence in the journal.
                value["raw_deg"] = None
            value.setdefault("captured_at", time.monotonic())
            self.last_status = value
            if self.wall_panel is not None:
                self.wall_panel.update_status(value)
            self.last_state = value["state"]
            if self.welder_panel is not None:
                welder_value = value.get("welder")
                self.welder_panel.update_status(welder_value, value["state"])
                if welder_value:
                    word = welder_value["desired"][0]
                    self.welder_banner.setText(f"WELDER SIMULATED · {welder_value['state'].upper()} · E01 command {int(bool(word & 1))} · E02 command {int(bool(word & 2))} · Physical E-stop/feedback unconfigured")
            self.refresh_telemetry()
            preparation = value.get("preparation_timing")
            if preparation:
                measured = value.get("preparation_elapsed_s")
                self.preparation_label.setText(
                    f"Preparation · {'measured —' if measured is None else f'measured {measured:.2f} s'}"
                    f" / nominal {preparation['nominal_total_s']:.2f} s / goal {preparation['target_s']:.2f} s"
                    + (" · nominal goal exceeded" if not preparation["nominal_meets_target"] else "")
                )
            else:
                self.preparation_label.setText(f"Preparation goal {settings.preparation_target_s:g} s · No accepted timing")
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
            colors = {"normal": ("#e8f3ee", "#215844"), "planning": ("#eaf0fd", "#294e91"),
                      "paused": ("#fff2cf", "#79560b"), "warning": ("#fff2cf", "#79560b"),
                      "blocked": ("#fff0e0", "#8c4a14"), "fault": ("#fbe8e9", "#a12535")}
            if severity != self.state_severity:
                background, foreground = colors[severity]
                self.state_label.setStyleSheet(
                    f"background: {background}; color: {foreground}; padding: 8px; border-radius: 5px;"
                )
                self.state_severity = severity
            if severity in ("fault", "blocked"):
                message = value["message"]
                title += ": " + (message if len(message) <= 220 else message[:217] + "…")
            self.state_label.setText(title)
            self.state_label.setToolTip(value["message"])
            if main3 and severity not in ("fault", "blocked"):
                stage = (value.get("wall") or {}).get("stage", "standby")
                if stage == "standby":
                    action = "Choose Crawl only, Arm recovery + weave, or Combined below."
                elif stage == "crawl":
                    action = "Start crawl or hold WASD. Stop chassis + hold keeps the arm unchanged."
            self.next_action.setText(action)
            self.message_detail.setText(value["message"])
            fault_evidence = value.get("fault_evidence") or {}
            if value["state"] == "fault" and self.first_fault is None:
                self.first_fault = dict(message=value.get("fault") or value["message"],
                                        evidence=dict(arm=fault_evidence, chassis=value.get("chassis_feedback")))
            if self.first_fault is not None:
                self.fault_detail.setText("First fault (retained): " + str(self.first_fault["message"]) + "\n"
                                          + json.dumps(self.first_fault["evidence"], ensure_ascii=True, sort_keys=True))
            self.output_label.setText(
                f"Selected: arm {'ON' if value['arm_on'] else 'OFF'} / chassis {'ON' if value['chassis_on'] else 'OFF'}"
                f" · Arm hold {'active' if value.get('holding') else 'inactive'}"
            )
            self.chassis_feedback.setText(chassis_summary(value.get("chassis_feedback")))
            progress = value.get("stage_progress")
            self.motion_progress.setVisible(progress is not None and not planning)
            if progress is not None:
                self.motion_progress.setValue(round(progress * 1000))
                elapsed, nominal = value.get("stage_elapsed_s"), value.get("stage_nominal_s")
                self.motion_progress.setFormat(
                    f"{'Block' if value['state'] == 'welding' else 'Path'} {progress*100:.0f}%"
                    + (f" · {'run' if value['state'] == 'welding' else 'leg'} elapsed {elapsed:.1f} s / nominal {'block' if value['state'] == 'welding' else 'leg'} {nominal:.1f} s" if elapsed is not None and nominal is not None else "")
                )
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
            # Older status snapshots can arrive between clicks on the two outputs.
            if (value.get("command_revision", 0) >= self.selection_revision
                    or value["state"] in ("fault", "resetting", "estopped")):
                self.selection_revision = 0
                self.arm.setChecked(value["arm_on"])
                self.chassis.setChecked(value["chassis_on"])
            if "safety_available" in value:
                self.safety_label.setText(
                    "Safety link connected · X E-stop · R reconnect · signal " + value.get("signal_light", "R")
                    if value["safety_available"] and not value.get("safety_error") else
                    "Safety link unavailable: " + str(value.get("safety_error") or "ROS environment not sourced")
                    + ". X stops this panel locally; remote controller stop is unavailable."
                )
            self.buttons["initial"].setEnabled(value["state"] == "planned")
            self.buttons["weld"].setEnabled(value["state"] == "ready" and (
                not main2 or value.get("welder", {}).get("state") == "ready"))
            self.buttons["reset"].setEnabled(bool(value.get("reset_available")))
            if self.storage_controls is not None:
                storage = bool(value.get("storage_recovery"))
                self.storage_controls.setVisible(storage)
                if self.welder_panel is not None:
                    self.welder_panel.setEnabled(not storage)
                if self.wall_panel is not None:
                    self.wall_panel.setEnabled(not storage)
                self.storage_folder_button.setEnabled(storage and bool(value.get("reset_available")))
                self.buttons["reset"].setText("Recover session  [R]" if storage else "Reconnect / Reset  [R]")
                self.buttons["reset"].setToolTip(
                    "Retry session logging in your user data folder; successful startup stays disarmed."
                    if storage else "Save fault evidence and recover the existing owners; outputs stay disarmed.")
            self.buttons["calculate"].setEnabled(
                not value["pending"]
                and value["state"] not in WeldController.ACTIVE
                and value["state"] not in ("fault", "resetting", "estopped")
            )
            self.update_output_availability(value["state"])
            goal = value.get("joint_goal")
            motion = value.get("measured_motion") if value["state"] == "welding" else None
            self.show_motor_frequency(value)
            self.table.horizontalHeaderItem(2).setText(
                f"{goal['label']}\nraw angle (°)" if goal else "Stage goal raw\nangle (°)"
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
                    self.table.item(i, 3).setText(
                        f"{goal['raw_deg'][i]-angle:+.4f}" if goal else "—"
                    )
            else:
                for i in range(6):
                    for column in (1, 3):
                        self.table.item(i, column).setText("—")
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
                ("Measured motor frequency" if args.execute else "Simulated motor frequency")
                + f" — Requested weave: {settings.hz/settings.time_scale:.3f} Hz  |  Planned weave: {planned_text}"
            )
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
                if self.preview is not None:
                    self.preview.shutdown()
                event.accept()

    return Window()


def main(argv=None):
    from robot_description.paths import model_directory

    root = Path(__file__).resolve().parents[4]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--main-2", action="store_true", help="experimental MAIN 2.0 with simulated welding; no physical welder output")
    parser.add_argument("--main-3", action="store_true", help="wall commissioning with WASD chassis override and torque records")
    parser.add_argument("--wheel-torque-nm", type=float, default=None, help="wall wheel cap, 12-20 Nm; default from wall profile")
    parser.add_argument("--manual-speed-mm-s", type=float, default=3.0)
    parser.add_argument("--manual-yaw-rad-s", type=float, default=.03)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--simulate", action="store_true")
    mode.add_argument(
        "--audit",
        action="store_true",
        help="offline initial-pose and speed audit; opens no hardware",
    )
    mode.add_argument(
        "--plan-only",
        action="store_true",
        help="solve and validate complete motion offline, without motor owners",
    )
    parser.add_argument(
        "--arm",
        action="store_true",
        help="make the arm owner available; UI motion starts OFF",
    )
    parser.add_argument(
        "--chassis",
        action="store_true",
        help="make the chassis owner available; UI feed starts OFF",
    )
    parser.add_argument("--supported", action="store_true")
    parser.add_argument("--a2-rest-recovery", action="store_true",
                        help="explicit supported retreat from the recorded mounted A2 CW rest stop, inward only at <=1 deg/s")
    parser.add_argument("--mapping-confirmed", action="store_true")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument(
        "--mapping",
        type=Path,
        default=None,
    )
    parser.add_argument(
        "--initial-pose",
        type=Path,
        default=None,
    )
    parser.add_argument(
        "--a1-encoder-turns",
        type=int,
        choices=(-1, 0, 1),
        default=0,
        help="initial A1 branch relative to the saved mapping; hardware Calculate selects the nearest equivalent target from fresh feedback; simulation keeps this branch",
    )
    start_mode = parser.add_mutually_exclusive_group()
    start_mode.add_argument(
        "--demo-initial",
        action="store_true",
        help="simulation-only interior pose; never a hardware substitute",
    )
    start_mode.add_argument(
        "--start-report",
        type=Path,
        help="offline only: initialize fake shafts from a saved six-axis disabled diagnostic",
    )
    parser.add_argument(
        "--no-preview", action="store_true", help="disable the embedded 3D renderer"
    )
    parser.add_argument(
        "--arm-profile",
        type=Path,
        help="arm rig file (default: 125%% rated-torque welding profile for planning and hardware)",
    )
    parser.add_argument(
        "--chassis-profile", type=Path,
        default=None,
        help="wheel mapping and limits; default is the commissioned four-motor split-bus profile",
    )
    parser.add_argument(
        "--profile",
        choices=("debug", "weld"),
        default="debug",
        help="weld uses the original 2 Hz target and native guarded model limits; debug retains low-speed policy",
    )
    parser.add_argument("--hz", type=float)
    parser.add_argument("--amplitude-mm", type=float, default=10.0)
    parser.add_argument("--feed-mm-s", type=float)
    parser.add_argument(
        "--cycles", type=int, default=6,
        help="cycles in the checked plan/preview block; the panel repeats it until Pause unless --single-pass is set",
    )
    parser.add_argument(
        "--tracker", choices=("pid", "paced"), default="pid",
        help="PID position tracking with bounded velocity feedforward (default), or legacy feedback-paced preparation",
    )
    parser.add_argument(
        "--weld-a1-shaper-only", action="store_true",
        help="Arm-only PID trial: omit A1 host correction during welding and retain command shaping",
    )
    parser.add_argument(
        "--weld-response-profile", type=Path,
        help="Explicit provisional A1/A6 periodic response profile for continuous arm-only welding",
    )
    parser.add_argument(
        "--single-pass", action="store_true",
        help="stop and hold after the planned --cycles; by default welding repeats until Pause / Hold",
    )
    parser.add_argument(
        "--optimize-preparation",
        action="store_true",
        help="compare shorter checked staging poses within selected limits; explicitly permits them on hardware",
    )
    parser.add_argument("--preparation-planner", choices=("direct-first", "staged"),
                        default="direct-first", help="prefer a checked direct raised approach, or compare all staging candidates")
    parser.add_argument(
        "--approach-lift-mm",
        type=float,
        default=0.0,
        help="require a checked raised-tool approach at this height above the weld point (0–150 mm); 0 retains automatic route selection",
    )
    parser.add_argument(
        "--lowering-seconds",
        type=float,
        default=0.0,
        help="minimum duration of the final lowering move; requires --approach-lift-mm, leaves earlier moves unchanged (0 keeps existing timing)",
    )
    parser.add_argument(
        "--prep-seconds",
        type=float,
        help="total preparation timing goal: Main 1.0 weld profile 10 s, otherwise 5 s; does not override limits",
    )
    parser.add_argument(
        "--time-scale",
        type=float,
        default=1.0,
        help="explicit common slowdown of arm frequency and chassis feed",
    )
    parser.add_argument(
        "--strict-timing",
        action="store_true",
        help="reject infeasible timing instead of automatically slowing it",
    )
    parser.add_argument(
        "--lock-base-yaw",
        action="store_true",
        help="retain the old fixed-D1 experiment instead of using D1 redundancy",
    )
    parser.add_argument(
        "--max-speed-deg-s",
        type=float,
        help=f"preparation speed request: Main 1.0 weld profile 30 deg/s, otherwise 5 deg/s; maximum {MAX_PREPARATION_SPEED_DEG_S:g}; motor guards still apply",
    )
    parser.add_argument(
        "--solution",
        type=Path,
        help="reuse a CMA-ES candidate; revalidate fingerprints and the complete route",
    )
    parser.add_argument(
        "--output", type=Path,
        help="optional new report path (default under build/weld/apg35f_air/sessions/ for air or build/weld/sessions/ for water)",
    )
    args = parser.parse_args(argv)
    if args.main_2 and args.main_3:
        parser.error("Select one Main version")
    if args.main_3:
        if not args.execute:
            os.environ["ROS_DOMAIN_ID"] = "97"
        if args.execute and not args.supported:
            parser.error("Wall hardware requires --supported, including chassis-only operation")
        if not 0 < args.manual_speed_mm_s <= 12 or not 0 < args.manual_yaw_rad_s <= .07:
            parser.error("Manual wall speed must be 0-12 mm/s and yaw 0-0.07 rad/s")
        if args.wheel_torque_nm is not None and not 12 <= args.wheel_torque_nm <= 20:
            parser.error("Wheel torque selection must be 12-20 Nm")
        if args.feed_mm_s is None:
            args.feed_mm_s = 3.0
    if args.chassis_profile is None:
        args.chassis_profile = root / "src/bringup/config" / (
            "chassis_wall_test.yaml" if args.main_3 else "chassis_four_motor_bench.yaml")
    if args.main_2:
        os.environ["ROS_DOMAIN_ID"] = "96"
    if args.main_2 and args.execute:
        parser.error("MAIN 2.0 currently supports simulation only; use the existing Main Program for commissioned motion")
    from controls.tools.context import current_tool_id
    if current_tool_id() == "apg35f_air" and args.weld_response_profile is not None:
        parser.error("APG35F has no measured response profile; APW503 compensation belongs to the water-cooled gun only")
    # Operator-selected Main 1.0 preparation speed; debug and MAIN 2.0 retain
    # their previous commissioning defaults. Explicit CLI values always win.
    faster_preparation = not (args.main_2 or args.main_3) and args.profile == "weld"
    if args.max_speed_deg_s is None:
        args.max_speed_deg_s = 30.0 if faster_preparation else 5.0
    if args.prep_seconds is None:
        args.prep_seconds = 10.0 if faster_preparation else 5.0
    experiment = json.loads(
        (root / "src/controls/config/weld_experiment.json").read_text()
    )
    if args.hz is None:
        args.hz = experiment["frequency_hz"] if args.profile == "weld" else 2.0
    if args.feed_mm_s is None:
        args.feed_mm_s = (
            args.hz * experiment["feed_distance_per_cycle_mm"]
            if args.profile == "weld"
            else 12.0
        )
    if args.optimize_preparation and args.audit:
        parser.error("--optimize-preparation requires planning; it is unavailable with --audit")
    if args.weld_a1_shaper_only and (
        args.tracker != "pid" or not args.arm or args.chassis or args.plan_only or args.audit
    ):
        parser.error("--weld-a1-shaper-only requires a live panel with --arm alone and --tracker pid")
    args.weld_response_document = None
    if args.weld_response_profile is not None:
        if (args.tracker != "pid" or not args.arm or args.chassis or args.plan_only
                or args.audit or args.single_pass or args.weld_a1_shaper_only):
            parser.error("--weld-response-profile requires continuous --arm alone, --tracker pid, and no A1 isolation switch")
        try:
            args.weld_response_document = json.loads(args.weld_response_profile.read_text())
            if not isinstance(args.weld_response_document, dict):
                raise ValueError("Expected a response profile object")
        except (OSError, ValueError) as exc:
            parser.error(f"Cannot read weld response profile: {exc}")
    if args.a2_rest_recovery and not (args.execute and args.arm and args.supported):
        parser.error("--a2-rest-recovery requires --execute --arm --supported")
    if args.execute:
        if not (args.arm or args.chassis):
            parser.error("Select --arm and/or --chassis explicitly for hardware")
        if args.arm and not args.supported:
            parser.error("Arm hardware requires --supported")
        if args.chassis and not args.mapping_confirmed:
            parser.error("Chassis hardware requires --mapping-confirmed")
        if args.demo_initial:
            parser.error("--demo-initial is simulation-only")
        if args.start_report:
            parser.error(
                "--start-report is offline-only; hardware always uses fresh feedback"
            )
    else:
        if not (args.arm or args.chassis):
            args.arm = args.chassis = True
    if args.start_report and args.audit:
        parser.error("--start-report requires simulation or --plan-only")
    output = args.output
    try:
        from motors.arm_calibration import CHASSIS_MAPPING, CHASSIS_STANDBY
        config = root / "src/robot_description/config"
        if args.arm_profile is None:
            args.arm_profile = config / WELD_RIG
        if args.mapping is None:
            args.mapping = config / (CHASSIS_MAPPING if args.main_3 or (args.execute and args.arm) else "arm_calibration_measured.json")
        if args.initial_pose is None:
            args.initial_pose = config / (CHASSIS_STANDBY if args.mapping.name == CHASSIS_MAPPING else "arm_initial_measured.json")
        from controls.tools.context import uses_tool_profile
        validate_tool = uses_tool_profile(current_tool_id()) or (args.execute and args.arm)
        tool_identity = selected_tool_identity() if validate_tool else None
        if (tool_identity is not None and args.weld_response_document is not None
                and args.weld_response_document.get("scene_fingerprint") != tool_identity["scene_fingerprint"]):
            raise ValueError("Response profile belongs to a different model. "
                             "The archived v7 response cannot be applied to the corrected gun mass.")
        if output is not None and not (args.main_2 and not args.audit and not args.plan_only) and output.exists():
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
            wall_gravity_envelope=args.main_3,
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
            optimize_preparation=args.optimize_preparation,
            approach_lift_m=args.approach_lift_mm / 1000,
            lowering_min_s=args.lowering_seconds,
            preparation_planner=args.preparation_planner,
        )
        if output is None:
            output = main3_output_path() if args.main_3 else main2_output_path() if args.main_2 else new_session_report(root)
            if not (args.main_2 or args.main_3):
                print(f"Latest session: {root / 'build/weld/latest'}", flush=True)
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
                )
            )
            print(
                json.dumps(
                    dict(
                        initial_raw_deg=result["initial_raw_deg"],
                        preparation_timing=result["preparation_timing"],
                        weld_start_check=result["weld_start_check"],
                        effective_hz=result["effective_hz"],
                        feed_mm_s=result["feed_m_s"] * 1000,
                        optimization=result["optimization"],
                    ),
                    indent=2,
                )
            )
            exit_code = 0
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
