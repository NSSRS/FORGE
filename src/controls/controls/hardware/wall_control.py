"""Wall commissioning arbitration and powered wheel hold; no independent transport."""

import math
import threading
import time

from .weld_ports import ChassisOwner


class OutputInhibited(RuntimeError):
    """A stop/close superseded this dispatch; not a motor fault."""


class KeyboardIntent:
    """Latest input, not a command queue. Cancellation changes the input epoch."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.epoch = 0
        self.keys = frozenset()
        self.updated = 0.0

    def clear(self):
        with self.lock:
            self.epoch += 1
            self.keys = frozenset()
            self.updated = self.clock()

    def update(self, keys, epoch):
        with self.lock:
            if epoch == self.epoch:
                self.keys = frozenset(keys) & frozenset("WASD")
                self.updated = self.clock()

    def read(self):
        with self.lock:
            return (self.epoch, self.keys if self.clock() - self.updated < .15 else frozenset())


class WallChassisOwner(ChassisOwner):
    """Reuse the sole MotorBus owner; never equate an enabled servo with a brake.

    Hold targets are captured once from stationary cached observations. Repeated
    snapshots are bridge observations, not independently verified CAN freshness.
    Startup/reconnect do not enable torque. No reset loop or new CAN polling.
    """

    def __init__(self, config, *, clock=time.monotonic, **kwargs):
        p = config["motor_driver"]["ros__parameters"]
        if p.get("limit_units") != "torque_nm" or p.get("motor_model") != "EC-A4310-P2-36":
            raise ValueError("MAIN 3.0 requires the EC-A4310-P2-36 Nm wall profile")
        if not 0 < p["max_velocity_rpm"] <= 5:
            raise ValueError("Wall wheel speed must be <= 5 RPM")
        super().__init__(config, **kwargs)
        self.clock = clock
        self.mode = "disarmed"
        self.targets = {}
        self.rpm = {i: 0.0 for i in self.drive.motor_ids}
        self.last_command_s = self.clock()
        self.settle_started = None
        self.hold_requested_s = None
        self.hold_verified = False
        self.hold_error_deg = {}
        self.slew = min(float(p.get("target_slew_rpm_s", 1.5)), 1.5)
        if not math.isfinite(self.slew) or self.slew <= 0:
            raise ValueError("Positive wheel slew limit required")

    def command_guard(self):
        if getattr(self, "output_inhibited", lambda: False)():
            raise OutputInhibited("Wheel output inhibited by stop/close")

    def twist(self, forward, yaw):
        if not all(math.isfinite(x) for x in (forward, yaw)) or abs(forward) > .012 or abs(yaw) > .07:
            raise ValueError("Wall command exceeds 12 mm/s or 0.07 rad/s")
        now = self.clock()
        dt = min(.05, max(0, now - self.last_command_s))
        desired = self.drive.mix(forward, yaw)
        for motor, target in zip(self.drive.motor_ids, desired):
            self.command_guard()
            previous = self.rpm[motor]
            actual = previous + max(-self.slew * dt, min(self.slew * dt, target - previous))
            self.bus.velocity(motor, actual)
            self.rpm[motor] = actual
        self.last_command_s = now
        self.last_feed = forward
        self.mode = "velocity"
        self.targets = {}
        self.hold_verified = False
        self.settle_started = self.hold_requested_s = None

    def velocity(self, feed):
        if not 0 <= feed <= .012:
            raise ValueError("Invalid automatic feed")
        self.twist(feed, 0.0)

    def request_hold(self):
        if self.mode in ("settling", "position_hold"):
            return
        self.bus.check()
        self.command_guard()
        self.bus.stop()
        self.last_feed = 0.0
        self.rpm = {i: 0.0 for i in self.drive.motor_ids}
        self.targets = {}
        self.mode = "settling"
        self.hold_verified = False
        self.settle_started = None
        self.hold_requested_s = self.clock()
        self.last_command_s = self.clock()

    def stop(self):
        if self.mode in ("velocity", "settling", "position_hold"):
            self.request_hold()
        else:
            super().stop()

    def service_hold(self):
        if self.mode not in ("settling", "position_hold"):
            return
        rows = self.bus.snapshot()["motors"]
        now = self.clock()
        by_id = {row["motor_id"]: row for row in rows}
        if set(by_id) != set(self.drive.motor_ids):
            raise RuntimeError("Wheel hold requires all four feedback rows")
        for row in rows:
            for field in ("position", "velocity", "electrical"):
                stamp = row.get(field + "_observed_s")
                if stamp is None or not math.isfinite(stamp) or not 0 <= now - stamp <= .25:
                    raise RuntimeError("Stale wheel observation; powered hold is unverified")
            if row.get("error") != 0 or not all(math.isfinite(row[k]) for k in ("position_deg", "velocity_rpm")):
                raise RuntimeError("Invalid or faulted wheel feedback")
        stationary = all(abs(row["velocity_rpm"]) <= .2 for row in rows)
        if self.mode == "settling":
            self.bus.stop()
            if now - self.hold_requested_s > 3.0:
                raise RuntimeError("Wheel hold capture timed out; load must remain restrained")
            if not stationary:
                self.settle_started = None
                return
            if self.settle_started is None:
                self.settle_started = now
            if now - self.settle_started < .25:
                return
            targets = {i: row["position_deg"] for i, row in by_id.items()}
            if any(not -720 <= value <= 720 for value in targets.values()):
                raise RuntimeError("Hold target outside existing absolute wheel bounds; no automatic rebasing")
            self.targets = targets
            self.mode = "position_hold"
        self.hold_error_deg = {i: by_id[i]["position_deg"] - q for i, q in self.targets.items()}
        if any(abs(error) > 3.0 for error in self.hold_error_deg.values()):
            raise RuntimeError("Wheel position hold drift exceeds 3 degrees")
        for motor, position in self.targets.items():
            self.command_guard()
            self.bus.position(motor, position)
        self.hold_verified = stationary and all(abs(x) <= .5 for x in self.hold_error_deg.values())

    def emergency_stop(self):
        self.mode = "inhibited"
        self.targets = {}
        self.hold_verified = False
        super().emergency_stop()

    def reconnect(self):
        super().reconnect()
        self.mode = "disarmed"
        self.targets = {}
        self.hold_error_deg = {}
        self.rpm = {i: 0.0 for i in self.drive.motor_ids}
        self.hold_verified = False
        self.last_command_s = self.clock()

    def close(self):
        try:
            super().close()
        finally:
            self.mode = "closed"
            self.hold_verified = False

    def cached_feedback(self):
        value = super().cached_feedback()
        value.update(target_rpm=dict(self.rpm), wall_mode=self.mode,
                     hold_target_deg=dict(self.targets), hold_error_deg=dict(self.hold_error_deg),
                     position_stable_observed=self.hold_verified,
                     drive_enabled=None, mechanical_brake_engaged=None,
                     holding_guaranteed=False)
        return value


class WallCoordinator:
    """Resolve exactly one chassis command while the existing arm controller ticks."""

    def __init__(self, controller, intent, *, speed=.003, yaw=.03):
        self.c = controller
        self.intent = intent
        self.stage = "standby"
        self.source = "stopped"
        self.speed, self.yaw = speed, yaw
        self.first_fault = None
        self.last_epoch = intent.epoch

    def interrupt(self):
        self.intent.clear()
        self.source = "stopped"

    def stage_select(self, stage):
        if stage not in ("standby", "crawl", "arm", "combined"):
            raise ValueError("Unknown wall test stage")
        if stage in ("arm", "combined") and self.c.arm is None:
            raise ValueError("Arm owner unavailable")
        if stage in ("crawl", "combined") and self.c.chassis is None:
            raise ValueError("Chassis owner unavailable")
        self.interrupt()
        self.c.select(stage in ("arm", "combined"), stage == "combined")
        self.stage = stage
        self.c.event("wall_stage", stage=stage, orientation="head_up_vertical")

    def start_crawl(self):
        if self.stage != "crawl" or self.c.fault or self.c.estopped:
            raise ValueError("Select healthy crawl-only stage first")
        self.source = "crawl"
        self.c.event("wall_crawl_started", speed_m_s=self.speed)

    def resume_auto(self):
        if self.stage != "combined" or self.c.state != "welding" or not self.c.chassis_on:
            raise ValueError("Automatic feed requires an active combined weave")
        if self.intent.read()[1]:
            raise ValueError("Release WASD before resuming automatic feed")
        self.source = "auto"
        self.c.event("wall_auto_feed_resumed")

    def start_weave(self):
        self.source = "auto" if self.stage == "combined" else "stopped"

    def snapshot(self):
        return dict(stage=self.stage, authority=self.source, orientation="head_up_vertical",
                    manual_speed_m_s=self.speed, manual_yaw_rad_s=self.yaw,
                    keyboard_epoch=self.intent.epoch, first_fault=self.first_fault,
                    arm_continues_during_wasd=True, auto_resume_on_key_release=False,
                    gravity_policy="all_direction_static_envelope", physical_qualification=False)

    def tick(self, allowed):
        c, chassis = self.c, self.c.chassis
        epoch, keys = self.intent.read()
        if epoch != self.last_epoch:
            self.source = "stopped"
            self.last_epoch = epoch
        if not allowed:
            self.source = "stopped"
            keys = frozenset()
        # Preserve all controller feedback/fault checks and emergency stops.
        # Suppress only its routine feed dispatch; this thread resolves it below.
        c.tick(dispatch_chassis=False)
        if c.fault and self.first_fault is None:
            self.first_fault = str(c.fault)
        if chassis is None:
            return
        try:
            if c.estopped or chassis.mode in ("inhibited", "closed"):
                self.source = "stopped"
                return
            chassis.check()
            if c.fault:
                self.source = "stopped"
                chassis.stop()
                chassis.service_hold()
                return
            if keys and self.stage != "standby":
                if self.source != "wasd":
                    c.event("wall_wasd_takeover", arm_state=c.state)
                self.source = "wasd"
            if self.source == "wasd":
                forward = self.speed * (int("W" in keys) - int("S" in keys))
                yaw = self.yaw * (int("A" in keys) - int("D" in keys))
                if forward or yaw:
                    chassis.twist(forward, yaw)
                else:
                    chassis.stop()  # Latch manual authority after release.
            elif self.source == "crawl":
                chassis.twist(self.speed, 0)
            elif self.source == "auto" and c.state == "welding" and c.chassis_on:
                chassis.velocity(c.plan["feed_m_s"])
            else:
                chassis.stop()
            chassis.service_hold()
        except OutputInhibited:
            self.source = "stopped"
            c.event("wall_output_cancelled", reason="stop_or_close_superseded_dispatch")
            try:
                chassis.emergency_stop()
            except Exception as exc:
                c.fail(exc)
        except Exception as exc:
            if self.first_fault is None:
                self.first_fault = str(exc)
            self.source = "stopped"
            # A failed hold cannot be represented as locked. Latch and shut down
            # through the existing bridge; do not repeatedly re-enable it.
            try:
                chassis.emergency_stop()
            finally:
                c.fail(exc)
