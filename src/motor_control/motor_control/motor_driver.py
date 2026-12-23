"""ROS 2 wrapper for the native FORGE ENCOS motor driver."""

from __future__ import annotations

import math
import time
from dataclasses import fields

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from geometry_msgs.msg import TwistStamped

from motors import MotorBus, MotorConfig, MotorError
from motors.torque_limits import resolve_drive_limits
from motors.journal import SessionJournal
from motors.safety import ESTOP_TOPIC, RECONNECT_TOPIC, SafetyEventOrder
from .differential import CommandLease, DifferentialDrive
from .rpm_ramp import RpmRamp
from .telemetry import TelemetryPublisher, encos_frame


class ForgeMotorDriver(Node):
    """Own one bridge and handle chassis control or direct-RPM commissioning."""

    def __init__(self) -> None:
        super().__init__("motor_driver")
        self.declare_parameter("simulate", True)
        self.declare_parameter("execute", False)
        self.declare_parameter("interface", "enp86s0")
        self.declare_parameter("command_mode", "chassis")
        self.declare_parameter("mapping_confirmed", False)
        self.declare_parameter("bench_omit_motor_id", 0)
        self.declare_parameter("motor_ids", [1, 2, 3, 4])
        self.declare_parameter("max_velocity_rpm", 30.0)
        self.declare_parameter("limit_units", "current_a")
        self.declare_parameter("command_timeout_s", 0.20)
        self.declare_parameter("log_motor_targets", False)
        self._log_motor_targets = self.get_parameter("log_motor_targets").value
        self._last_target_log = -math.inf

        simulate = bool(self.get_parameter("simulate").value)
        interface = str(self.get_parameter("interface").value)
        self._motor_ids = tuple(int(value) for value in self.get_parameter("motor_ids").value)
        self.declare_parameter("motor_slots", list(range(len(self._motor_ids))))
        motor_slots = tuple(self.get_parameter("motor_slots").value)
        self._max_velocity = float(self.get_parameter("max_velocity_rpm").value)
        units = self.get_parameter("limit_units").value
        parameters = dict(limit_units=units, max_velocity_rpm=self._max_velocity)
        if units == "torque_nm":
            self.declare_parameter("motor_model", "")
            self.declare_parameter("max_torque_nm", 12.0)
            maximum = self.get_parameter("max_torque_nm").value
            self.declare_parameter("torque_limit_motor_ids", list(self._motor_ids))
            self.declare_parameter("torque_limits_nm", [maximum] * len(self._motor_ids))
            for key in ("motor_model", "max_torque_nm", "torque_limit_motor_ids", "torque_limits_nm"):
                parameters[key] = self.get_parameter(key).value
            # Sentinel declarations reject a stale current profile merged with Nm overrides.
            for key, empty in (("max_current_a", 0.0), ("current_limit_motor_ids", [0]),
                               ("current_limits_a", [0.0])):
                self.declare_parameter(key, empty)
                if self.get_parameter(key).value != empty:
                    raise ValueError("Do not mix Nm settings with legacy current settings")
        else:
            self.declare_parameter("max_current_a", 2.0)
            current = self.get_parameter("max_current_a").value
            self.declare_parameter("current_limit_motor_ids", list(self._motor_ids))
            self.declare_parameter("current_limits_a", [current] * len(self._motor_ids))
            for key in ("max_current_a", "current_limit_motor_ids", "current_limits_a"):
                parameters[key] = self.get_parameter(key).value
        self._drive_limits = resolve_drive_limits(self._motor_ids, parameters)
        self._current_limits = self._drive_limits.current_a
        self.declare_parameter("target_slew_rpm_s", 0.0)
        self._ramp = RpmRamp(self.get_parameter("target_slew_rpm_s").value)
        self.declare_parameter("telemetry_jsonl", "")
        self._journal = None
        self._last_journal_warning = -math.inf
        self._sent_targets = None
        self._requested_targets = None
        self._command_timeout = float(self.get_parameter("command_timeout_s").value)

        if not simulate and not bool(self.get_parameter("execute").value):
            raise RuntimeError("Hardware requires simulate:=false and execute:=true")
        if not 0.02 <= self._command_timeout <= 0.20:
            raise ValueError("command_timeout_s must be between 0.02 and 0.20")

        self._command_mode = self.get_parameter("command_mode").value
        if self._command_mode not in ("chassis", "direct_rpm"):
            raise ValueError("command_mode must be chassis or direct_rpm")
        self._lease = None
        if self._command_mode == "chassis":
            if not simulate and not self.get_parameter("mapping_confirmed").value:
                raise ValueError("Chassis hardware requires mapping_confirmed:=true")
            defaults = DifferentialDrive()
            geometry = {"motor_ids": self._motor_ids, "max_velocity_rpm": self._max_velocity}
            for field in fields(defaults):
                if field.name in geometry:
                    continue
                value = getattr(defaults, field.name)
                self.declare_parameter(field.name, list(value) if isinstance(value, tuple) else value)
                geometry[field.name] = self.get_parameter(field.name).value
            self.declare_parameter("command_frame", "base_link")
            self._lease = CommandLease(DifferentialDrive(**geometry), self._command_timeout,
                                       self.get_parameter("command_frame").value)

        # Keep all four wheels in the mixer; omit only the explicitly absent
        # bench motor from transport, readiness, commands and measured states.
        self._mix_motor_ids = self._motor_ids
        omitted = self.get_parameter("bench_omit_motor_id").value
        if units == "torque_nm" and omitted:
            raise ValueError("Nm wall trials require all four motors")
        if type(omitted) is not int or (omitted != 0 and (
                self._lease is None or omitted not in self._motor_ids)):
            raise ValueError("bench_omit_motor_id must be 0 or a configured chassis motor ID")
        if (len(motor_slots) != len(self._motor_ids)
                or any(type(slot) is not int or not 0 <= slot < 6 for slot in motor_slots)
                or len(set(motor_slots)) != len(motor_slots)):
            raise ValueError("motor_slots must contain one unique integer 0-5 per configured motor")
        if omitted:
            motor_slots = tuple(slot for motor_id, slot in zip(self._motor_ids, motor_slots)
                                if motor_id != omitted)
            self._motor_ids = tuple(i for i in self._motor_ids if i != omitted)
            self.get_logger().warning(
                f"Bench chassis test: motor {omitted} omitted; four-wheel mixing retained")

        configs = [
            MotorConfig(motor_id, -720.0, 720.0, self._max_velocity,
                        self._current_limits[motor_id])
            for motor_id in self._motor_ids
        ]
        kwargs = {"simulate": True} if simulate else {
            "interface": interface,
            "execute": True,
        }
        journal_path = self.get_parameter("telemetry_jsonl").value
        if journal_path:
            self._journal = SessionJournal(journal_path)
        try:
            self._bus = MotorBus(configs, motor_slots=motor_slots, **kwargs)
            self._bus.wait_ready(timeout=3.0)
            self._bus.snapshot()  # Require the additive native telemetry ABI before commands.
        except Exception:
            try:
                if hasattr(self, "_bus"):
                    self._bus.close()
            finally:
                if self._journal:
                    self._journal.close()
            raise
        if self._journal:
            self._journal.record(dict(
                kind="configuration", format_version=1, simulate=simulate,
                interface=interface, motor_ids=self._motor_ids, motor_slots=motor_slots,
                **self._drive_limits.metadata(),
                max_velocity_rpm=self._max_velocity, target_slew_rpm_s=self._ramp.rate,
                target_basis="host_request_before_native_slew",
                command_timeout_s=self._command_timeout))
        self._targets = [0.0] * len(self._motor_ids)
        self._last_command: float | None = None
        self._closed = False
        self._estopped = False
        self._safety_order = SafetyEventOrder()
        self._command_fence_ns = 0
        self._awaiting_motion = False

        self._state_publisher = self.create_publisher(JointState, "/joint_states", 10)
        self._telemetry = TelemetryPublisher(self, self._state_publisher,
                                            'encos:simulation' if simulate else 'encos:' + interface)
        topic = "/cmd_vel" if self._lease is not None else "/drive/motor_rpm_commands"
        self._command_subscription = self.create_subscription(
            TwistStamped if self._lease is not None else Float64MultiArray,
            topic, self._receive_chassis if self._lease is not None else self._receive_command, 1)
        self._estop_publisher = self.create_publisher(Empty, ESTOP_TOPIC, 10)
        self._estop_subscription = self.create_subscription(Empty, ESTOP_TOPIC, lambda msg, info: self.emergency_stop(msg, info), 10)
        self._reconnect_subscription = self.create_subscription(Empty, RECONNECT_TOPIC, lambda msg, info: self.reconnect(msg, info), 10)
        self._timer = self.create_timer(0.02, self._update)
        mode = "simulation" if simulate else f"hardware on {interface}"
        budget = (f"; wheel torque limits (Nm)={self._drive_limits.torque_nm}"
                  if self._drive_limits.torque_nm is not None else "")
        self.get_logger().info(
            f"Ready in {mode}; motor IDs={self._motor_ids}; command topic={topic}{budget}"
        )

    def _receive_chassis(self, message: TwistStamped) -> None:
        stamp_ns = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if self._estopped or stamp_ns <= self._command_fence_ns:
            return
        t = message.twist
        if self._awaiting_motion and t.linear.x == 0 and t.angular.z == 0:
            return  # Centered radio/keyboard heartbeats must not activate servo mode.
        try:
            self._lease.receive(
                (t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z),
                message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
                message.header.frame_id, self.get_clock().now().nanoseconds, time.monotonic())
            self._awaiting_motion = False
        except ValueError as error:
            self.get_logger().error(f"Rejected chassis command: {error}")

    def _receive_command(self, message: Float64MultiArray) -> None:
        if self._estopped:
            return
        values = list(message.data)
        valid = (
            len(values) == len(self._motor_ids)
            and all(math.isfinite(value) and abs(value) <= self._max_velocity
                    for value in values)
        )
        if not valid:
            self.get_logger().error(
                f"Rejected command: require {len(self._motor_ids)} finite RPM values "
                f"within +/-{self._max_velocity}"
            )
            return
        self._targets = values
        self._last_command = time.monotonic()

    def _clear_commands(self):
        self._ramp.reset()
        self._sent_targets = None
        self._requested_targets = None
        self._targets = [0.0] * len(self._motor_ids)
        self._last_command = None
        if self._lease is not None:
            self._lease = CommandLease(self._lease.drive, self._lease.timeout_s, self._lease.frame_id)

    def emergency_stop(self, _message=None, info=None):
        self._safety_order.stop(info)
        self._estopped = True
        self._awaiting_motion = True
        self._clear_commands()
        try:
            self._bus.emergency_stop()
            self.get_logger().warning('E-stop latched: ENCOS commands inhibited and bridge outputs shut down; torque disable is not verified')
        except Exception as error:
            self.get_logger().error(f'E-stop shutdown failed; reconnect inhibited: {error}')

    def _broadcast_failed_reconnect(self):
        # Receive-stop never republishes; one failed recovery relatches peers.
        self._safety_order.stop()
        try:
            self._estop_publisher.publish(Empty())
        except Exception as error:
            self.get_logger().error(f'Failed to broadcast recovery failure; local E-stop remains latched: {error}')

    def reconnect(self, _message=None, info=None):
        if not self._safety_order.reconnect(info):
            return
        if not self._estopped:
            return
        if self._lease is None:
            self.get_logger().error('Direct-RPM commissioning has unstamped commands; restart its stopped session explicitly')
            self._broadcast_failed_reconnect()
            return
        try:
            self._bus.reconnect()
            self._clear_commands()
            self._command_fence_ns = self.get_clock().now().nanoseconds
            self._estopped = False
            self.get_logger().info('ENCOS reconnected query-only; waiting for a new command stamped after recovery')
        except Exception as error:
            self._estopped = True
            self.get_logger().error(f'Reconnect failed; E-stop stays latched: {error}')
            self._broadcast_failed_reconnect()

    def _publish_state(self) -> None:
        sample = self._bus.snapshot()
        if self._journal:
            now = time.monotonic()
            self._journal.record(dict(
                kind="sample", monotonic_s=now, estopped=self._estopped,
                requested_rpm=self._requested_targets, target_rpm=self._sent_targets,
                estimated_torque_nm=self._drive_limits.estimated_feedback_nm(sample),
                snapshot=sample, journal_dropped=self._journal.dropped))
            if ((self._journal.error or self._journal.dropped)
                    and now - self._last_journal_warning >= 5):
                self.get_logger().error(
                    f"Incomplete chassis journal: dropped={self._journal.dropped}; error={self._journal.error}")
                self._last_journal_warning = now
        self._telemetry.publish(*encos_frame(sample, self._motor_ids, time.monotonic()))

    def _update(self) -> None:
        if self._estopped:
            try:
                self._publish_state()
            except (MotorError, ValueError) as error:
                self._telemetry.error('encos', error)
            return
        try:
            self._bus.check()
            targets = None
            if self._lease is not None:
                targets = self._lease.output(time.monotonic(), self.get_clock().now().nanoseconds)
                if targets is not None:
                    by_id = dict(zip(self._mix_motor_ids, targets))
                    targets = [by_id[i] for i in self._motor_ids]
            elif self._last_command is not None:
                stale = (
                    time.monotonic() - self._last_command > self._command_timeout
                )
                targets = [0.0] * len(self._motor_ids) if stale else self._targets
            if targets is not None:
                self._requested_targets = dict(zip(self._motor_ids, targets))
                targets = self._ramp.step(targets, time.monotonic())
                self._sent_targets = dict(zip(self._motor_ids, targets))
                if self._log_motor_targets:
                    now = time.monotonic()
                    if now - self._last_target_log >= 0.1:
                        self.get_logger().info("MotorBus targets (RPM): " + ", ".join(
                            f"ID {motor_id}={target:+.3f}"
                            for motor_id, target in zip(self._motor_ids, targets)))
                        self._last_target_log = now
                for motor_id, target in zip(self._motor_ids, targets):
                    self._bus.velocity(motor_id, target)
            self._publish_state()
        except (MotorError, ValueError) as error:
            try:
                self._publish_state()  # Preserve the latched fault before closing the owner.
            except (MotorError, ValueError) as telemetry_error:
                self._telemetry.error('encos', telemetry_error)
            self.get_logger().fatal(f"Motor session fault: {error}")
            self.close()
            if rclpy.ok():
                rclpy.shutdown()

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            try:
                self._bus.close()
            finally:
                if self._journal:
                    self._journal.record(dict(kind="closed", journal_dropped=self._journal.dropped))
                    self._journal.close()
                    if self._journal.error or self._journal.dropped:
                        self.get_logger().error(
                            f"Incomplete chassis journal: dropped={self._journal.dropped}; error={self._journal.error}")

    def destroy_node(self) -> bool:
        self.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ForgeMotorDriver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError, MotorError) as error:
        if node is not None:
            node.get_logger().fatal(str(error))
        else:
            print(f"motor_driver: {error}")
        raise SystemExit(1) from error
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
