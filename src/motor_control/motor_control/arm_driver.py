# Cross-layer TODOs: ROS-02 / CAL-01; see ../TODO.md and docs/ARM_LAYER_TODOS.md.
"""Separate ROS arm transport; never routes Damiao commands to the chassis bus."""
import json
import math
import os
from pathlib import Path
import time
from types import SimpleNamespace

from motors.arm_bench import stationary_disabled
from motors.safety import ESTOP_TOPIC, RECONNECT_TOPIC, SafetyEventOrder

from .arm_signal import ARM_LIGHT_TOPIC, arm_light_state


def validate_command(msg, names, now_ns):
    """Require complete, newly stamped six-joint commands in raw shaft units."""
    stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    if not 0 <= now_ns - stamp <= 100_000_000:
        raise ValueError('arm command must be stamped within 100 ms')
    if list(msg.name) != names or any(len(getattr(msg,k)) != 6 for k in ('position','velocity','effort')):
        raise ValueError('arm command must contain the configured six names and all three vectors')
    if not all(math.isfinite(v) for k in ('position','velocity','effort') for v in getattr(msg,k)):
        raise ValueError('arm command contains nonfinite values')
    return stamp



def verify_disabled_arm(bus, *, allow_fault=False, timeout=1.0, dwell=.2,
                        clock=time.monotonic, sleep=time.sleep):
    """Same-owner disable refresh with complete, fresh stationary acknowledgements."""
    end = clock() + timeout
    stationary_since = None
    while clock() < end:
        bus.stop()
        sample = bus.snapshot()
        now = clock()
        rows = sample['motors']
        complete = len(rows) == 6 and [row['slot'] for row in rows] == list(range(6))
        elapsed_ms = (now - sample['host_received_monotonic_s']) * 1000
        acquisition = sample['acquisition_duration_ms']
        valid = (complete and (allow_fault or not sample['fault'])
                 and math.isfinite(elapsed_ms) and elapsed_ms >= 0
                 and math.isfinite(acquisition) and acquisition >= 0)
        for row in rows:
            age = row.get('age_ms')
            valid = valid and bool(
                row['configured'] and row['feedback_valid']
                and age is not None and math.isfinite(age) and age >= 0
                and all(isinstance(row[key], (int, float)) and math.isfinite(row[key])
                        for key in ('position', 'velocity', 'torque', 'mos_c', 'rotor_c'))
                and max(row['mos_c'], row['rotor_c']) < 80
                and stationary_disabled(SimpleNamespace(
                    enabled=row['enabled'], stopping=row['stopping'], status=row['status'],
                    age_ms=age + elapsed_ms + acquisition, velocity=row['velocity'])))
        if valid:
            if stationary_since is None:
                stationary_since = now
            if now - stationary_since >= dwell:
                return sample
        else:
            stationary_since = None
        sleep(.02)
    raise TimeoutError('All six arm motors must acknowledge fresh, disabled, stationary, cool feedback')


def reconnect_disabled_arm(bus, evidence_path, *, timeout=1.0,
                           clock=time.monotonic, sleep=time.sleep):
    """Recover this generic ROS ArmBus without enabling or changing bench modes.

    Persist first-fault evidence before any reset, re-probe the invalidated range
    cache, and verify disabled feedback again. Never open another transport.
    """
    try:
        sample = verify_disabled_arm(bus, allow_fault=True, timeout=timeout, clock=clock, sleep=sleep)
        if sample['fault']:
            fault = bus.fault_snapshot()
            if not fault or not fault['fault']:
                raise RuntimeError('Cannot establish retained first-fault evidence; no reset sent')
            path = Path(evidence_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('x', encoding='utf-8') as stream:
                json.dump(dict(fault_before=fault, disabled_before=sample), stream, indent=2, allow_nan=False)
                stream.write('\n')
                stream.flush()
                os.fsync(stream.fileno())
            # A disk stall must not make the pre-reset check stale.
            verify_disabled_arm(bus, allow_fault=True, timeout=timeout, clock=clock, sleep=sleep)
            bus.reset_fault()
            for slot in range(6):
                bus.probe(slot)
                end = clock() + timeout
                while True:
                    state = bus.state(slot)
                    if state.enabled or state.stopping or state.fault:
                        raise RuntimeError('Arm changed state during disabled range recovery')
                    if state.registers & 7 == 7:
                        break
                    if clock() >= end:
                        raise TimeoutError(f'A{slot+1}: range recovery timed out')
                    sleep(.005)
        return verify_disabled_arm(bus, timeout=timeout, clock=clock, sleep=sleep)
    except Exception:
        try:
            bus.stop()
        except Exception:
            pass
        raise


def driver_class():
    """Load ROS lazily so command validation remains usable offline."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty, String
    from std_srvs.srv import Trigger
    from motors.arm import ArmBus
    from .telemetry import DamiaoTelemetry, TelemetryPublisher

    class ArmDriver(Node):
        def __init__(self):
            super().__init__('arm_driver')
            self.bus = None
            self.declare_parameter('execute',False)
            self.declare_parameter('port','')
            self.declare_parameter('profile','')
            self.declare_parameter('recovery_directory', str(Path(__file__).resolve().parents[3] / 'build/arm/ros-recovery'))
            if not self.get_parameter('execute').value:
                raise RuntimeError('Arm hardware is opt-in: execute:=true plus a confirmed profile and explicit port')
            with open(self.get_parameter('profile').value) as stream:
                self.profile=json.load(stream)
            self.names=[j['name'] for j in self.profile['joints']]
            if len(self.names)!=6 or len(set(self.names))!=6:
                raise ValueError('six unique arm names are required')
            self.last_stamp=0
            self.command_fence_ns=0
            self.estopped=False
            self.safety_order=SafetyEventOrder()
            self.last_command_at=0.0
            self.running=False
            self.light_failed=False
            self.light_goals=()
            self.bus=ArmBus(self.get_parameter('port').value)
            try:
                self.bus.configure(self.profile)
                for i in range(6): self.bus.probe(i)
            except Exception:
                self.bus.close()
                raise
            self.publisher=self.create_publisher(JointState,'/arm/joint_states',10)
            self.light_publisher=self.create_publisher(String,ARM_LIGHT_TOPIC,1)
            self.telemetry_publisher=TelemetryPublisher(self,self.publisher,'damiao:DM-MC02')
            try:
                self.telemetry=DamiaoTelemetry(self.bus,self.telemetry_publisher,self.names,
                    [joint['bus'] for joint in self.profile['joints']])
            except Exception:
                self.bus.close()
                raise
            self.subscription=self.create_subscription(JointState,'/arm/command',self.command,1)
            self.estop_publisher=self.create_publisher(Empty,ESTOP_TOPIC,10)
            self.estop_subscription=self.create_subscription(Empty,ESTOP_TOPIC,lambda msg, info: self.emergency_stop(msg, info),10)
            self.reconnect_subscription=self.create_subscription(Empty,RECONNECT_TOPIC,lambda msg, info: self.reconnect(msg, info),10)
            self.enable_service=self.create_service(Trigger,'~/enable',self.enable)
            self.disable_service=self.create_service(Trigger,'~/disable',self.disable)
            self.reset_service=self.create_service(Trigger,'~/reset',self.reset)
            self.timer=self.create_timer(.04,self.poll)

        def command(self,msg):
            if self.estopped:
                return
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if stamp <= self.command_fence_ns:
                return
            try:
                stamp=validate_command(msg,self.names,self.get_clock().now().nanoseconds)
                if stamp <= self.last_stamp:
                    raise ValueError('replayed arm command')
                for i,j in enumerate(self.profile['joints']):
                    self.bus.command(i,msg.position[i],msg.velocity[i],j['limits']['kp'],j['limits']['kd'],msg.effort[i])
                self.light_goals=tuple(
                    (position if joint['limits']['kp'] else None,
                     velocity if joint['limits']['kd'] else 0.)
                    for position, velocity, joint in zip(msg.position, msg.velocity, self.profile['joints'])
                )
                self.last_stamp=stamp
                self.last_command_at=time.monotonic()
            except Exception as exc:
                self.fail(exc)

        def fail(self,exc):
            self.get_logger().error(str(exc))
            self.running=False
            self.last_command_at=0.0
            self.light_failed=True
            try: self.bus.stop()
            except Exception: pass

        def enable(self,request,response):
            try:
                if self.estopped:
                    raise RuntimeError('E-stop is latched; request safety reconnect first')
                if time.monotonic()-self.last_command_at > .1:
                    raise ValueError('send a fresh complete command at measured positions before enabling')
                for i in range(6): self.bus.enable(i)
                self.running=True
                self.light_failed=False
                response.success=True
                response.message='Arm enabled; continue publishing fresh commands within 150 ms'
            except Exception as exc:
                self.fail(exc); response.success=False; response.message=str(exc)
            return response

        def disable(self,request,response):
            try:
                self.bus.stop(); self.running=False; self.last_command_at=0.0
                response.success=True; response.message='Disable requested; check feedback for acknowledgement'
            except Exception as exc:
                self.light_failed=True
                response.success=False; response.message=str(exc)
            return response

        def reset(self,request,response):
            try:
                if self.estopped:
                    raise RuntimeError('E-stop is latched; reset cannot bypass safety reconnect')
                self.bus.reset_fault()
                for i in range(6): self.bus.probe(i)
                self.last_command_at=0.0; self.last_stamp=0
                self.light_failed=False
                response.success=True; response.message='Fault reset; re-probing motor parameters'
            except Exception as exc:
                self.light_failed=True
                response.success=False; response.message=str(exc)
            return response

        def emergency_stop(self, _message=None, info=None):
            self.safety_order.stop(info)
            self.estopped=True
            self.running=False
            self.last_command_at=0.0
            self.light_failed=True
            self.light_goals=()
            try:
                self.light_publisher.publish(String(data='R'))
            except Exception as exc:
                self.get_logger().error(f'Arm red light publication failed: {exc}')
            try:
                self.bus.stop()
            except Exception as exc:
                self.get_logger().error(f'Arm E-stop disable request failed: {exc}')

        def reconnect(self, _message=None, info=None):
            if not self.safety_order.reconnect(info):
                return
            if not self.estopped:
                return
            try:
                directory=Path(self.get_parameter('recovery_directory').value)
                reconnect_disabled_arm(self.bus, directory / f'fault-{time.time_ns()}.json')
                self.running=False
                self.last_command_at=0.0
                self.command_fence_ns=self.get_clock().now().nanoseconds
                self.last_stamp=self.command_fence_ns
                self.light_goals=()
                self.estopped=False
                self.light_failed=False
                self.get_logger().info('Arm reconnected disabled; send fresh commands and explicitly enable')
            except Exception as exc:
                self.safety_order.stop()
                self.estopped=True
                self.fail(exc)
                # Do not let a light/publication error replace the recovery error
                # or prevent the other live owners from receiving the stop.
                try:
                    self.light_publisher.publish(String(data='R'))
                except Exception as light_error:
                    self.get_logger().error(f'Arm red light publication failed: {light_error}')
                try:
                    self.estop_publisher.publish(Empty())
                except Exception as publish_error:
                    self.get_logger().error(f'Failed to broadcast arm recovery failure; E-stop remains latched: {publish_error}')

        def poll(self):
            color = 'R'
            try:
                sample=self.telemetry.poll()
                if sample['fault']:
                    if self.running: self.fail(RuntimeError('MC02 latched an arm fault'))
            except Exception as exc:
                self.telemetry_publisher.error('damiao',exc)
                self.fail(exc)
            else:
                if not self.light_failed and not self.estopped:
                    color=arm_light_state(sample,self.light_goals if self.running else ())
            self.light_publisher.publish(String(data=color))

        def destroy_node(self):
            try:
                if self.bus: self.bus.close()
            finally: super().destroy_node()

    return ArmDriver


def main(args=None):
    import rclpy
    ArmDriver=driver_class()
    rclpy.init(args=args)
    node=None
    try:
        node=ArmDriver(); rclpy.spin(node)
    finally:
        if node: node.destroy_node()
        rclpy.shutdown()
