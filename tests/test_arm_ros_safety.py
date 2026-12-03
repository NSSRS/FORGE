"""Arm ROS safety events and same-owner disabled recovery; never physical I/O."""
import source_paths
import importlib.util
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from motor_control.arm_driver import reconnect_disabled_arm, verify_disabled_arm
from test_motor_telemetry import arm_sample, NAMES


class Clock:
    def __init__(self): self.now = 10.
    def __call__(self): return self.now
    def sleep(self, delay): self.now += delay


def fake_bus(clock=time.monotonic):
    bus = Mock()
    bus.faulted = False
    generation = 0
    def sample():
        nonlocal generation
        generation += 1
        value = arm_sample(clock())
        value['generation'] = generation
        value['fault'] = bus.faulted
        for row in value['motors']:
            row['velocity'] = 0.
        return value
    bus.snapshot.side_effect = sample
    bus.fault_snapshot.side_effect = lambda: dict(fault=bus.faulted, reason=1)
    bus.state.return_value = SimpleNamespace(enabled=False, stopping=False, fault=False, registers=7)
    bus.base_info.return_value = dict(api_version=1, capabilities=4096, build_id=123, command_lease_ms=150)
    bus.bus_health.return_value = dict(status_flags=0, tx_failed=0, bus_off_events=0)
    return bus


class ArmRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.bus = fake_bus(self.clock)
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.evidence = Path(self.directory.name) / 'fault.json'

    def reconnect(self):
        return reconnect_disabled_arm(self.bus, self.evidence, timeout=.3,
                                      clock=self.clock, sleep=self.clock.sleep)

    def test_estop_only_reconnect_stays_disabled_without_reset(self):
        sample = self.reconnect()
        self.assertFalse(sample['fault'])
        self.bus.reset_fault.assert_not_called()
        self.bus.enable.assert_not_called()
        self.bus.command.assert_not_called()
        self.bus.probe.assert_not_called()
        self.assertFalse(self.evidence.exists())
        self.assertGreaterEqual(self.clock.now, 10.4)

    def test_fault_evidence_is_saved_before_reset_and_all_ranges_reprobed(self):
        self.bus.faulted = True
        def reset():
            self.assertTrue(json.loads(self.evidence.read_text())['fault_before']['fault'])
            self.bus.faulted = False
        self.bus.reset_fault.side_effect = reset
        self.reconnect()
        self.bus.reset_fault.assert_called_once()
        self.assertEqual([call.args[0] for call in self.bus.probe.call_args_list], list(range(6)))
        self.bus.enable.assert_not_called()
        self.bus.command.assert_not_called()

    def test_every_motor_must_be_fresh_disabled_stationary_and_cool(self):
        for changes in ({'enabled': True}, {'stopping': True}, {'status': 9},
                        {'age_ms': 80}, {'velocity': .031}, {'configured': False},
                        {'feedback_valid': False}, {'mos_c': 80}, {'torque': float('nan')}):
            with self.subTest(changes=changes):
                bus = fake_bus(self.clock)
                sample = bus.snapshot.side_effect
                def altered():
                    value = sample()
                    value['motors'][5].update(changes)
                    return value
                bus.snapshot.side_effect = altered
                with self.assertRaisesRegex(TimeoutError, 'six arm motors'):
                    verify_disabled_arm(bus, timeout=.05, clock=self.clock, sleep=self.clock.sleep)
                bus.reset_fault.assert_not_called()
                bus.enable.assert_not_called()

    def test_failed_evidence_write_never_erases_fault(self):
        self.bus.faulted = True
        self.evidence.write_text('preserve')
        with self.assertRaises(FileExistsError):
            self.reconnect()
        self.bus.reset_fault.assert_not_called()
        self.assertEqual(self.evidence.read_text(), 'preserve')
        self.bus.stop.assert_called()

    def test_missing_fault_evidence_blocks_reset(self):
        self.bus.faulted = True
        self.bus.fault_snapshot.side_effect = None
        self.bus.fault_snapshot.return_value = None
        with self.assertRaisesRegex(RuntimeError, 'first-fault'):
            self.reconnect()
        self.bus.reset_fault.assert_not_called()

    def test_failed_range_probe_never_enables(self):
        self.bus.faulted = True
        self.bus.reset_fault.side_effect = lambda: setattr(self.bus, 'faulted', False)
        self.bus.probe.side_effect = RuntimeError('range probe failed')
        with self.assertRaisesRegex(RuntimeError, 'range probe failed'):
            self.reconnect()
        self.bus.enable.assert_not_called()
        self.bus.command.assert_not_called()
        self.bus.stop.assert_called()


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2 Jazzy')
class ArmRosSafetyTests(unittest.TestCase):
    def test_topics_latch_red_and_reconnect_rejects_old_commands_and_enable_bypass(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Empty, String
        from std_srvs.srv import Trigger
        from motor_control.arm_driver import driver_class
        from motors.safety import ESTOP_TOPIC, RECONNECT_TOPIC

        bus = fake_bus()
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory) / 'profile.json'
            profile.write_text(json.dumps({'joints': [dict(name=n, bus=1 if i == 0 else 2,
                limits=dict(kp=1., kd=.1)) for i, n in enumerate(NAMES)]}))
            rclpy.init(args=['--ros-args', '-p', 'execute:=true', '-p', f'profile:={profile}',
                            '-p', 'port:=fake-only', '-p', f'recovery_directory:={directory}'])
            nodes = []
            executor = SingleThreadedExecutor()
            try:
                with patch('motors.arm.ArmBus', return_value=bus) as factory:
                    arm = driver_class()(); nodes.append(arm)
                factory.assert_called_once_with('fake-only')
                probe = Node('arm_safety_probe'); nodes.append(probe)
                stop = probe.create_publisher(Empty, ESTOP_TOPIC, 10)
                reconnect = probe.create_publisher(Empty, RECONNECT_TOPIC, 10)
                lights = []
                probe.create_subscription(String, '/arm/signal_light', lambda msg: lights.append(msg.data), 10)
                for node in nodes: executor.add_node(node)
                def spin(seconds):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        executor.spin_once(timeout_sec=.005)
                def command():
                    msg = JointState()
                    msg.header.stamp = probe.get_clock().now().to_msg()
                    msg.name = NAMES
                    msg.position = msg.velocity = msg.effort = [0.] * 6
                    return msg

                spin(.25)
                old = command()
                arm.command(old)
                self.assertEqual(bus.command.call_count, 6)
                stop.publish(Empty()); spin(.1)
                self.assertTrue(arm.estopped)
                self.assertEqual(arm.estop_subscription._callback_type.name, 'WithMessageInfo')
                self.assertEqual(arm.reconnect_subscription._callback_type.name, 'WithMessageInfo')
                with patch('motor_control.arm_driver.reconnect_disabled_arm') as recover:
                    arm.reconnect(None, {'source_timestamp': arm.safety_order.last_stop_ns - 1})
                    arm.reconnect(None, {'source_timestamp': 0})
                    recover.assert_not_called()
                self.assertTrue(arm.estopped)
                self.assertEqual(lights[-1], 'R')
                self.assertFalse(arm.enable(Trigger.Request(), Trigger.Response()).success)
                self.assertFalse(arm.reset(Trigger.Request(), Trigger.Response()).success)
                arm.command(command())
                self.assertEqual(bus.command.call_count, 6)
                bus.reset_fault.assert_not_called()
                reconnect.publish(Empty()); spin(.6)
                self.assertFalse(arm.estopped)
                self.assertFalse(arm.running)
                self.assertEqual(lights[-1], 'G')
                bus.enable.assert_not_called()
                self.assertFalse(arm.enable(Trigger.Request(), Trigger.Response()).success)
                arm.command(old)
                self.assertEqual(bus.command.call_count, 6)
                arm.command(command())
                self.assertEqual(bus.command.call_count, 12)
                self.assertTrue(arm.enable(Trigger.Request(), Trigger.Response()).success)
                self.assertEqual(bus.enable.call_count, 6)

                # Transport publication failure must never suppress motor disable.
                with patch.object(arm.light_publisher, 'publish', side_effect=RuntimeError('light down')):
                    count = bus.stop.call_count
                    arm.emergency_stop()
                    self.assertGreater(bus.stop.call_count, count)
                with patch.object(arm.estop_publisher, 'publish') as broadcast:
                    arm.emergency_stop()
                    broadcast.assert_not_called()  # No stop publication loop.
                    with patch('motor_control.arm_driver.reconnect_disabled_arm', side_effect=RuntimeError('not stationary')):
                        arm.reconnect()
                    broadcast.assert_called_once()
                    self.assertIsInstance(broadcast.call_args.args[0], Empty)
                with patch.object(arm.estop_publisher, 'publish', side_effect=RuntimeError('DDS down')):
                    with patch('motor_control.arm_driver.reconnect_disabled_arm', side_effect=RuntimeError('still moving')):
                        arm.reconnect()  # Publication errors cannot replace recovery failure.
                self.assertTrue(arm.estopped)
                self.assertTrue(arm.light_failed)
                arm.poll(); spin(.05)
                self.assertEqual(lights[-1], 'R')
            finally:
                for node in reversed(nodes):
                    executor.remove_node(node)
                    node.destroy_node()
                executor.shutdown()
                if rclpy.ok(): rclpy.shutdown()
