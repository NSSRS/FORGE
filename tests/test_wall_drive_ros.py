"""Real ROS messages -> Python owner -> native C -> socket-free fake CAN."""
import source_paths
import ctypes
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch


@unittest.skipUnless(importlib.util.find_spec('rclpy') and os.environ.get('ENCOS_TEST_LIBRARY'),
                     'requires ROS and the socket-free native test library')
class WallRosTests(unittest.TestCase):
    def test_wall_profile_through_ros_and_native_packets_with_deadman_and_journal(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from geometry_msgs.msg import TwistStamped
        from motor_control.motor_driver import ForgeMotorDriver
        library = Path(os.environ['ENCOS_TEST_LIBRARY']).resolve()
        self.assertEqual(library.name, 'libencos_driver_test.so')
        fake = ctypes.CDLL(str(library))
        fake.fake_slot_current_word.argtypes = [ctypes.c_int]
        fake.fake_slot_frames.argtypes = [ctypes.c_int]
        profile = Path(__file__).resolve().parents[1] / 'src/bringup/config/chassis_wall_test.yaml'
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, FORGE_MOTORS_LIBRARY=str(library)):
            journal = Path(directory) / 'drive.jsonl'
            rclpy.init(args=['--ros-args', '--params-file', str(profile),
                            '-p', 'simulate:=false', '-p', 'execute:=true',
                            '-p', 'mapping_confirmed:=true', '-p', 'interface:=forge-test-four',
                            '-p', 'max_torque_nm:=20.0',
                            '-p', 'torque_limit_motor_ids:=[4, 2, 1, 3]',
                            '-p', 'torque_limits_nm:=[12.0, 14.0, 20.0, 16.0]',
                            '-p', f'telemetry_jsonl:={journal}'])
            executor = SingleThreadedExecutor()
            nodes = []
            try:
                driver = ForgeMotorDriver(); nodes.append(driver)
                probe = Node('wall_drive_test'); nodes.append(probe)
                publisher = probe.create_publisher(TwistStamped, '/cmd_vel', 1)
                for node in nodes:
                    executor.add_node(node)

                def spin(seconds, speed=None):
                    end = time.monotonic() + seconds
                    next_publish = 0.
                    while time.monotonic() < end:
                        if speed is not None and time.monotonic() >= next_publish:
                            command = TwistStamped()
                            command.header.frame_id = 'base_link'
                            command.header.stamp = probe.get_clock().now().to_msg()
                            command.twist.linear.x = speed
                            publisher.publish(command)
                            next_publish = time.monotonic() + .02
                        executor.spin_once(timeout_sec=.005)

                spin(.3)
                self.assertIsNone(driver._sent_targets)
                spin(2.6, .012)
                driver._bus.check()
                for slot, word in [(0, 117), (1, 80), (3, 91), (4, 66)]:
                    self.assertEqual(fake.fake_slot_current_word(slot), word)
                self.assertEqual(fake.fake_slot_frames(2), 0)
                self.assertEqual(fake.fake_slot_frames(5), 0)
                self.assertGreater(driver._sent_targets[1], 2.8)
                self.assertLess(driver._sent_targets[3], -2.8)
                spin(.23)  # Publisher silence: the existing lease produces zero immediately.
                self.assertEqual(list(driver._sent_targets.values()), [0.] * 4)
                driver.emergency_stop()
                driver.reconnect()
                spin(.08)
                self.assertFalse(driver._bus._active)
                self.assertIsNone(driver._sent_targets)
            finally:
                for node in reversed(nodes):
                    executor.remove_node(node)
                    node.destroy_node()
                executor.shutdown()
                if rclpy.ok():
                    rclpy.shutdown()
            rows = [json.loads(line) for line in journal.read_text().splitlines()]
            self.assertEqual(rows[0]['torque_limits_nm']['4'], 12.)
            self.assertEqual(rows[0]['torque_limits_nm']['1'], 20.)
            self.assertLessEqual(rows[0]['effective_torque_limits_nm']['1'], 20.)
            moving = [r for r in rows if r.get('target_rpm') and r['target_rpm']['1'] > 0]
            self.assertGreater(len(moving), 80)
            self.assertIn('electrical_observed_s', moving[-1]['snapshot']['motors'][0])
            self.assertEqual(set(moving[-1]['estimated_torque_nm']), {'1', '2', '3', '4'})
            self.assertEqual(rows[-1]['journal_dropped'], 0)
