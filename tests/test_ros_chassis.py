"""Real ROS topic integration, automatically enabled on the Jazzy host."""
import source_paths  # source-checkout package imports
import importlib.util
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/motor_control"))


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2 Jazzy")
class RosChassisTests(unittest.TestCase):
    def test_estop_topic_and_reconnect_reject_queued_commands(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import Empty
        from motor_control.motor_driver import ForgeMotorDriver

        rclpy.init(args=['--ros-args', '-p', 'simulate:=true', '-p', 'execute:=false'])
        executor = SingleThreadedExecutor()
        nodes = []
        try:
            driver = ForgeMotorDriver(); nodes.append(driver)
            probe = Node('chassis_safety_test'); nodes.append(probe)
            stop = probe.create_publisher(Empty, '/safety/estop', 10)
            reconnect = probe.create_publisher(Empty, '/safety/reconnect', 10)
            for node in nodes:
                executor.add_node(node)

            def spin(seconds):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=.005)

            spin(.3)
            command = TwistStamped()
            command.header.frame_id = 'base_link'
            command.header.stamp = probe.get_clock().now().to_msg()
            command.twist.linear.x = .02
            driver._receive_chassis(command)
            driver._update()
            self.assertTrue(driver._bus._active)
            stop.publish(Empty()); spin(.1)
            self.assertTrue(driver._estopped)
            self.assertEqual(driver._estop_subscription._callback_type.name, 'WithMessageInfo')
            self.assertEqual(driver._reconnect_subscription._callback_type.name, 'WithMessageInfo')
            with patch.object(driver._bus, 'reconnect') as recover:
                driver.reconnect(None, {'source_timestamp': driver._safety_order.last_stop_ns - 1})
                driver.reconnect(None, {'source_timestamp': 0})
                recover.assert_not_called()
            self.assertTrue(driver._estopped)
            driver._receive_chassis(command)
            self.assertIsNone(driver._lease.targets)
            reconnect.publish(Empty()); spin(.1)
            self.assertFalse(driver._estopped)
            self.assertFalse(driver._bus._active)
            self.assertFalse(driver._bus._backend.commands)
            driver._receive_chassis(command)  # Queued pre-reconnect message.
            driver._update()
            self.assertFalse(driver._bus._active)
            command.header.stamp = probe.get_clock().now().to_msg()
            command.twist.linear.x = 0.
            driver._receive_chassis(command)
            driver._update()
            self.assertFalse(driver._bus._active)  # Neutral heartbeats stay query-only.
            command.header.stamp = probe.get_clock().now().to_msg()
            command.twist.linear.x = .02
            driver._receive_chassis(command)
            driver._update()
            self.assertTrue(driver._bus._active)
            with patch.object(driver._estop_publisher, 'publish') as broadcast:
                driver.emergency_stop()
                broadcast.assert_not_called()  # Receive-stop must never form a publish loop.
                with patch.object(driver._bus, 'reconnect', side_effect=RuntimeError('missing feedback')):
                    driver.reconnect()
                broadcast.assert_called_once()
                self.assertIsInstance(broadcast.call_args.args[0], Empty)
                self.assertTrue(driver._estopped)
                broadcast.reset_mock()
                driver._lease = None  # Unstamped direct-RPM refusal relatches peers too.
                driver.reconnect()
                broadcast.assert_called_once()
                self.assertIsInstance(broadcast.call_args.args[0], Empty)
            with patch.object(driver._estop_publisher, 'publish', side_effect=RuntimeError('DDS down')):
                driver.reconnect()  # A publication failure must preserve the local latch.
            self.assertTrue(driver._estopped)
        finally:
            for node in reversed(nodes):
                executor.remove_node(node)
                node.destroy_node()
            executor.shutdown()
            if rclpy.ok():
                rclpy.shutdown()

    def test_chassis_topics_motor_feedback_and_publisher_loss(self):
        self.run_chassis()

    def test_three_motor_bench_profile_topics_and_publisher_loss(self):
        self.run_chassis(bench=True)

    def test_four_motor_split_bus_profile_topics_and_publisher_loss(self):
        self.run_chassis(four=True)

    def run_chassis(self, bench=False, four=False):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from geometry_msgs.msg import TwistStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray
        from motor_control.motor_driver import ForgeMotorDriver

        # All hardware execution is explicitly disabled, even if environment differs.
        args = ["--ros-args"]
        if bench or four:
            name = 'chassis_four_motor_bench.yaml' if four else 'chassis_bench.yaml'
            config = Path(__file__).resolve().parents[1] / 'src/bringup/config' / name
            args += ["--params-file", str(config)]
        args += ["-p", "simulate:=true", "-p", "execute:=false"]
        rclpy.init(args=args)
        nodes = []
        executor = SingleThreadedExecutor()
        try:
            driver = ForgeMotorDriver(); nodes.append(driver)
            if four:
                self.assertEqual([m['slot'] for m in driver._bus.snapshot()['motors']], [0, 1, 3, 4])
            probe = Node("chassis_test_probe"); nodes.append(probe)
            states = []
            raw_pub = probe.create_publisher(Float64MultiArray, "/drive/motor_rpm_commands", 1)
            probe.create_subscription(JointState, "/joint_states", states.append, 10)
            pub = probe.create_publisher(TwistStamped, "/cmd_vel", 1)
            for node in nodes:
                executor.add_node(node)

            def spin_for(seconds, target=None):
                end = time.monotonic() + seconds
                next_send = 0
                while time.monotonic() < end:
                    if target is not None and time.monotonic() >= next_send:
                        msg = TwistStamped()
                        msg.header.stamp = probe.get_clock().now().to_msg()
                        msg.header.frame_id = "base_link"
                        msg.twist.linear.x, msg.twist.angular.z = target
                        pub.publish(msg)
                        next_send = time.monotonic() + 0.02
                    executor.spin_once(timeout_sec=0.005)

            spin_for(1.0)
            self.assertTrue(states)
            self.assertEqual(raw_pub.get_subscription_count(), 0)  # One command path only.
            self.assertEqual(states[-1].name, [f"motor_{i}_output" for i in range(1, 4 if bench else 5)])
            for target, signs in [((0.02, 0.0), (-1, -1, 1, 1)),
                                  ((0.0, 0.07), (1, 1, 1, 1)),
                                  ((0.0, -0.07), (-1, -1, -1, -1))]:
                spin_for(0.4, target)
                expected = signs[:3] if bench else signs
                if four:
                    expected = tuple(-sign for sign in expected)  # Mounted motor polarity, Dec 18.
                self.assertEqual(len(states[-1].velocity), len(expected))
                self.assertTrue(all(v * s > 0 for v, s in zip(states[-1].velocity, expected)))
                if four:
                    import math
                    self.assertTrue(all(abs(v) <= 5 * math.tau / 60 + 1e-6 for v in states[-1].velocity))
            # Upstream disappears while the unified driver keeps running.
            spin_for(0.6)
            self.assertTrue(all(abs(v) < 0.01 for v in states[-1].velocity))
        finally:
            for node in reversed(nodes):
                executor.remove_node(node)
                node.destroy_node()
            executor.shutdown()
            if rclpy.ok():
                rclpy.shutdown()
