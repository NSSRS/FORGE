"""Real keyboard PTY -> ROS -> four simulated wheels; never physical motors."""
import source_paths
import importlib.util
import os
from pathlib import Path
import pty
import subprocess
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2 Jazzy')
class RosKeyboardTests(unittest.TestCase):
    def test_repeated_keys_directions_expiry_and_shared_stop_reconnect(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Empty
        from motor_control.motor_driver import ForgeMotorDriver

        profile = ROOT/'src/bringup/config/chassis_four_motor_bench.yaml'
        rclpy.init(args=['--ros-args', '--params-file', str(profile),
                        '-p', 'simulate:=true', '-p', 'execute:=false',
                        '-p', 'mapping_confirmed:=false'])
        executor = SingleThreadedExecutor()
        driver = probe = child = None
        master, slave = pty.openpty()
        try:
            driver = ForgeMotorDriver()
            probe = Node('keyboard_probe')
            states, stops, reconnects = [], [], []
            probe.create_subscription(JointState, '/joint_states', states.append, 10)
            probe.create_subscription(Empty, '/safety/estop', stops.append, 10)
            probe.create_subscription(Empty, '/safety/reconnect', reconnects.append, 10)
            executor.add_node(driver)
            executor.add_node(probe)
            child = subprocess.Popen(
                [sys.executable, '-u', '-c', 'from teleop.keyboard_teleop import main; main()',
                 '--ros-args', '--params-file', str(profile)],
                stdin=slave, stdout=slave, stderr=slave)
            os.close(slave)
            slave = None

            def spin(seconds, key=None):
                end = time.monotonic() + seconds
                next_key = time.monotonic()
                while time.monotonic() < end:
                    if key is not None and time.monotonic() >= next_key:
                        os.write(master, key)
                        next_key = time.monotonic() + .04
                    executor.spin_once(timeout_sec=.005)
                self.assertIsNone(child.poll(), 'keyboard process exited unexpectedly')

            deadline = time.monotonic() + 5
            while probe.count_publishers('/cmd_vel') == 0 or not states:
                spin(.05)
                self.assertLess(time.monotonic(), deadline, 'keyboard ROS discovery timed out')
            spin(.3)
            self.assertFalse(driver._bus._active)
            self.assertEqual(states[-1].name, [f'motor_{i}_output' for i in range(1, 5)])
            os.write(master, b'w')  # A single event must not initiate motion.
            spin(.2)
            self.assertFalse(driver._bus._active)
            for key, signs in ((b'w', (1, 1, -1, -1)), (b's', (-1, -1, 1, 1)),
                               (b'a', (-1, -1, -1, -1)), (b'd', (1, 1, 1, 1))):
                spin(.45, key)
                self.assertTrue(all(v*s > 0 for v, s in zip(states[-1].velocity, signs)),
                                (key, states[-1].velocity))
                spin(.4)  # No terminal release event; the lease requests zero.
                self.assertTrue(all(abs(v) < .01 for v in states[-1].velocity))
            spin(.4, b'w')
            os.write(master, b'x')
            spin(.2)
            self.assertTrue(driver._estopped)
            self.assertTrue(stops)
            spin(.3, b'w')
            self.assertFalse(driver._bus._active)
            self.assertTrue(driver._bus._backend_closed)
            self.assertIsNone(driver._lease.targets)
            self.assertTrue(driver._bus.snapshot()['output_shutdown'])
            # Shutdown telemetry is historical, not a new zero-speed measurement.
            os.write(master, b'r')
            spin(.3)
            self.assertTrue(reconnects)
            self.assertFalse(driver._estopped or driver._bus._active)
            spin(.3)
            self.assertFalse(driver._bus._active)
            spin(.4, b'w')
            self.assertTrue(any(abs(v) > .01 for v in states[-1].velocity))
            os.write(master, b' ')
            spin(.3)
            self.assertTrue(all(abs(v) < .01 for v in states[-1].velocity))
            os.write(master, b'q')
            child.wait(timeout=5)
            self.assertEqual(child.returncode, 0)
        finally:
            if child is not None and child.poll() is None:
                child.terminate()
                child.wait(timeout=5)
            if slave is not None:
                os.close(slave)
            os.close(master)
            for node in (probe, driver):
                if node is not None:
                    executor.remove_node(node)
                    node.destroy_node()
            executor.shutdown()
            if rclpy.ok():
                rclpy.shutdown()
