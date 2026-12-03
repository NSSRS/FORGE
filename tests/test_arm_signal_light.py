"""Arm indication policy and ROS-to-USB forwarding using a virtual serial port."""
import source_paths
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import unittest

from motor_control.arm_signal import ARM_LIGHT_TOPIC, arm_light_state


class ArmLightStateTests(unittest.TestCase):
    def test_motion_fault_and_stale_feedback(self):
        joint = dict(slot=0, configured=True, status=0, enabled=False, stopping=False,
                     feedback_valid=True, age_ms=2, position=0., velocity=0.)
        snapshot = dict(motors=[joint], fault=False, acquisition_duration_ms=2.)
        self.assertEqual(arm_light_state(snapshot), "G")
        joint.update(enabled=True, status=1)
        self.assertEqual(arm_light_state(snapshot, ((0., 0.),)), "G")
        self.assertEqual(arm_light_state(snapshot, ((0.02, 0.),)), "Y")
        self.assertEqual(arm_light_state(snapshot, ((None, -0.1),)), "Y")
        joint["velocity"] = -0.04
        self.assertEqual(arm_light_state(snapshot), "Y")
        joint["age_ms"] = 98
        self.assertEqual(arm_light_state(snapshot), "R")
        joint.update(enabled=False, status=8, stopping=True)
        self.assertEqual(arm_light_state(snapshot), "R")
        joint["status"] = 0
        self.assertEqual(arm_light_state(snapshot), "Y")
        snapshot["fault"] = True
        self.assertEqual(arm_light_state(snapshot), "R")


@unittest.skipUnless(importlib.util.find_spec('rclpy') and importlib.util.find_spec('serial'),
                     'requires ROS and pyserial')
class RosLightTests(unittest.TestCase):
    def test_usb_heartbeat_colors_and_stale_ros_status(self):
        import pty
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String, Empty

        master, slave = pty.openpty()
        os.set_blocking(master, False)
        root = Path(__file__).resolve().parents[1]
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join((str(root / "src/teleop"),
                                            str(root / "src/motor_control"),
                                            env.get("PYTHONPATH", "")))
        rclpy.init()
        node = Node("arm_signal_light_test")
        publisher = node.create_publisher(String, ARM_LIGHT_TOPIC, 1)
        estop = node.create_publisher(Empty, '/safety/estop', 10)
        reconnect = node.create_publisher(Empty, '/safety/reconnect', 10)
        process = subprocess.Popen(
            [sys.executable, "-c", "from teleop.arm_signal_light import main; main()",
             "--ros-args", "-p", f"serial_port:={os.ttyname(slave)}"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )

        def expect(color, *, publish=None):
            state = ord(color)
            frame = bytes((0xA5, state, state ^ 0xFF))
            deadline = time.monotonic() + 4
            received = bytearray()
            while time.monotonic() < deadline and process.poll() is None:
                if publish is not None:
                    publisher.publish(String(data=publish))
                rclpy.spin_once(node, timeout_sec=0.02)
                try:
                    received.extend(os.read(master, 4096))
                except BlockingIOError:
                    pass
                if frame in received:
                    return
            details = process.communicate()[0] if process.poll() is not None else received.hex()
            self.fail(f"Expected {color} frame from USB bridge: {details}")

        try:
            expect("R")
            expect("G", publish="G")
            expect("Y", publish="Y")
            expect("R")
            expect("G", publish="G")
            expect("R", publish="invalid")
            estop.publish(Empty())
            expect("R", publish="G")
            # Let in-flight old color frames drain, then sample the latch under
            # sustained competing healthy updates.
            time.sleep(.2)
            try:os.read(master,4096)
            except BlockingIOError:pass
            received=bytearray();end=time.monotonic()+.35
            while time.monotonic()<end:
                publisher.publish(String(data='G'))
                rclpy.spin_once(node,timeout_sec=.02)
                try:received.extend(os.read(master,4096))
                except BlockingIOError:pass
            self.assertIn(bytes.fromhex('A5 52 AD'),received)
            self.assertNotIn(bytes.fromhex('A5 47 B8'),received)
            reconnect.publish(Empty())
            expect('G',publish='G')
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            process.communicate(timeout=5)
            node.destroy_node()
            rclpy.try_shutdown()
            os.close(master)
            os.close(slave)
