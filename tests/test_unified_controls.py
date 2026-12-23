"""Exercise actual node callbacks with a minimal ROS facade and no hardware."""
import source_paths  # source-checkout package imports
import importlib.util
import json
from pathlib import Path
import sys
import time
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

PACKAGE = Path(__file__).resolve().parents[1] / "src/motor_control"
sys.path.insert(0, str(PACKAGE))


class Message:
    def __init__(self):
        self.header = NS(stamp=NS(sec=10, nanosec=0), frame_id="base_link")
        self.twist = NS(linear=NS(x=0.0, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=0.0))
        self.data = []
        self.status = []
        self.values = []


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.parameters = {}
        self.subscriptions = []
        self.publications = []

    def declare_parameter(self, name, value):
        self.parameters[name] = self.overrides.get(name, value)

    def get_parameter(self, name):
        return NS(value=self.parameters[name])

    def create_subscription(self, kind, topic, callback, depth):
        self.subscriptions.append(topic)
        return NS()

    def create_publisher(self, kind, topic, depth):
        self.publications.append(topic)
        return Mock()

    def create_timer(self, *args):
        return Mock()

    def get_logger(self):
        return Mock()

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=10_000_000_000, to_msg=lambda: NS(sec=10, nanosec=0)))


class UnifiedTests(unittest.TestCase):
    def test_nm_limits_reach_native_configs_by_id_and_reject_mixed_units(self):
        FakeNode.overrides = dict(limit_units='torque_nm', motor_model='EC-A4310-P2-36',
                                  max_velocity_rpm=5., max_torque_nm=20.,
                                  torque_limit_motor_ids=[4, 2, 1, 3],
                                  torque_limits_nm=[12., 14., 20., 16.])
        driver = self.load('motor_driver').ForgeMotorDriver()
        self.addCleanup(driver.close)
        self.assertEqual({c.motor_id: c.max_current_a for c in self.bus_class.call_args.args[0]},
                         {1: 11.7, 2: 8., 3: 9.1, 4: 6.6})
        self.assertEqual(driver._drive_limits.torque_nm, {1: 20., 2: 14., 3: 16., 4: 12.})
        self.bus_class.reset_mock()
        FakeNode.overrides['max_current_a'] = 10.7
        with self.assertRaisesRegex(ValueError, 'mix Nm'):
            self.load('motor_driver').ForgeMotorDriver()
        self.bus_class.assert_not_called()

    def test_per_id_current_limits_reach_owner_and_bad_maps_never_open_it(self):
        FakeNode.overrides = dict(max_current_a=10.7, current_limit_motor_ids=[4, 2, 1, 3],
                                  current_limits_a=[6., 7.8, 10.7, 8.5])
        driver = self.load('motor_driver').ForgeMotorDriver()
        self.addCleanup(driver.close)
        self.assertEqual({c.motor_id: c.max_current_a for c in self.bus_class.call_args.args[0]},
                         {1: 10.7, 2: 7.8, 3: 8.5, 4: 6.})
        self.bus_class.reset_mock()
        FakeNode.overrides['current_limit_motor_ids'] = [1, 2, 3, 3]
        with self.assertRaises(ValueError):
            self.load('motor_driver').ForgeMotorDriver()
        self.bus_class.assert_not_called()

    def test_wall_ramp_expiry_stop_and_reconnect_reset(self):
        FakeNode.overrides = dict(target_slew_rpm_s=1.5, max_velocity_rpm=5.)
        module = self.load('motor_driver')
        driver = module.ForgeMotorDriver()
        self.addCleanup(driver.close)
        msg = Message()
        msg.twist.linear.x = .02
        with patch.object(module.time, 'monotonic', return_value=1.):
            driver._receive_chassis(msg)
            driver._update()
        with patch.object(module.time, 'monotonic', return_value=1.02):
            driver._update()
        self.assertAlmostEqual(max(abs(a.args[1]) for a in self.bus.velocity.call_args_list[-4:]), .03)
        with patch.object(module.time, 'monotonic', return_value=1.21):
            driver._update()
        self.assertEqual([a.args[1] for a in self.bus.velocity.call_args_list[-4:]], [0.] * 4)
        driver.emergency_stop()
        self.assertIsNone(driver._ramp.output)
        driver.reconnect()
        self.assertIsNone(driver._ramp.output)
        self.assertIsNone(driver._lease.targets)

    def test_wall_journal_uses_cached_owner_and_preserves_caps_targets_and_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'wall.jsonl'
            FakeNode.overrides = dict(telemetry_jsonl=str(path), max_current_a=10.7,
                                      target_slew_rpm_s=1.5)
            module = self.load('motor_driver')
            driver = module.ForgeMotorDriver()
            self.bus.snapshot.reset_mock()
            driver._update()
            self.bus.snapshot.assert_called_once()
            self.bus.velocity.assert_not_called()
            driver.emergency_stop()
            driver._update()
            driver.close()
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual(rows[0]['current_trips_a']['1'], 13.375)
            self.assertIsNone(rows[1]['target_rpm'])
            self.assertTrue(rows[-2]['estopped'])
            self.assertEqual(rows[-1]['kind'], 'closed')
            self.assertEqual(rows[-1]['journal_dropped'], 0)
            self.bus_class.assert_called_once()
            self.bus_class.reset_mock()
            with self.assertRaises(FileExistsError):
                module.ForgeMotorDriver()
            self.bus_class.assert_not_called()

    def setUp(self):
        FakeNode.overrides = {}
        modules = {"rclpy": NS(ok=lambda: True), "rclpy.node": NS(Node=FakeNode),
                   "sensor_msgs.msg": NS(JointState=Message),
                   "std_msgs.msg": NS(Float64MultiArray=Message, Empty=Message),
                   "geometry_msgs.msg": NS(TwistStamped=Message)}
        modules['diagnostic_msgs.msg'] = NS(DiagnosticArray=Message,
                                           DiagnosticStatus=Message, KeyValue=Message)
        self.facade = patch.dict(sys.modules, modules)
        self.facade.start()
        self.addCleanup(self.facade.stop)
        self.bus_class = patch("motors.MotorBus").start()
        self.addCleanup(patch.stopall)
        self.bus = self.bus_class.return_value
        self.bus.state.return_value = NS(position_deg=0.0, velocity_rpm=0.0)
        def snapshot():
            now = time.monotonic()
            return dict(api_version=1, simulated=True, fault=0, timestamp_basis='simulation',
                can_freshness_verified=False, captured_monotonic_s=now,
                motors=[dict(motor_id=c.motor_id, slot=slot, position_deg=0., velocity_rpm=0.,
                    current_a=0., temperature_c=25., error=0, position_observed_s=now,
                    velocity_observed_s=now, electrical_observed_s=now)
                    for c, slot in zip(self.bus_class.call_args.args[0],
                                       self.bus_class.call_args.kwargs['motor_slots'])])
        self.bus.snapshot.side_effect = snapshot

    def load(self, name):
        package = 'teleop' if name == 'keyboard_teleop' else 'motor_control'
        spec = importlib.util.spec_from_file_location(
            package + "._test_" + name, PACKAGE.parent / package / package / (name + ".py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_default_driver_handles_turning_and_expiry_in_one_node(self):
        module = self.load("motor_driver")
        driver = module.ForgeMotorDriver()
        self.assertEqual(driver.subscriptions, ["/cmd_vel", "/safety/estop", "/safety/reconnect"])
        driver._update()
        self.bus.velocity.assert_not_called()
        msg = Message()
        msg.twist.angular.z = 0.07
        with patch.object(module.time, "monotonic", return_value=1):
            driver._receive_chassis(msg)
            driver._update()
        self.assertEqual([c.args[0] for c in self.bus.velocity.call_args_list], [1, 2, 3, 4])
        self.assertTrue(all(c.args[1] > 0 for c in self.bus.velocity.call_args_list))
        self.bus.velocity.reset_mock()
        with patch.object(module.time, "monotonic", return_value=1.21):
            driver._update()
        self.assertEqual([c.args[1] for c in self.bus.velocity.call_args_list], [0] * 4)

    def test_target_log_matches_bus_calls_after_mixing_and_expiry(self):
        FakeNode.overrides = {"log_motor_targets": True, "bench_omit_motor_id": 4,
                              "max_velocity_rpm": 20.0}
        module = self.load("motor_driver")
        driver = module.ForgeMotorDriver()
        logger = Mock()
        driver.get_logger = lambda: logger
        driver._update()
        logger.info.assert_not_called()  # Query-only has no target yet.
        msg = Message()
        msg.twist.linear.x, msg.twist.angular.z = .08, .28
        with patch.object(module.time, "monotonic", return_value=1):
            driver._receive_chassis(msg)
            driver._update()
        expected = "MotorBus targets (RPM): " + ", ".join(
            f"ID {call.args[0]}={call.args[1]:+.3f}"
            for call in self.bus.velocity.call_args_list)
        logger.info.assert_called_once_with(expected)
        self.assertEqual(len(self.bus.velocity.call_args_list), 3)
        with patch.object(module.time, "monotonic", return_value=1.21):
            driver._update()
        logger.info.assert_called_with(
            "MotorBus targets (RPM): ID 1=+0.000, ID 2=+0.000, ID 3=+0.000")

    def test_bench_omission_keeps_four_wheel_mix_and_filters_by_id(self):
        # Reorder IDs so omitting motor 4 cannot accidentally shift targets.
        FakeNode.overrides = {"motor_ids": [4, 3, 1, 2],
                              "motor_slots": [4, 3, 0, 1], "bench_omit_motor_id": 4}
        module = self.load("motor_driver")
        driver = module.ForgeMotorDriver()
        self.assertEqual(driver.subscriptions, ["/cmd_vel", "/safety/estop", "/safety/reconnect"])
        configs = self.bus_class.call_args.args[0]
        self.assertEqual([c.motor_id for c in configs], [3, 1, 2])
        self.assertEqual(self.bus_class.call_args.kwargs["motor_slots"], (3, 0, 1))
        for n, (v, w, signs) in enumerate(((.02, 0, (1, -1, -1)),
                                         (-.02, 0, (-1, 1, 1)),
                                         (0, .07, (1, 1, 1)),
                                         (0, -.07, (-1, -1, -1)))):
            msg = Message()
            msg.header.stamp.nanosec = n + 1
            msg.twist.linear.x, msg.twist.angular.z = v, w
            driver.get_clock = lambda: NS(now=lambda: NS(
                nanoseconds=10_000_000_100, to_msg=lambda: NS(sec=10, nanosec=100)))
            self.bus.velocity.reset_mock()
            with patch.object(module.time, "monotonic", return_value=1):
                driver._receive_chassis(msg)
                driver._update()
            calls = self.bus.velocity.call_args_list
            self.assertEqual([c.args[0] for c in calls], [3, 1, 2])
            self.assertTrue(all(c.args[1] * sign > 0 for c, sign in zip(calls, signs)))
        self.bus.velocity.reset_mock()
        with patch.object(module.time, "monotonic", return_value=1.21):
            driver._update()
        self.assertEqual([c.args for c in self.bus.velocity.call_args_list],
                         [(3, 0), (1, 0), (2, 0)])
        state = driver._state_publisher.publish.call_args.args[0]
        self.assertEqual(state.name, ["motor_3_output", "motor_1_output", "motor_2_output"])

    def test_direct_commissioning_uses_only_original_topic(self):
        FakeNode.overrides = {"command_mode": "direct_rpm", "motor_ids": [1, 2, 3]}
        driver = self.load("motor_driver").ForgeMotorDriver()
        self.assertEqual(driver.subscriptions, ["/drive/motor_rpm_commands", "/safety/estop", "/safety/reconnect"])
        msg = Message(); msg.data = [2.0, 2.0, 2.0]
        driver._receive_command(msg)
        driver._update()
        self.assertEqual([c.args for c in self.bus.velocity.call_args_list], [(1, 2), (2, 2), (3, 2)])

    def test_bad_chassis_mapping_and_unconfirmed_hardware_never_open_bus(self):
        for overrides in ({"motor_ids": [1, 2, 3]},
                          {"simulate": False, "execute": True}, {"command_mode": "typo"},
                          {"bench_omit_motor_id": 99},
                          {"command_mode": "direct_rpm", "bench_omit_motor_id": 4}):
            FakeNode.overrides = overrides
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                self.load("motor_driver").ForgeMotorDriver()
        self.bus_class.assert_not_called()

    def test_single_keyboard_selects_message_and_directions(self):
        module = self.load("keyboard_teleop")
        keyboard = module.KeyboardTeleop()
        self.assertEqual(keyboard.publications, ["/safety/estop", "/safety/reconnect", "/cmd_vel"])
        keyboard.publish((0.02, 0.07))
        msg = keyboard._publisher.publish.call_args.args[0]
        self.assertEqual((msg.twist.linear.x, msg.twist.angular.z), (0.02, 0.07))
        self.assertIn("a", keyboard._keys.commands)
        FakeNode.overrides = {"command_mode": "direct_rpm"}
        with self.assertRaisesRegex(ValueError, "chassis/WASD only"):
            module.KeyboardTeleop()

    def test_keyboard_rejects_reconnect_published_before_stop(self):
        keyboard = self.load("keyboard_teleop").KeyboardTeleop()
        keyboard.emergency_stop(info={"source_timestamp": 200})
        keyboard.reconnect(info={"source_timestamp": 100})
        self.assertTrue(keyboard._estopped)
        keyboard.publish((.02, .07))
        msg = keyboard._publisher.publish.call_args.args[0]
        self.assertEqual((msg.twist.linear.x, msg.twist.angular.z), (0., 0.))
        keyboard.reconnect(info={"source_timestamp": 201})
        self.assertFalse(keyboard._estopped)

    def test_radio_requires_calibration_and_monitor_has_no_publisher(self):
        FakeNode.overrides = {"input_source": "radio"}
        with self.assertRaises(ValueError):
            self.load("keyboard_teleop").KeyboardTeleop()
        FakeNode.overrides = {"input_source": "radio_monitor"}
        monitor = self.load("keyboard_teleop").KeyboardTeleop()
        self.assertEqual(monitor.publications, [])
