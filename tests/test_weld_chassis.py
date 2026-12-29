"""Combined welding through the four-wheel owner; fake bridge only."""
import source_paths
from contextlib import redirect_stdout
import ctypes
import io
import math
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import yaml
from motors import MotorBus, MotorError
from controls.hardware import weld_app
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_dashboard import chassis_summary
from controls.hardware.weld_ports import ChassisOwner, SimulatedArm
from controls.hardware.weld_recording import cached_chassis_evidence
from test_weld_hardware import Clock, simple_plan

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "src/bringup/config/chassis_four_motor_bench.yaml"


def profile():
    return yaml.safe_load(PROFILE.read_text())


class ChassisTests(unittest.TestCase):
    def test_nm_profile_reaches_weld_owner_without_amp_settings(self):
        config = yaml.safe_load((ROOT/'src/bringup/config/chassis_wall_test.yaml').read_text())
        config['motor_driver']['ros__parameters'].update(
            max_torque_nm=20., torque_limit_motor_ids=[4, 2, 1, 3],
            torque_limits_nm=[12., 14., 20., 16.])
        with patch('motors.MotorBus') as factory:
            factory.return_value.snapshot.return_value = {}
            owner = ChassisOwner(config, simulate=False, execute=True, mapping_confirmed=True)
            self.assertEqual({c.motor_id: c.max_current_a for c in factory.call_args.args[0]},
                             {1: 11.7, 2: 8., 3: 9.1, 4: 6.6})
            self.assertEqual(owner.cached_feedback()['torque_limits_nm'][4], 12.)
            owner.close()

    def test_per_id_current_limits_reach_weld_owner_and_cached_evidence(self):
        config = profile()
        config['motor_driver']['ros__parameters'].update(
            max_current_a=10.7, current_limit_motor_ids=[4, 2, 1, 3],
            current_limits_a=[6., 7.8, 10.7, 8.5])
        with patch('motors.MotorBus') as factory:
            factory.return_value.snapshot.return_value = {}
            owner = ChassisOwner(config, simulate=False, execute=True, mapping_confirmed=True)
            self.assertEqual({c.motor_id: c.max_current_a for c in factory.call_args.args[0]},
                             {1: 10.7, 2: 7.8, 3: 8.5, 4: 6.})
            self.assertEqual(owner.cached_feedback()['current_limits_a'][4], 6.)
            owner.close()
        config['motor_driver']['ros__parameters']['current_limits_a'][0] = 10.8
        with patch('motors.MotorBus') as factory, self.assertRaises(ValueError):
            ChassisOwner(config, simulate=False, execute=True, mapping_confirmed=True)
        factory.assert_not_called()

    def test_standard_motion_retains_commissioned_split_bus_profile(self):
        # Stop at window creation: no owner is constructed by this CLI check.
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(weld_app, "make_window") as window, \
                patch("PyQt5.QtWidgets.QApplication") as app, \
                redirect_stdout(io.StringIO()):
            app.instance.return_value = app.return_value
            window.return_value.worker.report = {}
            window.return_value.worker.failed = False
            self.assertEqual(weld_app.main([
                "--simulate", "--motion-mode", "standard", "--arm", "--chassis", "--output", str(Path(directory)/"session.json")
            ]), 0)
            args = window.call_args.args[0]
            self.assertEqual(args.chassis_profile, PROFILE)
            self.assertFalse(args.single_pass)

    def test_hardware_legacy_implicit_slots_rejected_before_open(self):
        config = profile()
        del config["motor_driver"]["ros__parameters"]["motor_slots"]
        with patch("motors.MotorBus") as bus:
            with self.assertRaisesRegex(ValueError, "explicit motor_slots"):
                ChassisOwner(config, simulate=False, execute=True, mapping_confirmed=True)
            bus.assert_not_called()

    def test_missing_motor_or_feed_clipping_rejected_before_open(self):
        for change in ({"bench_omit_motor_id": 4}, {"max_velocity_rpm": 2.0}):
            config = profile()
            config["motor_driver"]["ros__parameters"].update(change)
            with self.subTest(change=change), patch("motors.MotorBus") as bus:
                with self.assertRaises(ValueError):
                    ChassisOwner(config, simulate=False, execute=True, mapping_confirmed=True)
                bus.assert_not_called()

    def test_evidence_reads_only_snapshot_and_survives_close(self):
        with patch("motors.MotorBus") as factory:
            bus = factory.return_value
            bus.snapshot.return_value = {"motors": [], "fault": 0}
            owner = ChassisOwner(profile(), simulate=False, execute=True, mapping_confirmed=True)
            bus.reset_mock()
            value = cached_chassis_evidence(owner)
            self.assertEqual(bus.mock_calls, [unittest.mock.call.snapshot()])
            self.assertEqual(value["commanded_feed_m_s"], 0)
            self.assertEqual(list(value["target_rpm"]), [1, 2, 3, 4])
            owner.close()
            bus.reset_mock()
            self.assertTrue(cached_chassis_evidence(owner)["closed"])
            bus.assert_not_called()
            self.assertEqual(bus.mock_calls, [])

    def test_feedback_errors_do_not_escape_logging_or_stop_handling(self):
        self.assertIsNone(cached_chassis_evidence(None))
        owner = Mock()
        owner.cached_feedback.side_effect = MotorError("snapshot unavailable")
        self.assertEqual(cached_chassis_evidence(owner), {"error": "snapshot unavailable"})

    def test_display_preserves_unknowns_and_observation_ages(self):
        value = dict(commanded_feed_m_s=.006, snapshot=dict(simulated=False, fault=0, motors=[
            dict(motor_id=1, velocity_rpm=-1.432, velocity_observed_s=9.99, error=0),
            dict(motor_id=2, velocity_rpm=None, velocity_observed_s=None, error=0),
            dict(motor_id=3, velocity_rpm=1.432, velocity_observed_s=9., error=7),
        ]))
        text = chassis_summary(value, now=10)
        self.assertIn("request 6.00 mm/s", text)
        self.assertIn("Cached wheel RPM", text)
        self.assertIn("M1 -1.43 (10 ms)", text)
        self.assertIn("M2 —", text)
        self.assertIn("M3 +1.43 (1000 ms) error 7", text)
        self.assertIn("(2000 ms)", chassis_summary(value, now=11))


@unittest.skipUnless(os.environ.get("ENCOS_TEST_LIBRARY"), "requires socket-free fake bridge")
class NativeWeldChassisTests(unittest.TestCase):
    def setUp(self):
        library = os.environ["ENCOS_TEST_LIBRARY"]
        # This library implements SOEM in memory and has no network transport.
        self.fake = ctypes.CDLL(library)
        self.fake.fake_fault.argtypes = [ctypes.c_int]
        self.fake.fake_slot_controls.argtypes = [ctypes.c_int]
        self.fake.fake_slot_frames.argtypes = [ctypes.c_int]
        self.clock = Clock()
        self.arm = SimulatedArm([0]*6, clock=self.clock)
        def fake_bus(configs, **kwargs):
            self.assertEqual(kwargs["interface"], "enp86s0")
            self.assertEqual(kwargs["motor_slots"], [0, 1, 3, 4])
            self.assertEqual([(c.max_velocity_rpm, c.max_current_a) for c in configs], [(5., 2.)]*4)
            kwargs.update(interface="forge-test-four", library=library)
            return MotorBus(configs, **kwargs)
        with patch("motors.MotorBus", side_effect=fake_bus):
            self.chassis = ChassisOwner(profile(), simulate=False, execute=True, mapping_confirmed=True)
        self.c = WeldController(self.arm, self.chassis, clock=self.clock,
                                pose_check=lambda *a, **k: None, continuous_weld=True)
        self.addCleanup(self.c.close)

    def tick(self, count=1, sleep=0):
        for _ in range(count):
            self.clock.advance()
            self.c.tick()
            if sleep:
                time.sleep(sleep)

    def ready(self, feed=.006, chassis=True):
        self.c.select(True, chassis)
        plan = simple_plan(chassis=chassis)
        plan["feed_m_s"] = feed
        self.c.load_plan(plan)
        self.c.go_initial()
        for _ in range(500):
            self.tick()
            if self.c.state == "ready":
                break
        self.assertEqual(self.c.state, "ready", self.c.message)
        # Recovery, approach and Ready have never activated a wheel.
        self.assertEqual(self.fake.fake_controls(), 0)

    def test_combined_continuous_feed_uses_plan_and_pause_zeros_every_slot(self):
        self.assertEqual(self.fake.fake_controls(), 0)
        self.ready()
        self.c.start_weld()
        self.tick(80, .01)
        self.assertEqual(self.c.state, "welding", self.c.message)
        evidence = cached_chassis_evidence(self.chassis)
        self.assertEqual(evidence["commanded_feed_m_s"], .006)
        sample = evidence["snapshot"]
        self.assertEqual([(r["motor_id"], r["slot"]) for r in sample["motors"]],
                         [(1, 0), (2, 1), (3, 3), (4, 4)])
        rpm = .006*60/(2*math.pi*.04)
        for row, sign in zip(sample["motors"], (1, 1, -1, -1)):
            self.assertAlmostEqual(row["velocity_rpm"], sign*rpm, places=4)
        self.assertEqual(self.fake.fake_moving_word(), 20)  # wire encoding: 2 A
        self.assertEqual([self.fake.fake_slot_frames(s) for s in (2, 5)], [0, 0])
        self.c.pause()
        self.tick(8, .01)
        self.assertTrue(self.arm.enabled)
        self.assertEqual(self.c.state, "paused")
        self.assertEqual(self.chassis.last_feed, 0)
        self.assertTrue(all(r["velocity_rpm"] == 0 for r in self.chassis.bus.snapshot()["motors"]))
        self.assertEqual(self.fake.fake_stopped_word(), 20)

    def test_unselected_chassis_never_activates_during_arm_weld(self):
        self.ready(chassis=False)
        self.c.start_weld()
        self.tick(60, .01)
        self.assertEqual(self.c.state, "welding", self.c.message)
        self.assertEqual(self.fake.fake_controls(), 0)

    def test_chassis_fault_stops_combined_welding(self):
        self.ready()
        self.c.start_weld()
        self.tick(20, .01)
        self.fake.fake_fault(3)
        self.tick(10, .01)
        self.assertEqual(self.c.state, "fault", self.c.message)
        self.assertFalse(self.arm.enabled or self.c.arm_on or self.c.chassis_on)
        self.assertEqual(self.chassis.last_feed, 0)
        evidence = cached_chassis_evidence(self.chassis)
        self.assertNotEqual(evidence["snapshot"]["fault"], 0)
        self.assertTrue(any(row["error"] for row in evidence["snapshot"]["motors"]))

    def test_arm_fault_zeros_wheels_and_estop_reconnect_does_not_replay(self):
        self.ready()
        self.c.start_weld()
        self.tick(20, .01)
        self.c.fail(RuntimeError("injected arm fault"))
        time.sleep(.08)
        self.assertEqual(self.chassis.last_feed, 0)
        self.assertTrue(all(r["velocity_rpm"] == 0 for r in self.chassis.bus.snapshot()["motors"]))
        self.c.emergency_stop()
        self.c.reconnect(Path("unused-fake-evidence.json"))
        self.assertFalse(self.arm.enabled or self.c.arm_on or self.c.chassis_on)
        self.assertIsNone(self.c.plan)
        self.tick(10, .01)
        self.assertEqual(self.fake.fake_controls(), 0)


if __name__ == "__main__":
    unittest.main()
