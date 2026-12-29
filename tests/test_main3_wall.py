"""Offline wall arbitration, bounded holding, stale feedback and export tests."""
import source_paths
from copy import deepcopy
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import yaml

from controls.hardware.wall_control import KeyboardIntent, WallChassisOwner, WallCoordinator
from controls.hardware.wall_recording import export_session
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_ports import SimulatedArm
from test_weld_hardware import simple_plan

ROOT = Path(__file__).resolve().parents[1]


class Clock:
    def __init__(self):
        self.t = 100.
    def __call__(self):
        return self.t
    def advance(self):
        self.t += .02


class WallTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.config = yaml.safe_load((ROOT / "src/bringup/config/chassis_wall_test.yaml").read_text())
        self.owner = WallChassisOwner(self.config, simulate=True, execute=False, mapping_confirmed=False, clock=self.clock)
        self.owner.bus._backend.clock = self.clock
        self.owner.bus._backend.last = self.clock()
        self.arm = SimulatedArm([0] * 6, clock=self.clock)
        self.c = WeldController(self.arm, self.owner, clock=self.clock, pose_check=lambda raw, **kw: None,
                                continuous_weld=True)
        self.keys = KeyboardIntent(self.clock)
        self.wall = WallCoordinator(self.c, self.keys)

    def tearDown(self):
        self.owner.close()

    def tick(self, count=1, keys=(), allowed=True):
        for _ in range(count):
            self.clock.advance()
            self.keys.update(keys, self.keys.epoch)
            self.wall.tick(allowed)

    def ready(self):
        self.wall.stage_select("combined")
        self.c.load_plan(simple_plan(chassis=True))
        self.c.go_initial()
        for _ in range(500):
            self.tick()
            if self.c.state == "ready":
                return
        self.fail(self.c.message)

    def test_startup_is_query_only_and_torque_cap_unchanged(self):
        self.tick(30)
        self.assertFalse(self.owner.bus._backend.commands)
        self.assertEqual(self.owner.mode, "disarmed")
        self.assertEqual(set(self.owner.drive_limits.torque_nm.values()), {12.})

    def test_wasd_preserves_arm_weave_and_release_does_not_resume_auto(self):
        self.ready()
        self.c.start_weld()
        self.wall.start_weave()
        self.tick(10)
        self.assertEqual(self.wall.source, "auto")
        self.tick(15, keys="S")
        self.assertEqual(self.c.state, "welding", self.c.message)
        self.assertTrue(self.arm.enabled)
        self.assertLess(self.owner.last_feed, 0)
        self.tick(30)
        self.assertEqual(self.wall.source, "wasd")
        self.assertEqual(self.owner.last_feed, 0)
        self.assertEqual(self.owner.mode, "position_hold", self.c.message)
        self.assertEqual(self.c.state, "welding")
        self.wall.resume_auto()
        self.tick(2)
        self.assertGreater(self.owner.last_feed, 0)

    def test_stop_captures_once_and_never_recaptures_drift(self):
        self.owner.request_hold()
        self.tick(20)
        original = dict(self.owner.targets)
        self.assertEqual(len(original), 4)
        self.owner.bus._backend.positions[1] += .2
        self.tick()
        self.assertEqual(self.owner.targets, original)
        self.assertIsNone(self.owner.cached_feedback()["mechanical_brake_engaged"])

    def test_large_drift_latches_fault_and_inhibits_hold(self):
        self.owner.request_hold()
        self.tick(20)
        snapshot = deepcopy(self.owner.bus.snapshot())
        snapshot["motors"][0]["position_deg"] += 4
        with patch.object(self.owner.bus, "snapshot", return_value=snapshot):
            self.tick()
        self.assertIn("drift", self.c.fault)
        self.assertEqual(self.owner.mode, "inhibited")
        with patch.object(self.c, "fail", wraps=self.c.fail) as fail:
            self.tick(30, keys="W")
            fail.assert_not_called()
        self.assertEqual(self.owner.mode, "inhibited")

    def test_stale_or_faulted_feedback_cannot_capture_hold(self):
        for change in ({"electrical_observed_s": 90.}, {"error": 4}):
            with self.subTest(change=change):
                self.owner.mode = "disarmed"
                self.owner.request_hold()
                snapshot = deepcopy(self.owner.bus.snapshot())
                snapshot["motors"][0].update(change)
                with patch.object(self.owner.bus, "snapshot", return_value=snapshot):
                    with self.assertRaises(RuntimeError):
                        self.owner.service_hold()
                self.assertFalse(self.owner.targets)

    def test_cancel_epoch_rejects_stale_pressed_key(self):
        old = self.keys.epoch
        self.keys.update("W", old)
        self.keys.clear()
        self.keys.update("W", old)
        self.assertFalse(self.keys.read()[1])

    def test_no_input_after_timeout_and_no_command_after_estop(self):
        self.wall.stage_select("crawl")
        self.tick(5, keys="W")
        self.assertGreater(self.owner.last_feed, 0)
        self.keys.updated -= 1
        self.wall.tick(True)
        self.assertEqual(self.owner.last_feed, 0)
        self.c.emergency_stop()
        self.tick(4, keys="W")
        self.assertEqual(self.owner.mode, "inhibited")
        self.assertTrue(self.c.estopped)

    def test_per_wheel_stop_guard_wins_mid_dispatch(self):
        calls = []
        def inhibited():
            calls.append(1)
            return len(calls) > 1
        self.owner.output_inhibited = inhibited
        self.clock.advance()
        with self.assertRaisesRegex(RuntimeError, "inhibited"):
            self.owner.twist(.003, 0)
        self.assertEqual(len(self.owner.bus._backend.commands), 1)

    def test_ramp_and_speed_cap_and_no_automatic_rebase(self):
        self.wall.stage_select("crawl")
        self.tick(10, keys="WA")
        self.assertLessEqual(max(abs(v) for v in self.owner.rpm.values()), .3 + 1e-6)
        self.assertLessEqual(max(abs(v) for v in self.owner.drive.mix(.012, .07)), 5.)
        self.owner.mode = "disarmed"
        self.owner.request_hold()
        snapshot = deepcopy(self.owner.bus.snapshot())
        for row in snapshot["motors"]:
            row.update(position_deg=721, velocity_rpm=0)
        self.owner.settle_started = self.clock() - .3
        with patch.object(self.owner.bus, "snapshot", return_value=snapshot):
            with self.assertRaisesRegex(RuntimeError, "absolute wheel bounds"):
                self.owner.service_hold()

    def test_stop_race_is_cancellation_not_a_fabricated_motor_fault(self):
        self.wall.stage_select("crawl")
        calls = []
        def inhibited():
            calls.append(1)
            return len(calls) > 1
        self.owner.output_inhibited = inhibited
        self.tick(keys="W")
        self.assertEqual(self.owner.mode, "inhibited")
        self.assertIsNone(self.c.fault)
        self.assertIsNone(self.wall.first_fault)
        self.assertTrue(any(e["event"] == "wall_output_cancelled" for e in self.c.events))


class ExportTests(unittest.TestCase):
    def test_sessions_in_one_folder_do_not_collide_or_overwrite_existing_exports(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            legacy = folder / "motors.csv"
            legacy.write_text("existing evidence")
            exports = []
            for name in ("first.jsonl", "second.jsonl"):
                journal = folder / name
                journal.write_text(json.dumps(dict(kind="session", simulated=True)) + "\n")
                result = export_session(journal)
                exports.append(result)
                self.assertTrue(Path(result["csv"]).is_file())
                self.assertTrue(Path(result["summary"]).is_file())
                with self.assertRaises(FileExistsError):
                    export_session(journal)
            self.assertNotEqual(exports[0]["csv"], exports[1]["csv"])
            self.assertNotEqual(exports[0]["summary"], exports[1]["summary"])
            self.assertEqual(legacy.read_text(), "existing evidence")

    def test_excludes_stale_and_simulated_torque_but_keeps_raw_csv(self):
        for simulated in (False, True):
            with self.subTest(simulated=simulated), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / "session.jsonl"
                record = dict(kind="sample", time_s=10., state="welding", wall=dict(stage="combined", authority="wasd"),
                              wall_arm=[dict(joint=1, torque_feedback_nm=2., age_ms=5., enabled=True)],
                              chassis=dict(estimated_torque_nm={"1": 12.}, torque_limits_nm={"1": 12.},
                                           snapshot=dict(captured_monotonic_s=10.001, fault=0,
                                                         motors=[dict(motor_id=1, error=0, electrical_observed_s=10.001)])))
                stale = deepcopy(record)
                stale["time_s"] = 11.
                stale["wall_arm"][0]["age_ms"] = 500.
                path.write_text("\n".join(json.dumps(r) for r in [dict(kind="session", simulated=simulated), record, stale]))
                result = export_session(path)
                summary = json.loads(Path(result["summary"]).read_text())
                arm = summary["stages"]["combined/welding/A1"]
                self.assertEqual(arm["rms_nm"], None if simulated else 2.)
                self.assertEqual(arm["valid_torque_samples"], 0 if simulated else 1)
                wheel = summary["stages"]["combined/welding/W1"]
                self.assertEqual(wheel["peak_abs_nm"], None if simulated else 12.)
                with Path(result["csv"]).open() as file:
                    self.assertEqual(len(list(csv.DictReader(file))), 4)


if __name__ == "__main__":
    unittest.main()
