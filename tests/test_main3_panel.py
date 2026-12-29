"""Qt tests with existing fake safety/planning fixture and simulated motors."""
import source_paths
import json
import os
import signal
from types import SimpleNamespace
from pathlib import Path
import unittest
from unittest.mock import patch
from test_weld_panel import WeldPanelTests, weld_app, QtWidgets, QtCore, QtTest, ROOT


class Main3PanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        original = weld_app.make_window
        def main3_window(args, *rest):
            args.motion_mode = "wall"
            args.no_preview = self._testMethodName != "test_standby_preserves_hold_and_selector_waits_for_explicit_disable"
            if self._testMethodName == "test_chassis_only_fault_reset_and_new_hold":
                args.arm = False
            args.chassis_profile = ROOT / "src/bringup/config/chassis_wall_test.yaml"
            return original(args, *rest)
        with patch.object(weld_app, "make_window", side_effect=main3_window):
            WeldPanelTests.setUp(self)
        self.c = self.window.worker.controller
        self.wall = self.window.worker.wall
        self.panel = self.window.wall_panel
        self.set_foreground(True)

    def tearDown(self):
        WeldPanelTests.tearDown(self)
    wait = WeldPanelTests.wait
    set_foreground = WeldPanelTests.set_foreground

    def select_crawl(self):
        self.panel.buttons["crawl"].click()
        self.wait(lambda: self.wall.stage == "crawl")

    def test_stage_keyboard_child_focus_release_hold_and_exports(self):
        self.assertIn("MAIN 3.0", self.window.windowTitle())
        self.select_crawl()
        QtTest.QTest.keyPress(self.panel.table, QtCore.Qt.Key_W)
        self.wait(lambda: self.c.chassis.last_feed > 0)
        QtTest.QTest.keyRelease(self.panel.table, QtCore.Qt.Key_W)
        self.wait(lambda: self.c.chassis.mode == "position_hold")
        self.assertEqual(self.wall.source, "wasd")
        self.window.close()
        self.wait(lambda: not self.window.worker.isRunning())
        report = self.window.worker.report
        self.assertNotIn("wall_export_error", report)
        self.assertTrue(Path(report["wall_exports"]["csv"]).exists())

    def test_focus_loss_stops_crawl_without_resuming_held_key(self):
        self.select_crawl()
        QtTest.QTest.keyPress(self.window, QtCore.Qt.Key_W)
        self.wait(lambda: self.c.chassis.last_feed > 0)
        self.set_foreground(False)
        self.wait(lambda: self.c.chassis.last_feed == 0)
        self.set_foreground(True)
        QtTest.QTest.qWait(200)
        self.assertEqual(self.c.chassis.last_feed, 0)

    def test_standby_unlocks_gun_selection_after_combined_and_invalidates_wasd(self):
        self.panel.buttons["combined"].click()
        self.wait(lambda: self.c.arm_on and self.c.chassis_on)
        self.wait(lambda: not self.window.gun_selector.combo.isEnabled())
        self.assertIn("Standby", self.window.gun_selector.hint.text())
        QtTest.QTest.keyPress(self.panel.table, QtCore.Qt.Key_W)
        self.wait(lambda: self.c.chassis.last_feed > 0)
        self.panel.buttons["standby"].click()
        self.wait(lambda: self.wall.stage == "standby" and self.c.chassis.last_feed == 0)
        self.wait(lambda: self.window.gun_selector.combo.isEnabled())
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.c.arm.enabled)
        self.assertIsNone(self.c.plan)
        self.assertFalse(self.window.worker.wall_keys.read()[1])
        QtTest.QTest.keyRelease(self.panel.table, QtCore.Qt.Key_W)
        QtTest.QTest.keyPress(self.panel.table, QtCore.Qt.Key_W)
        QtTest.QTest.qWait(100)
        self.assertEqual(self.c.chassis.last_feed, 0)
        QtTest.QTest.keyRelease(self.panel.table, QtCore.Qt.Key_W)

    def test_standby_preserves_hold_and_selector_waits_for_explicit_disable(self):
        self.panel.buttons["arm"].click()
        self.wait(lambda: self.c.arm_on)
        self.window.worker.send("calculate")
        self.wait(lambda: self.executor.future is not None)
        WeldPanelTests.finish_arm_plan(self)
        self.window.worker.send("initial")
        self.wait(lambda: self.c.state == "ready")
        self.assertTrue(self.c.arm_holding)
        self.panel.buttons["standby"].click()
        self.wait(lambda: self.wall.stage == "standby")
        self.assertTrue(self.c.arm_holding and self.c.arm.enabled)
        self.assertFalse(self.window.gun_selector.combo.isEnabled())
        self.window.buttons["disable"].click()
        self.wait(lambda: self.window.gun_selector.combo.isEnabled())
        self.assertFalse(self.c.arm_holding or self.c.arm.enabled)

    def test_explicit_reset_hold_leaves_arm_disarmed_and_plain_r_does_not_hold(self):
        self.window.worker.send("estop")
        self.wait(lambda: self.c.estopped)
        self.window.worker.send("reset")
        self.wait(lambda: not self.c.estopped)
        self.assertEqual(self.c.chassis.mode, "disarmed")
        self.window.worker.send("estop")
        self.wait(lambda: self.c.estopped)
        self.window.worker.send("wall_reset_hold")
        self.wait(lambda: self.c.chassis.mode == "position_hold")
        self.assertFalse(self.c.arm.enabled or self.c.arm_on or self.c.chassis_on)
        self.assertIsNone(self.c.plan)

    def test_new_estop_during_recovery_prevents_hold(self):
        self.window.worker.send("estop")
        self.wait(lambda: self.c.estopped)
        original = self.c.chassis.reconnect
        def interrupted():
            original()
            self.window.worker.send("estop", remote=True)
        with patch.object(self.c.chassis, "reconnect", side_effect=interrupted):
            self.window.worker.send("wall_reset_hold")
            self.wait(lambda: any(e["event"] == "reconnect_completed" for e in self.c.events))
            QtTest.QTest.qWait(100)
        self.assertTrue(self.c.estopped)
        self.assertEqual(self.c.chassis.mode, "inhibited")
        self.assertFalse(self.c.chassis.targets)

    def test_chassis_only_fault_reset_and_new_hold(self):
        self.assertIsNone(self.c.arm)
        self.c.chassis.bus._backend.fault = 3
        self.wait(lambda: self.c.fault is not None)
        self.window.worker.send("wall_reset_hold")
        self.wait(lambda: self.c.chassis.mode == "position_hold")
        self.assertIsNone(self.c.fault)
        self.assertFalse(self.c.chassis_on)

    def test_ctrl_c_joins_active_chassis_owner(self):
        from controls.tools.qt_runtime import run_window
        self.select_crawl()
        QtTest.QTest.keyPress(self.window, QtCore.Qt.Key_W)
        self.wait(lambda: self.c.chassis.last_feed > 0)
        previous = signal.getsignal(signal.SIGINT)
        QtCore.QTimer.singleShot(100, lambda: os.kill(os.getpid(), signal.SIGINT))
        self.assertEqual(run_window(self.app, self.window), signal.SIGINT)
        self.assertFalse(self.window.worker.isRunning())
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertTrue(self.window.worker.report["chassis_session"]["closed"])
        self.assertEqual(signal.getsignal(signal.SIGINT), previous)

    def test_event_loop_exception_still_joins_owner(self):
        from controls.tools.qt_runtime import run_window
        def fail():
            raise RuntimeError("Injected event-loop failure")
        previous = signal.getsignal(signal.SIGINT)
        with self.assertRaisesRegex(RuntimeError, "event-loop failure"):
            run_window(SimpleNamespace(exec_=fail), self.window)
        self.assertFalse(self.window.worker.isRunning())
        self.assertTrue(self.window.worker.report["chassis_session"]["closed"])
        self.assertEqual(signal.getsignal(signal.SIGINT), previous)

    def test_logging_loss_latches_fault_without_manual_motion(self):
        self.select_crawl()
        self.window.worker.journal.error = "Injected storage failure"
        self.wait(lambda: self.c.fault is not None)
        QtTest.QTest.keyPress(self.window, QtCore.Qt.Key_W)
        QtTest.QTest.qWait(100)
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertIn("logging", self.c.fault)


if __name__ == "__main__":
    unittest.main()
