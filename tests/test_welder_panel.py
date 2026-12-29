"""Exercise Main 3 with the existing fake motor/Qt fixture, no live owners."""
import source_paths
import json
import time
import unittest
from unittest.mock import patch

from test_weld_panel import weld_app, QtWidgets, QtTest, QtCore


class MainPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        from test_weld_panel import WeldPanelTests
        original = weld_app.make_window
        def main2_window(args, *rest):
            args.welder = "simulated"
            return original(args, *rest)
        with patch.object(weld_app, "make_window", side_effect=main2_window):
            WeldPanelTests.setUp(self)
        self.cell = self.window.worker.welder
        self.c = self.window.worker.controller
        self.set_foreground(True)

    def tearDown(self):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.tearDown(self)

    def wait(self, predicate, seconds=3):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.wait(self, predicate, seconds)

    def set_foreground(self, active):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.set_foreground(self, active)

    def connect(self):
        self.wait(lambda: self.window.welder_panel.buttons["welder_connect"].isEnabled())
        self.window.welder_panel.buttons["welder_connect"].click()
        self.wait(lambda: self.cell.snapshot()["state"] == "disarmed")

    def ready_chassis(self):
        from controls.hardware.weld_control import chassis_only_plan
        from controls.hardware.weld_plan import Settings
        from motors.arm_calibration import digest
        self.window.chassis.click()
        self.wait(lambda: self.c.chassis_on)
        self.window.buttons["calculate"].click()
        self.wait(lambda: self.executor.future is not None)
        plan = chassis_only_plan(Settings())
        plan["request_fingerprint"] = digest(self.executor.request)
        self.executor.future.set_result(plan)
        self.wait(lambda: self.c.state == "planned")
        self.wait(lambda: self.window.buttons["initial"].isEnabled())
        self.window.buttons["initial"].click()
        self.wait(lambda: self.c.state == "ready")

    def start_cycle(self):
        self.connect()
        self.ready_chassis()
        self.assertFalse(self.window.buttons["weld"].isEnabled())
        self.wait(lambda: self.window.welder_panel.buttons["welder_arm"].isEnabled())
        self.window.welder_panel.buttons["welder_arm"].click()
        self.wait(lambda: self.cell.snapshot()["state"] == "ready")
        self.wait(lambda: self.window.buttons["weld"].isEnabled())
        self.window.buttons["weld"].click()
        self.assertNotEqual(self.c.state, "welding")
        self.wait(lambda: self.c.state == "welding")
        self.wait(lambda: self.c.chassis.last_feed > 0)

    def test_interface_e02_then_e01_and_pause_zero_chassis(self):
        self.assertIn("MAIN 3.0", self.window.windowTitle())
        self.assertTrue(self.window.console.isAncestorOf(self.window.run_panel))
        self.assertTrue(self.window.console.isAncestorOf(self.window.welder_panel.recipe))
        self.assertTrue(self.window.console.isAncestorOf(self.window.welder_panel))
        self.assertTrue(self.window.welder_panel.buttons["welder_arm"].isVisible())
        self.start_cycle()
        self.assertEqual(self.cell.snapshot()["desired"][0], 3)
        QtTest.QTest.keyClick(self.window, QtCore.Qt.Key_Space)
        self.wait(lambda: self.c.state == "paused")
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.assertFalse(self.cell.snapshot()["armed"])
        QtTest.QTest.qWait(200)
        self.assertNotEqual(self.c.state, "welding")
        self.window.close()
        self.wait(lambda: not self.window.worker.isRunning())
        self.assertTrue(self.window.worker.report["welder"]["simulated"])
        rows = [json.loads(line) for line in self.journal_path.read_text().splitlines()]
        self.assertTrue(any(row.get("kind") == "welder" for row in rows))

    def test_estop_resets_disarmed_without_replaying_motion(self):
        self.start_cycle()
        QtTest.QTest.keyClick(self.window, QtCore.Qt.Key_X)
        self.wait(lambda: self.c.estopped)
        self.assertTrue(self.cell.snapshot()["estopped"])
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.wait(lambda: self.window.buttons["reset"].isEnabled())
        QtTest.QTest.keyClick(self.window, QtCore.Qt.Key_R)
        self.wait(lambda: not self.c.estopped)
        self.wait(lambda: self.cell.snapshot()["state"] == "disarmed")
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.cell.snapshot()["armed"])
        self.assertIsNone(self.c.plan)

    def test_arc_loss_pauses_motion_and_fault_stays_latched(self):
        self.start_cycle()
        self.window.worker.send("welder_inject", "arc")
        self.wait(lambda: self.cell.snapshot()["fault"] is not None)
        self.wait(lambda: self.c.state == "paused")
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.window.worker.send("welder_inject", None)
        QtTest.QTest.qWait(150)
        self.assertTrue(self.cell.snapshot()["fault"])
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_focus_loss_while_e02_ready_requires_fresh_arm(self):
        self.connect()
        self.ready_chassis()
        self.window.worker.send("welder_arm")
        self.wait(lambda: self.cell.snapshot()["state"] == "ready")
        self.set_foreground(False)
        self.wait(lambda: not self.cell.snapshot()["armed"])
        self.set_foreground(True)
        QtTest.QTest.qWait(150)
        self.assertFalse(self.cell.snapshot()["armed"])
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_release_drops_queued_service_press(self):
        self.connect()
        worker = self.window.worker
        # Hold the queue lock indirectly by pausing owner progress in its tick.
        import threading
        entered, release = threading.Event(), threading.Event()
        original = self.c.tick
        def blocked_tick(**kwargs):
            entered.set()
            release.wait(.5)
            original(**kwargs)
        with patch.object(self.c, "tick", side_effect=blocked_tick):
            self.assertTrue(entered.wait(.5))
            worker.send("welder_service", "wire_forward")
            worker.send("welder_release")
            release.set()
        QtTest.QTest.qWait(100)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.assertFalse(any(e["action"] == "service" for e in self.cell.snapshot()["events"]))

    def test_arm_motion_still_uses_checked_start_and_pause_hold(self):
        from test_weld_panel import WeldPanelTests
        self.connect()
        self.finish_arm_plan = lambda: WeldPanelTests.finish_arm_plan(self)
        WeldPanelTests.ready_arm(self)
        self.assertTrue(self.c.arm_holding)
        self.window.worker.send("welder_arm")
        self.wait(lambda: self.cell.snapshot()["state"] == "ready")
        self.window.worker.send("weld")
        self.wait(lambda: self.c.state == "welding")
        self.window.worker.send("pause")
        self.wait(lambda: self.c.state == "paused")
        self.assertTrue(self.c.arm_holding)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_pause_during_arc_start_cannot_start_motion_later(self):
        self.connect()
        self.ready_chassis()
        self.window.worker.send("welder_arm")
        self.wait(lambda: self.cell.snapshot()["state"] == "ready")
        self.window.worker.send("weld")
        self.wait(lambda: self.cell.snapshot()["state"] == "starting")
        self.window.worker.send("pause")
        QtTest.QTest.qWait(250)
        self.assertNotEqual(self.c.state, "welding")
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertFalse(self.cell.snapshot()["armed"])


if __name__ == "__main__":
    unittest.main()
