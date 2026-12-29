"""Combined wall + simulated-welder workflow, using existing fake motor owners."""
import source_paths
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_weld_panel import weld_app, QtWidgets, QtTest, QtCore


class UnifiedMainPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        from test_weld_panel import WeldPanelTests, ROOT
        original = weld_app.make_window
        def unified_window(args, *rest):
            args.motion_mode = "wall"
            args.welder = "simulated"
            args.chassis_profile = ROOT/'src/bringup/config/chassis_wall_test.yaml'
            return original(args, *rest)
        with patch.object(weld_app, "make_window", side_effect=unified_window):
            WeldPanelTests.setUp(self)
        self.c = self.window.worker.controller
        self.cell = self.window.worker.welder
        self.wall = self.window.worker.wall
        QtTest.QTest.qWait(30)
        self.set_foreground(True)
        self.wait(lambda: self.window.worker.motion_allowed())

    def tearDown(self):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.tearDown(self)

    def wait(self, predicate, seconds=4):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.wait(self, predicate, seconds)

    def set_foreground(self, active):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.set_foreground(self, active)

    def connect(self):
        self.window.worker.send('welder_connect')
        self.wait(lambda:self.cell.snapshot()['state']=='disarmed')

    def ready(self):
        from test_weld_panel import WeldPanelTests
        self.window.worker.send('wall_stage','combined')
        self.wait(lambda:self.c.arm_on and self.c.chassis_on)
        self.window.worker.send('calculate')
        self.wait(lambda:self.executor.future is not None)
        WeldPanelTests.finish_arm_plan(self)
        self.window.worker.send('initial')
        self.wait(lambda:self.c.state=='ready')

    def arm(self):
        self.window.worker.send('welder_arm')
        self.wait(lambda:self.cell.snapshot()['state']=='ready')

    def start(self):
        self.connect();self.ready();self.arm()
        self.window.worker.send('weld')
        self.wait(lambda:self.c.state=='welding')
        self.wait(lambda:self.c.chassis.last_feed>0)

    def test_independent_columns_and_shortcuts_do_not_change_mode(self):
        w = self.window
        self.assertIn("MAIN 3.0", w.windowTitle())
        self.assertFalse(w.findChildren(QtWidgets.QTabWidget))
        self.wait(lambda: w.wall_panel.buttons["standby"].isChecked())
        self.assertFalse(w.buttons["calculate"].isEnabled())
        revision = w.worker.command_revision
        controls = (w.run_panel, w.wall_panel.wheels, w.welder_panel.recipe, w.welder_panel)
        status = (w.motors, w.welder_panel.feedback, w.details)
        for item in (*controls, *status):
            column = w.console if item in controls else w.monitor
            other = w.monitor if column is w.console else w.console
            self.assertTrue(column.isAncestorOf(item))
            previous = other.verticalScrollBar().value()
            column.ensureWidgetVisible(item)
            self.app.processEvents()
            self.assertFalse(item.visibleRegion().isEmpty())
            self.assertEqual(previous, other.verticalScrollBar().value())
            for fixed in (w.state_label, w.next_action, w.output_label, w.welder_banner,
                          w.welder_panel.buttons["welder_disarm"], w.preview.picture,
                          w.buttons["pause"], w.buttons["estop"], w.buttons["disable"]):
                self.assertFalse(fixed.visibleRegion().isEmpty())
        self.assertTrue(w.to_controls.isVisible())
        w.to_controls.click()
        self.assertEqual(w.console.verticalScrollBar().value(), 0)
        self.assertEqual(w.monitor.verticalScrollBar().value(), 0)
        w.details_toggle.click()
        self.assertFalse(w.details.visibleRegion().isEmpty())
        self.assertEqual(revision, w.worker.command_revision)
        self.assertEqual(self.wall.stage, "standby")
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.cell.snapshot()['armed'])
        self.assertEqual(self.c.chassis.last_feed,0)

    def test_header_light_changes_independently_of_link_and_clears_on_loss(self):
        w = self.window
        w.worker.status.disconnect(w.show_status)
        w.apply_work_area(QtCore.QRect(0, 0, 1920, 1080))
        w.resize(1120, 768)
        header = w.header_status
        snapshot = dict(w.last_status, safety_available=True, safety_error=None)
        colors = set()
        widths = set()
        for code, text in [("G", "Green signal"), ("Y", "Yellow signal"), ("R", "Red signal"),
                           (None, "Signal unknown")]:
            w.show_status(dict(snapshot, signal_light=code))
            self.app.processEvents()
            self.assertEqual(header.link.text(), "Safety link connected")
            self.assertEqual(header.link.property("tone"), "connected")
            self.assertEqual(header.signal.text(), text)
            self.assertTrue(header.signal.isVisible())
            self.assertEqual(header.signal.height(), header.environment.height())
            self.assertLess(header.link.geometry().right(), header.signal.x())
            self.assertLess(header.signal.geometry().right(), w.gun_selector.x())
            self.assertEqual(w.width(), 1120)
            colors.add(header.signal.palette().window().color().name())
            if code:
                widths.add(header.signal.width())
        self.assertEqual(len(colors), 4)
        self.assertEqual(len(widths), 1)
        w.resize(960, 768)
        for available, error in [(False, None), (True, "Connection lost")]:
            w.show_status(dict(snapshot, safety_available=available, safety_error=error, signal_light="G"))
            self.app.processEvents()
            self.assertEqual(header.link.property("tone"), "red")
            self.assertIn("Local stop only", header.link.text())
            self.assertIn("Remote stop unavailable", header.link.text())
            self.assertEqual(header.link.toolTip(), error or "ROS unavailable")
            self.assertFalse(header.signal.isVisible())
            self.assertEqual(w.width(), 960)
            self.assertGreaterEqual(header.link.width(), header.link.sizeHint().width())
        w.show_status(dict(snapshot, signal_light="Y"))
        self.assertTrue(header.signal.isVisible())
        self.assertEqual(header.signal.text(), "Yellow signal")
        self.assertFalse(header.link.toolTip())
        self.app.processEvents()
        self.assertGreaterEqual(header.signal.width(), header.signal.sizeHint().width())

    def test_three_columns_align_at_desktop_scales(self):
        w = self.window
        preview = w.content.widget(0)
        w.wall_panel.buttons["combined"].click()
        self.wait(lambda: w.wall_panel.buttons["combined"].isChecked())
        for desktop, window in [((1920, 1080), (1120, 768)), ((1920, 1080), (1280, 720)),
                                ((2560, 1440), (1707, 1067)),
                                ((3840, 2160), (2560, 1600))]:
            with self.subTest(desktop=desktop):
                w.apply_work_area(QtCore.QRect(0, 0, *desktop))
                w.resize(*window)
                self.app.processEvents()
                sizes = w.content.sizes()
                self.assertLessEqual(sizes[0] * 3, sum(sizes))
                self.assertGreaterEqual(sizes[0] / sum(sizes), .27)
                origin = QtCore.QPoint()
                self.assertLess(preview.mapTo(w, origin).x() + preview.width(), w.console.mapTo(w, origin).x())
                self.assertLess(w.console.mapTo(w, origin).x() + w.console.width(), w.monitor.mapTo(w, origin).x())
                self.assertEqual(preview.horizontalScrollBar().maximum(), 0)
                for widget in (w.preview.reset_view, w.preview.play, w.preview.speed):
                    rect = QtCore.QRect(widget.mapTo(preview.viewport(), QtCore.QPoint()), widget.size())
                    self.assertTrue(preview.viewport().rect().contains(rect), rect)
                for column in (w.console, w.monitor):
                    self.assertEqual(column.horizontalScrollBar().maximum(), 0)
                for table in (w.wall_panel.table, w.table):
                    self.assertEqual(table.horizontalScrollBar().maximum(), 0)
                    self.assertEqual(table.verticalScrollBar().maximum(), 0)
                for widget in (w.wall_panel.buttons["combined"], *w.run_panel.steps.values(), w.motors):
                    area = (w.monitor if widget is w.motors else w.console).viewport()
                    rect = QtCore.QRect(widget.mapTo(area, origin), widget.size())
                    self.assertTrue(area.rect().contains(rect), rect)
                self.assertEqual(len(w.motors.wheels), 4)
                self.assertEqual(len(w.motors.arm), 6)
                for row in (*w.motors.wheels, *w.motors.arm):
                    for item, first in zip(row, w.motors.wheels[0]):
                        self.assertEqual((item.x(), item.width()), (first.x(), first.width()))
                w.details_toggle.click()
                w.to_controls.click()
                self.app.processEvents()
                self.assertEqual(w.content.sizes(), sizes)

    def test_drag_and_reset_preview_divider_do_not_change_controller_or_camera(self):
        w = self.window
        w.apply_work_area(QtCore.QRect(0, 0, 1920, 1080))
        w.resize(1440, 900)
        self.app.processEvents()
        original = w.content.sizes()
        handle = w.content.handle(1)
        revision = w.worker.command_revision
        w.content.moveSplitter(original[0] - 90, 1)
        adjusted = w.content.sizes()
        self.assertLess(adjusted[0], original[0])
        w.monitor.jump_to(w.details)
        w.to_controls.click()
        self.app.processEvents()
        self.assertAlmostEqual(w.content.sizes()[0], adjusted[0], delta=1)
        w.content.moveSplitter(w.width(), 1)
        self.assertLessEqual(3 * w.content.sizes()[0], sum(w.content.sizes()))
        QtTest.QTest.mouseDClick(handle, QtCore.Qt.LeftButton)
        self.assertEqual(w.content.sizes(), original)
        self.assertEqual(w.worker.command_revision, revision)
        self.assertEqual(w.preview.camera_zoom, 1)
        self.assertFalse(self.c.arm.enabled or self.c.chassis_on)

    def test_equipment_details_expand_in_place_and_do_not_select_outputs(self):
        w = self.window
        w.resize(1280, 720)
        self.app.processEvents()
        revision = w.worker.command_revision
        for toggle, body in ((w.motors.wheel_toggle, w.wall_panel),
                             (w.motors.arm_toggle, w.telemetry.parent()),
                             (w.welder_panel.records_toggle, w.welder_panel.records)):
            self.assertFalse(body.isVisible())
            self.assertTrue(toggle.parent().isAncestorOf(body))
            toggle.click()
            self.wait(lambda: body.isVisible() and not body.visibleRegion().isEmpty())
            self.assertEqual(w.console.verticalScrollBar().value(), 0)
            self.assertEqual(w.monitor.horizontalScrollBar().maximum(), 0)
            toggle.click()
            self.assertFalse(body.isVisible())
            w.scroll_to_top()
        self.assertEqual(w.worker.command_revision, revision)
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.cell.snapshot()["armed"])

    def test_diagnostics_separate_timing_and_retain_fault_evidence(self):
        w = self.window
        w.worker.status.disconnect(w.show_status)
        source = dict(w.last_status, state="fault", message="A4 tracking fault",
                      fault_evidence={"sample": 12345}, preparation_elapsed_s=3.02,
                      preparation_timing=dict(nominal_total_s=2.99, target_s=10, nominal_meets_target=True))
        w.show_status(source)
        self.assertEqual([v.text() for v in w.details.time_fields], ["3.02 s", "2.99 s", "10.00 s"])
        self.assertIn("A4 tracking fault", w.details.alert.text())
        self.assertNotIn("12345", w.details.alert.text())
        self.assertIn("12345", w.details.report())
        with patch.object(QtWidgets.QApplication, "clipboard") as clipboard:
            w.details.copy.click()
            clipboard.return_value.setText.assert_called_once_with(w.details.report())
            w.details.files.itemAtPosition(0, 2).widget().click()
            clipboard.return_value.setText.assert_called_with(str(self.journal_path))
        w.show_status(dict(source, state="idle", message="Reset", preparation_timing=None,
                           preparation_elapsed_s=None, fault_evidence=None))
        self.assertEqual(w.details.time_fields[0].text(), "—")
        self.assertIn("A4 tracking fault", w.details.alert.text())
        self.assertIn("12345", w.details.report())

    def test_scrolling_over_recipe_or_fault_selector_does_not_edit(self):
        from PyQt5 import QtGui
        w = self.window
        panel = w.welder_panel
        w.console.jump_to(panel.recipe)
        bar = w.console.verticalScrollBar()
        revision = w.worker.command_revision
        for field in (panel.mode, panel.primary, panel.secondary, panel.failure):
            field.setFocus()
            before = bar.value()
            direction = 120 if before > bar.maximum() // 2 else -120
            old = field.currentIndex() if isinstance(field, QtWidgets.QComboBox) else field.value()
            pos = field.rect().center()
            wheel = QtGui.QWheelEvent(
                QtCore.QPointF(pos), QtCore.QPointF(field.mapToGlobal(pos)),
                QtCore.QPoint(), QtCore.QPoint(0, direction), QtCore.Qt.NoButton,
                QtCore.Qt.NoModifier, QtCore.Qt.ScrollUpdate, False)
            self.app.sendEvent(field, wheel)
            if direction > 0:
                self.assertLess(bar.value(), before)
            else:
                self.assertGreater(bar.value(), before)
            self.assertEqual(field.currentIndex() if isinstance(field, QtWidgets.QComboBox)
                             else field.value(), old)
        self.assertEqual(revision, w.worker.command_revision)

    def test_overview_uses_existing_freshness_and_never_fills_missing_wheels(self):
        import time
        w = self.window
        w.worker.status.disconnect(w.show_status)
        value = dict(w.last_status, raw_deg=[10.0] * 6, captured_at=time.monotonic(),
                     feedback_age_ms=1, joint_goal=dict(label="Weld start", raw_deg=[12.0] * 6),
                     telemetry=[dict(joint=i, age_ms=1, torque_feedback_nm=-2.3) for i in range(1, 7)],
                     chassis_feedback=dict(snapshot=dict(motors=[dict(motor_id=2, velocity_rpm=-1.5, current_a=3.2)])))
        w.show_status(value)
        self.assertEqual(w.motors.arm[0][1].text(), "10.0")
        self.assertEqual(w.motors.arm[0][2].text(), "12.0")
        self.assertEqual(w.motors.arm[5][3].text(), "-2.3")
        w.motors.arm_toggle.click()
        self.assertTrue(w.telemetry.isVisible())
        self.assertEqual(w.to_goal[0].text(), "A1   +2.0000°")
        self.assertTrue(w.residuals.isVisible())
        self.assertFalse(w.table.isVisible())
        self.assertEqual("W2", w.motors.wheels[0][0].text())
        self.assertEqual("-1.50", w.motors.wheels[0][1].text())
        self.assertEqual("—", w.motors.wheels[1][0].text())
        self.assertEqual("W2", w.wall_panel.table.item(0, 0).text())
        self.assertEqual("—", w.wall_panel.table.item(1, 0).text())
        self.assertEqual(w.wall_panel.table.item(0, 1).text(), "3.20")
        w.show_status(dict(value, captured_at=time.monotonic() - 1, chassis_feedback=None))
        self.assertIn("Cached", w.motors.arm_source.text())
        self.assertEqual(w.motors.arm[5][3].text(), "—")
        self.assertTrue(w.telemetry.isVisible())
        self.assertEqual("—", w.motors.wheels[0][1].text())

    def test_run_buttons_walk_through_checked_weave_without_scrolling(self):
        from test_weld_panel import WeldPanelTests
        w = self.window
        w.resize(1280, 720)
        steps = w.run_panel.steps

        def click(item):
            self.wait(lambda: item.isEnabled() and item.isVisible())
            self.assertEqual(w.console.verticalScrollBar().value(), 0)
            self.assertFalse(item.visibleRegion().isEmpty())
            QtTest.QTest.mouseClick(item, QtCore.Qt.LeftButton)

        click(w.wall_panel.buttons["combined"])
        self.wait(lambda: w.wall_panel.buttons["combined"].isChecked())
        self.assertFalse(self.c.arm.enabled or self.cell.snapshot()["connected"])
        self.assertEqual(steps["calculate"].property("tone"), "primary")
        click(steps["calculate"])
        self.wait(lambda: self.executor.future is not None and w.planning_progress.isVisible())
        self.assertFalse(steps["initial"].isEnabled())
        WeldPanelTests.finish_arm_plan(self)
        click(steps["initial"])
        self.wait(lambda: self.c.state == "ready" and "Connect" in w.next_action.text())
        self.assertFalse(self.cell.snapshot()["armed"] or steps["weld"].isEnabled())
        click(steps["welder_connect"])
        self.wait(lambda: steps["welder_arm"].isEnabled())
        self.assertEqual(steps["welder_arm"].property("tone"), "primary")
        self.assertFalse(self.cell.snapshot()["armed"] or steps["weld"].isEnabled())
        click(steps["welder_arm"])
        self.wait(lambda: steps["weld"].isEnabled())
        self.assertEqual(self.c.state, "ready")
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertEqual(self.cell.snapshot()["desired"][0], 2)
        self.assertEqual(w.welder_panel.words[0][0].text(), "0002")
        self.assertEqual(w.welder_panel.ready_signal.text(), "Requested")
        self.assertEqual(steps["weld"].property("tone"), "primary")
        click(steps["weld"])
        self.wait(lambda: self.c.state == "welding" and self.c.chassis.last_feed > 0)
        click(w.buttons["pause"])
        self.wait(lambda: self.c.state == "paused" and steps["calculate"].property("tone") == "primary")
        self.assertFalse(steps["weld"].isEnabled())
        self.assertTrue(self.c.arm_holding)
        self.assertEqual(self.c.chassis.last_feed, 0)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_crawl_replaces_weave_and_shows_manual_takeover(self):
        w = self.window
        panel = w.wall_panel
        self.wait(lambda: panel.buttons["crawl"].isEnabled())
        panel.buttons["crawl"].click()
        self.wait(lambda: panel.crawl.isVisible())
        self.assertTrue(panel.buttons["crawl"].isChecked())
        self.assertFalse(w.run_panel.sequence.isVisible())
        self.assertFalse(w.buttons["calculate"].isEnabled())
        self.assertEqual(self.c.chassis.last_feed, 0)
        QtTest.QTest.keyPress(w, QtCore.Qt.Key_W)
        self.wait(lambda: panel.key_labels["W"].property("tone") == "pressed")
        self.wait(lambda: self.c.chassis.last_feed > 0)
        QtTest.QTest.keyRelease(w, QtCore.Qt.Key_W)
        self.wait(lambda: not panel.key_labels["W"].property("tone") and self.c.chassis.last_feed == 0)
        panel.buttons["standby"].click()
        self.wait(lambda: panel.buttons["standby"].isChecked())
        self.assertFalse(panel.crawl.isVisible())
        self.assertFalse(self.c.arm.enabled or self.c.chassis_on)

    def test_ready_focus_loss_reverts_to_explicit_arm_step(self):
        self.connect()
        self.ready()
        self.arm()
        w = self.window
        self.wait(lambda: w.buttons["weld"].isEnabled())
        self.set_foreground(False)
        self.wait(lambda: "focus" in w.next_action.text().lower() and not w.buttons["weld"].isEnabled())
        self.set_foreground(True)
        self.wait(lambda: w.welder_panel.buttons["welder_arm"].property("tone") == "primary")
        self.assertFalse(w.buttons["weld"].isEnabled() or self.cell.snapshot()["armed"])
        self.assertTrue(self.c.arm_holding)

    def test_welder_fault_explains_reset_and_never_rearms(self):
        w = self.window
        self.connect()
        self.ready()
        self.arm()
        self.wait(lambda: w.buttons["weld"].isEnabled())
        w.console.jump_to(w.welder_panel)
        welder = w.welder_panel
        welder.failure.setCurrentIndex(welder.failure.findData("welder"))
        self.wait(lambda: "Welder stopped" in w.state_label.text())
        self.assertIn("reset", w.next_action.text())
        self.assertFalse(w.buttons["weld"].isEnabled())
        welder.failure.setCurrentIndex(0)
        self.wait(lambda: welder.connect_here.isEnabled())
        welder.connect_here.click()
        self.wait(lambda: self.cell.snapshot()["state"] == "disarmed")
        w.to_controls.click()
        self.assertFalse(w.buttons["weld"].isEnabled())
        self.assertFalse(self.cell.snapshot()["armed"])
        self.assertEqual(self.c.chassis.last_feed, 0)

    def test_arc_confirmation_starts_arm_and_auto_chassis_together(self):
        self.connect();self.ready();self.arm()
        self.assertEqual(self.c.chassis.last_feed,0)
        self.window.worker.send('weld')
        self.wait(lambda:self.cell.snapshot()['state']=='starting')
        self.assertEqual(self.c.state,'ready')
        self.assertEqual(self.c.chassis.last_feed,0)
        self.wait(lambda:self.c.state=='welding' and self.c.chassis.last_feed>0)
        self.assertEqual(self.wall.source,'auto')
        self.assertEqual(self.cell.snapshot()['desired'][0],3)

    def test_manual_override_keeps_weave_and_release_does_not_resume_feed(self):
        self.start()
        QtTest.QTest.keyPress(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.wall.source=='wasd')
        self.assertEqual(self.c.state,'welding')
        self.assertTrue(self.cell.snapshot()['motion_permitted'])
        QtTest.QTest.keyRelease(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.c.chassis.last_feed==0)
        self.assertEqual(self.wall.source,'wasd')
        self.window.worker.send('wall_resume')
        self.wait(lambda:self.wall.source=='auto' and self.c.chassis.last_feed>0)

    def test_arc_loss_invalidates_held_keys_and_reset_never_resumes(self):
        self.start()
        QtTest.QTest.keyPress(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.wall.source=='wasd')
        self.window.worker.send('welder_inject','arc')
        self.wait(lambda:self.c.state=='paused' and self.c.chassis.last_feed==0)
        self.assertFalse(self.wall.intent.read()[1])
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('welder_inject',None)
        self.window.worker.send('welder_connect')
        self.wait(lambda:self.cell.snapshot()['state']=='disarmed')
        QtTest.QTest.qWait(150)
        self.assertEqual(self.c.chassis.last_feed,0)
        self.assertNotEqual(self.c.state,'welding')

    def test_stage_change_cancels_pending_arc_start(self):
        self.connect();self.ready();self.arm()
        self.window.worker.send('weld')
        self.wait(lambda:self.cell.snapshot()['state']=='starting')
        self.window.worker.send('wall_stage','crawl')
        self.wait(lambda:self.wall.stage=='crawl')
        QtTest.QTest.qWait(180)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.assertNotEqual(self.c.state,'welding')
        self.assertEqual(self.c.chassis.last_feed,0)

    def test_services_blocked_while_crawling_and_hold_clears_welding(self):
        self.connect()
        self.window.worker.send('wall_stage','crawl')
        self.wait(lambda:self.wall.stage=='crawl')
        self.window.worker.send('wall_crawl')
        self.wait(lambda:self.c.chassis.last_feed>0)
        self.window.worker.send('welder_service','wire_forward')
        self.wait(lambda:'Blocked' in self.c.message)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('wall_hold')
        self.wait(lambda:self.c.chassis.last_feed==0)
        self.wait(lambda:self.cell.snapshot()['motion_allowed'])
        self.window.worker.send('welder_service','wire_forward')
        self.wait(lambda:self.cell.snapshot()['service']=='wire_forward')
        self.window.worker.send('welder_release')
        self.wait(lambda:self.cell.snapshot()['service'] is None)

    def test_pause_and_estop_clear_both_subsystems(self):
        self.start()
        self.window.worker.send('pause')
        self.wait(lambda:self.c.state=='paused' and self.c.chassis.last_feed==0)
        self.assertTrue(self.c.arm_holding)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('estop')
        self.wait(lambda:self.c.estopped)
        self.assertTrue(self.cell.snapshot()['estopped'])
        self.window.worker.send('reset')
        self.wait(lambda:not self.c.estopped)
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.c.arm.enabled)
        self.assertIsNone(self.c.plan)


class MainOptionsTests(unittest.TestCase):
    def options(self,*args):
        from controls.hardware.main_options import parse_main_options
        return parse_main_options(list(args),Path(__file__).resolve().parents[1])

    def test_primary_defaults_include_both_workflows(self):
        args=self.options()
        self.assertEqual((args.motion_mode,args.welder),('wall','simulated'))
        self.assertEqual(args.chassis_profile.name,'chassis_wall_test.yaml')
        self.assertFalse(args.execute)
        self.assertEqual(args.max_speed_deg_s,100)
        self.assertEqual(args.prep_seconds,10)

    def test_standard_motion_uses_same_required_recovery_preset(self):
        args=self.options('--motion-mode','standard','--profile','weld','--welder','off')
        self.assertEqual((args.max_speed_deg_s,args.prep_seconds),(100,10))
        self.assertEqual(args.chassis_profile.name,'chassis_four_motor_bench.yaml')

    def test_hardware_rejects_simulated_welder_and_keeps_explicit_gates(self):
        for argv in (['--execute'],['--execute','--arm'],
                     ['--execute','--arm','--supported','--welder','simulated']):
            with self.subTest(argv=argv),self.assertRaises(SystemExit):self.options(*argv)
        args=self.options('--execute','--arm','--supported')
        self.assertEqual(args.welder,'off')

    def test_archived_main2_flag_cannot_override_simulation_guard(self):
        args=self.options('--main-2','--welder','off')
        self.assertEqual(args.welder,'simulated')
        with self.assertRaises(SystemExit):self.options('--main-2','--execute','--arm','--supported')


if __name__=='__main__':unittest.main()
