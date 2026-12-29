"""Recover Main 3 session storage before creating motion owners; no hardware."""
import source_paths
from contextlib import redirect_stdout
import errno
import io
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5 import QtWidgets, QtTest, QtCore
from controls.hardware import main_app
from controls.hardware.weld_plan import Settings
from controls.hardware.weld_recording import SessionJournal
from controls.tools import runtime
from controls.tools.session_paths import main_output_path
from motors.arm_calibration import CalibrationMap
from test_weld_panel import Executor

ROOT = Path(__file__).resolve().parents[1]


class MainSessionPathTests(unittest.TestCase):
    def test_user_state_paths_are_unique_and_do_not_create_directories(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"XDG_STATE_HOME": directory}):
            first = main_output_path(tool_id="apg35f_air")
            second = main_output_path(tool_id="apg35f_air")
            self.assertTrue(first.is_relative_to(Path(directory)/"forge/main3/apg35f_air/sessions"))
            self.assertNotEqual(first, second)
            self.assertFalse(first.parent.exists())

    def test_relative_xdg_is_ignored_and_selected_folder_is_respected(self):
        with patch.dict(os.environ, {"XDG_STATE_HOME": "relative-state"}), patch.object(Path, "home", return_value=Path("/test-user")):
            self.assertTrue(main_output_path(tool_id="apg35f_air").is_relative_to(Path("/test-user/.local/state/forge/main3")))
        with tempfile.TemporaryDirectory() as directory:
            path = main_output_path(tool_id="apw503_water", directory=directory)
            self.assertTrue(path.is_relative_to(Path(directory)/"main3/apw503_water"))

    def test_runtime_uses_user_storage_for_both_tools_and_keeps_explicit_output(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"XDG_STATE_HOME": directory}), \
                patch.object(runtime, "configure"), patch.object(runtime.importlib, "import_module") as imports:
            for tool in ("apg35f_air", "apw503_water"):
                with self.subTest(tool=tool):
                    runtime._run_selected("controls.hardware.main_app", ["--motion-mode", "standard", "--welder", "simulated", "--simulate", "--gun", tool, "--initial-pose", "/initial.json"])
                    args = imports.return_value.main.call_args.args[0]
                    output = Path(args[args.index("--output")+1])
                    self.assertTrue(output.is_relative_to(Path(directory)/"forge/main3"/tool))
            runtime._run_selected("controls.hardware.main_app", ["--motion-mode", "standard", "--welder", "simulated", "--simulate", "--gun", "apg35f_air", "--initial-pose", "/initial.json", "--output", "/explicit/session.json"])
            args = imports.return_value.main.call_args.args[0]
            self.assertEqual(args[args.index("--output")+1], "/explicit/session.json")

    def test_final_report_uses_recovered_path(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(main_app, "make_window") as window, \
                patch("PyQt5.QtWidgets.QApplication") as app, redirect_stdout(io.StringIO()):
            blocked = Path(directory)/"blocked/session.json"
            recovered = Path(directory)/"recovered/session.json"
            def factory(args, *_):
                args.output = recovered
                args.journal_path = recovered.with_suffix(".jsonl")
                result = Mock()
                result.worker.report = {"simulated": True, "storage_recovery": [{"event": "storage_recovered"}]}
                result.worker.failed = False
                return result
            window.side_effect = factory
            app.instance.return_value = app.return_value
            self.assertEqual(main_app.main(["--motion-mode", "standard", "--welder", "simulated", "--simulate", "--output", str(blocked)]), 0)
            self.assertFalse(blocked.exists())
            self.assertTrue(json.loads(recovered.read_text())["simulated"])


class MainStorageRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.base = Path(self.temp.name)
        self.blocked = self.base/"unwritable"
        self.default_state = self.base/"user-state"
        self.deny_default = False
        self.allow_original = False
        self.initial_errno = errno.EACCES
        self.entered = self.release = None
        self.window = None
        self.patches = []
        def start(p):
            self.patches.append(p)
            return p.start()
        start(patch.dict(os.environ, {"XDG_STATE_HOME": str(self.default_state)}))
        start(patch.object(main_app, "ProcessPoolExecutor", return_value=Executor()))
        self.safety = start(patch.object(main_app, "SafetyLink"))
        self.safety.return_value.start.return_value = True
        self.safety.return_value.error = None
        self.safety.return_value.reconnect.side_effect = lambda: self.safety.call_args.args[1]()
        self.geometry = start(patch.object(main_app, "WeldGeometry"))
        self.journals = start(patch.object(main_app, "SessionJournal", side_effect=self.open_journal))

    def open_journal(self, path):
        path = Path(path)
        if not self.allow_original and path.is_relative_to(self.blocked):
            raise OSError(self.initial_errno, os.strerror(self.initial_errno), str(path.parent))
        if self.deny_default and path.is_relative_to(self.default_state):
            raise PermissionError(errno.EACCES, "User log directory is also unwritable", str(path.parent))
        if self.entered is not None:
            self.entered.set()
            if not self.release.wait(2):
                raise TimeoutError("Test did not release journal initialization")
        return SessionJournal(path)

    def open_window(self, *, main2=True):
        self.args = SimpleNamespace(
            motion_mode="standard", welder="simulated" if main2 else "off", arm=True, chassis=True, execute=False, no_preview=True,
            port="no-hardware", mapping_confirmed=False,
            arm_profile=ROOT/"src/robot_description/config/arm_rig_a1_a6.json",
            chassis_profile=ROOT/"src/bringup/config/chassis_four_motor_bench.yaml",
            output=self.blocked/"session.json", journal_path=self.blocked/"session.jsonl",
        )
        mapping = CalibrationMap(json.loads((ROOT/"src/robot_description/config/arm_calibration_measured.json").read_text()))
        self.window = main_app.make_window(self.args, mapping, list(mapping.simulation_pose().values()), Settings(), ROOT)
        self.window.show()
        self.wait(lambda: self.window.last_state == "fault")
        self.worker = self.window.worker

    def wait(self, predicate, seconds=3):
        end = time.monotonic()+seconds
        while time.monotonic() < end and not predicate():
            QtTest.QTest.qWait(10)
        self.assertTrue(predicate(), self.window.state_label.text() if self.window else "No window")

    def retry(self):
        self.wait(lambda: self.window.buttons["reset"].isEnabled())
        QtTest.QTest.keyClick(self.window, QtCore.Qt.Key_R)

    def assert_disarmed(self):
        self.wait(lambda: self.worker.controller is not None and self.window.last_state == "idle")
        c = self.worker.controller
        self.assertFalse(c.arm_on or c.chassis_on or c.arm_holding or c.arm.enabled)
        self.assertEqual(c.chassis.last_feed, 0)
        self.assertIsNone(c.plan)
        self.assertFalse(self.worker.welder.snapshot()["armed"])
        self.assertEqual(self.worker.welder.snapshot()["desired"][0], 0)

    def close_window(self):
        if self.window is not None:
            self.window.close()
            self.wait(lambda: not self.window.worker.isRunning())
            self.window.close()

    def tearDown(self):
        if self.release is not None:
            self.release.set()
        self.close_window()
        for p in reversed(self.patches):
            p.stop()
        self.temp.cleanup()

    def test_permission_failure_stays_recoverable_and_r_starts_disarmed(self):
        self.open_window()
        self.assertIsNone(self.worker.controller)
        self.assertTrue(self.worker.isRunning())
        self.assertIn("Session storage unavailable", self.window.state_label.text())
        self.assertTrue(self.window.storage_controls.isVisible())
        self.assertIn("Recover session", self.window.buttons["reset"].text())
        self.worker.send("select", True, True)
        self.worker.send("weld")
        self.worker.send("welder_connect")
        self.retry()
        self.assert_disarmed()
        self.assertTrue(self.worker.journal.path.is_relative_to(self.default_state))
        self.assertIsNone(self.worker.storage_fault)
        self.assertIn("Permission denied", self.window.first_fault["message"])
        self.assertFalse(self.window.storage_controls.isVisible())
        self.close_window()
        self.assertFalse(self.worker.failed)
        self.assertIsNone(self.worker.report["fault"])
        self.assertTrue(any(e["event"] == "storage_recovered" for e in self.worker.report["storage_recovery"]))
        rows = [json.loads(line) for line in self.worker.journal.path.read_text().splitlines()]
        self.assertTrue(any(r.get("kind") == "session_storage" and r.get("errno") == errno.EACCES for r in rows))

    def test_failed_retry_stays_blocked_until_another_folder_is_selected(self):
        self.deny_default = True
        self.open_window()
        self.retry()
        self.wait(lambda: len([e for e in self.worker.storage_history if e["event"] == "storage_failed"]) == 2)
        self.wait(lambda: self.window.storage_folder_button.isEnabled())
        self.assertIsNone(self.worker.controller)
        self.assertTrue(self.worker.isRunning())
        selected = self.base/"different-disk"
        with patch.object(QtWidgets.QFileDialog, "getExistingDirectory", return_value=str(selected)):
            self.window.storage_folder_button.click()
        self.assert_disarmed()
        self.assertTrue(self.worker.journal.path.is_relative_to(selected/"main3"))

    def test_new_estop_interrupts_inflight_storage_recovery(self):
        self.open_window()
        self.entered, self.release = threading.Event(), threading.Event()
        self.retry()
        self.wait(self.entered.is_set)
        self.worker.send("estop")
        self.release.set()
        self.wait(lambda: self.window.last_state == "estopped" and self.window.buttons["reset"].isEnabled())
        self.assertIsNone(self.worker.controller)
        self.assertTrue(self.worker.estop_gate.is_set())
        self.retry()
        self.assert_disarmed()
        self.assertFalse(self.worker.estop_gate.is_set())

    def test_close_while_waiting_for_storage_does_not_hang_or_create_owners(self):
        self.open_window()
        self.close_window()
        self.assertIsNone(self.worker.controller)
        self.assertTrue(self.worker.failed)
        self.assertIn("not recovered", self.worker.report["fault"])

    def test_close_during_retry_does_not_construct_owners(self):
        self.open_window()
        self.entered, self.release = threading.Event(), threading.Event()
        self.retry()
        self.wait(self.entered.is_set)
        self.window.close()
        self.release.set()
        self.wait(lambda: not self.worker.isRunning())
        self.assertIsNone(self.worker.controller)

    def test_existing_report_is_preserved_when_recovering_to_fresh_session(self):
        self.blocked.mkdir()
        report = self.blocked/"session.json"
        report.write_text('{"existing_evidence": true}')
        self.open_window()
        self.assertIn("Existing report is protected", self.worker.storage_fault)
        self.retry()
        self.assert_disarmed()
        self.assertEqual(report.read_text(), '{"existing_evidence": true}')
        self.assertNotEqual(self.args.output, report)

    def test_readonly_or_full_storage_can_recover_to_fresh_user_session(self):
        for code in (errno.EROFS, errno.ENOSPC):
            with self.subTest(errno=code):
                self.initial_errno = code
                self.open_window()
                self.retry()
                self.assert_disarmed()
                self.close_window()

    def test_motion_only_mode_also_recovers_before_creating_owners(self):
        self.open_window(main2=False)
        self.assertIsNone(self.worker.controller)
        self.assertTrue(self.worker.isRunning())
        self.retry()
        self.wait(lambda: self.worker.controller is not None)
        self.assertIsNone(self.worker.welder)
        self.assertFalse(self.worker.controller.arm_on or self.worker.controller.chassis_on)


if __name__ == "__main__":
    unittest.main()
