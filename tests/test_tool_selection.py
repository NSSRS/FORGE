"""Cached-state gun selection must not switch a live controller or transport."""
import os
import time
import unittest
from dataclasses import dataclass
from unittest.mock import patch

import source_paths
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5 import QtCore, QtWidgets
from controls.tools import selection


@dataclass(frozen=True)
class Profile:
    id: str
    label: str
    description: str

    def metadata(self):
        return dict(mass_kg=1.75, mass_source='Operator physical measurement on 2026-12-07',
                    wire_tip_d6_m=[-.00005, -.000530410989, -.223164003944])


PROFILES = (Profile('apw503_water', 'APW503 water cooled', 'Original gun'),
            Profile('apg35f_air', 'APG35F air cooled', 'Corrected D6 mount'))


def quiet_status(**changes):
    status = dict(state='idle', arm_on=False, chassis_on=False, holding=False,
                  pending=False, command_revision=0, captured_at=time.monotonic(), feed_m_s=0)
    status.update(changes)
    return status


class Worker(QtCore.QObject):
    status = QtCore.pyqtSignal(object)
    command_revision = 0


class Window(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.worker = Worker(self)
        self.arm = QtWidgets.QCheckBox(self)
        self.chassis = QtWidgets.QCheckBox(self)
        self.closing = False
        self.close_requests = 0
        self.layout = QtWidgets.QVBoxLayout(self)
        self.gun_selector = selection.add_gun_selector(self, self.layout)

    def closeEvent(self, event):
        # The real panel waits for its existing owner here. No fake teardown
        # or process launch is used to make a tool selection pass.
        self.close_requests += 1
        self.closing = True
        event.ignore()


class GunSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        selection.consume_pending_tool()
        self.patches = [
            patch.object(selection, 'current_tool_id', return_value='apw503_water'),
            patch.object(selection, 'list_profiles', return_value=PROFILES),
            patch.object(selection, 'get_profile', side_effect=lambda key: next(p for p in PROFILES if p.id == key)),
        ]
        for item in self.patches:
            item.start()
        self.window = Window()
        self.selector = self.window.gun_selector

    def tearDown(self):
        self.selector.timer.stop()
        self.window.deleteLater()
        self.app.processEvents()
        selection.consume_pending_tool()
        for item in reversed(self.patches):
            item.stop()

    def choose(self, index):
        self.selector.combo.setCurrentIndex(index)
        self.selector.combo.activated.emit(index)

    def test_dropdown_lists_both_tools_but_starts_locked(self):
        self.assertEqual([self.selector.combo.itemData(i) for i in range(2)],
                         ['apw503_water', 'apg35f_air'])
        self.assertFalse(self.selector.combo.isEnabled())
        self.assertIn('-223.164', self.selector.details.text())
        self.assertEqual(self.window.close_requests, 0)

    def test_disabled_owner_allows_orderly_close_without_live_profile_mutation(self):
        self.window.worker.status.emit(quiet_status())
        self.assertTrue(self.selector.combo.isEnabled())
        self.choose(1)
        self.assertEqual(self.window.close_requests, 1)
        self.assertTrue(self.window.closing)
        self.assertEqual(self.selector.active_id, 'apw503_water')
        self.assertFalse(self.selector.combo.isEnabled())
        self.assertEqual(selection.consume_pending_tool(), 'apg35f_air')
        self.assertIsNone(selection.consume_pending_tool())

    def test_outputs_hold_planning_and_motion_cannot_switch(self):
        for change in (dict(arm_on=True), dict(chassis_on=True), dict(holding=True),
                       dict(pending=True), dict(state='welding'), dict(state='resetting'),
                       dict(state='fault'), dict(feed_m_s=.012)):
            with self.subTest(change=change):
                self.window.worker.status.emit(quiet_status(**change))
                self.assertFalse(self.selector.combo.isEnabled())
                self.choose(1)
                self.assertEqual(self.selector.combo.currentData(), 'apw503_water')
                self.assertEqual(self.window.close_requests, 0)
                self.assertIsNone(selection.consume_pending_tool())

    def test_queued_command_and_unacknowledged_output_selection_lock_dropdown(self):
        self.window.worker.status.emit(quiet_status())
        self.window.worker.command_revision = 1
        self.selector.refresh()
        self.assertFalse(self.selector.combo.isEnabled())
        self.choose(1)
        self.assertEqual(self.window.close_requests, 0)
        self.window.worker.status.emit(quiet_status(command_revision=1))
        self.assertTrue(self.selector.combo.isEnabled())
        self.window.arm.setChecked(True)
        self.selector.refresh()
        self.assertFalse(self.selector.combo.isEnabled())
        self.choose(1)
        self.assertEqual(self.window.close_requests, 0)

    def test_stale_missing_or_nonfinite_state_never_enables_switch(self):
        self.assertFalse(selection.switch_allowed(None))
        for changes in (dict(captured_at=time.monotonic()-1), dict(captured_at=float('nan')),
                        dict(feed_m_s=None), dict(feed_m_s=float('nan')), dict(holding=None)):
            with self.subTest(changes=changes):
                self.assertFalse(selection.switch_allowed(quiet_status(**changes)))
        self.assertFalse(selection.switch_allowed(quiet_status(), closing=True))
        self.assertFalse(selection.switch_allowed(quiet_status(), outputs_selected=True))

    def test_demo_summary_shows_selected_seam_and_separate_standby(self):
        metadata = dict(demo=dict(seam_xy_m=[-.460, 0]),
                        initial_pose_file='arm_initial_demo.json')
        with patch.object(Profile, 'metadata', return_value=metadata):
            summary = selection.profile_summary(PROFILES[1])
        self.assertIn('Demo floor seam: X -460, Y 0 mm', summary)
        self.assertIn('Separate air-cooled standby', summary)
        with patch.object(Profile, 'metadata', return_value={}):
            water_summary = selection.profile_summary(PROFILES[0])
        self.assertNotIn('Demo floor seam', water_summary)
        self.assertNotIn('Separate air-cooled standby', water_summary)

    def test_selection_of_current_gun_never_closes_session(self):
        self.window.worker.status.emit(quiet_status())
        self.selector.request_change(0)
        self.assertEqual(self.window.close_requests, 0)
        self.assertIsNone(selection.consume_pending_tool())

    def test_programmatic_index_change_does_not_restart_session(self):
        self.window.worker.status.emit(quiet_status())
        self.selector.combo.setCurrentIndex(1)
        self.assertEqual(self.window.close_requests, 0)
        self.assertIsNone(selection.consume_pending_tool())



class AirSimulatedStartTests(unittest.TestCase):
    """Exercise the actual owner branch with the existing fake-panel fixture."""
    @classmethod
    def setUpClass(cls):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.setUpClass()

    def check_start(self, tool_id, *, demo=False, explicit=None, execute=False):
        from pathlib import Path
        from types import SimpleNamespace
        from test_weld_panel import WeldPanelTests, ROOT
        from controls.hardware import weld_app, weld_ports
        from controls.hardware.weld_control import WeldController
        from controls.controller.weld_plan import Settings
        from controls.tools import context

        fixture = WeldPanelTests('test_switches_are_independent_and_start_off')
        fixture.setUp()
        try:
            fixture.window.close()
            fixture.wait(lambda: not fixture.window.worker.isRunning())
            mapped = list(fixture.mapping.simulation_pose().values())
            selected = list(mapped)
            selected[0] += 0.25
            measured = list(mapped)
            measured[0] -= 0.25
            fake_hardware = weld_ports.SimulatedArm(measured)
            args = SimpleNamespace(
                arm=True, chassis=False, execute=execute, no_preview=True,
                port='fake-only', mapping_confirmed=False,
                arm_profile=ROOT / 'src/robot_description/config/arm_rig_a1_a6.json',
                journal_path=Path(fixture.evidence.name) / 'selected-start.jsonl',
                start_raw_deg=explicit, demo_initial=demo,
            )
            original_simulated_arm = weld_ports.SimulatedArm
            with patch.object(context, 'current_tool_id', return_value=tool_id), \
                    patch.object(weld_app, 'controller_class', return_value=WeldController), \
                    patch.object(weld_ports, 'SimulatedArm', wraps=original_simulated_arm) as simulated, \
                    patch.object(weld_ports, 'ArmOwner', return_value=fake_hardware) as hardware:
                fixture.window = weld_app.make_window(
                    args, fixture.mapping, selected, Settings(cycles=1), ROOT)
                fixture.window.show()
                fixture.wait(lambda: fixture.window.worker.controller is not None)
                if execute:
                    simulated.assert_not_called()
                    hardware.assert_called_once()
                    self.assertIs(fixture.window.worker.controller.arm, fake_hardware)
                    self.assertFalse(fake_hardware.enabled or fake_hardware.commands)
                else:
                    hardware.assert_not_called()
                    expected = explicit if explicit is not None else (
                        selected if tool_id == 'apg35f_air' and not demo else mapped)
                    self.assertEqual(simulated.call_args.args[0], expected)
                    self.assertFalse(fixture.window.worker.controller.arm.enabled)
        finally:
            fixture.tearDown()

    def test_air_default_simulated_start_uses_selected_standby(self):
        self.check_start('apg35f_air')

    def test_air_explicit_demo_initial_retains_mapping_pose(self):
        self.check_start('apg35f_air', demo=True)

    def test_air_explicit_report_start_wins_over_selected_standby(self):
        self.check_start('apg35f_air', explicit=[0, -50, 100, 173, 0, 64])

    def test_water_default_simulated_start_stays_unchanged(self):
        self.check_start('apw503_water')

    def test_hardware_uses_owner_feedback_and_never_simulated_standby(self):
        self.check_start('apg35f_air', execute=True)


class ToolTrackingPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.setUpClass()

    def tracker_report(self, tool_id):
        from test_weld_panel import WeldPanelTests
        from controls.tools import tracking
        fixture = WeldPanelTests('test_switches_are_independent_and_start_off')
        with patch.object(tracking, 'current_tool_id', return_value=tool_id):
            fixture.setUp()
            try:
                fixture.window.close()
                fixture.wait(lambda: not fixture.window.worker.isRunning())
                return fixture.window.worker.report['tracker']
            finally:
                fixture.tearDown()

    def test_air_panel_reports_zero_initial_lead_and_own_unmeasured_source(self):
        report = self.tracker_report('apg35f_air')
        self.assertEqual(tuple(report['lead_time_s']), (0.0,) * 6)
        self.assertEqual(report['welding_gun_id'], 'apg35f_air')
        self.assertNotEqual(report['initial_estimate_source'], 'weld-1794907065402842317.jsonl')
        self.assertIn('unmeasured', report['initial_estimate_source'].lower())
        self.assertFalse(report['hardware_qualified'])

    def test_water_panel_tracking_report_retains_exact_legacy_defaults(self):
        from controls.controller.tracking import TrackingSettings
        self.assertEqual(self.tracker_report('apw503_water'), TrackingSettings().document())

    def test_air_report_keeps_startup_identity_if_profile_changes_before_save(self):
        from pathlib import Path
        import io,json,tempfile
        from contextlib import redirect_stdout
        from controls.hardware import weld_app
        from controls.tools import context
        identity = dict(id='apg35f_air', profile_fingerprint='startup-profile', scene_fingerprint='startup-scene')
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(context, 'current_tool_id', return_value='apg35f_air'), \
                patch.object(weld_app, 'selected_tool_identity', side_effect=[identity, RuntimeError('profile changed')]) as query, \
                patch.object(weld_app, 'audit', return_value=dict(initial_issues=[], speed_report=dict(within_limits=True))), \
                redirect_stdout(io.StringIO()):
            output = Path(directory) / 'session.json'
            self.assertEqual(weld_app.main(['--audit', '--output', str(output)]), 0)
            self.assertEqual(json.loads(output.read_text())['welding_gun'], identity)
            query.assert_called_once()


class AirResponseCliTests(unittest.TestCase):
    def test_abbreviated_response_option_is_rejected_before_files_or_hardware(self):
        import io
        from pathlib import Path
        from contextlib import redirect_stderr
        from controls.hardware import weld_app, weld_ports
        from controls.tools import context
        for option in (['--weld-response', 'water-v7.json'],
                       ['--weld-response=water-v7.json']):
            with self.subTest(option=option), \
                    patch.object(context, 'current_tool_id', return_value='apg35f_air'), \
                    patch.object(Path, 'read_text', side_effect=AssertionError('Must reject before reading model or profile files')), \
                    patch.object(weld_ports, 'ArmOwner') as arm_owner, \
                    patch.object(weld_ports, 'ChassisOwner') as chassis_owner, \
                    patch.object(weld_app, 'make_window') as panel, \
                    patch.object(weld_app, 'selected_tool_identity') as identity, \
                    redirect_stderr(io.StringIO()) as errors:
                with self.assertRaises(SystemExit) as stopped:
                    weld_app.main(['--execute', '--arm', '--supported', *option])
                self.assertEqual(stopped.exception.code, 2)
                self.assertIn('APG35F has no measured response profile', errors.getvalue())
                arm_owner.assert_not_called()
                chassis_owner.assert_not_called()
                panel.assert_not_called()
                identity.assert_not_called()

if __name__ == '__main__':
    unittest.main()
