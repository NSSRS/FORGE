"""Synthetic panel curves and fake register I/O; never connect to a welder."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from welding_machine import calibration_cli, ready_console
from welding_machine.linearization import LinearAxis, SetpointCalibration, fit_panel_log
from test_welder_ready_console import Clock
import test_welder_ready_console as ready_tests


def profile():
    # Deliberately synthetic non-1:1 curves, not machine calibration.
    return {'schema_version': 1, 'kind': 'panel_setpoint_affine',
            'setup_id': 'SYNTHETIC-TEST-ONLY', 'mode': 'dc', 'n08': 'cre', 'n11': 'on',
            'physical_output_calibration': False,
            'current_a': {'points': [[1000, 60], [3000, 160], [5000, 260]], 'tolerance': 0.1},
            'voltage_v': {'points': [[2000, 15], [4000, 25], [6000, 35]], 'tolerance': 0.01}}


def panel_log():
    events = [{'event': 'session_start', 'host': 'synthetic-test.invalid', 'unit': 255}]
    for r2, r3 in [(1000, 4000), (3000, 4000), (5000, 4000), (3000, 2000), (3000, 6000)]:
        events.append({'event': 'panel_sample', 'source': 'operator_panel_reading', 'E01': 0,
                       'command_words': [2, 0, r2, r3], 'mode': 0, 'n08': 'cre', 'n11': 'on',
                       'left_unit': 'A', 'right_unit': 'V', 'seconds_since_setpoint_verification': 2.0,
                       'panel_left': 0.05 * r2 + 10, 'panel_right': 0.005 * r3 + 5})
    return events


def fit_log(events, **kwargs):
    options = dict(setup_id='SYNTHETIC-TEST-ONLY', mode='dc', current_at_raw3=4000,
                   voltage_at_raw2=3000, current_tolerance=0.1, voltage_tolerance=0.01)
    options.update(kwargs)
    return fit_panel_log(events, **options)


class CurveTests(unittest.TestCase):
    def test_affine_inverse_separates_offset_and_channel_units(self):
        cal = SetpointCalibration.from_dict(profile())
        self.assertAlmostEqual(cal.current.intercept, 10)
        self.assertAlmostEqual(cal.voltage.intercept, 5)
        self.assertEqual(cal.convert('set', (200, 24)), ('pair', (3800, 3800)))
        self.assertEqual(cal.convert('amps', 60), ('raw2', 1000))
        self.assertEqual(cal.convert('volts', 35), ('raw3', 6000))
        self.assertFalse(cal.summary()['physical_output_calibration'])

    def test_rejects_extrapolation_nonfinite_and_boolean_values(self):
        cal = SetpointCalibration.from_dict(profile())
        for value in (59, 261, float('nan'), float('inf'), True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                cal.current.encode(value)
        for value in (11, 14, 36, 46):
            with self.assertRaises(ValueError):
                cal.voltage.encode(value)

    def test_rounding_is_deterministic(self):
        cal = SetpointCalibration.from_dict(profile())
        self.assertEqual(cal.current.encode(100.025), 1801)
        self.assertEqual(cal.voltage.encode(24.0025), 3801)

    def test_bad_curves_and_tolerances_are_rejected(self):
        bad = [([[0, 30], [65535, 500]], 1),
               ([[0, 30], [1000, 30], [2000, 100]], 1),
               ([[0, 200], [1000, 100], [2000, 30]], 1),
               ([[0, 30], [1000, 40], [2000, 300]], 1),
               ([[0, 30], [1, 100], [2, 170]], 1),
               ([[0, 30], [1000, 100], [65536, 200]], 1),
               ([[0, 10], [1000, 100], [2000, 200]], 1),
               ([[0, 30], [1000, 100], [2000, 170]], 0)]
        for points, tolerance in bad:
            with self.subTest(points=points, tolerance=tolerance), self.assertRaises(ValueError):
                LinearAxis.fit('current_a', points, tolerance)

    def test_load_recomputes_coefficients_and_checks_context(self):
        data = profile()
        data['current_a']['fit_report'] = {'slope': 999, 'intercept': -10000}
        cal = SetpointCalibration.from_dict(data)
        self.assertEqual(cal.current.encode(160), 3000)
        for context in [('other', 0, 'cre', 'on'), (cal.setup_id, 1, 'cre', 'on'),
                        (cal.setup_id, 0, 'spd', 'on'), (cal.setup_id, 0, 'cre', 'off')]:
            with self.assertRaises(ValueError):
                cal.require_context(*context)

    def test_panel_log_fits_with_explicit_fixed_other_channel(self):
        result = fit_log(panel_log())
        cal = SetpointCalibration.from_dict(result)
        self.assertEqual(cal.convert('set', (160, 25)), ('pair', (3000, 4000)))
        self.assertEqual(result['measurement']['current_at_raw3'], 4000)

    def test_log_rejects_feedback_unsettled_wrong_units_mode_arc_and_setup(self):
        for field, value in [('source', 'feedback'), ('seconds_since_setpoint_verification', None),
                             ('seconds_since_setpoint_verification', 0.5), ('left_unit', 'm/min'),
                             ('mode', 1), ('E01', 1), ('setup_id', 'another-machine'),
                             ('command_words', [3, 0, 1000, 4000])]:
            events = panel_log()
            events[1][field] = value
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                fit_log(events)

    def test_cross_coupling_rejected(self):
        events = panel_log()
        events[3]['panel_right'] = 27
        with self.assertRaisesRegex(ValueError, 'held channel'):
            fit_log(events)


class ConsoleTests(unittest.TestCase):
    def make(self, calibrated=True):
        device = ready_tests.SetpointTests.RegisterDevice(base=10)
        events, clock = [], Clock()
        cal = SetpointCalibration.from_dict(profile()) if calibrated else None
        owner = ready_console.ReadySession(device, events.append, control=10, clock=clock,
                                           fault_active_level=0, auto_clear_err31=False, startup_mode='dc',
                                           n08='cre', n11='on', calibration=cal,
                                           setup_id='SYNTHETIC-TEST-ONLY')
        owner.open()
        owner.tick()
        return owner, device, events, clock

    def test_pair_uses_single_fc16_preserves_other_words_and_verifies_echo(self):
        owner, device, events, clock = self.make()
        clock.advance()
        state = owner.tick('set 200 24')
        self.assertEqual(device.writes[-2:], [(10, [2]), (12, [3800, 3800])])
        self.assertEqual(device.words, [2, 3, 3800, 3800])
        self.assertTrue(state['setpoint_pending'])
        clock.advance()
        owner.tick()
        event = [e for e in events if e['event'] == 'setpoint_verified'][-1]
        self.assertFalse(event['panel_value_verified'])
        self.assertEqual(event['request']['conversion']['requested'], (200, 24))
        self.assertTrue(all(not words[0] & 1 for address, words in device.writes if address == 10))
        self.assertTrue(owner.close()['clear_readback'])

    def test_single_channel_and_restore(self):
        owner, device, _, clock = self.make()
        clock.advance()
        owner.tick('amps 100')
        self.assertEqual(device.writes[-1], (12, [1800]))
        clock.advance()
        owner.tick('volts 20')
        self.assertEqual(device.writes[-1], (13, [3000]))
        clock.advance()
        owner.tick('restore')
        self.assertEqual(device.writes[-1], (12, [0x1234, 0x5678]))
        owner.close()

    def test_no_calibration_invalid_and_out_of_range_commands_do_not_write_recipe(self):
        for calibrated, commands in [(False, ['amps 100', 'volts 20', 'set 100 20']),
                                     (True, ['amps 29', 'volts 50', 'set 100 50', 'amps nan', 'set 1',
                                             'amps 10 20', 'set inf 20', 'volts -1'])]:
            owner, device, events, clock = self.make(calibrated)
            for command in commands:
                clock.advance()
                owner.tick(command)
            self.assertFalse(any(address in (12, 13) for address, _ in device.writes))
            self.assertEqual(sum(e['event'] == 'command_rejected' for e in events), len(commands))
            owner.close()

    def test_service_and_fault_block_calibrated_requests(self):
        for kind in ('service', 'fault'):
            owner, device, events, clock = self.make()
            if kind == 'service':
                clock.advance()
                owner.tick('wire 2')
            else:
                device.status[0] = 0x1F60
            clock.advance()
            owner.tick('set 100 20')
            self.assertFalse(any(address in (12, 13) for address, _ in device.writes))
            self.assertTrue(any(e['event'] == 'command_rejected' for e in events))
            owner.close()

    def test_lost_pair_ack_is_not_retried_and_shutdown_clears(self):
        owner, device, _, clock = self.make()
        device.fail_recipe_ack = True
        clock.advance()
        with self.assertRaises(OSError):
            owner.tick('set 100 20')
        result = owner.close()
        self.assertEqual(sum(address == 12 for address, _ in device.writes), 1)
        self.assertTrue(result['clear_readback'])

    def test_calibration_context_rejected_before_any_io(self):
        device = ready_tests.SetpointTests.RegisterDevice()
        with self.assertRaises(ValueError):
            ready_console.ReadySession(device, lambda event: None,
                                        calibration=SetpointCalibration.from_dict(profile()),
                                        startup_mode='pulse', n08='cre', n11='on',
                                        setup_id='SYNTHETIC-TEST-ONLY')
        self.assertEqual(device.writes, [])


class CliTests(unittest.TestCase):
    def test_fit_preview_and_no_overwrite_without_network(self):
        with tempfile.TemporaryDirectory() as tmp:
            log, output = Path(tmp) / 'samples.jsonl', Path(tmp) / 'calibration.json'
            log.write_text(''.join(json.dumps(e) + '\n' for e in panel_log()))
            args = ['fit', '--log', str(log), '--output', str(output), '--setup-id', 'SYNTHETIC-TEST-ONLY',
                    '--mode', 'dc', '--current-at-raw3', '4000', '--voltage-at-raw2', '3000',
                    '--current-tolerance-a', '0.1', '--voltage-tolerance-v', '0.01']
            with patch('socket.socket', side_effect=AssertionError('Network forbidden')):
                with redirect_stdout(StringIO()):
                    self.assertEqual(calibration_cli.main(args), 0)
                original = output.read_bytes()
                with redirect_stderr(StringIO()):
                    self.assertEqual(calibration_cli.main(args), 2)
                self.assertEqual(output.read_bytes(), original)
                preview = StringIO()
                with redirect_stdout(preview):
                    self.assertEqual(calibration_cli.main(['preview', '--calibration', str(output),
                        '--setup-id', 'SYNTHETIC-TEST-ONLY', '--mode', 'dc',
                        '--current-a', '200', '--voltage-v', '24']), 0)
                self.assertEqual(json.loads(preview.getvalue())['register_2_3'], [3800, 3800])
                with redirect_stdout(StringIO()):
                    self.assertEqual(ready_console.main(['--host', 'synthetic-test.invalid', '--unit', '255',
                        '--control-address', '0', '--feedback-address', '0', '--startup-mode', 'dc',
                        '--n08', 'cre', '--n11', 'on', '--calibration', str(output),
                        '--setup-id', 'SYNTHETIC-TEST-ONLY']), 0)

    def test_missing_or_wrong_profile_rejected_before_connect(self):
        with patch('welding_machine.ready_console.WelderClient.tcp') as connect:
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                ready_console.main(['--host', 'synthetic-test.invalid', '--unit', '255',
                                    '--control-address', '0', '--feedback-address', '0',
                                    '--calibration', '/nonexistent/profile.json', '--execute'])
            connect.assert_not_called()


if __name__ == '__main__':
    unittest.main()
