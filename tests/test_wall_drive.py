"""Wall profile and acceleration policy checks; no physical transport."""
import source_paths
from copy import deepcopy
from contextlib import redirect_stdout, redirect_stderr
import io
from pathlib import Path
import tempfile
import unittest

import yaml

from motors.current_limits import resolve_current_limits, current_trip_a
from motors.torque_limits import torque_to_current_a, estimated_torque_nm, resolve_drive_limits
from motor_control.rpm_ramp import RpmRamp
from motor_control.wall_profile import prepare, main

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / 'src/bringup/config/chassis_wall_test.yaml'


class WallDriveTests(unittest.TestCase):
    def test_nm_endpoints_and_intermediate_choices_use_measured_curve(self):
        for torque, amps in [(12., 6.6), (14., 8.), (16., 9.1), (18., 10.1), (20., 11.7)]:
            with self.subTest(torque=torque):
                self.assertEqual(torque_to_current_a(torque), amps)
                self.assertLessEqual(estimated_torque_nm(amps), torque)
                self.assertAlmostEqual(estimated_torque_nm(-amps), -estimated_torque_nm(amps))
        self.assertIsNone(estimated_torque_nm(100.))
        self.assertIsNone(estimated_torque_nm(None))
        limits = resolve_drive_limits([1, 2, 3, 4], dict(
            limit_units='torque_nm', motor_model='EC-A4310-P2-36', max_torque_nm=12.))
        feedback = limits.estimated_feedback_nm({'motors': [
            {'motor_id': 1, 'current_a': -6.6}, {'motor_id': 2, 'current_a': None},
            {'motor_id': 3, 'current_a': 100.}, {'motor_id': 4, 'current_a': 0.}]})
        self.assertAlmostEqual(feedback[1], -11.7)
        self.assertEqual([feedback[i] for i in (2, 3, 4)], [None, None, 0.])
        last = 0.
        for step in range(801):
            torque = 12 + step / 100
            amps = torque_to_current_a(torque)
            self.assertGreaterEqual(amps, last)
            self.assertLessEqual(estimated_torque_nm(amps), torque + 1e-9)
            last = amps

    def test_nm_rejects_out_of_range_unknown_model_mixed_units_and_high_speed(self):
        for value in [0, 11.9, 20.1, float('nan'), float('inf'), True]:
            with self.subTest(value=value), self.assertRaises(ValueError):
                torque_to_current_a(value)
        base = dict(limit_units='torque_nm', motor_model='EC-A4310-P2-36', max_torque_nm=12.)
        for change in [dict(motor_model='unknown'), dict(max_current_a=2.),
                       dict(max_velocity_rpm=6.), dict(torque_limits_nm=[12.]*4),
                       dict(torque_limit_motor_ids=[1, 2, 3, 3], torque_limits_nm=[12.]*4),
                       dict(limit_units='current_a')]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                resolve_drive_limits([1, 2, 3, 4], dict(base, **change))

    def test_id_mapping_is_complete_order_independent_and_scalar_compatible(self):
        self.assertEqual(resolve_current_limits([1, 2, 3, 4], 2), dict.fromkeys(range(1, 5), 2.))
        caps = resolve_current_limits([4, 2, 1, 3], 10.7, [1, 2, 3, 4], [10.7, 7.8, 8.5, 6.])
        self.assertEqual(list(caps), [4, 2, 1, 3])
        self.assertEqual(caps[1], 10.7)
        self.assertEqual(caps[4], 6.)
        self.assertEqual(current_trip_a(10.7), 13.375)

    def test_bad_current_maps_rejected_before_transport(self):
        for ids, amps in [([1, 2, 3], [2.]*3), ([1, 2, 3, 3], [2.]*4),
                          ([True, 2, 3, 4], [2.]*4), ([1, 2, 3, 5], [2.]*4),
                          (None, [2.]*4), ([1, 2, 3, 4], None)]:
            with self.subTest(ids=ids, amps=amps), self.assertRaises(ValueError):
                resolve_current_limits([1, 2, 3, 4], 10.7, ids, amps)
        for amp in [0, -.1, float('nan'), float('inf'), True, 10.71, 10.8]:
            with self.subTest(amp=amp), self.assertRaises(ValueError):
                resolve_current_limits([1, 2, 3, 4], 10.7, [1, 2, 3, 4], [amp, 2., 2., 2.])

    def test_ramp_is_bounded_under_jitter_reversal_and_long_gap(self):
        ramp = RpmRamp(1.5)
        self.assertEqual(ramp.step([5., 5., -5., -5.], 0.), [0.] * 4)
        prior, now = [0.] * 4, 0.
        for dt in [.02, .035, .005, .1] * 20:
            now += dt
            target = [5., 5., -5., -5.] if now < 1 else [-5., -5., 5., 5.]
            actual = ramp.step(target, now)
            self.assertLessEqual(max(abs(a-b) for a, b in zip(actual, prior)), 1.5 * min(dt, .04) + 1e-10)
            self.assertAlmostEqual(actual[0], -actual[2])
            prior = actual
        self.assertEqual(ramp.step([0.] * 4, now), [0.] * 4)
        ramp.reset()
        self.assertEqual(ramp.step([5.] * 4, now + 10), [0.] * 4)
        self.assertEqual(RpmRamp(0).step([5.] * 4, now), [5.] * 4)

    def test_profiles_preserve_routing_and_cannot_silently_enable_hardware(self):
        original = yaml.safe_load(TEMPLATE.read_text())
        before = deepcopy(original)
        result, report = prepare(original, 20., {2: 14., 4: 16.}, 12, 'trial.jsonl')
        p = result['motor_driver']['ros__parameters']
        self.assertEqual(original, before)
        self.assertEqual(p['torque_limits_nm'], [20., 14., 20., 16.])
        self.assertFalse(any('current' in key for key in p))
        self.assertFalse(any('current' in key for key in report))
        self.assertEqual(p['motor_slots'], [0, 1, 3, 4])
        self.assertEqual(p['wheel_directions'], [1., 1., -1., -1.])
        self.assertTrue(p['simulate'])
        self.assertFalse(p['execute'])
        self.assertFalse(p['mapping_confirmed'])
        self.assertEqual(p['max_velocity_rpm'], 5.)
        self.assertEqual(report['torque_limits_nm'][1], 20.)
        self.assertLessEqual(report['effective_torque_limits_nm'][1], 20.)
        self.assertGreater(report['estimated_feedback_trip_nm'][1], 20.)
        self.assertEqual(result['keyboard_teleop']['ros__parameters']['speed_m_s'], .012)
        reordered = deepcopy(original)
        rp = reordered['motor_driver']['ros__parameters']
        rp['motor_ids'] = [4, 2, 1, 3]
        with self.assertRaises(ValueError):
            prepare(reordered, 20., {}, 12, 'trial.jsonl')
        rp['motor_slots'] = [4, 1, 0, 3]
        reordered, _ = prepare(reordered, 20., {4: 12.}, 12, 'trial.jsonl')
        self.assertEqual(reordered['motor_driver']['ros__parameters']['torque_limits_nm'], [12., 20., 20., 20.])

    def test_profile_rejects_invalid_limits_speeds_or_missing_motors(self):
        original = yaml.safe_load(TEMPLATE.read_text())
        for cap, override, speed in [(20.1, {}, 3), (20., {5: 12}, 3),
                                     (12., {2: 14.}, 3), (20., {}, 30),
                                     (20., {}, float('nan')), (20., {}, 0)]:
            with self.subTest(cap=cap, override=override, speed=speed), self.assertRaises(ValueError):
                prepare(original, cap, override, speed, 'trial.jsonl')
        original['motor_driver']['ros__parameters']['bench_omit_motor_id'] = 4
        with self.assertRaises(ValueError):
            prepare(original, 12., {}, 3, 'trial.jsonl')

    def test_profile_command_preserves_existing_run_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'run.yaml'
            args = ['--output', str(path)]
            with redirect_stdout(io.StringIO()):
                self.assertEqual(main(args, default_template=TEMPLATE), 0)
            content = path.read_bytes()
            config = yaml.safe_load(content)['motor_driver']['ros__parameters']
            self.assertEqual(config['max_torque_nm'], 12.)
            self.assertEqual(config['torque_limits_nm'], [12.]*4)
            with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                main(args, default_template=TEMPLATE)
            self.assertEqual(path.read_bytes(), content)
