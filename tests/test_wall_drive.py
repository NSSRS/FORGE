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
from motor_control.rpm_ramp import RpmRamp
from motor_control.wall_profile import prepare, main

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / 'src/bringup/config/chassis_wall_test_125_candidate.yaml'


class WallDriveTests(unittest.TestCase):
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
        result, report = prepare(original, 10.7, {2: 7.8, 4: 8.5}, 12, 'trial.jsonl')
        p = result['motor_driver']['ros__parameters']
        self.assertEqual(original, before)
        self.assertEqual(p['current_limits_a'], [10.7, 7.8, 10.7, 8.5])
        self.assertEqual(p['motor_slots'], [0, 1, 3, 4])
        self.assertEqual(p['wheel_directions'], [1., 1., -1., -1.])
        self.assertTrue(p['simulate'])
        self.assertFalse(p['execute'])
        self.assertFalse(p['mapping_confirmed'])
        self.assertEqual(p['max_velocity_rpm'], 5.)
        self.assertEqual(report['current_trips_a'][1], 13.375)
        self.assertEqual(result['keyboard_teleop']['ros__parameters']['speed_m_s'], .012)

    def test_profile_rejects_invalid_limits_speeds_or_missing_motors(self):
        original = yaml.safe_load(TEMPLATE.read_text())
        for cap, override, speed in [(10.8, {}, 3), (10.7, {5: 2}, 3),
                                     (6., {2: 7.8}, 3), (10.7, {}, 30),
                                     (10.7, {}, float('nan')), (10.7, {}, 0)]:
            with self.subTest(cap=cap, override=override, speed=speed), self.assertRaises(ValueError):
                prepare(original, cap, override, speed, 'trial.jsonl')
        original['motor_driver']['ros__parameters']['bench_omit_motor_id'] = 4
        with self.assertRaises(ValueError):
            prepare(original, 6., {}, 3, 'trial.jsonl')

    def test_profile_command_preserves_existing_run_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'run.yaml'
            args = ['--output', str(path), '--current-a', '7.8', '--motor-current', '4=6.0']
            with redirect_stdout(io.StringIO()):
                self.assertEqual(main(args, default_template=TEMPLATE), 0)
            content = path.read_bytes()
            with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                main(args, default_template=TEMPLATE)
            self.assertEqual(path.read_bytes(), content)
