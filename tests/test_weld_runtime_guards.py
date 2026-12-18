"""Live guards preserve mechanical checks without advisory scene work or file IO."""
import source_paths
from copy import deepcopy
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from motors.arm_calibration import CalibrationMap
from controls.controller.weld_plan import WeldGeometry
from controls.controller.shoulder_recovery import A2RestRetreat
from controls.controller.endpoint_recovery import A3Retreat
from test_weld_shoulder_recovery import REQUEST, START
from test_weld_endpoint_recovery import candidate_mapping, START as A3_START

ROOT = Path(__file__).resolve().parents[1]
DISPATCH = json.loads((ROOT/'tests/fixtures/weld_a2_dispatch_20261218.json').read_text())


class RuntimeGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mapping = CalibrationMap(REQUEST['mapping'])
        cls.full = WeldGeometry(cls.mapping, enforce_spatial_clearance=False)
        cls.live = WeldGeometry(cls.mapping, enforce_spatial_clearance=False, runtime_guards=True)

    def tearDown(self):
        self.full.mapping = self.live.mapping = self.mapping
        self.live.reset_runtime_validation()

    def assert_same_outcome(self, raw, policy):
        try:
            expected = self.full.check_endpoint(raw, policy)
        except ValueError as error:
            with self.assertRaises(ValueError) as actual:
                self.live.check_endpoint(raw, policy)
            self.assertEqual(str(actual.exception), str(error))
        else:
            self.assertAlmostEqual(self.live.check_endpoint(raw, policy), expected, places=7)
            np.testing.assert_allclose(self.live.data.geom_xpos, self.full.data.geom_xpos, atol=1e-10)

    def test_recorded_a2_paths_and_feedback_deviations_match_full_guard(self):
        for start in (START, DISPATCH['policy']['start_raw_deg']):
            policy = A2RestRetreat(tuple(start), self.mapping.fingerprint)
            for fraction in np.linspace(0, 1, 13):
                raw = np.asarray(start)*(1-fraction)+policy.goal*fraction
                self.assert_same_outcome(raw, policy.document())
            for axis in (0, 2, 3, 4, 5):
                for delta in (-.2, .2, .251):
                    raw = np.array(start); raw[axis] += delta
                    self.assert_same_outcome(raw, policy.document())
        for name in ('measured_raw_deg', 'command_raw_deg'):
            self.assert_same_outcome(DISPATCH[name], DISPATCH['policy'])

    def test_a3_endpoint_keeps_its_original_depth_and_direction_rules(self):
        mapping = candidate_mapping()
        self.full.mapping = self.live.mapping = mapping
        policy = A3Retreat(tuple(A3_START), mapping.fingerprint)
        for fraction in np.linspace(0, 1, 9):
            raw = A3_START*(1-fraction)+policy.goal*fraction
            self.assert_same_outcome(raw, policy.document())
        for distances in ((-.16,), (-.08, -.09), (0., 0.)):
            with patch.object(self.live.stops, 'signed_clearance', side_effect=distances):
                with self.assertRaises(ValueError):
                    self.live.check_endpoint(A3_START, policy.document())

    def test_live_checks_exclude_advisory_scene_but_observation_keeps_it(self):
        policy = A2RestRetreat(tuple(START), self.mapping.fingerprint)
        with patch.object(self.live.mj, 'mj_collision', side_effect=AssertionError('Advisory work in live tick')), \
             patch.object(self.live, 'inspect_contacts', side_effect=AssertionError('Advisory work in live tick')):
            self.live.check_endpoint(START, policy.document())
            self.live.check(policy.goal)
        report = self.live.observe(START)
        self.assertTrue(any('Arm/environment' in message for message in report))
        self.assertTrue(self.live.contact_report)
        with self.assertRaisesRegex(ValueError, 'hardware advisory'):
            WeldGeometry(self.mapping, runtime_guards=True)
        self.live.enforce_spatial_clearance = True
        try:
            with self.assertRaisesRegex(ValueError, 'hardware advisory'):
                self.live.check(policy.goal)
        finally:
            self.live.enforce_spatial_clearance = False

    def test_policy_cache_avoids_file_io_and_invalidates_on_new_start_or_mapping(self):
        policy = A2RestRetreat(tuple(START), self.mapping.fingerprint)
        self.live.reset_runtime_validation()
        self.live.check_endpoint(START, policy.document())
        with patch.object(Path, 'read_text', side_effect=AssertionError('File IO in live tick')):
            raw = START.copy(); raw[1] += .1
            self.live.check_endpoint(raw, policy.document())
            self.live.check_endpoint(START, policy.document())
            self.live.reset_runtime_validation()
            with self.assertRaisesRegex(AssertionError, 'File IO'):
                self.live.check_endpoint(START, policy.document())
        self.live.check_endpoint(START, policy.document())
        self.live.mapping = CalibrationMap(deepcopy(self.mapping.document))
        with patch.object(self.live.mapping, 'require_current_a4', wraps=self.live.mapping.require_current_a4) as validate:
            self.live.check_endpoint(START, policy.document())
            self.assertEqual(validate.call_count, 1)
            changed_start = START.copy(); changed_start[1] += .01
            changed = A2RestRetreat(tuple(changed_start), self.mapping.fingerprint)
            self.live.check_endpoint(changed_start, changed.document())
            self.assertEqual(validate.call_count, 2)
        # Even an in-place edit with an unchanged saved fingerprint invalidates.
        for axis in ('1', '2'):
            self.live.mapping = CalibrationMap(deepcopy(self.mapping.document))
            self.live.check_endpoint(START, policy.document())
            self.live.mapping.joints[axis]['model_intercept_deg'] += .1
            with self.assertRaisesRegex(ValueError, 'calibration mapping changed'):
                self.live.check_endpoint(START, policy.document())

    def test_overlap_second_stop_and_linkage_still_reject(self):
        policy = A2RestRetreat(tuple(START), self.mapping.fingerprint)
        for distances in ((-1.501,), (-1., -1.01)):
            with patch.object(self.live.stops, 'signed_clearance', side_effect=distances):
                with self.assertRaises(ValueError):
                    self.live.check_endpoint(START, policy.document())
        with patch.object(self.live.stops, 'measure', return_value=[
                dict(geom_names=['collision_469','collision_519'], distance_mm=0.)]):
            with self.assertRaisesRegex(ValueError, 'Adjacent mechanical stop'):
                self.live.check_endpoint(START, policy.document())
            with self.assertRaisesRegex(ValueError, 'Adjacent mechanical stop'):
                self.live.check(policy.goal)
        with patch.object(self.live.closure, 'apply', return_value=False):
            with self.assertRaisesRegex(ValueError, 'linkage'):
                self.live.check_endpoint(START, policy.document())
        with patch.object(self.live.stops.fcl, 'collide', return_value=10000):
            with self.assertRaisesRegex(ValueError, 'Incomplete'):
                self.live.check_endpoint(START, policy.document())


if __name__ == '__main__':
    unittest.main()
