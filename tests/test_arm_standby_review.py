"""Offline standby route and archived feedback regressions. No motor owner."""
from copy import deepcopy
import json
import math
import unittest
from unittest.mock import patch

import numpy as np

import source_paths
from controls.controller import standby_review as review
from controls.controller.recovery import recovery_path
from controls.controller.weld_plan import Settings
from controls.controller.reference_session import ReferenceSession
from test_weld_recovery import Obstacle


class Crossing(Obstacle):
    def check(self, raw, **kwargs):
        a, b = raw[:2]
        if .15 < b < .85 and not .4 <= a <= .6:
            raise ValueError('Crossing requires intermediate A1 clearance')


class IntermediateTests(unittest.TestCase):
    def test_cross_in_both_directions_with_stationary_knots(self):
        for a, b in [(0., 1.), (1., 0.)]:
            start = np.array([a, a, 0, 0, 0, 0])
            goal = np.array([b, b, 0, 0, 0, 0])
            p, r = recovery_path(Crossing(), start, goal, Settings())
            self.assertEqual(r['intermediate'], dict(joint=1, fraction=.5))
            self.assertEqual(len(r['waypoint_times_s']), 3)
            np.testing.assert_array_equal(p.positions[0], start)
            np.testing.assert_array_equal(p.positions[-1], goal)
            p.check_raw_bounds([(0., 1.)]*2 + [(0., 0.)]*4)
            for t, expected in zip(r['waypoint_times_s'], [(.5, a), (.5, b), (b, b)]):
                q, rate = p.sample(t)
                np.testing.assert_allclose(q[:2], expected, atol=1e-10)
                np.testing.assert_allclose(rate, 0., atol=1e-8)
            Crossing().validate_path(p)

    def test_join_is_rechecked_and_blocked_start_never_escapes(self):
        class BlockJoin(Crossing):
            def validate_path(self, path, **kw):
                if len(path.times) > 65:
                    raise ValueError('joined spline rejected')
                super().validate_path(path, **kw)
        with self.assertRaisesRegex(ValueError, 'joined spline rejected'):
            recovery_path(BlockJoin(), [0.]*6, [1.,1.,0.,0.,0.,0.], Settings())
        g = Crossing()
        with patch.object(g, 'validate_path') as validate:
            with self.assertRaisesRegex(ValueError, 'Crossing'):
                recovery_path(g, [0.,.5,0.,0.,0.,0.], [1.]*6, Settings())
            validate.assert_not_called()


class StandbyReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.session = ReferenceSession(review.ROOT, review.ROOT / 'build/arm_tests')
        cls.standby = json.loads((review.ROOT / 'src/robot_description/config' /
                                  review.CHASSIS_STANDBY).read_text())

    def setUp(self):
        raw = self.standby['raw_output_shaft_deg'].copy()
        rows = [dict(joint=i, enabled=False, status=0, age_ms=2., velocity_rad_s=0.,
                     feedback_valid=True, raw_position_deg=raw[i-1], raw_position_rad=math.radians(raw[i-1]),
                     **{key:motor[key] for key in ('bus', 'can_id', 'feedback_id')})
                for i, motor in enumerate(self.session.plan['motors'], 1)]
        self.record = dict(schema='forge.disabled_feedback_check',
                           profile_digest=self.session.record['profile_digest'],
                           mapping_fingerprint=self.session.mapping.fingerprint,
                           controller=dict(identity_verified=True, motor_targets_sent=False,
                                           motor_parameter_writes=False),
                           mean_raw_deg=raw, window_means_deg=[raw.copy(),raw.copy()],
                           samples=[dict(source='disabled-refresh', fault=False, generation=i,
                                         host_received_monotonic_s=i*.09, feedback=deepcopy(rows))
                                    for i in range(16)])

    def test_recalculate_raw_and_reject_bad_recordings(self):
        np.testing.assert_allclose(review.archived_pose(self.record, self.session),
                                   self.record['mean_raw_deg'])
        for field, bad in [('status', 1), ('enabled', True), ('bus', 0), ('age_ms', 80),
                           ('feedback_valid', False), ('velocity_rad_s', .04),
                           ('raw_position_rad', math.nan), ('raw_position_deg', 100.)]:
            record = deepcopy(self.record)
            record['samples'][6]['feedback'][1][field] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                review.archived_pose(record, self.session)
        for field in ('mapping_fingerprint', 'profile_digest', 'mean_raw_deg', 'samples'):
            record = deepcopy(self.record)
            record[field] = [0.]*6 if field == 'mean_raw_deg' else [] if field == 'samples' else 'changed'
            with self.subTest(field=field), self.assertRaises(ValueError):
                review.archived_pose(record, self.session)

    def test_cable_or_standby_mismatch_rejected_before_search(self):
        raw = self.record['mean_raw_deg'].copy()
        with patch.object(review, 'WeldGeometry') as geometry:
            with self.assertRaisesRegex(ValueError, 'standby'):
                review.review(self.session, raw, dict(self.standby, mapping_fingerprint='changed'))
            raw[3] = self.session.mapping.a4_bounds[0] - .001
            with self.assertRaisesRegex(ValueError, 'fixed cable'):
                review.review(self.session, raw, self.standby)
            geometry.assert_not_called()

    def test_no_automatic_motion_even_at_standby(self):
        r = review.review(self.session, self.record['mean_raw_deg'], self.standby)
        self.assertEqual(r['status'], 'kinematic_route_only')
        self.assertFalse(r['motion_authorized'])
        self.assertNotIn('home', r)

    def test_mounted_shoulder_stop_cannot_become_a_live_route(self):
        raw = [-35.615885,-143.501728,116.093108,-182.953502,-12.360074,65.669154]
        with patch.object(review, '_summary', return_value={'route':'hypothetical'}) as check:
            r = review.review(self.session, raw, self.standby, (-143.807721, -2.109217))
        self.assertEqual(r['status'], 'blocked')
        self.assertFalse(r['motion_authorized'])
        self.assertNotIn('route', r)
        study = r['shoulder_study']
        self.assertFalse(study['first_motion_validated'])
        self.assertIn('Adjacent mechanical stop', study['first_leg_rejection'])
        self.assertGreater(study['first_clear_sample_ccw_deg'], 0)
        check.assert_called_once()
        delta = check.call_args.args[1] - raw
        np.testing.assert_allclose(delta, [0,study['first_clear_sample_ccw_deg'],0,0,0,0])
        self.assertGreaterEqual(study['modeled_gap_mm']['plate'], 2.)
        self.assertGreaterEqual(study['modeled_gap_mm']['shoulder'], .1)
