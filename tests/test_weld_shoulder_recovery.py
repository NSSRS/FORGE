"""Supported A2 resting-stop retreat; recorded geometry and fake motors only."""
import source_paths
from copy import deepcopy
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from motors.arm_calibration import CalibrationMap
from controls.controller.endpoint_recovery import prepare_retreat, retreat_policy, retreat_path
from controls.controller.shoulder_recovery import A2RestRetreat, CW_RAW_DEG, BACKOFF_RAW_DEG
from controls.controller.weld_plan import Settings, WeldGeometry, JointPath, move_path, build_plan
from controls.controller.measured_start import MeasuredStart
from controls.controller.tracking import TrackingSettings
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_ports import SimulatedArm
from simulation.weld_preview import PlanPlayback
from test_weld_hardware import Clock, simple_plan

ROOT = Path(__file__).resolve().parents[1]
REQUEST = json.loads((ROOT / 'tests/fixtures/weld_a2_rest_20261218.json').read_text())['request']
START = np.array(REQUEST['current_raw_deg'])


def small_plan(mapping, start):
    policy = A2RestRetreat(tuple(start), mapping.fingerprint)
    goal = policy.goal
    standby = goal.copy(); standby[0] += .3
    weld_start = standby.copy(); weld_start[0] += .3
    apex = weld_start.copy(); apex[0] += .1
    home = move_path(goal, standby, Settings())
    plan = simple_plan(chassis=False)
    plan.update(mapping=mapping.document, mapping_fingerprint=mapping.fingerprint,
                current_raw_deg=list(start), initial_raw_deg=standby.tolist(),
                measured_start=MeasuredStart(tuple(start), mapping.fingerprint).document(),
                home=home.document(), approach=move_path(standby, weld_start, Settings()).document(),
                weld=JointPath([0,.5,1], [weld_start,apex,weld_start], 'periodic_cubic').document(),
                recovery=dict(version=1,clearance_mm=2.,waypoint_times_s=[home.duration]),
                endpoint_recovery=dict(policy=policy.document(),path=retreat_path(policy).document(),
                                       speed_deg_s=1.,acceleration_deg_s2=5.))
    return plan


class ShoulderGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mapping = CalibrationMap(REQUEST['mapping'])
        cls.geometry = WeldGeometry(cls.mapping, enforce_spatial_clearance=False)

    def test_recorded_rest_clears_with_unchanged_raw_map_and_other_axes(self):
        before = deepcopy(self.mapping.document)
        with self.assertRaises(ValueError):
            prepare_retreat(self.geometry, START, Settings())
        endpoint = prepare_retreat(self.geometry, START, Settings(), allow_a2_rest=True)
        policy = retreat_policy(endpoint['policy'])
        rows = endpoint['separation_samples']
        self.assertAlmostEqual(rows[0]['signed_clearance_mm'], -1.274639298, places=6)
        self.assertGreater(rows[-1]['signed_clearance_mm'], .8)
        self.assertTrue(np.all(np.diff([r['signed_clearance_mm'] for r in rows]) >= -1e-6))
        self.geometry.check(policy.goal)
        self.assertEqual(self.mapping.document, before)
        path = JointPath.from_document(endpoint['path'])
        np.testing.assert_array_equal(path.positions[0], START)
        np.testing.assert_allclose(path.positions[:, [0,2,3,4,5]], np.tile(START[[0,2,3,4,5]], (len(path.times),1)))
        self.assertFalse(endpoint['hardware_qualified'])
        self.assertIsNone(prepare_retreat(self.geometry, policy.goal, Settings(), allow_a2_rest=True))

    def test_bounded_start_mapping_and_other_guards(self):
        edge = START.copy(); edge[1] = CW_RAW_DEG - .25
        A2RestRetreat(tuple(edge), self.mapping.fingerprint).check_raw(edge)
        # The independent penetration cap is stricter than raw reading tolerance.
        with self.assertRaisesRegex(ValueError, 'overlap'):
            prepare_retreat(self.geometry, edge, Settings(), allow_a2_rest=True)
        edge[1] = CW_RAW_DEG
        with self.assertRaisesRegex(ValueError, 'overlap'):
            prepare_retreat(self.geometry, edge, Settings(), allow_a2_rest=True)
        for axis, value in ((1, CW_RAW_DEG-.251), (1, float('nan')), (3, 86), (4, 115), (2, 152)):
            bad = START.copy(); bad[axis] = value
            with self.subTest(axis=axis), self.assertRaises(ValueError):
                prepare_retreat(self.geometry, bad, Settings(), allow_a2_rest=True)
        bad = deepcopy(self.mapping.document); bad['joints']['2']['model_intercept_deg'] += .1
        with self.assertRaises(ValueError):
            A2RestRetreat(tuple(START), CalibrationMap(bad).fingerprint).check_mapping(CalibrationMap(bad))
        with self.assertRaisesRegex(ValueError, 'supported hardware'):
            prepare_retreat(WeldGeometry(self.mapping), START, Settings(), allow_a2_rest=True)

    def test_deeper_worsening_and_second_stop_contact_remain_blocked(self):
        spec = A2RestRetreat(tuple(START), self.mapping.fingerprint).document()
        for values in ((-1.501,), (-1., -1.01)):
            with patch.object(self.geometry.stops, 'signed_clearance', side_effect=values):
                with self.assertRaises(ValueError):
                    self.geometry.check_endpoint(START, spec)
        with patch.object(self.geometry.stops, 'measure', return_value=[
            dict(geom_names=['collision_469','collision_519'], distance_mm=0.)]):
            with self.assertRaisesRegex(ValueError, 'Adjacent mechanical stop'):
                self.geometry.check_endpoint(START, spec)
        with patch.object(self.geometry.closure, 'apply', return_value=False):
            with self.assertRaisesRegex(ValueError, 'linkage'):
                self.geometry.check_endpoint(START, spec)


class ShoulderControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mapping = CalibrationMap(REQUEST['mapping'])
        cls.geometry = WeldGeometry(cls.mapping, enforce_spatial_clearance=False, runtime_guards=True)

    def setUp(self):
        self.clock = Clock()
        self.arm = SimulatedArm(START, clock=self.clock)
        self.control = WeldController(self.arm, clock=self.clock, pose_check=self.geometry.check,
            endpoint_check=self.geometry.check_endpoint, recovery_check=self.geometry.check_recovery,
            allow_a2_rest_recovery=True, tracking_settings=TrackingSettings())
        self.addCleanup(self.control.close)
        self.control.select(True, False)
        self.plan = small_plan(self.mapping, START)
        self.control.load_plan(self.plan)

    def ticks(self, count=1):
        for _ in range(count):
            self.clock.advance(); self.control.tick()

    def test_explicit_start_monotone_retreat_and_normal_handoff(self):
        self.assertFalse(self.arm.enabled)
        self.control.go_initial(); self.ticks(5)
        self.assertEqual(self.arm.commands, [])
        for _ in range(1500):
            self.ticks()
            if self.control.state in ('ready','paused','fault'):
                break
        self.assertEqual(self.control.state, 'ready', self.control.message)
        rows = [r for r in self.control.trace if r['stage']=='endpoint_recovery']
        commands = np.array([r['command_raw_deg'] for r in rows])
        self.assertTrue(np.all(np.diff(commands[:,1]) >= -1e-9))
        self.assertLessEqual(max(abs(np.diff(commands[:,1])/.02)), 1.)
        self.assertLessEqual(max(abs(np.diff(commands[:,1],n=2)/.02**2)), 5.)
        np.testing.assert_allclose(commands[:,[0,2,3,4,5]], np.tile(START[[0,2,3,4,5]], (len(rows),1)))
        self.assertTrue(all(r['tracker'] is None and max(r['speed_limit_deg_s']) <= 1 for r in rows))
        self.assertIsNone(self.arm.endpoint_policy)
        self.assertIsNone(self.control.measured_start)
        with self.assertRaises(ValueError): self.control.check_pose(START, recovery=True)
        play = PlanPlayback(self.plan)
        self.assertEqual(play.sample(0)[0], 'endpoint_recovery')

    def test_no_outward_command_to_older_preload(self):
        self.arm.q[1] += .1
        self.control.go_initial()
        self.arm.q[1] += .02; self.arm.target = self.arm.q.copy()
        self.ticks(40)
        self.assertEqual(self.control.state, 'endpoint_recovery', self.control.message)
        self.assertTrue(all(q[1] >= START[1] + .12 - 1e-8 for q in self.arm.commands))

    def test_pause_retains_hold_and_requires_replan(self):
        self.control.go_initial(); self.ticks(80); self.control.pause()
        target = self.arm.target.copy(); count = len(self.arm.commands)
        self.ticks(50)
        self.assertEqual(len(self.arm.commands), count)
        np.testing.assert_array_equal(self.arm.target, target)
        with self.assertRaises(ValueError): self.control.go_initial()
        self.control.load_plan(small_plan(self.mapping,self.arm.q))
        self.control.go_initial(); self.ticks(30)
        self.assertEqual(self.control.state, 'endpoint_recovery', self.control.message)

    def test_outward_feedback_and_staleness_fault_without_further_commands(self):
        self.control.go_initial(); self.ticks(100)
        self.arm.q[1] -= .3; self.arm.target = self.arm.q.copy()
        before = len(self.arm.commands); self.ticks()
        self.assertEqual(self.control.state, 'fault')
        self.assertIn('outward', self.control.message)
        self.assertEqual(len(self.arm.commands), before)
        self.assertFalse(self.arm.enabled)

    def test_stale_feedback_and_activation_drift(self):
        self.arm.q[1] -= .3
        with self.assertRaises(ValueError): self.control.go_initial()
        self.assertFalse(self.arm.enabled)
        self.arm.q = START.copy(); self.control.go_initial(); self.ticks(30)
        read = self.arm.read
        def stale():
            value=read(); value.age_ms[1]=80; return value
        self.arm.read=stale
        before=len(self.arm.commands); self.ticks()
        self.assertEqual(self.control.state,'fault')
        self.assertFalse(self.arm.enabled)
        self.assertEqual(len(self.arm.commands),before)

    def test_authorization_and_path_limits(self):
        self.control.allow_a2_rest_recovery=False
        with self.assertRaisesRegex(ValueError,'authorization'): self.control.load_plan(self.plan)
        self.control.allow_a2_rest_recovery=True
        for change in (
            lambda p:p['endpoint_recovery'].update(speed_deg_s=1.001),
            lambda p:p['endpoint_recovery'].update(acceleration_deg_s2=5.001),
            lambda p:p['endpoint_recovery']['path']['raw_deg'][1].__setitem__(1, START[1]-.01),
            lambda p:p['endpoint_recovery']['path']['raw_deg'][1].__setitem__(3, START[3]+.01),
        ):
            plan=deepcopy(self.plan); change(plan)
            with self.assertRaises(ValueError): self.control.load_plan(plan)
        self.assertFalse(self.arm.enabled)


if __name__ == '__main__':
    unittest.main()
