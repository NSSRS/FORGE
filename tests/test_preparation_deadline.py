"""Ten-second acceptance and observed-time checks without motor hardware."""
import source_paths
from copy import deepcopy
from pathlib import Path
import unittest

from controls.controller.preparation import preparation_requirement
from controls.hardware.main_options import parse_main_options
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_ports import SimulatedArm
from test_weld_hardware import Clock, FakeChassis
from test_weld_preparation import preparation_plan, LimitedArm


class DeadlineTests(unittest.TestCase):
    def make_control(self, arm_type=SimulatedArm):
        clock = Clock()
        arm = arm_type([0] * 6, clock=clock)
        c = WeldController(arm, FakeChassis(), clock=clock, pose_check=lambda raw, **kw: None,
                           preparation_deadline_s=10, continuous_weld=True)
        c.select(True, True)
        return clock, arm, c

    def advance(self, clock, c, seconds):
        for _ in range(round(seconds / .02)):
            clock.advance()
            c.tick()

    def test_main_default_is_ten_seconds_and_cannot_request_longer(self):
        root = Path(__file__).resolve().parents[1]
        for extra in ([], ['--motion-mode', 'standard'], ['--profile', 'weld']):
            args = parse_main_options(extra, root)
            self.assertEqual((args.prep_seconds, args.max_speed_deg_s), (10, 100))
        for value in ('0', '11', 'nan', 'inf'):
            with self.subTest(value=value), self.assertRaises(SystemExit):
                parse_main_options(['--prep-seconds', value], root)

    def test_slow_plan_rejected_despite_forged_pass_flag_before_enabling(self):
        _, arm, c = self.make_control()
        plan = preparation_plan()
        plan['home']['times_s'] = [t * 10 for t in plan['home']['times_s']]
        plan['recovery']['waypoint_times_s'] = [plan['home']['times_s'][-1]]
        plan['preparation_requirement'] = dict(deadline_s=10, passes=True, nominal_total_s=1)
        with self.assertRaisesRegex(ValueError, 'Recovery requires'):
            c.load_plan(plan)
        self.assertIsNone(c.plan)
        self.assertFalse(arm.enabled)

    def test_lagging_recovery_pauses_with_hold_at_deadline_without_raising_limits(self):
        clock, arm, c = self.make_control(LimitedArm)
        arm.capacity = 1.0
        plan = preparation_plan()
        self.assertTrue(preparation_requirement(plan, 10)['passes'])
        c.load_plan(plan)
        c.go_initial()
        for _ in range(550):
            clock.advance()
            c.tick()
            if c.state == 'paused' or c.fault:
                break
        self.assertIsNone(c.fault, c.message)
        self.assertEqual(c.pause_cause, 'preparation_deadline', c.message)
        self.assertTrue(c.arm_holding and arm.enabled)
        self.assertEqual(c.chassis.last_feed, 0)
        self.assertIsNone(c.plan)
        self.assertEqual(arm.capacity, 1.0)
        self.assertIsNone(c.preparation_completed_s)

    def test_completion_is_measured_and_continuous_welding_is_not_cut_at_ten(self):
        clock, arm, c = self.make_control()
        c.load_plan(preparation_plan())
        c.go_initial()
        for _ in range(501):
            clock.advance()
            c.tick()
            if c.state == 'ready':
                break
        self.assertEqual(c.state, 'ready', c.message)
        self.assertLessEqual(c.preparation_completed_s, 10)
        self.assertTrue(any(e['event'] == 'preparation_completed' for e in c.events))
        c.start_weld()
        self.advance(clock, c, 12)
        self.assertEqual(c.state, 'welding', c.message)

    def test_deadline_includes_lowering_settling_and_endpoint_retreat(self):
        plan = preparation_plan()
        base = preparation_requirement(plan, 10)['nominal_total_s']
        plan['endpoint_recovery'] = dict(path=deepcopy(plan['home']))
        extended = preparation_requirement(plan, 10)['nominal_total_s']
        self.assertAlmostEqual(extended - base, plan['home']['times_s'][-1] + .2)

    def test_model_torque_excess_rejects_even_when_duration_meets_deadline(self):
        _, arm, c = self.make_control()
        plan = preparation_plan()
        plan['transition_dynamics'] = dict(
            reduced_mass_absolute_envelope=[[int(i == j) for j in range(6)] for i in range(6)],
            max_static_torque_nm=[6] * 6, torque_budget_nm=[5] * 6)
        report = preparation_requirement(plan, 10)
        self.assertLess(report['nominal_total_s'], 10)
        self.assertFalse(report['torque_control']['within_budget'])
        self.assertFalse(report['passes'])
        with self.assertRaisesRegex(ValueError, 'model torque budget'):
            c.load_plan(plan)
        self.assertIsNone(c.plan)
        self.assertFalse(arm.enabled)


if __name__ == '__main__':
    unittest.main()
