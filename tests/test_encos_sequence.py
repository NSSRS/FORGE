"""The four-wheel sequence uses one owner at a time, including on failure."""
import source_paths
from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
import math
from pathlib import Path
import tempfile
import unittest

from motors import MotorBus, MotorError
from motors.commissioning import BenchPlan, ROOT, run
from motors.encos_sequence import run_sequence, weld_schedule
from test_encos_commissioning import Clock


class SequenceTests(unittest.TestCase):
    def test_plan_describes_actual_bus_slots_and_commissioned_route(self):
        import yaml
        comparison = weld_schedule(direct=True)['profile_comparison']
        inventory = json.loads((ROOT / 'src/robot_description/config/chassis_motors.json').read_text())
        mapping = {m['can_id']: m['pdo_slot'] for m in inventory['commissioned_bench']}
        self.assertEqual(comparison['bench_slots'], [mapping[i] for i in comparison['motor_ids']])
        path = ROOT / 'src/bringup/config/chassis_four_motor_bench.yaml'
        config = yaml.safe_load(path.read_text())['motor_driver']['ros__parameters']
        from motors import MotorConfig
        bus = MotorBus([MotorConfig(i, -720, 720, config['max_velocity_rpm'], config['max_current_a'])
                        for i in config['motor_ids']], simulate=True, motor_slots=config.get('motor_slots'))
        try:
            actual = [m['slot'] for m in bus.snapshot()['motors']]
            self.assertEqual(comparison['default_weld_slots'], actual)
            self.assertEqual(comparison['same_routing'], actual == comparison['bench_slots'])
        finally:
            bus.close()

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.calls = []
        self.bus = None
        self.mutate = lambda r: None

    def runner(self, *, plan, simulate, report_path, query_only=False, weld_trip_6=False):
        self.assertTrue(simulate)
        self.assertTrue(self.bus is None or self.bus._closed)
        self.calls.append((plan.motor_ids, plan.motor_slots, None if query_only else plan.rpm))
        clock = Clock()

        def factory(cfg, **options):
            self.assertEqual([c.motor_id for c in cfg], list(plan.motor_ids))
            expected = dict(simulate=True, motor_slots=plan.motor_slots)
            if weld_trip_6:
                self.assertFalse(query_only)
                expected['weld_trip_6'] = True
            self.assertEqual(options, expected)
            self.assertEqual(cfg[0].max_current_a, 2.)
            self.bus = MotorBus(cfg, **options)
            self.bus._backend.clock, self.bus._backend.last = clock, clock()
            return self.bus

        r = run(simulate=True, plan=plan, query_only=query_only, clock=clock,
                sleep=clock.sleep, bus_factory=factory, weld_trip_6=weld_trip_6)
        self.assertTrue(self.bus._closed)
        if query_only:
            self.assertFalse(self.bus._active)
        else:
            self.assertEqual(self.bus._active, set(plan.motor_ids))
            self.assertEqual(r['command_seconds'], 10.)
            self.assertEqual(r['speed_trip_rpm'], 6. if weld_trip_6 else max(2., plan.rpm) + 1.)
            self.assertLessEqual(r['peak_reference_accel_rpm_s'], 1.500001)
            self.assertTrue(all(s['below_half_rpm'] for s in r['stages']))
            self.mutate(r)
        return r

    def exercise(self, **kwargs):
        with redirect_stdout(io.StringIO()):
            return run_sequence(simulate=True, folder=self.folder, runner=self.runner, **kwargs)

    def test_real_mixer_and_every_round_in_order(self):
        schedule = weld_schedule()
        expected = .012 * 60 / (math.tau * .04)
        self.assertEqual(schedule['weld_signed_rpm'], [expected, expected, -expected, -expected])
        self.assertAlmostEqual(schedule['goal_rpm'], 1.5 * expected)
        speeds = schedule['rounds_rpm']
        self.assertEqual((speeds[0], speeds[-1]), (1., schedule['goal_rpm']))
        self.assertIn(expected, speeds)
        self.assertTrue(all(0 < b - a <= .5 for a, b in zip(speeds, speeds[1:])))
        result = self.exercise()
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(self.calls, [((i,), (s,), rpm) for rpm in [None] + speeds
                                     for i, s in ((1, 0), (2, 1), (3, 3), (4, 4))])
        for stage in result['rounds']:
            for row in stage['results']:
                pos, neg = row['measured_rpm']
                self.assertAlmostEqual(pos, stage['rpm'], places=5)
                self.assertAlmostEqual(neg, -stage['rpm'], places=5)

    def test_half_speed_uses_automation_feed_without_bench_margin(self):
        rpm = .006 * 60 / (math.tau * .04)
        def verify(r):
            self.assertEqual([s['target_rpm'] for s in r['stages']], [rpm, -rpm])
            self.assertAlmostEqual(r['ramp_seconds'], 2.)
            self.assertAlmostEqual(r['plateau_seconds'], 6.)
            self.assertAlmostEqual(r['speed_trip_rpm'], 3.)
            self.assertAlmostEqual(r['speed_warning_rpm'], rpm*1.3)
            self.assertEqual(r['phase_current_ceiling_a'], 2.)
            self.assertLessEqual(max(abs(s['target_rpm'] or 0.) for s in r['samples']), rpm)
        self.mutate = verify
        result = self.exercise(half_speed=True, motor_id=1)
        self.assertTrue(result['half_speed'])
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(result['rounds_rpm'], [rpm])
        self.assertEqual(result['half_weld_feed_mm_s'], result['feed_mm_s']/2)
        self.assertEqual(result['rounds_rpm'][0], result['nominal_rpm']/2)
        self.assertEqual(self.calls, [((1,), (0,), None), ((1,), (0,), rpm)])

    def test_half_speed_follows_changed_automation_feed(self):
        from shutil import copyfile
        root = Path(self.folder)
        for name in ('chassis.yaml', 'chassis_four_motor_bench.yaml'):
            path = Path('src/bringup/config') / name
            (root / path).parent.mkdir(parents=True, exist_ok=True)
            copyfile(ROOT / path, root / path)
        experiment = root / 'src/controls/config/weld_experiment.json'
        experiment.parent.mkdir(parents=True)
        experiment.write_text(json.dumps(dict(frequency_hz=1.5, feed_distance_per_cycle_mm=6., feed_mm_s=9.)))
        plan = weld_schedule(root, half_speed=True, motor_id=1)
        self.assertEqual(plan['half_weld_feed_mm_s'], 4.5)
        self.assertAlmostEqual(plan['rounds_rpm'][0], .0045 * 60 / (math.tau * .04))
        with self.assertRaisesRegex(ValueError, 'nominal weld feed'):
            weld_schedule(root, weld_speed=True, motor_id=1)

    def test_weld_speed_is_one_nominal_round_isolated_to_motor_one(self):
        def verify(r):
            self.assertEqual([s['target_rpm'] for s in r['stages']], [2.865, -2.865])
            self.assertAlmostEqual(r['ramp_seconds'], 2.865)
            self.assertAlmostEqual(r['plateau_seconds'], 4.270)
            self.assertAlmostEqual(r['speed_trip_rpm'], 3.865)
            self.assertAlmostEqual(r['speed_warning_rpm'], 3.615)
            self.assertEqual(r['phase_current_ceiling_a'], 2.)
            self.assertLessEqual(max(abs(s['target_rpm'] or 0.) for s in r['samples']), 2.865)
        self.mutate = verify
        result = self.exercise(weld_speed=True, motor_id=1)
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(result['rounds_rpm'], [2.865])
        self.assertEqual(round(result['nominal_rpm'], 3), 2.865)
        self.assertEqual(self.calls, [((1,), (0,), None), ((1,), (0,), 2.865)])

    def test_weld_trip_6_only_for_m1_weld_motion(self):
        for selection in (dict(weld_speed=True), dict(motor_id=1),
                          dict(motor_id=1, direct=True), dict(motor_id=2, weld_speed=True)):
            with self.assertRaises(ValueError):
                self.exercise(weld_trip_6=True, **selection)
        self.assertFalse(self.calls)
        from motors import MotorConfig
        for motor, speed, slot in ((1, 2.865, 1), (2, 2.865, 0), (1, 4.3, 0)):
            with self.assertRaises(ValueError):
                MotorBus([MotorConfig(motor, -720, 720, speed, 2.)], motor_slots=(slot,),
                         weld_trip_6=True, simulate=True)
        def verify(report):
            self.assertEqual(report['phase_current_ceiling_a'], 2.)
            self.assertEqual(report['speed_trip_rpm'], 6.)
            self.assertAlmostEqual(report['sustained_trip_rpm'], 3.865)
            self.assertEqual(report['confirmation_timeout_s'], .030)
        self.mutate = verify
        result = self.exercise(weld_trip_6=True, weld_speed=True, motor_id=1)
        self.assertEqual(result['absolute_trip_rpm'], 6.)
        self.assertEqual(result['phase_current_ceiling_a'], 2.)
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(self.calls, [((1,), (0,), None), ((1,), (0,), 2.865)])

    def test_conflicting_rounds_rejected_before_idle(self):
        for modes in (dict(direct=True, half_speed=True), dict(direct=True, weld_speed=True),
                      dict(half_speed=True, weld_speed=True)):
            with self.assertRaises(ValueError):
                self.exercise(motor_id=1, **modes)
        self.assertFalse(self.calls)

    def test_single_4_3_round_is_isolated_and_ramps_from_rest(self):
        def check_legs(r):
            self.assertEqual(r['ramp_seconds'], 4.3)
            self.assertAlmostEqual(r['plateau_seconds'], 1.4)
            self.assertEqual(r['speed_trip_rpm'], 5.3)
            self.assertEqual(r['phase_current_ceiling_a'], 2.)
            for name, sign in [('positive', 1), ('negative', -1)]:
                leg = [s for s in r['samples'] if s['stage'] == name]
                self.assertEqual(leg[0]['target_rpm'], 0.)
                self.assertAlmostEqual(leg[-1]['target_rpm'], 0., delta=.001)
                self.assertAlmostEqual(max(sign * s['target_rpm'] for s in leg), 4.3)
                for a, b in zip(leg, leg[1:]):
                    dt = b['leg_elapsed_s'] - a['leg_elapsed_s']
                    self.assertLessEqual(abs(b['target_rpm'] - a['target_rpm']), 1.5 * dt + 1e-9)

        self.mutate = check_legs
        result = self.exercise(direct=True)
        self.assertTrue(result['direct'])
        self.assertEqual(result['rounds_rpm'], [4.3])
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(self.calls, [((i,), (slot,), rpm) for rpm in (None, 4.3)
                                     for i, slot in ((1, 0), (2, 1), (3, 3), (4, 4))])

    def test_selected_motor_only_including_idle(self):
        for motor, slot in ((1, 0), (2, 1), (3, 3), (4, 4)):
            with self.subTest(motor=motor), tempfile.TemporaryDirectory() as folder:
                self.calls.clear()
                with redirect_stdout(io.StringIO()):
                    result = run_sequence(folder=folder, simulate=True, direct=True,
                                          motor_id=motor, runner=self.runner)
                self.assertEqual(result['outcome'], 'passed')
                self.assertEqual(result['selected_motors'], [motor])
                self.assertEqual(result['idle_checked'], [motor])
                self.assertEqual(self.calls, [((motor,), (slot,), rpm) for rpm in (None, 4.3)])

    def test_invalid_selection_never_falls_back_to_all(self):
        for bad_id in (False, True, 0, 5, 1.0, '1'):
            with self.assertRaises(ValueError):
                self.exercise(direct=True, motor_id=bad_id)
        self.assertFalse(self.calls)

    def test_direct_abort_before_next_motor(self):
        def fault(r):
            raise MotorError('injected feedback fault')
        self.mutate = fault
        with self.assertRaisesRegex(MotorError, 'injected'):
            self.exercise(direct=True)
        self.assertEqual(len(self.calls), 5)
        self.assertTrue(self.bus._closed)

    def test_idle_never_activates(self):
        self.assertEqual(self.exercise(query_only=True)['outcome'], 'idle_only')
        self.assertEqual(len(self.calls), 4)
        self.assertTrue(all(c[2] is None for c in self.calls))

    def test_reduction_allows_peers_only_at_same_rpm(self):
        def reduce(r):
            if r['motor_ids'] == [2]:
                r['stages'][1]['ending_cap_rpm'] -= .25
        self.mutate = reduce
        result = self.exercise()
        self.assertEqual(result['outcome'], 'held')
        self.assertEqual(len(self.calls), 8)
        self.assertEqual(result['rounds'][0]['results'][1]['issues'], ['negative speed reduced'])

    def test_reduction_reports_hold_without_premature_pass(self):
        def reduce(r):
            tick = next(s for s in r['samples'] if s['stage'] == 'positive')
            tick['controller'].update(reduced=True, warning='speed_ripple', cap_rpm=3.14)
        self.mutate = reduce
        with redirect_stdout(io.StringIO()) as output:
            result = run_sequence(folder=self.folder, simulate=True, direct=True,
                                  motor_id=1, runner=self.runner)
        self.assertEqual(result['outcome'], 'held')
        self.assertNotIn('PASS', output.getvalue())
        self.assertIn('HOLD', output.getvalue())
        self.assertIn('speed_ripple lowered the cap to 3.140 RPM', output.getvalue())
        row = result['rounds'][0]['results'][0]
        self.assertEqual(row['reductions'][0]['reason'], 'speed_ripple')
        self.assertEqual(len(row['peak_abs_sampled_rpm']), 2)

    def test_moving_but_slow_encoder_blocks_next_speed(self):
        def slow(r):
            for s in r['samples']:
                if s['stage'] == 'positive':
                    s['telemetry']['motors'][0]['position_deg'] *= .8
        self.mutate = slow
        result = self.exercise()
        self.assertEqual(result['outcome'], 'held')
        self.assertEqual(len(self.calls), 8)
        self.assertEqual(result['rounds'][0]['results'][0]['issues'], ['positive speed not held'])

    def test_fault_on_motor_two_stops_before_three(self):
        def fault(r):
            if r['motor_ids'] == [2]:
                r['last_telemetry']['fault'] = 3
        self.mutate = fault
        with self.assertRaises(MotorError):
            self.exercise()
        self.assertEqual(len(self.calls), 6)
        summary = json.loads((self.folder / 'summary.json').read_text())
        self.assertEqual(summary['outcome'], 'failed')
        self.assertEqual(summary['current_test'], 'round01-m2')

    def test_confirmation_required_before_any_physical_owner(self):
        with redirect_stdout(io.StringIO()), self.assertRaises(ValueError):
            run_sequence(folder=self.folder, simulate=False, runner=self.runner)
        self.assertFalse(self.calls)

    def test_unreviewed_id_speed_slot_or_trip_rejected(self):
        for motor, rpm in [(0, 1.), (True, 2.), (5, 1.), (4, 0.), (3, math.nan), (3, 4.31)]:
            with self.assertRaises(ValueError):
                BenchPlan.single(motor, rpm)
        p = BenchPlan.single(3, 2.)
        for plan, opts in [(replace(p, motor_slots=(2,)), {}), (p, dict(ramp_trip_7=True))]:
            with self.assertRaises(ValueError):
                run(simulate=True, plan=plan, bus_factory=lambda *a, **k: self.fail('opened'), **opts)
