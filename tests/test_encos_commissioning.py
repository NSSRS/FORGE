"""Bounded commissioning exercises the real MotorBus simulator with a fake clock."""
import source_paths
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from motors import MotorBus, MotorError
from motors.commissioning import BenchPlan, ramp_command, run


class Clock:

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class CommissioningTests(unittest.TestCase):

    def exercise(self, plan, mutate=None, *, query_only=False, gentle_ramp=False, ramp_trip_7=False,
                 ramp_leg_seconds=None, startup_check=False):
        clock = Clock()
        opened = []

        def factory(configs, **kwargs):
            self.assertTrue(kwargs['simulate'])
            bus = MotorBus(configs, **kwargs)
            bus._backend.clock = clock
            bus._backend.last = clock()
            if mutate:
                mutate(bus)
            opened.append(bus)
            return bus
        with redirect_stdout(io.StringIO()):
            result = run(simulate=True, plan=plan, bus_factory=factory, clock=clock,
                         sleep=clock.sleep, query_only=query_only, gentle_ramp=gentle_ramp,
                         ramp_trip_7=ramp_trip_7, ramp_leg_seconds=ramp_leg_seconds,
                         startup_check=startup_check)
        return result, opened[0]

    def test_motor4_retains_physical_slot_and_both_direction_stops(self):
        result, bus = self.exercise(BenchPlan.fourth(only=True))
        self.assertEqual(result['motor_ids'], [4])
        self.assertEqual(result['motor_slots'], [4])
        self.assertEqual([s['target_rpm'] for s in result['stages']], [5, -5])
        self.assertTrue(all((s['below_half_rpm'] for s in result['stages'])))
        self.assertTrue(result['owner_closed'])
        self.assertTrue(bus._closed)
        for s in result['samples']:
            self.assertEqual([m['motor_id'] for m in s['telemetry']['motors']], [4])
            self.assertEqual([m['slot'] for m in s['telemetry']['motors']], [4])

    def test_four_motors_refresh_all_commands_in_split_slots(self):
        result, _ = self.exercise(BenchPlan.fourth())
        self.assertEqual(result['outcome'], 'passed')
        self.assertEqual(result['motor_slots'], [0, 1, 3, 4])
        for stage in result['stages']:
            self.assertEqual(set(stage['travel_deg']), {'1', '2', '3', '4'})
            for value in stage['travel_deg'].values():
                self.assertGreater(value * stage['target_rpm'], 0)
                self.assertLess(abs(value), 35)

    def test_idle_observation_reports_each_motor_without_motion(self):
        result, bus = self.exercise(BenchPlan.fourth(), query_only=True)
        self.assertEqual(result['schema'], 'forge.encos_idle_feedback')
        self.assertFalse(bus._active)
        self.assertTrue(bus._closed)
        self.assertFalse(result['can_freshness_verified'])
        self.assertEqual(set(result['stages'][0]['observed_updates']), {1, 2, 3, 4})
        self.assertTrue(all(n > 0 for n in result['stages'][0]['observed_updates'].values()))

    def test_gentle_ramp_has_bounded_signed_references_and_shorter_travel(self):
        result, bus = self.exercise(BenchPlan.fourth(), gentle_ramp=True)
        self.assertTrue(result['owner_closed'])
        self.assertEqual(result['command_seconds'], 1)
        self.assertEqual(result['speed_trip_rpm'], 6)
        self.assertTrue(all(c.max_current_a == 2 and c.max_velocity_rpm == 5
                            for c in bus.configs.values()))
        self.assertTrue(all(n > 0 for n in result['idle_check']['observed_updates'].values()))
        self.assertEqual(len(result['stages']), 2)
        for leg, name, sign in zip(result['stages'], ('positive', 'negative'), (1, -1)):
            samples = [s for s in result['samples'] if s['stage'] == name]
            self.assertEqual(samples[0]['target_rpm'], 0.)
            self.assertEqual(max(s['target_rpm'] * sign for s in samples), 5.)
            self.assertLess(abs(samples[-1]['target_rpm']), 0.02)
            for a, b in zip(samples, samples[1:]):
                dt = b['leg_elapsed_s'] - a['leg_elapsed_s']
                self.assertLessEqual(abs(a['target_rpm'] - b['target_rpm']), 18.75 * dt + 1e-10)
                self.assertGreaterEqual(b['target_rpm'] * sign, 0)
            for distance in leg['travel_deg'].values():
                self.assertAlmostEqual(distance * sign, 18., delta=0.1)
        for t, speed in [(-.1, 0), (0, 0), (.2, 2.5), (.4, 5), (.6, 5), (.8, 2.5), (1, 0), (1.1, 0)]:
            self.assertAlmostEqual(ramp_command(5, t, 1), speed)

    def test_long_ramp_duration_travel_and_stops(self):
        result, _ = self.exercise(BenchPlan.fourth(), gentle_ramp=True, ramp_trip_7=True,
                                  ramp_leg_seconds=10)
        self.assertEqual(result['command_seconds'], 10)
        self.assertEqual(result['planned_motion_seconds'], 20)
        self.assertEqual(result['ramp_seconds'], 2)
        self.assertEqual(result['plateau_seconds'], 6)
        self.assertEqual(result['peak_reference_accel_rpm_s'], 3.75)
        self.assertEqual(result['speed_trip_rpm'], 7)
        self.assertEqual(result['phase_current_ceiling_a'], 2)
        self.assertEqual([s['target_rpm'] for s in result['stages']], [5, -5])
        for name, sign, leg in zip(('positive', 'negative'), (1, -1), result['stages']):
            samples = [s for s in result['samples'] if s['stage'] == name]
            self.assertAlmostEqual(samples[-1]['leg_elapsed_s'], 10, delta=.011)
            self.assertLess(abs(samples[-1]['target_rpm']), .02)
            self.assertTrue(all(0 <= s['target_rpm'] * sign <= 5 for s in samples))
            self.assertTrue(leg['below_half_rpm'])
            for distance in leg['travel_deg'].values():
                self.assertAlmostEqual(distance * sign, 240., delta=.1)

    def test_startup_check_uses_lower_command_and_native_limit_in_both_directions(self):
        result, bus = self.exercise(BenchPlan.fourth(), gentle_ramp=True,
                                    ramp_leg_seconds=10, startup_check=True)
        self.assertTrue(all(c.max_velocity_rpm == 2 and c.max_current_a == 2
                            for c in bus.configs.values()))
        self.assertFalse(bus._ramp_trip_7)
        self.assertEqual(result['speed_trip_rpm'], 3)
        self.assertEqual(result['peak_reference_accel_rpm_s'], 1.5)
        self.assertEqual(result['planned_motion_seconds'], 20)
        self.assertEqual([s['target_rpm'] for s in result['stages']], [2, -2])
        self.assertAlmostEqual(ramp_command(2, .4, 10), .208)
        self.assertAlmostEqual(ramp_command(-2, 9.6, 10), -.208)
        self.assertAlmostEqual(ramp_command(2, 1, 10), 1.)
        self.assertAlmostEqual(ramp_command(2, 2, 10), 2.)
        samples = result['samples']
        first = next(n for n, s in enumerate(samples) if s['stage'] == 'positive')
        zeros = [s for s in samples[:first] if s['stage'] == 'startup_zero']
        self.assertGreaterEqual(len(zeros), 3)
        self.assertTrue(all(s['target_rpm'] == 0 for s in zeros))
        for sign, name, stage in zip((1, -1), ('positive', 'negative'), result['stages']):
            leg = [s for s in samples if s['stage'] == name]
            self.assertEqual(leg[0]['target_rpm'], 0)
            self.assertTrue(all(0 <= s['target_rpm'] * sign <= 2 for s in leg))
            for a, b in zip(leg, leg[1:]):
                dt = b['leg_elapsed_s'] - a['leg_elapsed_s']
                self.assertLessEqual(abs(b['target_rpm'] - a['target_rpm']), 1.5 * dt + 1e-10)
            for distance in stage['travel_deg'].values():
                self.assertAlmostEqual(distance * sign, 96., delta=.1)

    def test_zero_check_failure_prevents_nonzero_command(self):
        for stale in (False, True):
            commands = []

            def inject(bus):
                snapshot, send = bus.snapshot, bus.velocity

                def changed():
                    frame = snapshot()
                    if commands:
                        row = frame['motors'][2]
                        if stale:
                            row['velocity_observed_s'] = 0.
                        else:
                            row['velocity_rpm'] = -.51
                    return frame

                def record(i, rpm):
                    commands.append(rpm)
                    send(i, rpm)
                bus.snapshot, bus.velocity = changed, record

            with self.assertRaisesRegex(MotorError, 'stop timeout' if stale else 'start at rest'):
                self.exercise(BenchPlan.fourth(), inject, gentle_ramp=True,
                              ramp_leg_seconds=10, startup_check=True)
            self.assertEqual(set(commands), {0.})

    def test_startup_check_rejects_incompatible_profiles_before_open(self):
        for seconds, trip in [(None, False), (1, False), (10, True)]:
            with self.assertRaisesRegex(ValueError, 'Startup check'):
                run(simulate=True, plan=BenchPlan.fourth(), startup_check=True,
                    gentle_ramp=True, ramp_leg_seconds=seconds, ramp_trip_7=trip,
                    bus_factory=lambda *a, **k: self.fail('opened'))

    def test_ramp_duration_rejects_invalid_or_non_ramp_use_before_open(self):
        for seconds, gentle in [(0, True), (-1, True), (11, True), (True, True), (10, False)]:
            with self.subTest(seconds=seconds, gentle=gentle), self.assertRaises(ValueError):
                run(simulate=True, plan=BenchPlan.fourth(), gentle_ramp=gentle,
                    ramp_leg_seconds=seconds, bus_factory=lambda *a, **k: self.fail('opened'))

    def test_higher_trip_only_applies_to_four_motor_ramp(self):
        result, bus = self.exercise(BenchPlan.fourth(), gentle_ramp=True, ramp_trip_7=True)
        self.assertEqual(result['speed_trip_rpm'], 7)
        self.assertEqual(result['target_rpm'], 5)
        self.assertTrue(bus._ramp_trip_7)
        self.assertEqual(result['phase_current_ceiling_a'], 2)
        self.assertEqual([s['target_rpm'] for s in result['stages']], [5, -5])
        with self.assertRaisesRegex(ValueError, 'requires'):
            run(simulate=True, plan=BenchPlan.fourth(), ramp_trip_7=True,
                bus_factory=lambda *a, **k: self.fail('opened'))
        with self.assertRaisesRegex(ValueError, 'requires'):
            MotorBus(tuple(bus.configs.values()), simulate=True, motor_slots=(0, 1, 2, 3),
                     ramp_trip_7=True)

    def test_gentle_ramp_rejects_other_plans_before_opening(self):
        for plan, idle in [(BenchPlan(), False), (BenchPlan.fourth(only=True), False),
                           (BenchPlan.fourth(), True)]:
            with self.assertRaises(ValueError):
                run(simulate=True, plan=plan, gentle_ramp=True, query_only=idle,
                    bus_factory=lambda *a, **k: self.fail('opened'))

    def test_ramp_refuses_stale_idle_or_stop_samples_and_never_reverses(self):
        for during_stop in (False, True):
            commands = []

            def freeze(bus):
                snapshot, send = bus.snapshot, bus.velocity

                def record(i, rpm):
                    if i == 1:
                        commands.append(rpm)
                    send(i, rpm)

                def stale():
                    frame = snapshot()
                    row = frame['motors'][2]
                    if not during_stop:
                        row['position_observed_s'] = 0.
                    elif commands and commands[-1] == 0 and max(commands) == 5:
                        row.update(velocity_observed_s=0., velocity_rpm=0.)
                    return frame
                bus.velocity, bus.snapshot = record, stale

            with self.assertRaisesRegex(MotorError, 'stop timeout' if during_stop else 'idle position'):
                self.exercise(BenchPlan.fourth(), freeze, gentle_ramp=True)
            self.assertEqual(bool(commands), during_stop)
            self.assertFalse(any(rpm < 0 for rpm in commands))

    def test_ramp_aborts_on_scheduler_delay_and_closes(self):
        opened = []

        def delay(bus):
            opened.append(bus)
            original = bus.velocity

            def late(i, rpm):
                original(i, rpm)
                if i == 4 and rpm > 0:
                    bus._backend.clock.sleep(.04)
            bus.velocity = late

        with self.assertRaisesRegex(MotorError, 'without catch-up'):
            self.exercise(BenchPlan.fourth(), delay, gentle_ramp=True)
        self.assertTrue(opened[0]._closed)

    def test_idle_observation_fails_if_one_position_stops_advancing(self):
        def freeze(bus):
            snapshot = bus.snapshot
            def retained():
                sample = snapshot()
                sample['motors'][2]['position_observed_s'] = 0.0
                return sample
            bus.snapshot = retained
        with self.assertRaisesRegex(MotorError, 'Motor 3 idle position'):
            self.exercise(BenchPlan.fourth(), freeze, query_only=True)

    def test_missing_fourth_aborts_before_any_motion_and_records_failure(self):
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder) / 'failure.json'
            opened = []

            def factory(configs, **kwargs):
                bus = MotorBus(configs, **kwargs)
                opened.append(bus)

                def missing(**kwargs):
                    raise MotorError('missing motor IDs: [4]')
                bus.wait_ready = missing
                return bus
            with redirect_stdout(io.StringIO()), self.assertRaisesRegex(MotorError, 'missing motor'):
                run(simulate=True, plan=BenchPlan.fourth(), report_path=report, bus_factory=factory)
            saved = json.loads(report.read_text())
            self.assertEqual(saved['outcome'], 'failed')
            self.assertTrue(saved['owner_closed'])
            self.assertEqual(opened[0]._active, set())
            self.assertEqual(saved['stages'], [])

    def test_fault_is_not_reset_and_owner_closes(self):
        opened = []
        faults_at_close = []

        def fault(bus):
            opened.append(bus)
            original = bus.velocity
            close = bus.close

            def closing():
                faults_at_close.append(bus._backend.fault)
                close()
            bus.close = closing

            def command(motor_id, rpm):
                original(motor_id, rpm)
                bus._backend.fault = 3
            bus.velocity = command
        with self.assertRaisesRegex(MotorError, 'Latched motor fault'):
            self.exercise(BenchPlan.fourth(), fault)
        self.assertTrue(opened[0]._closed)
        self.assertEqual(faults_at_close, [3])

    def test_report_collision_rejects_before_opening_owner(self):
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder) / 'existing.json'
            report.write_text('original')
            with self.assertRaises(FileExistsError):
                run(simulate=True, report_path=report, bus_factory=lambda *a, **k: self.fail('opened'))
            self.assertEqual(report.read_text(), 'original')


if __name__ == '__main__':
    unittest.main()
