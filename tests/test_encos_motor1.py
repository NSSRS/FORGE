"""Closed-loop tests using synthetic shaft feedback and the MotorBus simulator."""
import source_paths
from contextlib import redirect_stdout
from dataclasses import replace
import io
import unittest

from motors import MotorBus, MotorError
from motors.commissioning import BenchPlan, ramp_command, run
from motors.encos_governor import SingleMotorGovernor
from motors.encos_motor1 import Motor1Governor
from test_encos_commissioning import Clock


def observation(t, position, speed, current=.2):
    motor = dict(motor_id=1, slot=0, error=0, position_deg=position, velocity_rpm=speed,
                 current_a=current, velocity_observed_s=t, position_observed_s=t, electrical_observed_s=t)
    return dict(captured_monotonic_s=t, motors=[motor], fault=0, failed_exchanges=0)


class GovernorTests(unittest.TestCase):
    def test_weld_trip_6_allows_isolated_peaks_and_requires_fresh_recovery(self):
        for sign in (1, -1):
            g = SingleMotorGovernor(1, 2.865, weld_trip_6=True)
            g.start_leg(sign, 0.)
            g.previous = 2.865
            for tick in range(1, 42):
                t = tick / 100
                i = (tick-1) // 2
                speed = 4.153 if i % 2 == 0 else 1.577
                snap = observation(t, sign*2.865*6*t, sign*speed)
                snap['motors'][0]['velocity_observed_s'] = (2*i+1) / 100
                cmd, info = g.step(sign*2.865, t, snap)
                self.assertFalse(info['reduced'])
                self.assertEqual(cmd, sign*2.865)
            with self.assertRaisesRegex(MotorError, 'Repeated'):
                g.step(sign*2.865, .43, observation(.43, sign*2.865*6*.43, sign*3.866))
            for case in ('hard', 'late', 'stale', 'wrong'):
                g.start_leg(sign, 0.)
                g.previous = 2.865
                if case in ('late', 'stale'):
                    g.step(sign*2.865, .01, observation(.01, 0., sign*4.153))
                    sample = observation(.03, 0., sign*4.153)
                    sample['motors'][0]['velocity_observed_s'] = .01
                    g.step(sign*2.865, .03, sample)
                    snap = observation(.05, 0., sign*2.865)
                    if case == 'stale':
                        snap['motors'][0].update(velocity_observed_s=.01, velocity_rpm=sign*4.153)
                else:
                    snap = observation(.01, 0., sign*(6.001 if case == 'hard' else -4.1))
                with self.assertRaises(MotorError):
                    g.step(sign*2.865, snap['captured_monotonic_s'], snap)

    def test_weld_ripple_first_near_trip_peak_with_two_distinct_lows(self):
        for sign in (1, -1):
            for speeds in ((1.499, 1.665, 3.668), (3.668, 1.499, 1.665),
                           (1.499, 3.668, 1.665), (1.499, 1.665, 3.60)):
                g = SingleMotorGovernor(1, 2.865)
                g.start_leg(sign, 0.)
                g.previous = 2.603
                for tick in range(1, 6):
                    t = tick / 100
                    i = (tick-1) // 2
                    snap = observation(t, sign*2.603*6*t, sign*speeds[i])
                    snap['motors'][0]['velocity_observed_s'] = (2*i+1) / 100
                    cmd, info = g.step(sign*2.603, t, snap)
                    self.assertEqual(info['reduced'], tick == 5 and max(speeds) >= 3.615)
                if max(speeds) >= 3.615:
                    self.assertEqual(info['warning'], 'speed_ripple')
                    self.assertAlmostEqual(sign*cmd, 2.603-.015)
                    self.assertAlmostEqual(g.cap, 3.615*2.603/3.668-.25)
                with self.assertRaisesRegex(MotorError, 'exceeded'):
                    g.step(sign*2.603, .06, observation(.06, 0., sign*4.153))

    def test_load_feedback_limits_without_catch_up_in_both_directions(self):
        for sign in (1, -1):
            for reason in ('current', 'tracking', 'speed'):
                with self.subTest(sign=sign, reason=reason):
                    g = Motor1Governor()
                    g.start_leg(sign, 0.)
                    command = position = 0.
                    reductions = []
                    for n in range(1000):
                        t = n / 100
                        reference = ramp_command(sign*2., t, 10.)
                        shaft_rpm = command
                        if reason == 'tracking' and 300 <= n < 315:
                            shaft_rpm *= .6
                        position += shaft_rpm * .06
                        speed = sign*2.7 if reason == 'speed' and 300 <= n <= 302 else shaft_rpm
                        amps = -1.1 if reason == 'current' and n == 300 else .2
                        old = command
                        command, info = g.step(reference, t, observation(t, position, speed, amps))
                        self.assertTrue(0 <= sign*command <= abs(reference))
                        self.assertLessEqual(abs(command-old), .01500001)
                        if info['reduced']:
                            reductions.append(info['warning'])
                        if 340 < n < 790:
                            self.assertAlmostEqual(sign*command, 1.75)
                    self.assertEqual(reductions, [reason])
                    g.start_leg(-sign, position)
                    self.assertEqual(g.cap, 1.75)

    def test_margin_is_for_feedback_only_and_leaves_room_for_raw_trip(self):
        for rpm, warn, trip in [(1., 1.30, 3.), (1.5, 1.95, 3.), (2., 2.60, 3.),
                                (2.5, 3.25, 3.5), (4.3, 5.05, 5.30)]:
            g = SingleMotorGovernor(1, rpm)
            self.assertAlmostEqual(g.warning_rpm, warn)
            self.assertAlmostEqual(g.trip_rpm, trip)
            self.assertEqual(g.cap, rpm)
            for sign in (1, -1):
                g.start_leg(sign, 0.)
                with self.assertRaises(MotorError):
                    g.step(sign*(rpm + .01), 0., observation(0., 0., 0.))
                with self.assertRaisesRegex(MotorError, 'exceeded'):
                    g.step(0., 0., observation(0., 0., sign*(trip + .001)))
        self.assertEqual(Motor1Governor.SPEED_WARNING_RPM, Motor1Governor().warning_rpm)

    def test_isolated_peak_and_cached_velocity_hold_then_resume_with_slew(self):
        for sign in (1, -1):
            g = SingleMotorGovernor(1, 4.3)
            g.start_leg(sign, 0.)
            g.previous = 3.3
            for n in range(1, 5):
                t = n / 100
                snap = observation(t, sign*3.3*6*t, sign*5.279)
                snap['motors'][0]['velocity_observed_s'] = .01
                command, info = g.step(sign*4.3, t, snap)
                self.assertEqual(command, sign*3.3)
                self.assertEqual(info['high_speed_samples'], 1)
                self.assertFalse(info['reduced'])
            command, info = g.step(sign*4.3, .05, observation(.05, sign*.99, sign*3.3))
            self.assertEqual(info['high_speed_samples'], 0)
            self.assertEqual(g.speed_events, 1)
            self.assertAlmostEqual(command, sign*3.315)
            self.assertEqual(g.cap, 4.3)

    def test_high_streak_requires_three_distinct_consecutive_observations(self):
        for sign in (1, -1):
            g = SingleMotorGovernor(1, 4.3)
            g.start_leg(sign, 0.)
            g.previous = 4.3
            for n, (speed, count) in enumerate([(5.1, 1), (5.1, 2), (4.3, 0), (5.1, 1),
                                                 (5.1, 1), (5.1, 2), (5.1, 3)], 1):
                t = n / 100
                snap = observation(t, sign*4.3*6*t, sign*speed)
                if n == 5:
                    snap['motors'][0]['velocity_observed_s'] = .04
                command, info = g.step(sign*4.3, t, snap)
                self.assertEqual(info['high_speed_samples'], count)
                self.assertEqual(info['reduced'], n == 7)
            self.assertAlmostEqual(g.cap, 4.05)
            self.assertAlmostEqual(sign * command, 4.285)
            self.assertEqual(g.speed_events, 2)
            g.start_leg(-sign, 0.)
            self.assertEqual(g.high_speed_samples, 0)
            self.assertEqual(g.speed_events, 0)
            self.assertAlmostEqual(g.cap, 4.05)

    def test_pending_speed_never_masks_current_stop_or_bad_timestamp(self):
        g = SingleMotorGovernor(1, 4.3)
        g.start_leg(1, 0.)
        g.previous = 3.
        _, info = g.step(3., .01, observation(.01, .18, 5.2, current=1.1))
        self.assertEqual(info['warning'], 'current')
        self.assertTrue(info['reduced'])
        command, _ = g.step(0., .02, observation(.02, .36, 5.2))
        self.assertEqual(command, 0.)
        frame = observation(.03, .36, 0.)
        frame['motors'][0]['velocity_observed_s'] = .01
        with self.assertRaisesRegex(MotorError, 'velocity time'):
            g.step(0., .03, frame)

    def test_three_separate_near_trip_peaks_in_200ms_reduce_once(self):
        for sign in (1, -1):
            for peaks, expected in [({2, 12, 18}, True), ({2, 14, 24}, False)]:
                g = SingleMotorGovernor(1, 4.3)
                g.start_leg(sign, 0.)
                g.previous = 3.7
                position = 0.
                cuts = []
                for n in range(1, 30):
                    t = n / 100
                    position += sign * g.previous * .06
                    stamp = n - n % 2
                    speed = 5.12 if stamp in peaks else g.previous
                    sample = observation(t, position, sign * speed)
                    sample['motors'][0]['velocity_observed_s'] = stamp / 100
                    _, decision = g.step(sign * 3.7, t, sample)
                    if decision['reduced']:
                        cuts.append((n, decision['warning']))
                self.assertEqual(cuts, [(18, 'repeated_speed_peaks')] if expected else [])
                self.assertEqual(g.speed_events, 3)
                g.start_leg(-sign, position)
                self.assertFalse(g.near_trip_stamps)
                self.assertEqual(g.rise_pause_s, 0.)
                self.assertAlmostEqual(g.cap, 3.45 if expected else 4.3)

    def test_paused_rise_resumes_without_catch_up_and_stops_on_time(self):
        for sign in (1, -1):
            g = SingleMotorGovernor(1, 4.3)
            g.start_leg(sign, 0.)
            cmd = position = 0.
            for n in range(1001):
                t = n / 100
                ref = ramp_command(sign*4.3, t, 10., ramp_s=g.ramp_s,
                                   rise_pause_s=g.rise_pause_s)
                position += cmd * .06
                snap = observation(t, position, sign*5.16 if n in (330, 331) else cmd)
                if n == 331:
                    snap['motors'][0]['velocity_observed_s'] = 3.30
                old = cmd
                cmd, info = g.step(ref, t, snap)
                self.assertFalse(info['reduced'])
                if n in (330, 331):
                    self.assertEqual(cmd, old)
                if n == 332:
                    self.assertAlmostEqual(cmd, ramp_command(sign*4.3, 3.30, 10., ramp_s=4.3))
                    self.assertLess(abs(cmd-old), .012)
                if n >= 570:
                    self.assertAlmostEqual(cmd, ramp_command(sign*4.3, t, 10., ramp_s=4.3))
            self.assertAlmostEqual(g.rise_pause_s, .02)
            self.assertEqual(cmd, 0.)

    def test_ripple_reserves_headroom_before_warning_and_survives_reversal(self):
        for sign in (1, -1):
            g = SingleMotorGovernor(1, 4.3)
            g.start_leg(sign, 0.)
            g.previous = 3.
            # All observations are below 5.05. Re-reading the first high
            # cannot serve as a second distinct observation.
            for n, (stamp, v) in enumerate([(.01, 4.5), (.01, 4.5), (.03, 2.),
                                             (.04, 2.1), (.05, 4.)], 1):
                t = n / 100
                snap = observation(t, sign*18*t, sign*v)
                snap['motors'][0]['velocity_observed_s'] = stamp
                cmd, info = g.step(sign*3., t, snap)
                self.assertEqual(info['reduced'], n == 5)
                self.assertAlmostEqual(cmd, sign*3.)
            self.assertEqual(info['warning'], 'speed_ripple')
            self.assertAlmostEqual(g.cap, 5.05/1.5 - .25)
            self.assertEqual(g.speed_events, 0)
            g.start_leg(-sign, 0.)
            self.assertFalse(g.ripple)
            self.assertAlmostEqual(g.cap, 5.05/1.5 - .25)

    def test_ripple_expires_and_respects_deceleration_and_other_protections(self):
        for case in ('expired', 'decel', 'current', 'trip', 'slew'):
            g = SingleMotorGovernor(1, 4.3)
            g.start_leg(1, 0.)
            g.previous = 3.5
            for n in range(1, 46):
                t = n / 100
                v = {1 if case == 'expired' else 42: 4.95, 43: 2.5, 44: 2.5,
                     45: 5.31 if case == 'trip' else 4.8}.get(n, 3.5)
                snap = observation(t, 21*t, v, 1.1 if case == 'current' and n == 45 else .2)
                ref = 3.49 if case == 'decel' and n == 45 else 3.5
                if case == 'trip' and n == 45:
                    with self.assertRaisesRegex(MotorError, 'exceeded'):
                        g.step(ref, t, snap)
                else:
                    cmd, info = g.step(ref, t, snap)
            if case in ('expired', 'decel'):
                self.assertEqual(g.cap, 4.3)
            elif case in ('current', 'slew'):
                self.assertEqual(info['warning'], 'current' if case == 'current' else 'speed_ripple')
                self.assertAlmostEqual(cmd, 3.485)
                self.assertLess(g.cap, 3.5)

    def test_late_tick_cannot_raise_request_by_more_than_one_period(self):
        g = SingleMotorGovernor(1, 4.3)
        g.start_leg(1, 0.)
        cmd, _ = g.step(2., .024, observation(.024, 0., 0.))
        self.assertAlmostEqual(cmd, .015)

    def test_monotonic_pacing_includes_host_work_and_rejects_long_gaps(self):
        for delay in (.00033, .012, .040):
            clock = Clock()
            def factory(cfg, **options):
                bus = MotorBus(cfg, **options)
                bus._backend.clock, bus._backend.last = clock, clock()
                velocity = bus.velocity
                def cost(i, rpm):
                    velocity(i, rpm)
                    if rpm:
                        clock.sleep(delay)
                bus.velocity = cost
                return bus
            with redirect_stdout(io.StringIO()):
                kwargs = dict(simulate=True, plan=BenchPlan.single(1, 4.3),
                              clock=clock, sleep=clock.sleep, bus_factory=factory)
                if delay > .03:
                    with self.assertRaisesRegex(MotorError, 'without catch-up'):
                        run(**kwargs)
                    continue
                report = run(**kwargs)
            for leg in report['timing'].values():
                self.assertLessEqual(leg['max_up_step_rpm'], .0150001)
                self.assertIsNone(leg['bridge_exchange_hz'])
                if delay < .01:
                    self.assertAlmostEqual(leg['host_hz'], 100.)
                else:
                    self.assertGreater(leg['max_host_gap_ms'], 20.)
                    self.assertLess(leg['host_hz'], 50.)

    def test_stalled_shaft_never_completes_a_leg(self):
        g = Motor1Governor()
        g.start_leg(1, 0.)
        with self.assertRaisesRegex(MotorError, 'stalled|minimum speed'):
            for n in range(200):
                t = n / 100
                g.step(ramp_command(2, t, 10), t, observation(t, 0., 0.))

    def test_invalid_or_faulted_feedback_aborts_before_command(self):
        for fields in (dict(slot=1), dict(motor_id=2), dict(velocity_rpm=3.141),
                       dict(current_a=-2.01), dict(error=1), dict(position_deg=-.6),
                       dict(position_deg=101.), dict(position_deg=float('nan')),
                       dict(velocity_observed_s=None), dict(position_observed_s=-1.),
                       dict(electrical_observed_s=-1.)):
            with self.subTest(fields=fields), self.assertRaises(MotorError):
                g = Motor1Governor()
                g.start_leg(1, 0.)
                frame = observation(0., 0., 0.)
                frame['motors'][0].update(fields)
                g.step(0., 0., frame)

    def test_cannot_select_higher_trip_or_other_mapping(self):
        p = BenchPlan.first()
        for plan, options in [(p, dict(ramp_trip_7=True)), (p, dict(ramp_leg_seconds=1)),
                              (replace(p, motor_slots=(1,)), {}), (replace(p, rpm=5), {})]:
            with self.assertRaises(ValueError):
                run(simulate=True, plan=plan, bus_factory=lambda *a, **k: self.fail('opened'), **options)

    def test_motor1_profile_with_real_simulator(self):
        for idle in (True, False):
            clock, opened = Clock(), []

            def factory(cfg, **options):
                self.assertEqual([c.motor_id for c in cfg], [1])
                self.assertEqual(options, dict(simulate=True, motor_slots=(0,)))
                bus = MotorBus(cfg, **options)
                bus._backend.clock, bus._backend.last = clock, clock()
                opened.append(bus)
                return bus

            with redirect_stdout(io.StringIO()):
                r = run(simulate=True, query_only=idle, plan=BenchPlan.first(),
                        clock=clock, sleep=clock.sleep, bus_factory=factory)
            self.assertTrue(r['owner_closed'])
            self.assertEqual(opened[0]._active, set() if idle else {1})
            if not idle:
                self.assertEqual(r['profile'], 'motor1_governor')
                self.assertEqual(r['speed_trip_rpm'], 3)
                self.assertEqual(r['speed_warning_rpm'], 2.6)
                self.assertEqual(r['speed_confirmations'], 3)
                self.assertEqual(r['speed_margin_fraction'], .3)
                self.assertTrue(all(s['speed_warning_events'] == s['cap_reductions'] == 0
                                    and s['peak_request_rpm'] == 2 for s in r['stages']))
                self.assertEqual([s['target_rpm'] for s in r['stages']], [2, -2])
                for s in r['stages']:
                    self.assertAlmostEqual(s['travel_deg']['1'], 48*s['target_rpm'], delta=.1)
                    self.assertTrue(s['below_half_rpm'])
                self.assertFalse(any(s.get('controller', {}).get('reduced') for s in r['samples']))
