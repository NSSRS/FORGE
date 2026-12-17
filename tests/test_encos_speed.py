"""Offline tests for cached observations, aliasing, faults and speed cuts."""
import source_paths
import math
import unittest

from motors.encos_speed import analyze


def trial(rpm=3.136, frequency=26.34):
    samples = []
    for n in range(350):
        t = n / 100
        tv = (n - n % 2) / 100
        ti = t
        m = dict(motor_id=1, slot=0, position_observed_s=tv, position_deg=6*rpm*tv,
                 velocity_observed_s=tv, velocity_rpm=rpm + math.sin(math.tau*frequency*tv),
                 electrical_observed_s=ti, current_a=.2 + .3*math.cos(math.tau*frequency*ti))
        telemetry = dict(motors=[m], simulated=False, failed_exchanges=0, fault=0)
        controller = dict(reduced=n == 12, cap_rpm=abs(rpm), warning='speed_ripple',
                          reported_rpm=m['velocity_rpm'])
        samples.append(dict(leg_elapsed_s=t, target_rpm=rpm, telemetry=telemetry,
                            controller=controller, stage='positive' if rpm > 0 else 'negative'))
    return dict(samples=samples, schema='forge.encos_bench', simulated=False, owner_closed=True,
                target_rpm=4.3, speed_trip_rpm=5.3, motor_ids=[1], motor_slots=[0],
                last_telemetry=samples[-1]['telemetry'])


class SpeedAnalysisTests(unittest.TestCase):
    def test_rates_and_alias_in_both_directions(self):
        for rpm, freq, expected in [(3.136, 26.34, 23.66), (-2.883, 24.22, 24.22)]:
            result = analyze(trial(rpm, freq))
            leg = result['legs']['positive' if rpm > 0 else 'negative']
            self.assertEqual(leg['cuts'][0]['reason'], 'speed_ripple')
            info = leg['steady']
            self.assertAlmostEqual(info['encoder_fit_rpm'], rpm)
            self.assertAlmostEqual(info['electrical_updates_hz'], 100.)
            self.assertAlmostEqual(info['velocity_updates_hz'], 50.)
            self.assertAlmostEqual(info['current_peak_hz'], freq, delta=.01)
            self.assertAlmostEqual(info['velocity_peak_hz'], expected, delta=.01)
            self.assertAlmostEqual(info['current_folded_into_velocity_hz'], expected, delta=.01)
            self.assertAlmostEqual(info['current_cycles_per_rev'], 504., delta=.3)

    def test_does_not_assign_a_frequency_to_dc_or_an_interrupted_ramp(self):
        report = trial(frequency=0.)
        leg = analyze(report)['legs']['positive']
        self.assertIsNone(leg['steady']['current_peak_hz'])
        self.assertIsNone(leg['steady']['velocity_peak_hz'])
        for s in report['samples']:
            s['target_rpm'] = s['leg_elapsed_s']
        report['last_telemetry']['fault'] = 3
        result = analyze(report)
        self.assertEqual(result['driver_fault'], 3)
        self.assertIsNone(result['legs']['positive']['steady'])
        self.assertNotIn('negative', result['legs'])

    def test_gaps_mixed_identity_and_stale_rewrites_fail(self):
        for issue in ('gap', 'id', 'simulation', 'duplicate', 'nan', 'reversed'):
            r = trial()
            s = r['samples'][101]
            m = s['telemetry']['motors'][0]
            if issue == 'gap':
                del r['samples'][80:100]
            elif issue == 'id':
                m['slot'] = 1
            elif issue == 'simulation':
                r['simulated'] = True
            elif issue == 'duplicate':
                m['velocity_rpm'] += .1
            elif issue == 'nan':
                m['current_a'] = math.nan
            else:
                s['leg_elapsed_s'] = .01
            with self.subTest(issue=issue), self.assertRaises(ValueError):
                analyze(r)
