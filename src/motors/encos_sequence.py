"""Individual ENCOS trials with a staged or single-round weld-speed margin test."""
from dataclasses import fields
import json
import math
from pathlib import Path

import yaml

from motor_control.differential import DifferentialDrive
from motors import MotorError
from motors.commissioning import BenchPlan, CURRENT_CEILING_A, INTERFACE, ROOT, WELD_RPM, run
from motors.encos_governor import SLOTS, SingleMotorGovernor


DIRECT_RPM = 4.3


def weld_schedule(root=ROOT, *, direct=False, half_speed=False, weld_speed=False, motor_id=None,
                  weld_trip_6=False):
    """Match weld_app's unscaled weld setting and ChassisOwner.velocity(feed)."""
    if motor_id is not None and (type(motor_id) is not int or motor_id not in SLOTS):
        raise ValueError('Select one of the commissioned motors 1 through 4')
    if weld_trip_6 and (motor_id != 1 or not weld_speed):
        raise ValueError('6 RPM trip requires --motor 1 --weld-speed')
    experiment = json.loads((root / 'src/controls/config/weld_experiment.json').read_text())
    feed = experiment['frequency_hz'] * experiment['feed_distance_per_cycle_mm'] / 1000
    if not 0 < feed <= .012 or not math.isclose(feed * 1000, experiment['feed_mm_s']):
        raise ValueError('Invalid or inconsistent nominal weld feed')

    def chassis(name):
        config = root / 'src/bringup/config' / name
        p = yaml.safe_load(config.read_text())['motor_driver']['ros__parameters']
        values = {f.name: p[f.name] for f in fields(DifferentialDrive)}
        drive = DifferentialDrive(**{k: tuple(v) if isinstance(v, list) else v
                                     for k, v in values.items()})
        if drive.motor_ids != tuple(SLOTS) or p.get('bench_omit_motor_id', 0):
            raise ValueError('Expected the complete four-motor chassis')
        return drive, p

    weld, default = chassis('chassis_four_motor_bench.yaml')
    bench, p = chassis('chassis_four_motor_bench.yaml')
    if (tuple(p['motor_slots']) != tuple(SLOTS.values()) or p['interface'] != INTERFACE
            or p['max_current_a'] != CURRENT_CEILING_A):
        raise ValueError('Unexpected split-bus mapping or current ceiling')
    signed = weld.mix(feed, 0.)
    nominal = max(map(abs, signed))
    goal = 1.5 * nominal
    # mix() can scale all four outputs together. Never accept clipped targets.
    if (signed != bench.mix(feed, 0.) or signed != [nominal, nominal, -nominal, -nominal]
            or nominal >= weld.max_velocity_rpm or goal > bench.max_velocity_rpm
            or nominal <= 1. or goal > SingleMotorGovernor.MAX_STAGE_RPM):
        raise ValueError('Check weld/bench speed, direction, gearing and unscaled goal')
    if sum((direct, half_speed, weld_speed)) > 1:
        raise ValueError('Select a single speed for the direct round')
    if weld_speed:
        if round(nominal, 3) != WELD_RPM or WELD_RPM > min(weld.max_velocity_rpm, bench.max_velocity_rpm):
            raise ValueError('2.865 RPM no longer matches the nominal weld feed or exceeds the speed limit')
        speeds = [WELD_RPM]
    elif half_speed:
        # Scale the automation feed before mixing. The 50% bench margin and
        # the rounding used by --direct-4-3 do not apply to this comparison.
        half_signed = weld.mix(feed / 2, 0.)
        if (half_signed != bench.mix(feed / 2, 0.) or half_signed != [v / 2 for v in signed]
                or nominal / 2 < 1.):
            raise ValueError('Half weld feed is inconsistent or below the 1 RPM bench minimum')
        speeds = [max(map(abs, half_signed))]
    elif direct:
        if round(goal, 1) != DIRECT_RPM or DIRECT_RPM > bench.max_velocity_rpm:
            raise ValueError('4.3 RPM no longer matches the rounded goal or exceeds the bench limit')
        speeds = [DIRECT_RPM]
    else:
        speeds = [1.]
        for target in (nominal, goal):
            while target - speeds[-1] > .5:
                speeds.append(speeds[-1] + .5)
            speeds.append(target)
    # The mixer can match even when a real ChassisOwner would route to a
    # different bus. MotorBus uses sequential slots if the profile omits them.
    default_slots = list(default.get('motor_slots', range(len(weld.motor_ids))))
    comparison = dict(motor_ids=list(weld.motor_ids), default_weld_slots=default_slots,
                      bench_slots=list(p['motor_slots']), same_routing=default_slots == list(p['motor_slots']),
                      default_weld_ceiling_rpm=weld.max_velocity_rpm,
                      four_motor_bench_ceiling_rpm=bench.max_velocity_rpm)
    return dict(direct=direct, half_speed=half_speed, weld_speed=weld_speed,
                phase_current_ceiling_a=CURRENT_CEILING_A, weld_trip_6=weld_trip_6,
                absolute_trip_rpm=6. if weld_trip_6 else None,
                sustained_trip_rpm=WELD_RPM + 1. if weld_trip_6 else None,
                half_weld_feed_mm_s=feed * 1000 / 2 if half_speed else None,
                selected_motors=list(SLOTS) if motor_id is None else [motor_id],
                profile_comparison=comparison,
                feed_mm_s=feed * 1000, wheel_radius_m=weld.wheel_radius_m,
                weld_signed_rpm=signed, nominal_rpm=nominal, goal_rpm=goal, rounds_rpm=speeds)


def check_owner(report, plan, simulated):
    t = report['last_telemetry']
    if (report['outcome'] != 'passed' or not report['owner_closed']
            or report['simulated'] != simulated or t['simulated'] != simulated
            or tuple(report['motor_ids']) != plan.motor_ids or tuple(report['motor_slots']) != plan.motor_slots
            or t['fault'] or t['failed_exchanges']
            or [(m['motor_id'], m['slot'], m['error']) for m in t['motors']]
            != [(plan.motor_ids[0], plan.motor_slots[0], 0)]
            or (not simulated and (t['last_wkc'], t['expected_wkc']) != (3, 3))):
        raise MotorError('Motor identity, transport or shutdown check failed')


def assess_motion(report, plan):
    """Check signed encoder displacement over the steady part of each leg."""
    motor = plan.motor_ids[0]
    if (report['command_seconds'] != 10. or report['target_rpm'] != plan.rpm
            or [s['target_rpm'] for s in report['stages']] != [plan.rpm, -plan.rpm]
            or not all(s['below_half_rpm'] for s in report['stages'])):
        raise MotorError(f'Motor {motor} incomplete motion or stop')
    edge = report['ramp_seconds'] + .20
    held, issues, peaks, reductions = [], [], [], []
    for stage, name in zip(report['stages'], ('positive', 'negative')):
        target = stage['target_rpm']
        if stage['travel_deg'][str(motor)] * target <= 0:
            raise MotorError(f'Motor {motor} wrong travel sign')
        leg = [s for s in report['samples'] if s['stage'] == name]
        if not leg:
            raise MotorError(f'Motor {motor} missing {name} feedback')
        peaks.append(max(abs(s['controller']['reported_rpm']) for s in leg))
        reductions.extend(dict(leg=name, at_s=s['leg_elapsed_s'], reason=s['controller']['warning'],
                               cap_rpm=s['controller']['cap_rpm']) for s in leg if s['controller']['reduced'])
        if stage['ending_cap_rpm'] != plan.rpm or any(s['controller']['reduced'] for s in leg):
            issues.append(f'{name} speed reduced')
        plateau = [s for s in leg if edge <= s['leg_elapsed_s'] <= 10. - edge]
        if not plateau:
            raise MotorError(f'Motor {motor} missing steady feedback')
        first, last = (s['telemetry']['motors'][0] for s in (plateau[0], plateau[-1]))
        span = last['position_observed_s'] - first['position_observed_s']
        if not 10. - 2 * edge - .15 <= span <= 10. - 2 * edge + .15:
            raise MotorError(f'Motor {motor} incomplete encoder window')
        measured = (last['position_deg'] - first['position_deg']) / (6 * span)
        if not math.isfinite(measured) or measured * target <= 0:
            raise MotorError(f'Motor {motor} invalid signed encoder speed')
        held.append(measured)
        if (abs(measured - target) > .10 * plan.rpm
                or any(abs(s['target_rpm'] - target) > .01 * plan.rpm for s in plateau)):
            issues.append(f'{name} speed not held')
    return dict(motor_id=motor, slot=plan.motor_slots[0], measured_rpm=held,
                peak_abs_sampled_rpm=peaks, reductions=reductions,
                ending_cap_rpm=report['stages'][-1]['ending_cap_rpm'], issues=issues)


def run_sequence(*, folder, simulate, query_only=False, direct=False, half_speed=False,
                 weld_speed=False, motor_id=None, weld_trip_6=False,
                 runner=run, confirm=None, capture=None):
    """A fault aborts immediately. A reduced cap or tracking miss blocks the next round."""
    folder = Path(folder)
    schedule = weld_schedule(direct=direct, half_speed=half_speed, weld_speed=weld_speed,
                             motor_id=motor_id, weld_trip_6=weld_trip_6)
    if weld_trip_6 and query_only:
        raise ValueError('Omit the speed profile for idle checks')
    motion_options = dict(weld_trip_6=True) if weld_trip_6 else {}
    motors = tuple(schedule['selected_motors'])
    order = ' -> '.join(map(str, motors))
    print(f'Selected motor IDs: {order}', flush=True)
    comparison = schedule['profile_comparison']
    if not comparison['same_routing']:
        print(f"Routing differs. Default weld slots {comparison['default_weld_slots']}, "
              f"bench slots {comparison['bench_slots']}. This trial uses the bench mapping.", flush=True)
    summary = dict(simulated=simulate, hardware_qualified=False, **schedule,
                   outcome='failed', idle_checked=[], rounds=[])
    if weld_speed:
        print(f"Nominal weld feed {schedule['feed_mm_s']:g} mm/s. "
              f"Target {WELD_RPM:.3f} RPM. Single round only.", flush=True)
    elif half_speed:
        print(f"50% of weld automation feed. {schedule['feed_mm_s']:g} -> "
              f"{schedule['half_weld_feed_mm_s']:g} mm/s. "
              f"Target {schedule['rounds_rpm'][0]:.6f} RPM. No faster round.", flush=True)
    else:
        print(f"Weld {schedule['feed_mm_s']:g} mm/s -> {schedule['nominal_rpm']:.6f} RPM. "
              f"Bench goal (+50%) {schedule['goal_rpm']:.6f} RPM.", flush=True)
    if direct and not query_only:
        print('Single 4.300 RPM round. Lower rounds skipped. Each motor ramps from zero.', flush=True)
    print('Rounds, RPM:', '  '.join(f'{n:.3f}' for n in schedule['rounds_rpm']), flush=True)
    with (folder / 'summary.json').open('x') as output:
        try:
            if not simulate and not query_only:
                if confirm is None or capture is None:
                    raise ValueError('Hardware motion requires interactive round approval and capture')
                confirm(None)
            for motor in motors:
                plan = BenchPlan.single(motor, 1.)
                r = runner(simulate=simulate, plan=plan, query_only=True,
                           report_path=folder / f'idle-m{motor}.json')
                check_owner(r, plan, simulate)
                summary['idle_checked'].append(motor)
            if query_only:
                summary['outcome'] = 'idle_only'
                return summary

            for index, rpm in enumerate(schedule['rounds_rpm'], 1):
                print(f'Round {index}: {rpm:.6f} RPM, motor IDs {order}.', flush=True)
                if not simulate:
                    confirm(rpm)
                results = []
                summary['rounds'].append(dict(rpm=rpm, results=results))
                for motor in motors:
                    plan = BenchPlan.single(motor, rpm)
                    name = folder / f'round{index:02d}-m{motor}'
                    summary['current_test'] = name.name
                    if simulate:
                        r = runner(simulate=True, plan=plan, report_path=name.with_suffix('.json'), **motion_options)
                    else:
                        with capture(name):
                            r = runner(simulate=False, plan=plan, report_path=name.with_suffix('.json'), **motion_options)
                    check_owner(r, plan, simulate)
                    if weld_trip_6 and (r.get('speed_trip_rpm') != 6. or r.get('phase_current_ceiling_a') != 2.
                                        or r.get('sustained_trip_rpm') != WELD_RPM + 1.):
                        raise MotorError('Incorrect motor 1 weld test limits')
                    result = assess_motion(r, plan)
                    results.append(result)
                    for cut in result['reductions']:
                        print(f"Motor {motor} {cut['leg']} at {cut['at_s']:.3f} s. "
                              f"{cut['reason']} lowered the cap to {cut['cap_rpm']:.3f} RPM.", flush=True)
                    forward, reverse = result['measured_rpm']
                    label = 'HOLD. ' + ', '.join(result['issues']) if result['issues'] else 'Speed held'
                    print(f'Motor {motor} target ±{rpm:.3f} RPM. Encoder {forward:+.3f}, {reverse:+.3f} RPM. '
                          f"Peak sampled magnitude {max(result['peak_abs_sampled_rpm']):.3f} RPM. {label}.", flush=True)
                    del summary['current_test']
                if any(result['issues'] for result in results):
                    summary['outcome'] = 'held'
                    return summary
            summary['outcome'] = 'passed'
            return summary
        except BaseException as exc:
            summary['error'] = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            json.dump(summary, output, indent=2, allow_nan=False)
            output.write('\n')
