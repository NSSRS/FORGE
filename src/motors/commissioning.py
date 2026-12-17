#!/usr/bin/env python3
"""Bounded ENCOS bench motion through the existing single MotorBus owner.

The compatibility launcher retains its historical three-motor CAN1 defaults.
The fourth-motor launcher uses the commissioned split bus and a 5 RPM trial.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

from motors import MotorBus, MotorConfig, MotorError
from motors.encos_governor import SingleMotorGovernor

INTERFACE = 'enp86s0'
MOTOR_IDS = (1, 2, 3)
TARGET_RPM = 30.0
COMMAND_DURATION_S = 2.0
CURRENT_CEILING_A = 2.0
WELD_RPM = 2.865
COMMAND_PERIOD_S = 0.02
STOP_THRESHOLD_RPM = 0.5
STOP_TIMEOUT_S = 1.5
# Leg duration -> seconds spent on each cubic edge, including deceleration.
RAMP_TIMES = {1: 0.4, 10: 2.0}
STARTUP_CHECK_RPM = 2.0
RAMP_PERIOD_S = SingleMotorGovernor.PERIOD_S
RAMP_STOP_SAMPLES = 3
RAMP_STOP_FRESH_S = 0.05
ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class BenchPlan:
    motor_ids: tuple[int, ...] = MOTOR_IDS
    motor_slots: tuple[int, ...] = (0, 1, 2)
    rpm: float = TARGET_RPM
    seconds: float = COMMAND_DURATION_S
    bidirectional: bool = False
    interface: str = INTERFACE
    isolated: bool = False

    @classmethod
    def single(cls, motor_id, rpm, *, interface=INTERFACE):
        governor = SingleMotorGovernor(motor_id, rpm)
        return cls(motor_ids=(motor_id,), motor_slots=(governor.slot,), rpm=rpm,
                   seconds=10., bidirectional=True, interface=interface, isolated=True)

    @classmethod
    def first(cls, *, interface=INTERFACE):
        return cls.single(1, SingleMotorGovernor.BASE_RPM, interface=interface)

    @classmethod
    def fourth(cls, *, only=False, interface=INTERFACE):
        return cls(
            motor_ids=(4,) if only else (1, 2, 3, 4),
            motor_slots=(4,) if only else (0, 1, 3, 4),
            rpm=5.0,
            seconds=1.0,
            bidirectional=True,
            interface=interface,
        )


def configs(plan=None) -> list[MotorConfig]:
    plan = plan or BenchPlan()
    ceiling = max(SingleMotorGovernor.BASE_RPM, plan.rpm) if plan.isolated else plan.rpm
    return [MotorConfig(i, -720.0, 720.0, ceiling, CURRENT_CEILING_A)
            for i in plan.motor_ids]


def ramp_command(target, elapsed, duration, *, ramp_s=None, rise_pause_s=0.):
    """Blend to and from the signed plateau with zero slope at each end."""
    if ramp_s is None:
        ramp_s = RAMP_TIMES[duration]
    u = max(0., min(1., (elapsed - rise_pause_s) / ramp_s, (duration - elapsed) / ramp_s))
    # Clamp before multiplying so the last ulp cannot exceed the native cap.
    return target * min(1., u * u * (3. - 2. * u))


def isolated_timing(samples):
    """Summarize completed host ticks after close, including a partial leg on fault."""
    result = {}
    for name in ('positive', 'negative'):
        leg = [s for s in samples if s['stage'] == name and 'controller' in s]
        if len(leg) < 2:
            continue
        times = [s['leg_elapsed_s'] for s in leg]
        span = times[-1] - times[0]
        if span <= 0:
            continue
        speeds = [abs(s['target_rpm']) for s in leg]
        summary = dict(host_hz=(len(leg) - 1) / span,
                       max_host_gap_ms=1000 * max(b-a for a, b in zip(times, times[1:])),
                       max_up_step_rpm=max(0., max(b-a for a, b in zip(speeds, speeds[1:]))),
                       rise_pause_s=leg[-1]['controller']['rise_pause_s'],
                       bridge_exchange_hz=None)
        start, end = leg[0]['telemetry'], leg[-1]['telemetry']
        dt = end['captured_monotonic_s'] - start['captured_monotonic_s']
        if start.get('exchanges') is not None and end.get('exchanges') is not None and dt > 0:
            summary['bridge_exchange_hz'] = (end['exchanges'] - start['exchanges']) / dt
        result[name] = summary
    return result


def print_states(bus, label, plan=None):
    plan = plan or BenchPlan()
    print(label, flush=True)
    for motor_id in plan.motor_ids:
        state = bus.state(motor_id)
        print(f'  motor {motor_id}: position={state.position_deg!r} deg, '
              f'velocity={state.velocity_rpm!r} rpm, current={state.current_a!r} A, '
              f'temperature={state.temperature_c!r} C, error={state.error}', flush=True)


def run(*, simulate, plan=None, report_path=None, bus_factory=MotorBus, query_only=False,
        gentle_ramp=False, ramp_trip_7=False, ramp_leg_seconds=None, startup_check=False,
        weld_trip_6=False, clock=time.monotonic, sleep=time.sleep):
    plan = plan or BenchPlan()
    single_id = None
    if plan.isolated or (len(plan.motor_ids) == 1 and plan != BenchPlan.fourth(
            only=True, interface=plan.interface)):
        if (len(plan.motor_ids) != 1 or gentle_ramp or ramp_trip_7 or startup_check
                or ramp_leg_seconds is not None
                or plan != BenchPlan.single(plan.motor_ids[0], plan.rpm, interface=plan.interface)):
            raise ValueError('Invalid isolated profile or conflicting four-motor options')
        single_id = plan.motor_ids[0]
    if weld_trip_6 and (query_only or single_id != 1 or plan.rpm != WELD_RPM):
        raise ValueError('6 RPM trip requires the isolated 2.865 RPM motor 1 trial')
    if gentle_ramp and (query_only or plan != BenchPlan.fourth(interface=plan.interface)):
        raise ValueError('Gentle ramp requires the four-motor bidirectional motion test')
    if ramp_trip_7 and not gentle_ramp:
        raise ValueError('The 7 RPM feedback trip requires --four-motors --gentle-ramp')
    if ramp_leg_seconds is not None:
        if (not gentle_ramp or type(ramp_leg_seconds) is not int
                or ramp_leg_seconds not in RAMP_TIMES):
            raise ValueError(f'Use --gentle-ramp with a leg duration from {tuple(RAMP_TIMES)} seconds')
        plan = replace(plan, seconds=float(ramp_leg_seconds))
    if startup_check:
        if not gentle_ramp or ramp_leg_seconds != 10 or ramp_trip_7:
            raise ValueError('Startup check requires the 10 s gentle ramp without --ramp-trip-7')
        # Set the native command ceiling too. Its standard +1 RPM feedback trip applies.
        plan = replace(plan, rpm=STARTUP_CHECK_RPM)
    governor = (SingleMotorGovernor(single_id, plan.rpm, weld_trip_6=weld_trip_6)
                if single_id and not query_only else None)
    if governor:
        gentle_ramp = True
    # Reserve output before acquiring any motor owner; never overwrite evidence.
    output = None
    if report_path is not None:
        report_path = Path(report_path)
        report_path.parent.mkdir(parents=True, exist_ok=True)
        output = report_path.open('x')
    report = dict(schema='forge.encos_bench', version=1, simulated=simulate,
                  hardware_qualified=False, interface=plan.interface,
                  motor_ids=list(plan.motor_ids), motor_slots=list(plan.motor_slots),
                  target_rpm=plan.rpm, command_seconds=plan.seconds,
                  phase_current_ceiling_a=CURRENT_CEILING_A,
                  bidirectional=plan.bidirectional, stages=[], samples=[],
                  outcome='failed', error=None, owner_closed=False,
                  can_freshness_verified=False)
    if query_only:
        report.update(schema='forge.encos_idle_feedback', target_rpm=None, command_seconds=0,
                      bidirectional=False, observation_seconds=2.0)
    if gentle_ramp:
        ramp_s = governor.ramp_s if governor else RAMP_TIMES[plan.seconds]
        report.update(observation_seconds=2.0, profile='cubic_ramp', ramp_seconds=ramp_s,
                      startup_check=startup_check, plateau_seconds=plan.seconds - 2 * ramp_s,
                      planned_motion_seconds=2 * plan.seconds,
                      command_period_s=RAMP_PERIOD_S, peak_reference_accel_rpm_s=1.5 * plan.rpm / ramp_s,
                      speed_trip_rpm=7.0 if ramp_trip_7 else plan.rpm + 1.0,
                      stop_observations_required=RAMP_STOP_SAMPLES,
                      stop_max_age_s=RAMP_STOP_FRESH_S, target_basis='host_request_before_native_slew')
    if governor:
        report.update(profile=f'motor{single_id}_governor', position_window_s=governor.WINDOW_S,
                      travel_limit_deg=governor.travel_limit_deg, speed_trip_rpm=governor.trip_rpm,
                      current_warning_a=governor.CURRENT_WARNING_A,
                      speed_warning_rpm=governor.warning_rpm,
                      speed_margin_fraction=governor.SPEED_MARGIN,
                      speed_trip_reserve_rpm=governor.TRIP_RESERVE_RPM,
                      speed_confirmations=governor.SPEED_CONFIRMATIONS,
                      near_trip_window_s=governor.PEAK_WINDOW_S,
                      ripple_window_s=governor.RIPPLE_WINDOW_S,
                      ripple_count_each_side=governor.RIPPLE_COUNT,
                      near_trip_rpm=governor.trip_rpm - governor.TRIP_RESERVE_RPM,
                      tracking_error_rpm=governor.TRACKING_ERROR_RPM,
                      backoff_rpm=governor.BACKOFF_RPM, settle_s=governor.SETTLE_S)
        if weld_trip_6:
            report.update(profile='motor1_weld_trip_6', sustained_trip_rpm=governor.sustained_rpm,
                          sustained_trip_samples=2, confirmation_timeout_s=.030,
                          min_peak_command_rpm=2., ripple_window_s=None, ripple_count_each_side=None,
                          near_trip_window_s=None, near_trip_rpm=None)
    bus = None
    started = clock()

    def sample(stage, target):
        telemetry = bus.snapshot()
        report['samples'].append(dict(elapsed_s=clock()-started, stage=stage,
                                      target_rpm=target, telemetry=telemetry))
        if single_id:
            rows = telemetry['motors']
            if (len(rows) != 1 or (rows[0]['motor_id'], rows[0]['slot']) != (single_id, plan.motor_slots[0])
                    or rows[0]['error'] or telemetry['fault'] or telemetry['failed_exchanges']):
                raise MotorError(f'Unexpected motor {single_id} identity, transport or feedback fault')
            if not telemetry['simulated'] and (telemetry['last_wkc'], telemetry['expected_wkc']) != (3, 3):
                raise MotorError('Unexpected EtherCAT working counter')
        return telemetry

    def stop_and_check(*, starting=False):
        stop_start = clock()
        last = {i: stop_start for i in plan.motor_ids}
        settled = {i: 0 for i in plan.motor_ids}
        while clock() - stop_start < STOP_TIMEOUT_S:
            bus.stop()
            bus.check()
            snapshot = sample('startup_zero' if starting else 'stop', 0.0)
            if gentle_ramp:
                # A cached low-speed sample from deceleration cannot authorize reversal.
                for row in snapshot['motors']:
                    i = row['motor_id']
                    stamp, rpm = row['velocity_observed_s'], row['velocity_rpm']
                    if stamp is not None and stamp > last[i]:
                        if starting and (rpm is None or not math.isfinite(rpm) or abs(rpm) >= STOP_THRESHOLD_RPM):
                            raise MotorError(f'Motor {i} did not start at rest with a zero command ({rpm} RPM)')
                        last[i] = stamp
                        settled[i] = settled[i] + 1 if rpm is not None and abs(rpm) < STOP_THRESHOLD_RPM else 0
                if all(settled[i] >= RAMP_STOP_SAMPLES
                       and 0 <= snapshot['captured_monotonic_s'] - last[i] < RAMP_STOP_FRESH_S
                       for i in plan.motor_ids):
                    bus.check()
                    return
            else:
                states = [bus.state(i) for i in plan.motor_ids]
                if all(s.velocity_rpm is not None and abs(s.velocity_rpm) < STOP_THRESHOLD_RPM
                       for s in states):
                    return
            sleep(RAMP_PERIOD_S if gentle_ramp else COMMAND_PERIOD_S)
        raise MotorError('Motors did not report below 0.5 RPM before stop timeout')

    def observe_idle():
        previous = {}
        baseline = None
        changes = {i: 0 for i in plan.motor_ids}
        peaks = {i: 0.0 for i in plan.motor_ids}
        until = clock() + report['observation_seconds']
        while clock() < until:
            bus.check()
            snapshot = sample('query_only', None)
            if snapshot['fault'] or {row['motor_id'] for row in snapshot['motors']} != set(plan.motor_ids):
                raise MotorError('Incomplete or faulted idle feedback snapshot')
            for row in snapshot['motors']:
                motor = row['motor_id']
                if single_id:
                    angle = row['position_deg']
                    if baseline is None:
                        baseline = angle
                    if angle is None or not math.isfinite(angle) or abs(angle - baseline) > .1:
                        raise MotorError(f'Motor {single_id} idle position missing or moving')
                stamp = row['position_observed_s']
                if stamp is None:
                    raise MotorError(f'No accepted idle position for motor {motor}')
                age = snapshot['captured_monotonic_s'] - stamp
                peaks[motor] = max(peaks[motor], age * 1000)
                if not math.isfinite(age) or not 0 <= age <= 0.25:
                    raise MotorError(f'Motor {motor} idle position is {age:.3f} s old')
                if motor in previous and stamp < previous[motor]:
                    raise MotorError(f'Motor {motor} idle timestamp moved backwards')
                if motor in previous and stamp > previous[motor]:
                    changes[motor] += 1
                previous[motor] = stamp
            sleep(COMMAND_PERIOD_S)
        if not all(changes.values()):
            raise MotorError(f'Idle position timestamps did not advance for every motor: {changes}')
        idle = dict(observed_updates=changes, peak_observed_age_ms=peaks)
        if gentle_ramp:
            report['idle_check'] = idle
        else:
            report['stages'].append(idle)
        for motor in plan.motor_ids:
            print(f'Motor {motor}: {changes[motor]} observed updates, '
                  f'peak sampled age {peaks[motor]:.1f} ms', flush=True)

    def run_motion():
        if weld_trip_6:
            print('Motor 1 only. Pause the rise at 3.615 RPM, reduce after three consecutive warnings. '
                  'Stop on two readings above 3.865 RPM or one above 6 RPM. '
                  'Only allow a single in-direction peak at commands of 2 RPM or more. '
                  'Require recovery within 30 ms.', flush=True)
        elif governor:
            print(f'Limit the ramp early on repeated speed swings in '
                  f'{governor.RIPPLE_WINDOW_S*1000:g} ms. Any reduction blocks a speed pass.', flush=True)
            print(f'Motor {single_id} only (slot {governor.slot}). '
                  f'At {governor.warning_rpm:.3f} RPM feedback, pause acceleration. '
                  f'Reduce the cap after {governor.SPEED_CONFIRMATIONS} consecutive '
                  f'high observations or {governor.SPEED_CONFIRMATIONS} separate peaks '
                  f'within {governor.TRIP_RESERVE_RPM:g} RPM of the trip in '
                  f'{governor.PEAK_WINDOW_S*1000:g} ms.', flush=True)
        if gentle_ramp:
            print(f"Gentle ramp: {ramp_s:g} s up, {report['plateau_seconds']:g} s at {plan.rpm:g} RPM, "
                  f"{ramp_s:g} s down per direction. "
                  f"Feedback trip above {report['speed_trip_rpm']:g} RPM in either direction. "
                  'Checking idle feedback before motion.', flush=True)
            observe_idle()
        if not simulate:
            print(f'HARDWARE MOTION: IDs {plan.motor_ids}, slots {plan.motor_slots}; '
                  f'{plan.rpm:g} RPM, {plan.seconds:g} s per direction, '
                  f'{CURRENT_CEILING_A:g} A phase-current ceiling. Secure all outputs.', flush=True)
            for remaining in (3, 2, 1):
                print(f'Starting in {remaining}...', flush=True)
                bus.check()
                sleep(1.)
        if gentle_ramp and plan.seconds == 10:
            # Activate Mode 2 at exactly zero. Position-only queries cannot verify speed.
            for motor_id in plan.motor_ids:
                bus.velocity(motor_id, 0.0)
            stop_and_check(starting=True)
        for direction in ((1, -1) if plan.bidirectional else (1,)):
            target = direction * plan.rpm
            positions = {i: bus.state(i).position_deg for i in plan.motor_ids}
            if governor:
                governor.start_leg(direction, positions[single_id])
                peak_request = 0.
                reductions = 0
            observed = {i: False for i in plan.motor_ids}
            phase_start = clock()
            previous = now = deadline = phase_start
            while True:
                elapsed = now - phase_start
                if gentle_ramp and now - previous > 3 * RAMP_PERIOD_S:
                    raise MotorError('Ramp update delayed over 30 ms; aborting without catch-up')
                if now >= phase_start + plan.seconds:
                    break
                previous = now
                command = target
                if gentle_ramp:
                    command = ramp_command(target, elapsed, plan.seconds, ramp_s=ramp_s,
                                           rise_pause_s=governor.rise_pause_s if governor else 0.)
                    if governor and elapsed >= plan.seconds - ramp_s:
                        # Never accelerate past the original start of deceleration.
                        command = direction * min(abs(command), governor.previous)
                if governor:
                    bus.check()
                    command, decision = governor.step(command, elapsed, bus.snapshot())
                    peak_request = max(peak_request, abs(command))
                    reductions += int(decision['reduced'])
                for i in plan.motor_ids:
                    bus.velocity(i, command)
                bus.check()
                snapshot = sample('positive' if direction > 0 else 'negative', command)
                if gentle_ramp:
                    report['samples'][-1]['leg_elapsed_s'] = elapsed
                    if governor:
                        report['samples'][-1]['controller'] = decision
                    if snapshot['fault']:
                        raise MotorError('Driver fault during ramp')
                for i in plan.motor_ids:
                    velocity = bus.state(i).velocity_rpm
                    observed[i] |= velocity is not None and velocity * direction >= STOP_THRESHOLD_RPM
                if governor:
                    # Absolute 100 Hz deadlines include time spent in the controller.
                    # Drop a missed slot rather than issue a burst of catch-up requests.
                    deadline += RAMP_PERIOD_S
                    finished = clock()
                    if deadline - finished < RAMP_PERIOD_S / 2:
                        deadline = finished + RAMP_PERIOD_S
                    sleep(max(0., min(deadline, phase_start + plan.seconds) - finished))
                else:
                    sleep(RAMP_PERIOD_S if gentle_ramp else COMMAND_PERIOD_S)
                now = clock()
            stop_and_check()
            missing = [i for i, seen in observed.items() if not seen]
            if missing:
                raise MotorError(f'No signed motion feedback for motor IDs: {missing}')
            stage = dict(
                target_rpm=target,
                below_half_rpm=True,
                travel_deg={str(i): bus.state(i).position_deg - positions[i] for i in plan.motor_ids},
            )
            if governor:
                travel = direction * stage['travel_deg'][str(single_id)]
                if not .5 < travel <= governor.travel_limit_deg:
                    raise MotorError(f'Motor {single_id} travel check failed ({travel:.3f} deg)')
                stage.update(ending_cap_rpm=governor.cap, peak_request_rpm=peak_request,
                             speed_warning_events=governor.speed_events, cap_reductions=reductions)
                print(f'Motor {single_id} peak request {peak_request:.3f} RPM, '
                      f'{governor.speed_events} speed warnings, {reductions} cap reductions. '
                      f'Ending cap {governor.cap:.3f} RPM.', flush=True)
            report['stages'].append(stage)
            print(f'Stop check complete for target {target:+g} RPM. Travel in degrees {stage["travel_deg"]}', flush=True)

    try:
        kwargs = dict(simulate=True) if simulate else dict(interface=plan.interface, execute=True)
        if ramp_trip_7:
            kwargs['ramp_trip_7'] = True
        if weld_trip_6:
            kwargs['weld_trip_6'] = True
        bus = bus_factory(configs(plan), motor_slots=plan.motor_slots, **kwargs)
        bus.wait_ready(timeout=3.0)  # Every selected ID is required, without omission.
        sample('initial', None)
        print_states(bus, 'Initial feedback:', plan)
        if query_only:
            observe_idle()
        else:
            run_motion()
        print_states(bus, 'Final feedback:', plan)
        report['outcome'] = 'passed'
    except BaseException as error:
        report['error'] = f'{type(error).__name__}: {error}'
        raise
    finally:
        try:
            if bus is not None:
                try:
                    report['last_telemetry'] = bus.snapshot()
                finally:
                    bus.close()
                    report['owner_closed'] = True
        except Exception as error:
            report['outcome'] = 'failed'
            report['close_error'] = f'{type(error).__name__}: {error}'
            raise
        finally:
            if governor:
                report['timing'] = isolated_timing(report['samples'])
            if output is not None:
                with output:
                    json.dump(report, output, indent=2, allow_nan=False)
                    output.write('\n')
                print(f'Report: {report_path}', flush=True)
    if query_only:
        print('Idle check complete. All selected motors supplied recurring positions.', flush=True)
    elif governor:
        print('Motion and stop checks complete. Target speed is graded separately.', flush=True)
    else:
        print('PASS: every selected motor reported both commanded motion and stop.', flush=True)
    return report


def main(*, default_four_motors=False):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--simulate', action='store_true')
    mode.add_argument('--execute', action='store_true')
    mode.add_argument('--query-only', action='store_true',
                      help='observe idle position updates on hardware for two seconds')
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--motor1-only', action='store_true',
                           help='Motor 1 only, CAN1 slot 0. Feedback governor, 2 RPM cap, 10 s each way')
    selection.add_argument('--motor4-only', action='store_true', help='Only CAN ID 4, PDO slot 4 on CAN2')
    selection.add_argument('--four-motors', action='store_true', help='Require IDs 1,2,3,4 in slots 0,1,3,4')
    parser.add_argument('--gentle-ramp', action='store_true',
                        help='Four motors only. Cubic ramps take 0.4 s for 1 s legs and 2 s for 10 s legs')
    parser.add_argument('--ramp-trip-7', action='store_true',
                        help='Four-motor gentle ramp only. Trip above 7 RPM feedback, keep commands at or below 5 RPM')
    parser.add_argument('--ramp-leg-seconds', type=int, choices=tuple(RAMP_TIMES),
                        help='Seconds per direction including both ramps. Gentle ramp only. Default 1')
    parser.add_argument('--startup-check', action='store_true',
                        help='Ten-second gentle ramp only. Use a 2 RPM cap and 3 RPM feedback trip')
    parser.add_argument('--interface', default=INTERFACE)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    if args.motor1_only:
        plan = BenchPlan.first(interface=args.interface)
    elif args.motor4_only or args.four_motors or default_four_motors:
        plan = BenchPlan.fourth(only=args.motor4_only, interface=args.interface)
    else:
        plan = BenchPlan(interface=args.interface)
    report_name = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ') + '.json'
    report_path = args.report or ROOT / 'build/encos/sessions' / report_name
    try:
        run(simulate=args.simulate, plan=plan, report_path=report_path, query_only=args.query_only,
            gentle_ramp=args.gentle_ramp, ramp_trip_7=args.ramp_trip_7,
            ramp_leg_seconds=args.ramp_leg_seconds, startup_check=args.startup_check)
    except (MotorError, ValueError, OSError, KeyboardInterrupt) as error:
        print(f'FAIL: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
