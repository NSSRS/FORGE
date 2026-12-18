"""Review recorded six-axis starts against APW503 standby. No motor transport.

Use the same mapping, A1 branch choice, geometry, stop checks and recovery
search as the controller. A blocked shoulder can be inspected in isolation.
The resulting report has no trajectories and cannot authorize any motion.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from motors.arm_calibration import CHASSIS_STANDBY, number
from motors.arm_endpoint import settled_endpoint
from .calibration import nearest_a1_recovery_branch
from .measured_start import MeasuredStart, RecoveryGeometry
from .path_sampling import geometry_times
from .recovery import RECOVERY_CLEARANCE_MM, recovery_path
from .reference_session import ReferenceSession
from .weld_plan import Settings, WeldGeometry, finite_vector, initial_from_model, move_path, speed_report


SHOULDER = ('collision_411', 'collision_463')
PLATE = ('collision_139', 'collision_463')
ROOT = Path(__file__).resolve().parents[4]


def archived_pose(record, session):
    """Recheck both stationary windows as of capture, never claim current feedback."""
    if record.get('profile_digest') != session.record['profile_digest']:
        raise ValueError('Different motor profile')
    current = session.mapping
    prior = current.document['a4_observation']['source_mapping_fingerprint']
    if record.get('mapping_fingerprint') not in (current.fingerprint, prior):
        raise ValueError('Unrecognized recording calibration')
    if record.get('schema') != 'forge.disabled_feedback_check':
        raise ValueError('Expected a disabled six-axis recording')
    return _capture(record, session.plan)


def _capture(record, plan):
    info = record['controller']
    if (info.get('identity_verified') is not True or info.get('motor_parameter_writes') is not False
            or info.get('motor_targets_sent') is not False):
        raise ValueError('Expected a verified, disabled-only capture')
    if len(record['window_means_deg']) != 2:
        raise ValueError('Expected two disabled observation windows')
    samples = record['samples']
    if len(samples) != 16 or len({s['generation'] for s in samples}) != 16:
        raise ValueError('Expected 16 distinct feedback snapshots')
    for sample in samples:
        if sample.get('fault') is not False or any(row.get('enabled') is not False
                                                    for row in sample['feedback']):
            raise ValueError('Missing or unsafe motor state')
        for row, motor in zip(sample['feedback'], plan['motors']):
            if any(row[key] != motor[key] for key in ('bus', 'can_id', 'feedback_id')):
                raise ValueError('Inconsistent CAN route')
            rad = number(row['raw_position_rad'], 'raw radians')
            if (abs(rad) > motor['ranges']['pmax']
                    or abs(math.degrees(rad) - number(row['raw_position_deg'], 'raw degrees')) > 1e-8):
                raise ValueError('Invalid encoder range or units')
    for window, expected in ((samples[:8], record['window_means_deg'][0]),
                             (samples[8:], record['window_means_deg'][1]),
                             (samples, record['mean_raw_deg'])):
        raw = settled_endpoint(window, window[-1]['host_received_monotonic_s'])
        if not np.allclose(raw, finite_vector(expected, 'saved mean'), rtol=0., atol=1e-8):
            raise ValueError('Stored mean disagrees with disabled feedback')
    return np.array(raw)


def recorded_shoulder(retake, session):
    if (retake.get('schema') != 'forge.disabled_a2_retake' or retake.get('a2_pair_complete') is not True
            or retake.get('profile_digest') != session.record['profile_digest']
            or retake.get('mapping_fingerprint') not in (session.mapping.fingerprint,
                session.mapping.document['a4_observation']['source_mapping_fingerprint'])):
        raise ValueError('Expected a matching A2 retake')
    raw = []
    for i, label in enumerate(('CW', 'CCW')):
        index = retake['selected'][str(i)]
        if type(index) is not int or not 0 <= index < len(retake['captures']):
            raise ValueError('Invalid A2 capture selection')
        step = retake['captures'][index]
        if step['joint'] != 2 or step['kind'] != label:
            raise ValueError('Inconsistent A2 endpoint labels')
        raw.append(float(_capture(step, session.plan)[1]))
    if not 0.5 <= raw[1] - raw[0] < 180:
        raise ValueError('A2 CW and CCW references are ambiguous')
    return raw


def _summary(geometry, start, target):
    settings = Settings()
    path, report = recovery_path(geometry, start, target, settings)
    speed = speed_report(path, settings)
    if (not speed['within_limits'] or not np.array_equal(path.positions[0], start)
            or not np.array_equal(path.positions[-1], target)):
        raise ValueError('Recovery timing or endpoints inconsistent')
    return dict(route=report['route'], checked_edges=report['checked_edges'],
                geometry_samples=len(geometry_times(path)), stops=len(report['waypoint_times_s']),
                kinematic_duration_s=path.duration, speed=speed)


def _shoulder_study(geometry, start, target, references):
    """Measure CCW separation only. The normal path validator still decides the initial leg."""
    report = dict(status='blocked', first_motion_validated=False, direction='CCW')
    if (references is None or not references[0] <= start[1] < target[1] <= references[1]
            or geometry.mapping.joints['2']['model_per_raw'] != -1.):
        return dict(report, reason='No matching inward shoulder reference')
    # The only changes examined here are on A2, within the recorded CW/CCW pair.
    # Stop as soon as the normal checks apply. Never skip an additional stop.
    for j, value in enumerate(start, 1):
        if j != 2:
            geometry.mapping.model(j, float(value))
    limit = min(5., target[1] - start[1])
    previous = None
    for delta in np.linspace(0., limit, math.ceil(limit / .02) + 1):
        raw = start.copy()
        raw[1] += delta
        geometry.observe(raw, clearance_mm=RECOVERY_CLEARANCE_MM)
        stops = {tuple(s['geom_names']):s['distance_mm'] for s in geometry.stops.measure()}
        if any(gap < .1 for key, gap in stops.items() if key != SHOULDER):
            return dict(report, reason='Additional mechanical stop')
        plate = next(geometry.concave.measure())['distance_mm']
        distances = np.array([stops[SHOULDER], plate])
        if previous is not None and np.any(distances < previous - 1e-6):
            return dict(report, reason='A shoulder gap decreased')
        previous = distances
        if distances[0] < .1 or plate < RECOVERY_CLEARANCE_MM:
            continue
        lo, hi = geometry.mapping.raw_limits(2)
        if not lo <= raw[1] <= hi:
            continue
        geometry.check(raw, clearance_mm=RECOVERY_CLEARANCE_MM)
        measured = MeasuredStart(tuple(start), geometry.mapping.fingerprint)
        probe = move_path(start, raw, Settings())
        try:
            RecoveryGeometry(geometry, measured).validate_path(probe, clearance_mm=RECOVERY_CLEARANCE_MM)
        except ValueError as exc:
            report['first_leg_rejection'] = str(exc)
        else:
            # A sampled pass cannot certify the initial, unresolved stop.
            report['reason'] = 'Initial stop unresolved even though subsequent samples passed'
        # Independent counterfactual only. Never return this hypothetical position
        # as a live start or join the two segments into an executable plan.
        report.update(first_clear_sample_ccw_deg=float(delta),
                      modeled_gap_mm=dict(shoulder=float(distances[0]), plate=float(plate)),
                      hypothetical_remaining_route=_summary(geometry, raw, target))
        return report
    return dict(report, reason='No normal handoff in the bounded inspection')


def review(session, current, standby, references=None):
    mapping = session.mapping
    mapping.require_current_a4()
    current = finite_vector(current, 'start')
    target = finite_vector(standby['raw_output_shaft_deg'], 'standby')
    if (standby['mapping_fingerprint'] != mapping.fingerprint or
            not np.allclose(initial_from_model(standby, mapping), target, rtol=0., atol=1e-8)):
        raise ValueError('APW503 standby and calibration disagree')
    mapping, target, branch = nearest_a1_recovery_branch(mapping, current, target)
    target = np.array(target)
    observed = MeasuredStart(tuple(current), mapping.fingerprint)
    observed.check_raw(mapping, current)
    geometry = WeldGeometry(mapping, enforce_spatial_clearance=False)
    geometry.check(target, clearance_mm=RECOVERY_CLEARANCE_MM)
    warnings = geometry.observe(current, clearance_mm=RECOVERY_CLEARANCE_MM)
    stops = list(geometry.stops.measure())
    result = dict(schema='forge.offline_standby_review', version=1, motion_authorized=False,
                  hardware_qualified=False, source_is_historical=True, target='APW503 standby',
                  mapping_fingerprint=mapping.fingerprint, a1_branch=branch, stops=stops,
                  start_warnings=warnings, status='blocked',
                  scope='Kinematics only. Spatial warnings are advisory. Mechanical stops and cable limits apply.')
    if any(row['distance_mm'] < .1 and tuple(row['geom_names']) == SHOULDER for row in stops):
        result['reason'] = 'A2 adjacent stop below 0.1 mm. No checked first movement.'
        try:
            result['shoulder_study'] = _shoulder_study(geometry, current, target, references)
        except ValueError as exc:
            result['study_error'] = str(exc)
        return result
    try:
        result['route'] = _summary(RecoveryGeometry(geometry, observed), current, target)
    except ValueError as exc:
        result['reason'] = str(exc)
    else:
        result['status'] = 'kinematic_route_only'
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--a2-retake', type=Path)
    args = parser.parse_args(argv)
    try:
        session = ReferenceSession(ROOT, ROOT / 'build/arm_tests')
        record = json.loads(args.recording.read_text())
        raw = archived_pose(record, session)
        bounds = recorded_shoulder(json.loads(args.a2_retake.read_text()), session) if args.a2_retake else None
        standby = json.loads((ROOT / 'src/robot_description/config' / CHASSIS_STANDBY).read_text())
        result = review(session, raw, standby, bounds)
        result.update(captured_utc=record['created_utc'], source_mapping=record['mapping_fingerprint'])
    except (KeyError, IndexError, TypeError, ValueError, OSError) as exc:
        result = dict(status='rejected', motion_authorized=False, reason=str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result['status'] == 'kinematic_route_only' else 2
