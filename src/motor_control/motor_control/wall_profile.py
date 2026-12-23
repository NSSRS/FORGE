"""Prepare a dated wall-drive run profile offline; never opens a motor owner."""

import argparse
from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import uuid

import yaml

from motors.current_limits import current_trip_a, resolve_current_limits
from .differential import DifferentialDrive


def prepare(template, current_a, overrides, speed_mm_s, journal):
    result = deepcopy(template)
    p = result['motor_driver']['ros__parameters']
    ids = p['motor_ids']
    if (set(ids) != {1, 2, 3, 4} or len(ids) != 4
            or p.get('bench_omit_motor_id', 0) or p['motor_slots'] != [0, 1, 3, 4]):
        raise ValueError('Wall test requires all four commissioned motor IDs and slots')
    if not math.isfinite(current_a) or not 0 < current_a <= p['max_current_a']:
        raise ValueError('Current ceiling exceeds the candidate template; review a new envelope separately')
    limits = {i: current_a for i in ids}
    if not set(overrides) <= set(ids):
        raise ValueError('Unknown motor ID in current override')
    limits.update(overrides)
    limits = resolve_current_limits(ids, current_a, ids, [limits[i] for i in ids])
    if not math.isfinite(speed_mm_s) or not 0 < speed_mm_s <= 20:
        raise ValueError('Wall trial speed must be greater than zero and at most 20 mm/s')
    if not journal:
        raise ValueError('A unique evidence journal is required for a prepared run')
    p.update(simulate=True, execute=False, mapping_confirmed=False,
             max_current_a=current_a, current_limit_motor_ids=list(ids),
             current_limits_a=[limits[i] for i in ids], telemetry_jsonl=str(journal))
    drive = DifferentialDrive(**{key: p[key] for key in DifferentialDrive.__dataclass_fields__})
    requested = speed_mm_s / 1000 * 60 / (math.tau * drive.wheel_radius_m)
    if max(requested * r * s for r, s in zip(drive.external_ratios, drive.wheel_rpm_scales)) > drive.max_velocity_rpm:
        raise ValueError('Requested speed would be clipped by the motor RPM cap')
    result['keyboard_teleop']['ros__parameters']['speed_m_s'] = speed_mm_s / 1000
    report = dict(format_version=1, hardware_operated=False,
                  motor_model='EC-A4310-P2-36', speed_mm_s=speed_mm_s,
                  current_limits_a=limits,
                  current_trips_a={i: current_trip_a(a) for i, a in limits.items()},
                  nominal_torque_nm={i: 1.4 * a for i, a in limits.items()},
                  torque_basis='nominal 1.4 Nm/A; not calibrated output torque; stall curve differs',
                  pending=['supply/regen capability', 'loaded mass', 'allowed overload duty', 'physical wall qualification'],
                  journal=str(journal))
    return result, report


def main(argv=None, *, default_template=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--template', type=Path, default=default_template, required=default_template is None)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--current-a', type=float, required=True, help='Common upper phase-current budget')
    parser.add_argument('--motor-current', action='append', default=[], metavar='ID=AMPS')
    parser.add_argument('--speed-mm-s', type=float, default=3.)
    args = parser.parse_args(argv)
    try:
        overrides = {}
        for value in args.motor_current:
            key, amps = value.split('=')
            motor_id = int(key)
            if motor_id in overrides:
                raise ValueError('Duplicate motor current override')
            overrides[motor_id] = float(amps)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + uuid.uuid4().hex[:8]
        journal = args.output.resolve().parent / (stamp + '.jsonl')
        config, report = prepare(yaml.safe_load(args.template.read_text()), args.current_a,
                                 overrides, args.speed_mm_s, journal)
        report_path = args.output.with_suffix('.review.json')
        if args.output.exists() or report_path.exists():
            raise ValueError('Output exists; use a new run filename to preserve evidence')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            yaml.safe_dump(config, stream, sort_keys=False)
        with report_path.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
        print(json.dumps(report, indent=2))
        print(f'Prepared {args.output}; hardware execution remains disabled.')
        return 0
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.error(str(error))
