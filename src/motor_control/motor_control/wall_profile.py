"""Prepare a dated wall-drive run profile offline; never opens a motor owner."""

import argparse
from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import uuid

import yaml

from motors.torque_limits import resolve_drive_limits, MIN_TORQUE_NM, MAX_TORQUE_NM
from .differential import DifferentialDrive


def prepare(template, torque_nm, overrides, speed_mm_s, journal):
    result = deepcopy(template)
    p = result['motor_driver']['ros__parameters']
    ids = p['motor_ids']
    if (set(ids) != {1, 2, 3, 4} or len(ids) != 4
            or p.get('bench_omit_motor_id', 0) or len(p['motor_slots']) != 4
            or dict(zip(ids, p['motor_slots'])) != {1: 0, 2: 1, 3: 3, 4: 4}):
        raise ValueError('Wall test requires all four commissioned motor IDs and slots')
    if p.get('limit_units') != 'torque_nm':
        raise ValueError('Wall preparation requires the Nm profile')
    if not math.isfinite(torque_nm) or not MIN_TORQUE_NM <= torque_nm <= MAX_TORQUE_NM:
        raise ValueError('Select a wheel torque limit between 12 and 20 Nm')
    limits = {i: torque_nm for i in ids}
    if not set(overrides) <= set(ids):
        raise ValueError('Unknown motor ID in torque override')
    limits.update(overrides)
    if not math.isfinite(speed_mm_s) or not 0 < speed_mm_s <= 20:
        raise ValueError('Wall trial speed must be greater than zero and at most 20 mm/s')
    if not journal:
        raise ValueError('A unique evidence journal is required for a prepared run')
    p.update(simulate=True, execute=False, mapping_confirmed=False,
             max_torque_nm=torque_nm, torque_limit_motor_ids=list(ids),
             torque_limits_nm=[limits[i] for i in ids], telemetry_jsonl=str(journal))
    resolved = resolve_drive_limits(ids, p)
    drive = DifferentialDrive(**{key: p[key] for key in DifferentialDrive.__dataclass_fields__})
    requested = speed_mm_s / 1000 * 60 / (math.tau * drive.wheel_radius_m)
    if max(requested * r * s for r, s in zip(drive.external_ratios, drive.wheel_rpm_scales)) > drive.max_velocity_rpm:
        raise ValueError('Requested speed would be clipped by the motor RPM cap')
    result['keyboard_teleop']['ros__parameters']['speed_m_s'] = speed_mm_s / 1000
    report = dict(format_version=2, hardware_operated=False,
                  speed_mm_s=speed_mm_s, **resolved.metadata(electrical=False),
                  torque_basis='Manufacturer 24 V stall curve; rounded down internally; physical torque uncalibrated',
                  pending=['supply/regen capability', 'loaded mass', 'allowed overload duty', 'physical wall qualification'],
                  journal=str(journal))
    return result, report


def main(argv=None, *, default_template=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--template', type=Path, default=default_template, required=default_template is None)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--torque-nm', type=float, default=12., help='Output-torque limit, 12-20 Nm (default: 12)')
    parser.add_argument('--motor-torque', action='append', default=[], metavar='ID=NM')
    parser.add_argument('--speed-mm-s', type=float, default=3.)
    args = parser.parse_args(argv)
    try:
        overrides = {}
        for value in args.motor_torque:
            key, torque = value.split('=')
            motor_id = int(key)
            if motor_id in overrides:
                raise ValueError('Duplicate motor torque override')
            overrides[motor_id] = float(torque)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '-' + uuid.uuid4().hex[:8]
        journal = args.output.resolve().parent / (stamp + '.jsonl')
        config, report = prepare(yaml.safe_load(args.template.read_text()), args.torque_nm,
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
