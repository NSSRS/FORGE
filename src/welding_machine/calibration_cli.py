"""Fit and preview panel-setpoint linearization without opening any transport."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

from .linearization import MODES, SetpointCalibration, fit_panel_log


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    fit = commands.add_parser('fit', help='Fit measured v9/v10 panel samples from one Ready-session JSONL')
    fit.add_argument('--log', type=Path, required=True)
    fit.add_argument('--output', type=Path, required=True)
    fit.add_argument('--setup-id', required=True, help='Identify the machine, interface and wire/gas/recipe setup')
    fit.add_argument('--mode', choices=tuple(MODES), required=True)
    fit.add_argument('--current-at-raw3', type=int, required=True, help='Fixed R3 used during current sweep')
    fit.add_argument('--voltage-at-raw2', type=int, required=True, help='Fixed R2 used during voltage sweep')
    fit.add_argument('--current-tolerance-a', type=float, required=True)
    fit.add_argument('--voltage-tolerance-v', type=float, required=True)
    fit.add_argument('--min-settle-seconds', type=float, default=1.0,
                     help='Minimum time after register echo; panel must also be observed stable')
    preview = commands.add_parser('preview', help='Convert A/V into outgoing words; no network access')
    preview.add_argument('--calibration', type=Path, required=True)
    preview.add_argument('--setup-id', required=True)
    preview.add_argument('--mode', choices=tuple(MODES), required=True)
    preview.add_argument('--current-a', type=float, required=True)
    preview.add_argument('--voltage-v', type=float, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == 'fit':
            source = args.log.read_bytes()
            events = [json.loads(line) for line in source.decode('utf-8').splitlines() if line.strip()]
            if any(not isinstance(event, dict) for event in events):
                raise ValueError('Each JSONL record must be an object')
            if sum(event.get('event') == 'session_start' for event in events) != 1:
                raise ValueError('Use one complete session log; do not combine different setups')
            profile = fit_panel_log(events, setup_id=args.setup_id, mode=args.mode,
                                    current_at_raw3=args.current_at_raw3, voltage_at_raw2=args.voltage_at_raw2,
                                    current_tolerance=args.current_tolerance_a,
                                    voltage_tolerance=args.voltage_tolerance_v,
                                    min_settle_seconds=args.min_settle_seconds)
            profile['evidence'] = {'log_sha256': hashlib.sha256(source).hexdigest(),
                                   'created_at': datetime.now(timezone.utc).isoformat()}
            calibration = SetpointCalibration.from_dict(profile)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open('x', encoding='utf-8') as stream:
                json.dump(profile, stream, indent=2, allow_nan=False)
                stream.write('\n')
            result = {'result': 'fitted', 'output': str(args.output), 'calibration': calibration.summary()}
        else:
            calibration = SetpointCalibration.load(args.calibration)
            calibration.require_context(args.setup_id, MODES[args.mode], 'cre', 'on')
            _, words = calibration.convert('set', (args.current_a, args.voltage_v))
            result = {'result': 'preview', 'requested_current_a': args.current_a,
                      'requested_voltage_v': args.voltage_v, 'register_2_3': list(words),
                      'calibration': calibration.summary()}
        result.update(network_access=False, E01=0, physical_output_calibration=False)
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0
    except (OSError, ValueError, TypeError) as exc:
        print(f'Calibration rejected: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
