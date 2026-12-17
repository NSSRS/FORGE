#!/usr/bin/env python3
"""Test one or all split-bus ENCOS motors separately, in stages or a single round."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'src/motor_control')]
from motors import MotorError
from motors.commissioning import INTERFACE
from motors.encos_governor import SLOTS, SingleMotorGovernor
from motors.encos_sequence import run_sequence, weld_schedule


def confirm(rpm, motor_id=None, weld_trip_6=False):
    if not sys.stdin.isatty():
        raise MotorError('Use a terminal at the bench')
    selection = f'motor {motor_id} only (slot {SLOTS[motor_id]})' if motor_id else 'motors 1, 2, 3, 4 individually'
    if rpm is None:
        print('Secure the chassis. Raise all wheels. Each shaft must be free to rotate independently.')
        print('Support and disable the arm. Close other controllers. Keep clear with the hardware stop in reach.')
        print('Inspect the secured shaft assembly and guards after any prior fault. Abort if in doubt.')
        action = f'check {selection} at rest (position queries only)'
    else:
        g = SingleMotorGovernor(motor_id or 1, rpm, weld_trip_6=weld_trip_6)
        print(f'Physical motion, one motor at a time. 10 s each way including {g.ramp_s:.3f} s ramps.')
        print(f'Nominal travel {g.travel_limit_deg - 4.:.1f} deg each way. Allow clearance for overrun.')
        print(f'Hold acceleration at {g.warning_rpm:.3f} RPM feedback. '
              f'Reduce the cap after {g.SPEED_CONFIRMATIONS} consecutive high readings.')
        if weld_trip_6:
            print('Two consecutive speeds above 3.865 RPM trip. Recovery required within 30 ms.')
            print('Only a single in-direction peak at commands of at least 2 RPM may wait for confirmation.')
            print('Continue ONLY if the 6 RPM trip is approved for this fitted shaft and the independent stop is ready.')
        else:
            print(f'{g.SPEED_CONFIRMATIONS} separate near-trip peaks in {g.PEAK_WINDOW_S*1000:g} ms also reduce the cap.')
            print('Repeated swings above and below the command can limit the ramp earlier.')
        print(f'2 A command ceiling. Raw speed trip above {g.trip_rpm:.3f} RPM.')
        print('Check all shafts are clear and stopped. Use the hardware stop for unexpected motion.')
        action = f'start {selection} at up to {rpm:.3f} RPM'
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print(f'Press Enter to {action}, or Ctrl+C to exit. ', end='', flush=True)
    if not select.select([sys.stdin], [], [], 90)[0] or sys.stdin.readline() != '\n':
        raise MotorError('Cancelled or timed out')
    if (Path('/sys/class/net') / INTERFACE / 'carrier').read_text().strip() != '1':
        raise MotorError(f'No link on {INTERFACE}')


@contextmanager
def capture(name):
    """Capture each trial independently, including closure on a fault."""
    log = name.with_suffix('.capture.log')
    with name.with_suffix('.pcap').open('xb') as data, log.open('xb') as errors:
        proc = subprocess.Popen(['/usr/bin/tcpdump', '-p', '-nn', '-i', INTERFACE, '-s', '0',
                                 '--immediate-mode', '-U', '-w', '-', 'ether proto 0x88a4'],
                                stdout=data, stderr=errors, stdin=subprocess.DEVNULL,
                                env=dict(os.environ, LC_ALL='C'), start_new_session=True)
        try:
            deadline = time.monotonic() + 3.
            while proc.poll() is None and time.monotonic() < deadline:
                if f'listening on {INTERFACE}' in log.read_text():
                    break
                time.sleep(.05)
            else:
                raise MotorError(f'Capture unavailable. See {log}')
            yield
            if proc.poll() is not None:
                raise MotorError(f'Capture ended early. See {log}')
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        if proc.returncode or data.tell() <= 24:
            raise MotorError(f'Incomplete capture. See {log}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--plan-only', action='store_true', help='Show the derived schedule offline')
    mode.add_argument('--simulate', action='store_true', help='Real-time kinematic rehearsal')
    mode.add_argument('--query-only', action='store_true', help='Hardware idle observations only')
    mode.add_argument('--execute', action='store_true', help='Operator-confirmed physical rounds')
    parser.add_argument('--motor', type=int, choices=tuple(SLOTS),
                        help='Limit both idle checks and motion to this one motor. Default: all four in order')
    speed = parser.add_mutually_exclusive_group()
    speed.add_argument('--direct-4-3', dest='direct', action='store_true',
                       help='Only the 4.300 RPM round, one motor at a time with ramps and stop checks')
    speed.add_argument('--weld-speed', action='store_true',
                       help='Only the 2.865 RPM round, verified against the nominal weld feed')
    speed.add_argument('--half-weld-feed', '--half-speed', dest='half_speed', action='store_true',
                       help='Only one round at 50%% of the configured weld automation feed')
    parser.add_argument('--weld-trip-6', action='store_true',
                        help='Isolated motor 1 at weld speed. 6 RPM raw trip, 3.865 RPM sustained trip, 2 A')
    args = parser.parse_args()
    if args.weld_trip_6 and (args.motor != 1 or not args.weld_speed):
        parser.error('--weld-trip-6 requires --motor 1 --weld-speed')
    if args.query_only and (args.direct or args.half_speed or args.weld_speed):
        parser.error('Omit the speed selection for stationary queries')
    selection = dict(direct=args.direct, half_speed=args.half_speed,
                     weld_speed=args.weld_speed, motor_id=args.motor, weld_trip_6=args.weld_trip_6)
    if args.plan_only:
        print(json.dumps(weld_schedule(**selection), indent=2))
        return 0
    if args.execute and not sys.stdin.isatty():
        parser.error('Hardware motion requires an interactive operator terminal')
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    mode_name = 'sim' if args.simulate else 'idle' if args.query_only else 'bench'
    folder = ROOT / 'build' / f'encos-sequence-{mode_name}-{stamp}'
    folder.mkdir(parents=True, exist_ok=False)
    print(f'Reports in {folder}', flush=True)
    try:
        result = run_sequence(folder=folder, simulate=args.simulate, query_only=args.query_only,
                              **selection,
                              confirm=lambda rpm: confirm(rpm, args.motor, args.weld_trip_6), capture=capture)
    except (MotorError, ValueError, OSError, KeyboardInterrupt) as exc:
        print(f'STOP: {type(exc).__name__} {exc}. No retry.', file=sys.stderr)
        return 1
    finally:
        if args.execute:
            print('Stay clear and verify every wheel is stopped. Zero speed does not prove torque removal.')
    if result['outcome'] == 'held':
        print('HOLD: speed reduced or missed. Sequence ended without advancing.')
        return 2
    if args.query_only:
        print('Idle checks passed. No spin requested.')
    elif args.simulate:
        print('Simulation completed. No hardware tested.')
    else:
        selection = f'motor {args.motor}' if args.motor else 'all four motors'
        print(f'PASS: {selection} held both directions through the final round.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
