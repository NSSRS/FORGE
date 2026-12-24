#!/usr/bin/env python3
"""Open chassis keyboard control, optionally with the manual arm window."""
import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[3]
ROLES = ('driver', 'keyboard', 'relay', 'viewer')
TITLES = ('1. Motor driver', '2. W/S/A/D keyboard', '3. Read-only feedback relay', '4. MuJoCo viewer')
ARM_PLAN = 'arm_rig_gun_a2_a6_load.json'


def conflict_pattern(simulate=False, arm=False):
    # Existing viewer/relay ports are shared even across ROS domains.
    names = ['motor_driver', 'keyboard_teleop', 'motor_state_relay', 'mujoco_motor_viewer\\.py']
    if not simulate:
        names += ['main_program(\\.py)?', 'control_weld(\\.py)?', 'pocket_teleop']
        if arm:
            names += ['arm_keyboard', 'arm_recording', 'arm_calibration',
                      'jog_dm_arm\\.py', 'record_arm_positions\\.py', 'calibrate_arm\\.py']
    return r'(^|[ /])(' + '|'.join(names) + r')( |$)'


def command(role, simulate, domain, authenticated=False, four_motors=False):
    name = 'chassis_four_motor_bench.yaml' if four_motors else 'chassis_bench.yaml'
    profile = str(ROOT / 'src/bringup/config' / name)
    if role == 'viewer':
        return [str(ROOT / 'scripts/run_motor_viewer.sh'), '--config', profile]
    if role == 'arm':
        args = [str(ROOT / '.venv/bin/python'), str(ROOT / 'scripts/jog_dm_arm.py'),
                '--simulate' if simulate else '--execute', '--supported',
                '--manual-travel', '--hold-all', '--speed-deg-s', '10',
                '--plan', str(ROOT / 'src/robot_description/config' / ARM_PLAN)]
        if not simulate:
            args += ['--smooth-jog', '--port', '/dev/ttyACM0']
    elif role == 'driver':
        args = ['ros2', 'launch', 'bringup', 'chassis.launch.py',
                f'config:={profile}', f'simulate:={str(simulate).lower()}',
                f'execute:={str(not simulate).lower()}',
                f'mapping_confirmed:={str(not simulate).lower()}']
    elif role == 'keyboard':
        args = ['ros2', 'run', 'teleop', 'keyboard_teleop',
                '--ros-args', '--params-file', profile]
    else:
        args = ['ros2', 'run', 'visualization', 'motor_state_relay']
    script = (f'cd {shlex.quote(str(ROOT))}\n'
              f'source {shlex.quote(str(ROOT / "scripts/ros2_env.sh"))}\n'
              f'export ROS_DOMAIN_ID={domain}\nexec {shlex.join(args)}')
    return ([] if simulate or authenticated else ['sudo']) + ['bash', '-lc', script]


def layout(simulate, domain, session=None, four_motors=False, arm=False):
    result = {
        'window': {'type': 'Window', 'parent': '', 'size': [1200, 800]},
        'columns': {'type': 'HPaned', 'parent': 'window', 'position': 600},
        'left': {'type': 'VPaned', 'parent': 'columns', 'order': 0, 'position': 400},
        'right': {'type': 'VPaned', 'parent': 'columns', 'order': 1, 'position': 400},
    }
    roles, titles = ROLES, TITLES
    if arm:
        result['right_lower'] = {'type': 'VPaned', 'parent': 'right', 'order': 1, 'position': 200}
        roles += ('arm',)
        titles += ('5. Arm joints (separate keyboard window)',)
    for index, (role, title) in enumerate(zip(roles, titles)):
        args = [sys.executable, str(ROOT / 'scripts/run_motor_test.py'), '--pane', role, '--domain', str(domain)]
        if session and role != 'viewer':
            args += ['--session', str(session)]
        if simulate:
            args.append('--simulate')
        if four_motors:
            args.append('--four-motors')
        if arm:
            args.append('--arm')
            if not simulate:
                args.append('--supported')
        result[role] = dict(type='Terminal', parent='left' if index < 2 else 'right',
                            order=index % 2, profile='forge', title=title,
                            command=shlex.join(args))
        if arm and role in ('viewer', 'arm'):
            result[role].update(parent='right_lower', order=0 if role == 'viewer' else 1)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulate', action='store_true', help='Run without hardware or sudo (domain 42)')
    parser.add_argument('--four-motors', action='store_true',
                        help='Require IDs 1/2 on CAN1 and 3/4 on CAN2; 5 RPM bench ceiling')
    parser.add_argument('--arm', action='store_true', help='Also open the manual arm joint window')
    parser.add_argument('--supported', action='store_true',
                        help='Confirm mechanical arm support throughout motion and torque disable')
    parser.add_argument('--domain', type=int, help='ROS domain (hardware 44, simulation 42)')
    parser.add_argument('--dry-run', action='store_true', help='Show commands without launching anything')
    parser.add_argument('--pane', choices=(*ROLES, 'arm'), help=argparse.SUPPRESS)
    parser.add_argument('--session', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--serve', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    domain = args.domain if args.domain is not None else (42 if args.simulate else 44)
    if not 0 <= domain <= 101:
        parser.error('choose a ROS domain from 0 through 101')
    if args.arm and not args.simulate and not args.supported:
        parser.error('combined keyboard hardware requires --supported; use --simulate for an offline preview')
    if args.pane == 'arm' and not args.arm:
        parser.error('the arm pane requires --arm')
    roles = ROLES + (('arm',) if args.arm else ())
    if args.serve:
        if os.geteuid() != 0 or 'SUDO_UID' not in os.environ:
            parser.error('the authenticated session must be started by the launcher through sudo')
        from bringup.motor_test_session import serve
        serve(args.serve, {role: command(role, False, domain, authenticated=True, four_motors=args.four_motors)
                           for role in roles if role != 'viewer'}, int(os.environ['SUDO_UID']))
        return
    if args.dry_run:
        if not args.simulate:
            print('One sudo authentication in launcher; driver/keyboard/relay run in its private session.')
        for role in roles:
            print(f'{role}: {shlex.join(command(role, args.simulate, domain, authenticated=True, four_motors=args.four_motors))}')
        return
    if args.pane:
        print(f'FORGE {args.pane} — {"SIMULATION" if args.simulate else "HARDWARE"}', flush=True)
        if args.pane == 'keyboard':
            print('Wait for the driver to report Ready before holding W/S/A/D. Space/X stops.', flush=True)
        if args.pane == 'viewer':
            print('The MuJoCo graphical window opens separately; closing it does not stop motors.', flush=True)
        if args.pane == 'arm':
            print('Focus the arm window: H hold all; 1–6 select; E arm; arrows jog; Space hold; D disables torque.', flush=True)
        try:
            if args.session and args.pane != 'viewer':
                from bringup.motor_test_session import attach
                attach(args.session / f'{args.pane}.sock')
                return
            if not args.simulate and args.pane != 'viewer':
                parser.error('hardware panes require an authenticated launcher session')
            result = subprocess.run(command(args.pane, args.simulate, domain, four_motors=args.four_motors), cwd=ROOT)
            print(f'Process exited with status {result.returncode}.', flush=True)
        except KeyboardInterrupt:
            print('\nPane stopped.', flush=True)
        return
    if os.geteuid() == 0:
        parser.error('run this launcher as your normal desktop user, without sudo')
    if not shutil.which('terminator'):
        parser.error('install Terminator first: sudo apt install terminator')
    if not (ROOT / 'build/motor_viewer/venv/bin/python').exists():
        parser.error('run ./scripts/setup_motor_viewer.sh first')
    if not (ROOT / 'install/ros2/setup.bash').exists():
        parser.error('build the ROS package first; see docs/MOTOR_MIRROR.md')
    if args.arm and not (ROOT / '.venv/bin/python').is_file():
        parser.error('the combined arm window requires the workspace .venv/bin/python')
    # Do not add a second EtherCAT owner or command publisher to an existing run.
    processes = subprocess.run(['pgrep', '-f', conflict_pattern(args.simulate, args.arm)],
                               capture_output=True, text=True)
    if processes.returncode == 0:
        parser.error('a conflicting Main Program, motor owner, keyboard, relay or viewer is already running; support the arm before disabling and closing the old session')
    if processes.returncode != 1:
        parser.error('could not check for existing motor owners; no session started')
    from configobj import ConfigObj
    if not args.simulate:
        print('Authenticate once for the motor owners, keyboard and relay.', flush=True)
        subprocess.run(['sudo', '-v'], check=True)
    with tempfile.TemporaryDirectory(prefix='forge-motor-test-') as folder:
        session = Path(folder)
        server = None
        try:
            if not args.simulate:
                server = subprocess.Popen(
                    ['sudo', '-n', '--preserve-env=DISPLAY,XAUTHORITY', '/usr/bin/python3', str(ROOT / 'scripts/run_motor_test.py'),
                     '--serve', str(session), '--domain', str(domain)]
                    + (['--four-motors'] if args.four_motors else [])
                    + (['--arm', '--supported'] if args.arm else []), stdin=subprocess.PIPE)
                deadline = time.monotonic() + 10
                while not (session / 'ready').exists():
                    if server.poll() is not None:
                        raise RuntimeError('Authenticated session failed to start')
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Authenticated session startup timed out')
                    time.sleep(.05)
            config = ConfigObj()
            config['global_config'] = {'suppress_multiple_term_dialog': False}
            config['profiles'] = {'forge': {'use_system_font': False, 'font': 'Monospace 10',
                                            'scrollback_lines': 5000, 'exit_action': 'hold'}}
            config['layouts'] = {'forge': layout(args.simulate, domain,
                                                None if args.simulate else session,
                                                four_motors=args.four_motors, arm=args.arm)}
            config['plugins'] = {}
            path = session / 'terminator.conf'
            config.filename = str(path)
            config.write()
            print(f'Opening {len(roles)} panes. No additional sudo prompts.', flush=True)
            print('The MuJoCo GUI opens separately. Focus the keyboard pane to drive.', flush=True)
            subprocess.run(['terminator', '--no-dbus', '--config', str(path), '--layout', 'forge'],
                           check=True)
        finally:
            if server is not None:
                # Pipe closure ends this session, including any remaining ROS children.
                server.stdin.close()
                server.wait(timeout=25)


if __name__ == '__main__':
    main()
