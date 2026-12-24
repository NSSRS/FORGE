"""Single-auth terminal session tests; only synthetic child programs are run."""
import source_paths  # source-checkout package imports
import contextlib
import io
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from run_motor_test import command, layout
from bringup.run_motor_test import conflict_pattern, main


class LauncherTests(unittest.TestCase):
    def test_combined_layout_writes_a_terminator_configuration(self):
        from configobj import ConfigObj
        with tempfile.TemporaryDirectory() as folder:
            config = ConfigObj()
            config['layouts'] = {'forge': layout(True, 95, four_motors=True, arm=True)}
            config.filename = str(Path(folder)/'terminator.conf')
            config.write()
            parsed = ConfigObj(config.filename)
            self.assertIn('arm', parsed['layouts']['forge'])
            self.assertEqual(parsed['layouts']['forge']['arm']['parent'], 'right_lower')

    @unittest.skipUnless(shutil.which('pgrep'), 'requires pgrep')
    def test_owner_pattern_is_accepted_by_real_pgrep(self):
        result = subprocess.run(['pgrep', '-f', conflict_pattern(False, True)],
                                capture_output=True, text=True)
        self.assertIn(result.returncode, (0, 1), result.stderr)

    def test_owner_conflict_or_detection_failure_never_reaches_sudo(self):
        for status in (0, 2):
            with self.subTest(status=status), patch('sys.argv', ['remote', '--arm', '--supported']), \
                 patch('os.geteuid', return_value=1000), patch('shutil.which', return_value='/bin/terminator'), \
                 patch.object(Path, 'exists', return_value=True), patch.object(Path, 'is_file', return_value=True), \
                 patch('bringup.run_motor_test.subprocess.run', return_value=subprocess.CompletedProcess([], status)) as run, \
                 contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                main()
            self.assertEqual(error.exception.code, 2)
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.args[0][0], 'pgrep')

    def test_combined_arm_modes_use_matching_profile_and_domain(self):
        for simulate in (True, False):
            script = command('arm', simulate, 95, authenticated=True)[-1]
            self.assertIn('export ROS_DOMAIN_ID=95', script)
            self.assertIn('arm_rig_gun_a2_a6_load.json', script)
            self.assertIn('--supported --manual-travel --hold-all --speed-deg-s 10', script)
            self.assertIn('--simulate' if simulate else '--execute', script)
            self.assertEqual('--smooth-jog' in script, not simulate)
            panes = layout(simulate, 95, None if simulate else Path('/tmp/session'),
                           four_motors=True, arm=True)
            self.assertIn('--arm', panes['arm']['command'])
            self.assertEqual(panes['arm']['parent'], 'right_lower')
            self.assertEqual('--session' in panes['arm']['command'], not simulate)

    def test_hardware_refuses_main_program_and_arm_owners(self):
        for name in ('main_program.py', 'main_program', 'control_weld.py', 'control_weld',
                     'jog_dm_arm.py', 'arm_keyboard', 'pocket_teleop', 'arm_recording'):
            cmd = f'/usr/bin/python3 /repo/scripts/{name} --execute'
            self.assertIsNotNone(re.search(conflict_pattern(False, True), cmd), name)
        self.assertIsNone(re.search(conflict_pattern(True, True),
                                   '/repo/.venv/bin/python /repo/scripts/main_program.py --execute'))
        self.assertIsNone(re.search(conflict_pattern(False, True),
                                   '/usr/bin/python3 /repo/scripts/run_motor_test.py --arm'))
        for name in ('motor_driver', 'keyboard_teleop', 'motor_state_relay', 'mujoco_motor_viewer.py'):
            self.assertIsNotNone(re.search(conflict_pattern(True, True), f'/usr/bin/python3 /bin/{name}'))

    def test_combined_hardware_requires_explicit_support_before_launch(self):
        result = subprocess.run([sys.executable, str(ROOT/'scripts/run_motor_test.py'),
                                 '--four-motors', '--arm', '--dry-run'], capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('requires --supported', result.stderr)

    def test_four_motor_profile_reaches_driver_keyboard_and_child_panes(self):
        import yaml
        name = 'chassis_four_motor_bench.yaml'
        for role in ('driver', 'keyboard'):
            self.assertIn(name, command(role, False, 44, four_motors=True)[-1])
            self.assertNotIn(name, command(role, False, 44)[-1])
        self.assertIn(name, command('viewer', False, 44, four_motors=True)[-1])
        for simulate in (True, False):
            panes = layout(simulate, 44, four_motors=True)
            for role in ('driver', 'keyboard', 'relay', 'viewer'):
                self.assertIn('--four-motors', panes[role]['command'])
        profile = yaml.safe_load((ROOT/'src/bringup/config'/name).read_text())
        config = profile['motor_driver']['ros__parameters']
        self.assertEqual(config['bench_omit_motor_id'], 0)
        self.assertEqual(config['motor_ids'], [1, 2, 3, 4])
        self.assertEqual(config['motor_slots'], [0, 1, 3, 4])
        self.assertEqual(config['max_velocity_rpm'], 5)
        self.assertEqual(config['max_current_a'], 2)

    def test_hardware_panes_attach_without_sudo_or_root_viewer(self):
        panes = layout(False, 44, Path('/tmp/example-session'))
        for role in ('driver', 'keyboard', 'relay'):
            self.assertIn('--session', panes[role]['command'])
            self.assertNotIn('sudo', panes[role]['command'])
            self.assertNotIn('sudo', command(role, False, 44, authenticated=True))
        self.assertNotIn('--session', panes['viewer']['command'])
        self.assertNotIn('sudo', command('viewer', False, 44))

    def test_session_owner_exit_cleans_up(self):
        self.exercise_session('owner')

    def test_ctrl_c_is_forwarded_to_child_terminal(self):
        self.exercise_session('ctrl_c')

    def exercise_session(self, stop):
        try:
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            with tempfile.TemporaryDirectory() as check:
                probe.bind(str(Path(check) / 'probe'))
            probe.close()
        except PermissionError:
            self.skipTest('requires local Unix sockets outside sandbox')
        with tempfile.TemporaryDirectory(prefix='forge-session-test-') as folder:
            path = Path(folder)
            read_fd, write_fd = os.pipe()
            # A real TTY is essential for the keyboard node's cbreak input.
            child = ("import os,sys,time; print('TTY='+str(sys.stdin.isatty()),flush=True); "
                     "print('PID='+str(os.getpid()),flush=True); "
                     "print('ECHO='+input(),flush=True); time.sleep(60)")
            code = ('import sys,os; sys.path.insert(0,sys.argv[1]); '
                    'from bringup.motor_test_session import serve; '
                    'serve(sys.argv[2], {"keyboard":[sys.executable,"-u","-c",sys.argv[4]]}, '
                    'os.getuid(),int(sys.argv[3]))')
            server = subprocess.Popen([sys.executable, '-c', code, str(ROOT/'src/bringup'),
                                       folder, str(read_fd), child], pass_fds=(read_fd,),
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            os.close(read_fd)
            try:
                deadline = time.monotonic() + 5
                while not (path/'ready').exists():
                    if server.poll() is not None:
                        self.fail(server.communicate()[1].decode())
                    self.assertLess(time.monotonic(), deadline)
                    time.sleep(.02)
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
                    sock.settimeout(5); sock.connect(str(path/'keyboard.sock'))
                    data = b''
                    while b'PID=' not in data or not data.endswith(b'\n'):
                        data += sock.recv(4096)
                    self.assertIn(b'TTY=True', data)
                    sock.sendall(b'w\n')
                    while b'ECHO=w' not in data:
                        data += sock.recv(4096)
                    if stop == 'owner':
                        os.close(write_fd); write_fd = None
                    else:
                        sock.sendall(b'\x03')
                    while sock.recv(4096):
                        pass
                if write_fd is not None:
                    os.close(write_fd); write_fd = None
                stdout, stderr = server.communicate(timeout=8)
                self.assertEqual(server.returncode, 0, stderr.decode())
                self.assertFalse((path/'ready').exists())
                self.assertFalse((path/'keyboard.sock').exists())
            finally:
                if write_fd is not None:
                    os.close(write_fd)
                if server.poll() is None:
                    server.terminate()
                    server.wait(timeout=8)
