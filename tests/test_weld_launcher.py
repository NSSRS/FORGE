"""ROS sourcing survives a sanitized environment; no GUI or motor owner."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class MainProgramLauncherTests(unittest.TestCase):
    def run_launcher(self, args=(), *, ros_ok=True, python_ok=True, qt=None, legacy=False, main1=False, uid=1000, sudo_ok=True):
        with tempfile.TemporaryDirectory(prefix='weld launcher ') as folder:
            root = Path(folder)
            scripts = root/'scripts'
            scripts.mkdir()
            for name in ('main_program.sh', 'control_weld.sh', 'main_1.sh'):
                shutil.copy2(ROOT/'scripts'/name, scripts/name)
            (scripts/'ros2_env.sh').write_text(
                'export PYTHONPATH=/test/ros/python\nexport LD_LIBRARY_PATH=/test/ros/lib\n'
                if ros_ok else 'return 17\n')
            if python_ok:
                python = root/'.venv/bin/python'
                python.parent.mkdir(parents=True)
                python.write_text('#!/bin/bash\n'
                                  'printf "%s\\n" "PY=$PYTHONPATH" "LD=$LD_LIBRARY_PATH" '
                                  '"QT=$QT_QPA_PLATFORM" "DOMAIN=${ROS_DOMAIN_ID:-}" "$@"\n')
                python.chmod(0o755)
            env = {k: v for k, v in os.environ.items()
                   if k not in ('PYTHONPATH', 'LD_LIBRARY_PATH', 'QT_QPA_PLATFORM')}
            env['ROS_DOMAIN_ID'] = '87'
            # Test elevation as an ordinary subprocess: no real sudo or owners.
            fake_bin = root/'fake-bin'
            fake_bin.mkdir()
            identity = fake_bin/'id'
            identity.write_text(f'#!/bin/bash\nprintf "%s\\n" "{uid}"\n')
            identity.chmod(0o755)
            sudo = fake_bin/'sudo'
            sudo.write_text('#!/bin/bash\nprintf "SUDO=%s\\n" "$1"\n'
                            + ('shift\nexec "$@"\n' if sudo_ok else 'exit 23\n'))
            sudo.chmod(0o755)
            env['PATH'] = str(fake_bin) + os.pathsep + env.get('PATH', '/usr/bin:/bin')
            if qt:
                env['QT_QPA_PLATFORM'] = qt
            result = subprocess.run(['bash', str(scripts/('main_1.sh' if main1 else 'control_weld.sh' if legacy else 'main_program.sh')), *args],
                                    cwd='/', env=env, text=True, capture_output=True)
            return result, str(scripts/'main_program.py')

    def test_sanitized_environment_sources_ros_then_forwards_exact_arguments(self):
        args = ['--execute', '--supported', '--arm', '--chassis', '--mapping-confirmed',
                '--a2-rest-recovery', '--arm-profile', 'path with spaces.json']
        result, entry = self.run_launcher(args)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(),
                         ['PY=/test/ros/python', 'LD=/test/ros/lib', 'QT=xcb', 'DOMAIN=87', entry, *args])

    def test_main1_defaults_to_requested_hardware_flags_and_preserved_sudo_environment(self):
        result, entry = self.run_launcher(main1=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[-8:],
                         [entry, '--arm', '--chassis', '--profile', 'weld',
                          '--execute', '--supported', '--mapping-confirmed'])
        self.assertIn('SUDO=--preserve-env=DISPLAY,XAUTHORITY,ROS_DOMAIN_ID', result.stdout)
        self.assertIn('DOMAIN=87', result.stdout)

    def test_main1_offline_and_help_modes_do_not_elevate_or_add_hardware_flags(self):
        for option in ('--simulate', '--audit', '--plan-only', '--main-2', '--help', '-h'):
            with self.subTest(option=option):
                result, entry = self.run_launcher([option], main1=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertNotIn('SUDO=', result.stdout)
                self.assertNotIn('--execute', result.stdout)
                self.assertNotIn('--supported', result.stdout)
                self.assertNotIn('--mapping-confirmed', result.stdout)
                self.assertEqual(result.stdout.splitlines()[-6:],
                                 [entry, '--arm', '--chassis', '--profile', 'weld', option])

    def test_main1_existing_root_session_does_not_run_sudo_again(self):
        result, entry = self.run_launcher(main1=True, uid=0)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('SUDO=', result.stdout)
        self.assertIn('--execute', result.stdout)
        self.assertIn(entry, result.stdout)

    def test_main1_failed_sudo_stops_before_python(self):
        result, entry = self.run_launcher(main1=True, sudo_ok=False)
        self.assertEqual(result.returncode, 23)
        self.assertNotIn(entry, result.stdout)
        self.assertNotIn('PY=', result.stdout)

    def test_main1_preserves_explicit_hardware_flags_and_speed_override(self):
        args = ['--execute', '--supported', '--mapping-confirmed', '--max-speed-deg-s', '10']
        result, entry = self.run_launcher(args, main1=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[-13:],
                         [entry, '--arm', '--chassis', '--profile', 'weld',
                          '--execute', '--supported', '--mapping-confirmed', *args])

    def test_main1_environment_check_does_not_open_panel(self):
        result, entry = self.run_launcher(['--check-environment'], main1=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(entry, result.stdout)
        self.assertIn('-B\n-c\n', result.stdout)
        self.assertNotIn('SUDO=', result.stdout)

    def test_legacy_launcher_forwards_to_the_same_main_program(self):
        args = ['--simulate', '--arm', '--chassis']
        result, entry = self.run_launcher(args, legacy=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[-4:], [entry, *args])

    def test_empty_arguments_do_not_add_hardware_authorization(self):
        result, entry = self.run_launcher()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[-1], entry)
        self.assertNotIn('--execute', result.stdout)

    def test_environment_check_uses_import_only_code_not_panel(self):
        result, entry = self.run_launcher(['--check-environment'])
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(entry, result.stdout)
        self.assertIn('-B\n-c\n', result.stdout)
        self.assertIn('from rclpy.context import Context', result.stdout)
        self.assertNotIn('SafetyLink(', result.stdout)

    def test_check_with_motion_arguments_is_not_silently_accepted(self):
        result, entry = self.run_launcher(['--check-environment', '--execute'])
        self.assertEqual(result.stdout.splitlines()[-3:], [entry, '--check-environment', '--execute'])

    def test_failed_ros_source_stops_before_python(self):
        result, _ = self.run_launcher(['--execute'], ros_ok=False)
        self.assertEqual(result.returncode, 17)
        self.assertEqual(result.stdout, '')

    def test_missing_venv_is_reported_before_launch(self):
        result, _ = self.run_launcher(python_ok=False)
        self.assertEqual(result.returncode, 2)
        self.assertIn('Missing workspace Python:', result.stderr)

    def test_explicit_qt_platform_is_preserved(self):
        result, _ = self.run_launcher(['--simulate'], qt='offscreen')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('QT=offscreen\n', result.stdout)


if __name__ == '__main__':
    unittest.main()
