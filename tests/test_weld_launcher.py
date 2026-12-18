"""ROS sourcing survives a sanitized environment; no GUI or motor owner."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class WeldLauncherTests(unittest.TestCase):
    def run_launcher(self, args=(), *, ros_ok=True, python_ok=True, qt=None):
        with tempfile.TemporaryDirectory(prefix='weld launcher ') as folder:
            root = Path(folder)
            scripts = root/'scripts'
            scripts.mkdir()
            shutil.copy2(ROOT/'scripts/control_weld.sh', scripts/'control_weld.sh')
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
            if qt:
                env['QT_QPA_PLATFORM'] = qt
            result = subprocess.run(['bash', str(scripts/'control_weld.sh'), *args],
                                    cwd='/', env=env, text=True, capture_output=True)
            return result, str(scripts/'control_weld.py')

    def test_sanitized_environment_sources_ros_then_forwards_exact_arguments(self):
        args = ['--execute', '--supported', '--arm', '--chassis', '--mapping-confirmed',
                '--a2-rest-recovery', '--arm-profile', 'path with spaces.json']
        result, entry = self.run_launcher(args)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(),
                         ['PY=/test/ros/python', 'LD=/test/ros/lib', 'QT=xcb', 'DOMAIN=87', entry, *args])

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
