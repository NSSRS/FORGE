"""Primary and archived launcher contracts with fake Python/sudo, no hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]


class MainLauncherTests(unittest.TestCase):
    def run_launcher(self,name='main_program.sh',args=(),*,ros_ok=True,python_ok=True):
        with tempfile.TemporaryDirectory(prefix='main launcher ') as folder:
            root=Path(folder);scripts=root/'scripts';scripts.mkdir()
            for item in ('main_program.sh','main_1.sh','main_2.sh','main_3.sh','control_weld.sh'):
                shutil.copyfile(ROOT/'scripts'/item,scripts/item)
            (scripts/'ros2_env.sh').write_text('export FORGE_TEST_ROS=sourced\n' if ros_ok else 'return 17\n')
            if python_ok:
                python=root/'.venv/bin/python';python.parent.mkdir(parents=True)
                python.write_text('#!/bin/bash\nprintf "%s\\n" "ROS=${FORGE_TEST_ROS:-none}" "DOMAIN=${ROS_DOMAIN_ID:-}" "QT=$QT_QPA_PLATFORM" "$@"\n')
                python.chmod(0o755)
            fake_bin=root/'bin';fake_bin.mkdir()
            sudo=fake_bin/'sudo';sudo.write_text('#!/bin/bash\necho UNEXPECTED_SUDO\nexit 91\n');sudo.chmod(0o755)
            env={**os.environ,'PATH':str(fake_bin)+os.pathsep+os.environ['PATH'],
                 'ROS_DOMAIN_ID':'87','QT_QPA_PLATFORM':'offscreen'}
            env.pop('FORGE_TEST_ROS',None)
            result=subprocess.run(['bash',str(scripts/name),*args],cwd='/',env=env,text=True,capture_output=True)
            return result,str(scripts/'main_program.py')

    def test_all_launch_names_use_one_primary_entry_without_hardware_defaults(self):
        for name in ('main_program.sh','main_1.sh','main_2.sh','main_3.sh','control_weld.sh'):
            with self.subTest(name=name):
                result,entry=self.run_launcher(name,ros_ok=False)
                self.assertEqual(result.returncode,0,result.stderr)
                self.assertIn(entry,result.stdout)
                self.assertIn('DOMAIN=97',result.stdout)
                for forbidden in ('UNEXPECTED_SUDO','--execute','--supported','--mapping-confirmed'):
                    self.assertNotIn(forbidden,result.stdout)
                if name in ('main_1.sh','main_2.sh'):self.assertIn('archived',result.stderr)

    def test_hardware_sources_ros_after_explicit_elevation_and_preserves_arguments(self):
        args=['--execute','--arm','--chassis','--supported','--mapping-confirmed','--arm-profile','path with spaces.json']
        for name in ('main_program.sh','main_1.sh','main_3.sh'):
            with self.subTest(name=name):
                result,entry=self.run_launcher(name,args)
                self.assertEqual(result.returncode,0,result.stderr)
                self.assertEqual(result.stdout.splitlines(),['ROS=sourced','DOMAIN=87','QT=offscreen',entry,*args])

    def test_archived_welder_entry_forces_simulator_even_with_override(self):
        result,_=self.run_launcher('main_2.sh',['--welder','off'])
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.splitlines()[-4:],['--welder','off','--welder','simulated'])

    def test_offline_modes_never_require_ros_or_elevate(self):
        for mode in ('--simulate','--audit','--plan-only','--help'):
            result,entry=self.run_launcher('main_program.sh',[mode],ros_ok=False)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertEqual(result.stdout.splitlines()[-2:],[entry,mode])
            self.assertNotIn('UNEXPECTED_SUDO',result.stdout)

    def test_environment_check_is_import_only_for_every_name(self):
        for name in ('main_program.sh','main_1.sh','main_2.sh','main_3.sh'):
            result,entry=self.run_launcher(name,['--check-environment'])
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertNotIn(entry,result.stdout)
            self.assertIn('-B\n-c\n',result.stdout)
            self.assertNotIn('SafetyLink(',result.stdout)

    def test_failed_hardware_ros_setup_stops_before_python(self):
        result,entry=self.run_launcher(args=['--execute'],ros_ok=False)
        self.assertEqual(result.returncode,17)
        self.assertNotIn(entry,result.stdout)

    def test_missing_python_fails_before_launch(self):
        result,_=self.run_launcher(python_ok=False)
        self.assertEqual(result.returncode,2)
        self.assertIn('Missing workspace Python',result.stderr)


if __name__=='__main__':unittest.main()
