"""Mounted Main integration: real spawned planning and simulated owners only."""
import source_paths
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
REPORT=ROOT/'build/simulation/mounted_recovery_v3/report.json'
PLAN=ROOT/'build/simulation/mounted-main-plan.json'


class MountedMainTests(unittest.TestCase):
    def test_hardware_and_explicit_target_rejected_before_model_loading(self):
        from controls.tools.mounted_session import configure_runtime
        for extra in (['--execute'],['--initial-pose','any.json']):
            with self.subTest(extra=extra),self.assertRaises(ValueError):
                configure_runtime('apg35f_air',['--mounted-recovery-report','missing.json',*extra])
        with self.assertRaisesRegex(ValueError,'requires --mounted'):
            configure_runtime('apg35f_air',['--mount-case','tilt_135_head_up'])

    def test_direct_app_cannot_silently_ignore_mounted_selection(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from controls.tools.mounted_session import apply_main_options
        with patch('controls.tools.mounted_session.active_context',return_value=None):
            with self.assertRaisesRegex(ValueError,'was not configured'):
                apply_main_options(SimpleNamespace(mounted_recovery_report='report.json'),None,None,None)

    @unittest.skipUnless(REPORT.exists(),'Generate the mounted v3 study first')
    def test_unresolved_head_down_start_is_rejected(self):
        from controls.tools.mounted_session import read_selection
        with self.assertRaisesRegex(ValueError,'no checked static'):
            read_selection(REPORT,'tilt_135_head_down')

    def probe(self,mode):
        env={**os.environ,'QT_QPA_PLATFORM':'offscreen','OPENBLAS_NUM_THREADS':'1'}
        for key in ('FORGE_MODEL_DIR','FORGE_WELDING_GUN','FORGE_TOOL_MANAGED_CONTEXT',
                    'FORGE_MOUNTED_RECOVERY_SESSION'):env.pop(key,None)
        result=subprocess.run([sys.executable,str(Path(__file__)),mode],cwd=ROOT,env=env,
                              text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=240)
        self.assertEqual(result.returncode,0,result.stdout[-7000:])
        self.assertIn('PROBE PASSED',result.stdout)

    @unittest.skipUnless(PLAN.exists(),'Generate the mounted Main plan first')
    def test_real_controller_completes_static_recovery_approach_and_weave(self):self.probe('controller')

    @unittest.skipUnless(REPORT.exists(),'Generate the mounted v3 study first')
    def test_main1_real_spawned_planner(self):self.probe('main1')

    @unittest.skipUnless(REPORT.exists(),'Generate the mounted v3 study first')
    def test_main2_real_spawned_planner(self):self.probe('main2')

    @unittest.skipUnless(REPORT.exists(),'Generate the mounted v3 study first')
    def test_main3_real_spawned_planner(self):self.probe('main3')


def controller_probe():
    from copy import deepcopy
    import numpy as np
    from controls.tools.runtime import configure
    from controls.tools.mounted_session import configure_runtime
    configure('apg35f_air')
    configure_runtime('apg35f_air',['--mounted-recovery-report',str(REPORT)])
    from controls.tools.planning import build_plan
    try:build_plan({})
    except ValueError as e:assert 'requires its recovery context' in str(e),str(e)
    else:raise AssertionError('Mounted planner silently accepted a request without its context')
    from controls.tools.planning import AirCooledWeldController
    from controls.tools.tracking import tracking_settings
    from controls.hardware.weld_ports import SimulatedArm
    from controls.controller.mounted_geometry import MountedGeometry
    from motors.arm_calibration import CalibrationMap
    from test_weld_hardware import Clock
    plan=json.loads(PLAN.read_text())
    clock=Clock();arm=SimulatedArm(plan['current_raw_deg'],clock=clock)
    g=MountedGeometry(CalibrationMap(plan['mapping']))
    control=AirCooledWeldController(arm,clock=clock,pose_check=g.check,
                                   tracking_settings=tracking_settings())
    control.select(True,False)
    control.load_plan(plan)
    assert not arm.enabled
    control.go_initial()
    seen=set()
    for _ in range(20000):
        clock.advance(.02);control.tick();seen.add(control.state)
        if control.state in ('ready','paused','fault'):break
    assert control.state=='ready',(control.state,control.message)
    assert 'initial' in seen and 'approach' in seen,seen
    control.start_weld()
    for _ in range(2000):
        clock.advance(.02);control.tick()
        if control.state in ('complete','paused','fault'):break
    assert control.state=='complete',(control.state,control.message)
    # A physical port may not accept the synthetic seed plan.
    arm.q=np.asarray(plan['current_raw_deg']).copy();arm.target=arm.q.copy();arm.speed[:]=0
    arm.offline=False
    try:control.load_plan(plan)
    except ValueError as e:assert 'offline-only' in str(e),str(e)
    else:raise AssertionError('Physical port accepted mounted study')
    arm.offline=True
    control.close()
    print('PROBE PASSED: static start -> Main recovery -> approach -> weld -> complete')


def gui_probe(mode):
    from unittest.mock import patch
    import time
    from controls.tools import runtime
    def review(app,window):
        from PyQt5 import QtTest
        def wait(predicate,seconds=150):
            until=time.monotonic()+seconds
            while not predicate() and time.monotonic()<until:QtTest.QTest.qWait(10)
            assert predicate(),window.state_label.text()
        try:
            window.show()
            wait(lambda:window.worker.controller is not None,20)
            c=window.worker.controller
            assert not c.arm_on and not c.chassis_on and not c.arm.enabled
            assert c.arm.offline
            window.worker.send('select',True,False)
            wait(lambda:c.arm_on,10)
            window.worker.send('calculate')
            wait(lambda:c.plan is not None or c.state=='fault')
            assert c.plan is not None,c.message
            assert c.plan['offline_only']
            assert c.plan['preview_floor_policy']=='strict'
            assert c.plan['mounted_recovery']['case']=='tilt_135_head_up'
            assert c.plan['motion_clearance']['stages']['home']['minimum_arm_mesh_steel_clearance_mm']>=2
            assert c.plan['motion_clearance']['stages']['weld']['minimum_arm_mesh_steel_clearance_mm']>=.5
            assert not c.arm.enabled
            if mode=='main2':assert window.worker.welder.snapshot()['simulated']
            print('PROBE PASSED:',mode,'Qt owner -> spawned planner -> accepted normal plan',flush=True)
        finally:
            window.close()
            wait(lambda:not window.worker.isRunning(),20)
        return None
    with tempfile.TemporaryDirectory() as folder,patch('controls.tools.qt_runtime.run_window',side_effect=review):
        entry={'main1':runtime.main,'main2':runtime.main2,'main3':runtime.main3}[mode]
        code=entry(['--gun','apg35f_air','--simulate','--arm','--no-preview','--profile','weld',
                    '--cycles','1','--mounted-recovery-report',str(REPORT),'--mount-case','tilt_135_head_up',
                    '--output',str(Path(folder)/'session.json')])
        assert code==0,code


if __name__=='__main__':
    if len(sys.argv)==2 and sys.argv[1] in ('controller','main1','main2','main3'):
        if sys.argv[1]=='controller':controller_probe()
        else:gui_probe(sys.argv[1])
    else:unittest.main()
