"""Real Main Qt owner + spawned mounted planner + simulated arc/motor workflow.

Run as a standalone process after generating the mounted v3 report. No fake
planning result is substituted; only motor and welder endpoints are simulated.
"""
import source_paths
from pathlib import Path
import json
import os
import sys
import time
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]


def run(output, case='tilt_135_head_up', preview=False, recalculate=False):
    from controls.tools import runtime
    observed=[]
    def exercise(app,window):
        from PyQt5 import QtTest,QtCore
        def wait(predicate,seconds=90):
            deadline=time.monotonic()+seconds
            while not predicate() and time.monotonic()<deadline:
                QtTest.QTest.qWait(10)
            c=window.worker.controller
            assert predicate(),(window.state_label.text(),None if c is None else c.message)
        try:
            window.show()
            wait(lambda:window.worker.controller is not None,20)
            c=window.worker.controller;cell=window.worker.welder
            assert c.arm.offline and not c.arm_on and not c.chassis_on and not c.arm.enabled
            assert cell.snapshot()['simulated']
            with patch.object(window,'isActiveWindow',return_value=True):
                app.sendEvent(window,QtCore.QEvent(QtCore.QEvent.ActivationChange))
                wait(lambda:window.worker.motion_allowed(),5)
                window.worker.send('welder_connect')
                wait(lambda:cell.snapshot()['state']=='disarmed',5)
                window.worker.send('wall_stage','combined')
                wait(lambda:c.arm_on and c.chassis_on,5)
                window.worker.send('calculate')
                wait(lambda:c.plan is not None or c.fault is not None)
                assert c.plan is not None,c.message
                assert c.plan['offline_only'] and c.plan['preview_floor_policy']=='strict'
                assert c.plan['mounted_recovery']['case']==case
                assert c.plan['preparation_requirement']['passes']
                assert c.plan['preparation_requirement']['nominal_total_s'] <= 10
                observed.append('fresh_spawned_plan_accepted')
                window.worker.send('initial')
                wait(lambda:c.state in ('ready','paused','fault'),75)
                assert c.state=='ready',c.message
                assert c.preparation_completed_s <= 10, c.preparation_completed_s
                assert c.chassis.last_feed==0
                observed.append('static_hang_recovered_and_lowered_to_original_weld_pose')
                if recalculate:
                    if preview:
                        window.preview.mode.setCurrentText('Checked path')
                    window.worker.send('calculate')
                    wait(lambda:window.worker.pending is not None,5)
                    if preview:
                        wait(lambda:window.preview.mode.currentText()=='Current pose',5)
                        wait(lambda:window.preview.picture.frame is not None,15)
                        observed.append('current_robot_remains_visible_during_recalculation')
                    wait(lambda:c.plan is not None or c.fault is not None)
                    assert c.plan is not None,c.message
                    assert c.plan['recovery']['surface_departure']['wire_clearance_mm']==.5
                    assert c.plan['recovery']['clearance_mm']==2
                    assert c.plan['preparation_requirement']['passes']
                    window.worker.send('initial')
                    wait(lambda:c.state in ('ready','paused','fault'),30)
                    assert c.state=='ready',c.message
                    assert c.preparation_completed_s <= 10,c.preparation_completed_s
                    observed.append('recalculated_at_weld_pose_withdrew_and_returned_ready_under_ten_seconds')
                window.worker.send('welder_arm')
                wait(lambda:cell.snapshot()['state']=='ready',5)
                window.worker.send('weld')
                wait(lambda:c.state=='welding' and c.chassis.last_feed>0,8)
                assert window.worker.wall.source=='auto'
                observed.append('simulated_arc_permitted_arm_and_chassis')
                QtTest.QTest.qWait(1200)
                assert c.state=='welding',c.message
                window.worker.send('pause')
                wait(lambda:c.state=='paused' and c.chassis.last_feed==0,5)
                assert c.arm_holding and cell.snapshot()['desired'][0]==0
                observed.append('pause_cleared_arc_stopped_feed_and_retained_arm_hold')
        finally:
            window.close();wait(lambda:not window.worker.isRunning(),20)
        return None
    with patch('controls.tools.qt_runtime.run_window',side_effect=exercise):
        code=runtime.main(['--gun','apg35f_air','--simulate','--arm','--chassis',
            *([] if preview else ['--no-preview']),
            '--profile','weld','--cycles','1',
            '--mounted-recovery-report',str(ROOT/'build/simulation/mounted_recovery_v3/report.json'),
            '--mount-case',case,'--output',str(output)])
    assert code==0,code
    result=json.loads(output.read_text())
    assert result['application']['primary']
    assert result['application']['welder']=='simulated'
    assert result['fault'] is None
    assert result['chassis_session']['closed']
    assert not result['welder']['connected']
    assert result['wall_exports']
    output.with_name('smoke-checks.json').write_text(json.dumps(dict(
        passed=True,scope='Real Main/Qt/planner with simulated hardware and arc',
        stages=observed,embedded_preview=preview,recalculate_from_weld=recalculate,
        hardware_qualified=False),indent=2)+'\n')
    print('SMOKE PASSED:',', '.join(observed),flush=True)


if __name__=='__main__':
    run(Path(sys.argv[1]).resolve(), sys.argv[2] if len(sys.argv)>2 else 'tilt_135_head_up',
        preview='--preview' in sys.argv[3:],recalculate='--recalculate' in sys.argv[3:])
