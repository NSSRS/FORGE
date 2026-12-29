"""Standalone real Main/Qt/renderer round trips through the gun dropdown.

Run in a fresh process with FORGE_GUN_SWITCH_TEST_DIR pointing to a new evidence
directory. All motors and welder endpoints are simulated. No accepted plan is
reused across a process replacement; both mounted and ordinary starts are checked.
"""
import source_paths
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def main():
    from PyQt5 import QtCore, QtTest
    from controls.tools import runtime
    from controls.tools.qt_runtime import run_window
    from controls.tools.mounted_session import active_context
    from controls.tools.context import current_tool_id

    folder = Path(os.environ['FORGE_GUN_SWITCH_TEST_DIR']).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    step = int(os.environ.get('FORGE_GUN_SWITCH_TEST_STEP', '0'))
    assert 0 <= step <= 3
    if step == 0:
        # Reproduce the review-folder collision that formerly cancelled restart.
        (folder / 'motors.csv').write_text('legacy evidence\n')
        (folder / 'torque-summary.json').write_text('{"legacy": true}\n')
    expected = 'apg35f_air' if step % 2 == 0 else 'apw503_water'
    failures = []

    def exercise(app, window):
        timer = QtCore.QTimer()
        stage = 'startup'
        deadline = time.monotonic() + 35
        preview_ready = False

        def tick():
            nonlocal stage, preview_ready
            try:
                assert time.monotonic() < deadline, f'Timed out at {stage}'
                c = window.worker.controller
                if c is None:
                    return
                assert not c.fault, c.message
                assert c.arm.offline and not c.arm.enabled
                if stage == 'startup':
                    assert current_tool_id() == expected
                    assert bool(active_context()) == (expected == 'apg35f_air')
                    assert not c.arm_on and not c.chassis_on and c.plan is None
                    assert window.gun_selector.active_id == expected
                    # Wait for an actual renderer frame, not a mocked preview.
                    preview_ready = window.preview.picture.frame is not None
                    if not preview_ready or not window.gun_selector.combo.isEnabled():
                        return
                    with patch.object(window, 'isActiveWindow', return_value=True):
                        app.sendEvent(window, QtCore.QEvent(QtCore.QEvent.ActivationChange))
                    window.wall_panel.buttons['combined'].click()
                    stage = 'selected'
                elif stage == 'selected':
                    if not (c.arm_on and c.chassis_on) or window.gun_selector.combo.isEnabled():
                        return
                    window.wall_panel.buttons['standby'].click()
                    stage = 'standby'
                elif stage == 'standby':
                    if not window.gun_selector.combo.isEnabled():
                        return
                    assert not c.arm_on and not c.chassis_on and c.plan is None
                    assert window.worker.wall.stage == 'standby'
                    evidence = dict(step=step, gun=expected, mounted=bool(active_context()),
                                    real_preview_frame=preview_ready, outputs_off=True, plan=None)
                    (folder / f'step-{step}.json').write_text(json.dumps(evidence, indent=2) + '\n')
                    timer.stop()
                    if step == 3:
                        window.close()
                    else:
                        os.environ['FORGE_GUN_SWITCH_TEST_STEP'] = str(step + 1)
                        combo = window.gun_selector.combo
                        combo.showPopup()
                        QtTest.QTest.keyClick(combo, QtCore.Qt.Key_Up if step % 2 == 0 else QtCore.Qt.Key_Down)
                        QtTest.QTest.keyClick(combo, QtCore.Qt.Key_Return)
                        assert window.gun_selector.requested_id != expected
                        assert window.gun_selector.requested_id is not None
            except Exception as exc:
                failures.append(f'{type(exc).__name__}: {exc}')
                timer.stop()
                window.close()

        timer.timeout.connect(tick)
        timer.start(30)
        try:
            return run_window(app, window)
        finally:
            timer.stop()
            assert not window.worker.failed, window.worker.report
            assert 'wall_export_error' not in window.worker.report

    argv = sys.argv[1:] if step else [
        '--gun', 'apg35f_air', '--simulate', '--arm', '--chassis', '--profile', 'weld',
        '--mounted-recovery-report', str(ROOT / 'build/simulation/mounted_recovery_v3/report.json'),
        '--mount-case', 'tilt_135_head_up', '--output', str(folder / 'initial-session.json')]
    with patch('controls.tools.qt_runtime.run_window', side_effect=exercise):
        result = runtime.main(argv)
    assert not failures, failures
    assert result == 0, result
    assert step == 3, f'Switch did not replace process at step {step}'
    for n in range(4):
        assert (folder / f'step-{n}.json').is_file()
    assert (folder / 'motors.csv').read_text() == 'legacy evidence\n'
    assert (folder / 'torque-summary.json').read_text() == '{"legacy": true}\n'
    print('PASS: real dropdown APG35F mounted -> APW503 -> APG35F mounted -> APW503; rendered and responsive in every session', flush=True)


if __name__ == '__main__':
    main()
