"""Software E-stop input/owner regressions with simulated motors only."""
import source_paths
import threading
import time
import unittest
from unittest.mock import Mock, patch

from test_pocket_controls import config, row
from teleop.pocket_input import PocketMapping, ArmIntent
from teleop.pocket_safety import PocketSafety
from teleop.pocket_arm import ArmWorker, ArmJogRunner, IntentMailbox
from teleop.arm_keyboard import ArmJogKeys, make_window
from motors.arm_position import SimulatedPositionPort
from motors.arm_group_hold import SimulatedGroupHoldPort


def safety_config():
    value = config()
    value['safety'] = {
        'estop': {'channel': 9, 'values': [174, 1811]},
        'reconnect': {'channel': 10, 'values': [174, 1811]},
    }
    return value


def safety_row(stop=False, reconnect=False, **kwargs):
    fields = row(**kwargs).split(',')
    fields[9] = '1811' if stop else '174'
    fields[10] = '1811' if reconnect else '174'
    return ','.join(fields)


class PocketSafetyTests(unittest.TestCase):
    def setUp(self):
        cfg = safety_config()
        self.safety = PocketSafety(PocketMapping(cfg), cfg)

    def test_blank_mapping_stays_unassigned(self):
        cfg = config()
        safety = PocketSafety(PocketMapping(cfg), cfg)
        self.assertFalse(safety.configured)
        self.assertIsNone(safety.receive('invalid', 1))
        self.assertFalse(safety.expired(5))

    def test_stop_dominates_reconnect_and_never_unlatches_on_release(self):
        self.safety.receive(safety_row(), 1)
        self.assertEqual(self.safety.receive(safety_row(True, True), 1.01), 'estop')
        self.assertTrue(self.safety.latched)
        self.assertFalse(self.safety.reconnect(1.01))
        self.assertIsNone(self.safety.receive(safety_row(False, True), 1.02))
        self.assertTrue(self.safety.latched)
        self.safety.receive(safety_row(), 1.03)
        self.assertEqual(self.safety.receive(safety_row(reconnect=True), 1.04), 'reconnect')
        self.assertTrue(self.safety.latched)  # No implied owner acknowledgement.
        self.assertTrue(self.safety.reconnect(1.04))

    def test_reconnect_needs_center_sticks_se_released_and_fresh_edge(self):
        for motion in ({'forward':1811}, {'y':1811}, {'se':1811}):
            self.setUp()
            self.safety.receive(safety_row(stop=True), 1)
            self.assertIsNone(self.safety.receive(safety_row(reconnect=True, **motion), 1.01))
            self.assertFalse(self.safety.reconnect(1.01))
            self.assertIsNone(self.safety.receive(safety_row(reconnect=True), 1.02))

    def test_invalid_expired_or_held_startup_cannot_manufacture_reconnect(self):
        self.safety.stop()
        self.assertIsNone(self.safety.receive(safety_row(reconnect=True), 1))
        self.assertTrue(self.safety.expired(1.2))
        self.assertFalse(self.safety.reconnect(1.2))
        self.assertIsNone(self.safety.receive(safety_row(reconnect=True), 1.21))
        self.assertEqual(self.safety.receive('bad', 1.22), 'estop')

    def test_channels_cannot_overlap_or_be_partially_configured(self):
        for change in ('overlap', 'partial'):
            cfg=safety_config()
            if change == 'overlap':cfg['safety']['estop']['channel']=1
            else:cfg['safety']['reconnect']=None
            with self.assertRaises(ValueError):PocketSafety(PocketMapping(cfg), cfg)


class ArmKeyboardSafetyTests(unittest.TestCase):
    def test_x_disables_group_hold_and_r_does_not_resume(self):
        port=SimulatedGroupHoldPort(window_degrees=None)
        keys=ArmJogKeys(port, 5)
        keys.press('h');self.assertTrue(port.holding)
        keys.press('x')
        self.assertTrue(keys.estopped);self.assertFalse(port.holding)
        for key in ('h','e','up'):keys.press(key)
        self.assertFalse(port.armed);self.assertFalse(port.moving)
        keys.release('up');keys.press('r')
        self.assertFalse(keys.estopped);self.assertFalse(port.armed)
        self.assertFalse(port.holding)
        keys.press('up');self.assertFalse(port.moving)

    def test_stop_during_recovery_wins_and_uses_no_second_owner(self):
        port=SimulatedPositionPort();keys=ArmJogKeys(port)
        keys.emergency_stop();self.assertTrue(keys.begin_recovery())
        with patch.object(port,'stop') as stop:
            keys.emergency_stop()
            stop.assert_not_called()
        keys.finish_recovery()
        self.assertTrue(keys.estopped);self.assertTrue(keys.failed)

    def test_failed_reconnect_does_not_clear_latch(self):
        port=SimulatedPositionPort();keys=ArmJogKeys(port)
        keys.emergency_stop()
        with patch.object(port,'recover',side_effect=RuntimeError('no feedback')):
            keys.recover()
        self.assertTrue(keys.estopped);self.assertTrue(keys.failed)


class PocketOwnerSafetyTests(unittest.TestCase):
    def test_stop_during_enable_revokes_motion(self):
        port=SimulatedPositionPort()
        mailbox=IntentMailbox();stop=threading.Event()
        runner=ArmJogRunner(port,mailbox,PocketMapping(config()),clock=lambda:1.,inhibited=stop.is_set)
        mailbox.put(ArmIntent(1,1,1,2.))
        original=port.arm
        def arm():
            original();stop.set()
        with patch.object(port,'arm',side_effect=arm):runner.tick()
        self.assertFalse(port.armed);self.assertFalse(port.moving)

    def test_worker_recovers_disarmed_and_new_stop_survives_recovery(self):
        port=SimulatedPositionPort()
        worker=ArmWorker(lambda:port,PocketMapping(config()))
        worker.start()
        self.assertTrue(worker.ready.wait(1))
        try:
            worker.request_estop()
            original=port.recover
            def recover(path):
                original(path);worker.request_estop()
            with patch.object(port,'recover',side_effect=recover):
                worker.request_reconnect()
                deadline=time.monotonic()+1
                while not port.report['events'] and time.monotonic()<deadline:time.sleep(.01)
                while worker.reconnect_requested.is_set() and time.monotonic()<deadline:time.sleep(.01)
                time.sleep(.03)
            self.assertTrue(worker.estopped.is_set())
            worker.request_reconnect()
            deadline=time.monotonic()+1
            while worker.estopped.is_set() and time.monotonic()<deadline:time.sleep(.01)
            self.assertFalse(worker.estopped.is_set())
            self.assertFalse(port.armed);self.assertFalse(port.moving)
        finally:worker.close()


class ArmWindowSafetyTests(unittest.TestCase):
    def test_refused_reconnect_relatches_other_owners(self):
        from PyQt5 import QtWidgets
        app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        link=Mock(required=False)
        port=SimulatedPositionPort()
        window=make_window(port,'SIMULATION',safety_link=link)
        try:
            window.keys.emergency_stop()
            window.keys.down.add('up')
            window.start_recovery()
            link.estop.assert_called_once()
            self.assertTrue(window.keys.estopped)
            self.assertFalse(port.armed)
        finally:
            window.keys.down.clear();window.close()
            app.processEvents()


if __name__ == '__main__':unittest.main()
