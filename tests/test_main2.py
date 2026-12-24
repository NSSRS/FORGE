"""MAIN 2.0 simulated welder lifecycle and owner/UI interlocks, no hardware."""
import source_paths
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import patch

from welding_machine.cell import WeldingCell, SimulatedWelder, Recipe
from welding_machine.registers import WorkMode


class WeldingCellTests(unittest.TestCase):
    def setUp(self):
        self.device = SimulatedWelder()
        self.cell = WeldingCell(factory=lambda: self.device)
        self.cell.ARC_TIMEOUT_S = .2
        self.cell.SERVICE_S = .08
        self.motion = "ready"
        self.cell.start()
        self.cell.update_motion(self.motion, allowed=True)
        self.cell.connect()
        self.wait(lambda s: s["connected"] and s["state"] == "disarmed")

    def tearDown(self):
        self.cell.close()

    def wait(self, predicate, timeout=2, *, heartbeat=True):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if heartbeat:
                self.cell.update_motion(self.motion, allowed=True)
            state = self.cell.snapshot()
            if predicate(state):
                return state
            time.sleep(.005)
        self.fail(str(self.cell.snapshot()))

    def arm(self):
        self.wait(lambda s: s["command_acknowledged"] and not s["feedback"]["arc"])
        self.cell.arm()
        self.wait(lambda s: s["state"] == "ready")

    def start_weld(self):
        self.arm()
        self.cell.start_weld()
        self.wait(lambda s: s["motion_permitted"])
        self.motion = "welding"

    def test_e02_then_e01_then_arc_confirmation(self):
        with self.assertRaises(ValueError):
            self.cell.start_weld()
        self.arm()
        self.assertEqual(self.cell.snapshot()["desired"], [2, 0, 30, 120])
        self.assertFalse(self.cell.snapshot()["motion_permitted"])
        self.cell.start_weld()
        self.assertEqual(self.cell.snapshot()["desired"], [3, 0, 30, 120])
        self.assertFalse(self.cell.snapshot()["motion_permitted"])
        self.wait(lambda s: s["motion_permitted"])
        self.cell.stop("Pause")
        state = self.wait(lambda s: s["command_acknowledged"] and s["desired"][0] == 0)
        self.assertFalse(state["armed"] or state["motion_permitted"])

    def test_estop_and_reconnect_never_resume(self):
        self.start_weld()
        self.cell.stop(estop=True)
        self.wait(lambda s: s["state"] == "estopped" and s["command_acknowledged"])
        with self.assertRaises(ValueError):
            self.cell.arm()
        self.motion = "idle"
        self.cell.connect()
        self.wait(lambda s: s["state"] == "disarmed")
        self.assertFalse(self.cell.snapshot()["armed"])
        self.assertEqual(self.device.words[0], 0)
        with self.assertRaises(ValueError):
            self.cell.arm()

    def test_focus_motion_fault_and_owner_heartbeat_clear(self):
        self.start_weld()
        self.cell.update_motion("welding", allowed=False)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.assertFalse(self.cell.snapshot()["motion_permitted"])
        self.motion = "ready"
        self.cell.update_motion("ready", allowed=True)
        self.arm()
        self.cell.update_motion("fault", allowed=True, fault=True)
        self.assertFalse(self.cell.snapshot()["armed"])
        self.cell.update_motion("ready", allowed=True)
        self.arm()
        self.wait(lambda s: not s["armed"], heartbeat=False)
        self.assertIn("heartbeat", self.cell.snapshot()["reason"])

    def test_arc_timeout_and_loss_latch_fault(self):
        self.cell.inject("arc")
        self.arm()
        self.cell.start_weld()
        self.wait(lambda s: s["fault"])
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.cell.inject(None)
        self.cell.connect()
        self.wait(lambda s: s["state"] == "disarmed")
        self.start_weld()
        self.cell.inject("arc")
        self.wait(lambda s: s["fault"])
        self.assertFalse(self.cell.snapshot()["motion_permitted"])

    def test_welder_fault_and_communication_loss_require_reset(self):
        for failure in ("welder", "link"):
            self.motion = "ready"
            self.cell.update_motion("ready", allowed=True)
            self.start_weld()
            self.cell.inject(failure)
            self.wait(lambda s: s["fault"])
            self.assertEqual(self.cell.snapshot()["desired"][0], 0)
            self.cell.inject(None)
            self.wait(lambda s: s["feedback_fresh"])
            self.assertTrue(self.cell.snapshot()["fault"])
            self.assertFalse(self.cell.snapshot()["armed"])
            self.cell.connect()
            self.wait(lambda s: s["state"] == "disarmed")

    def test_services_are_exclusive_bounded_and_clear_on_release(self):
        self.motion = "idle"
        self.cell.update_motion("idle", allowed=True)
        for signal, bit in (("gas_test", 8), ("wire_forward", 9), ("wire_reverse", 10),
                            ("touch_sense", 12), ("fault_reset", 11)):
            self.cell.service_start(signal)
            self.assertEqual(self.cell.snapshot()["desired"][0], 1 << bit)
            with self.assertRaises(ValueError):
                self.cell.service_start("wire_reverse")
            self.wait(lambda s: s["service"] is None)
            self.assertEqual(self.cell.snapshot()["desired"][0], 0)
        self.cell.service_start("wire_forward")
        self.cell.stop("Released")
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_raw_recipe_and_job_never_write_reserved_words(self):
        self.cell.configure(Recipe(WorkMode.PULSE_SYNERGIC, 65535, 500))
        self.assertEqual(self.cell.snapshot()["desired"], [4, 0, 65535, 500])
        self.cell.configure(Recipe(WorkMode.JOB, job=30))
        self.assertEqual(self.cell.snapshot()["desired"], [8, 30])
        with self.assertRaises(ValueError):
            self.cell.configure(Recipe(WorkMode.JOB, job=31))
        self.arm()
        with self.assertRaises(ValueError):
            self.cell.configure(Recipe())
        self.cell.stop()
        self.assertEqual(self.cell.snapshot()["desired"], [8, 30])

    def test_late_active_ack_cannot_undo_stop_or_replay_start(self):
        entered, release = threading.Event(), threading.Event()
        original = self.device.write_registers
        writes = []
        def blocked(address, words):
            writes.append(tuple(words))
            if words[0] & 1:
                entered.set()
                release.wait(1)
            original(address, words)
        self.device.write_registers = blocked
        self.arm()
        self.cell.start_weld()
        self.assertTrue(entered.wait(.5))
        try:
            self.cell.stop(estop=True)
            self.assertFalse(self.cell.snapshot()["motion_permitted"])
        finally:
            release.set()
        self.wait(lambda s: s["state"] == "estopped" and s["command_acknowledged"])
        self.assertEqual(self.device.words[0], 0)
        self.assertEqual(sum(bool(w[0] & 1) for w in writes), 1)

    def test_new_estop_wins_over_inflight_reset(self):
        self.cell.stop(estop=True)
        entered, release = threading.Event(), threading.Event()
        original = self.device.write_registers
        def blocked(address, words):
            entered.set()
            release.wait(1)
            original(address, words)
        self.device.write_registers = blocked
        self.cell.connect()
        self.assertTrue(entered.wait(.5))
        try:
            self.cell.stop(estop=True)
        finally:
            release.set()
        self.wait(lambda s: s["command_acknowledged"])
        self.assertTrue(self.cell.snapshot()["estopped"])

    def test_close_clears_all_action_and_ready_bits(self):
        self.start_weld()
        self.cell.close()
        self.assertEqual(self.device.words[0], 0)
        self.assertFalse(self.cell.snapshot()["armed"] or self.cell.snapshot()["connected"])

    def test_stop_invalidates_dequeued_arm_start_and_service(self):
        token = self.cell.command_token()
        self.cell.stop()
        with self.assertRaises(ValueError):
            self.cell.arm(token)
        with self.assertRaises(ValueError):
            self.cell.service_start("gas_test", token)
        self.arm()
        token = self.cell.command_token()
        self.cell.stop()
        with self.assertRaises(ValueError):
            self.cell.start_weld(token)
        self.assertEqual(self.cell.snapshot()["desired"][0], 0)

    def test_uncertain_active_write_is_not_retried(self):
        self.arm()
        original = self.device.write_registers
        writes = []
        def uncertain(address, words):
            writes.append(tuple(words))
            original(address, words)
            if words[0] & 1:
                raise OSError("Write applied, acknowledgement lost")
        self.device.write_registers = uncertain
        self.cell.start_weld()
        self.wait(lambda s: s["fault"] and s["command_acknowledged"])
        self.assertEqual(sum(bool(w[0] & 1) for w in writes), 1)
        self.assertEqual(self.device.words[0], 0)
        self.assertFalse(self.cell.snapshot()["motion_permitted"])

    def test_motion_completion_clears_both_signals(self):
        self.start_weld()
        self.motion = "complete"
        self.cell.update_motion(self.motion, allowed=True)
        self.wait(lambda s: s["command_acknowledged"] and s["desired"][0] == 0)
        self.assertFalse(self.cell.snapshot()["armed"])


if __name__ == "__main__":
    unittest.main()
