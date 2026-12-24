"""E02-only commissioning contract, failures, and loopback wire verification."""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from welding_machine import WelderClient
from welding_machine.ready_probe import main, run_probe
from test_welding_machine import tcp_device, MODBUS_AVAILABLE


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def wait(self, duration):
        self.now += duration


class Device:
    def __init__(self, control=0, feedback=None):
        self.words = [control, 3, 0x1234, 0x5678]
        self.feedback = feedback
        self.writes = []
        self.fail_enable = False
        self.fail_clear = False
        self.ready_feedback = None
        self.readback_override = None

    def read(self, table, address, *, count=1):
        if table == "holding-registers":
            if count == 1 and self.readback_override is not None:
                return (self.readback_override,)
            return tuple(self.words[:count])
        if self.feedback is not None:
            return self.feedback
        if self.words[0] & 2:
            return self.ready_feedback or (0x0040, 0x0900, 0, 0)
        return (0x1F60, 0x0900, 0, 0)

    def write_registers(self, address, words):
        self.writes.append((address, list(words)))
        self.words[0] = words[0]
        if (words[0] & 2 and self.fail_enable) or (not words[0] & 2 and self.fail_clear):
            raise OSError("Acknowledgement lost")


def probe(device, wait=None):
    clock = Clock()
    return run_probe(device, control_address=0, feedback_address=0, seconds=0.05,
                     clock=clock, wait=wait or clock.wait)


class ReadyProbeTests(unittest.TestCase):
    def test_only_e02_changes_all_known_modes_and_recipe_stays_intact(self):
        for mode in range(4):
            with self.subTest(mode=mode):
                base = mode << 2
                device = Device(base)
                report, status = probe(device)
                self.assertEqual(status, 0)
                self.assertEqual(report["result"], "ready_observed")
                self.assertEqual(device.writes, [(0, [base | 2]), (0, [base])])
                self.assertEqual(device.words, [base, 3, 0x1234, 0x5678])
                self.assertTrue(report["e02_clear_readback"])
                self.assertTrue(report["other_registers_unchanged"])
                self.assertFalse(report["physical_arc_off_verified"])
                self.assertEqual([x["feedback"]["fault_code"] for x in report["samples"]], [31, 0, 31])

    def test_initial_action_ready_reserved_and_unknown_modes_refuse_writes(self):
        for control in (1, 2, 0x100, 0x200, 0x400, 0x800, 0x1000, 0x8000, 0x20, 16, 28):
            with self.subTest(control=control):
                device = Device(control)
                report, status = probe(device)
                self.assertEqual(status, 2)
                self.assertEqual(report["result"], "preflight_refused")
                self.assertEqual(device.writes, [])

    def test_feedback_preconditions_refuse_writes(self):
        for feedback in ((0x41, 0, 0, 0), (0x44, 0, 0, 0), (0x40, 0, 1, 0),
                         (0x40, 0, 0, 1), (0, 0, 0, 0), (0x40, 0x8000, 0, 0),
                         (0x1E60, 0, 0, 0), (0x1F40, 0, 0, 0), (0x60, 0, 0, 0)):
            with self.subTest(feedback=feedback):
                device = Device(feedback=feedback)
                report, status = probe(device)
                self.assertEqual(status, 2)
                self.assertEqual(report["result"], "preflight_refused")
                self.assertEqual(device.writes, [])

    def test_err31_remaining_is_not_reported_as_success(self):
        device = Device(feedback=(0x1F60, 0x0900, 0, 0))
        report, status = probe(device)
        self.assertEqual((report["result"], status), ("ready_not_confirmed", 2))
        self.assertTrue(report["e02_clear_readback"])

    def test_lost_enable_ack_clears_without_repeating_enable(self):
        device = Device()
        device.fail_enable = True
        report, status = probe(device)
        self.assertEqual(status, 2)
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])
        self.assertTrue(report["e02_clear_readback"])
        self.assertNotIn("ready_write_acknowledged", report)

    def test_unexpected_feedback_and_competing_writer_abort_and_clear(self):
        for feedback, readback in (((0x1E60, 0, 0, 0), None), ((0x41, 0, 0, 0), None),
                                   (None, 3)):
            with self.subTest(feedback=feedback, readback=readback):
                device = Device()
                device.ready_feedback = feedback
                device.readback_override = readback
                report, status = probe(device)
                self.assertEqual((report["result"], status), ("failed", 2))
                self.assertEqual(device.writes, [(0, [2]), (0, [0])])
                self.assertTrue(report["e02_clear_readback"])

    def test_keyboard_interrupt_clears(self):
        def interrupt(_duration):
            raise KeyboardInterrupt
        device = Device()
        report, status = probe(device, wait=interrupt)
        self.assertEqual((report["result"], status), ("interrupted", 130))
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])
        self.assertTrue(report["e02_clear_readback"])

    def test_clear_failure_is_explicit_and_never_rearms(self):
        device = Device()
        device.fail_clear = True
        report, status = probe(device)
        self.assertEqual((report["result"], status), ("clear_unverified", 2))
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])
        self.assertIn("independent welder power disconnect", report["operator_action"])
        self.assertNotIn("e02_clear_readback", report)

    def test_preview_invalid_duration_and_existing_report_never_create_transport(self):
        args = ["--host", "192.168.9.9", "--unit", "255", "--control-address", "0", "--feedback-address", "0"]
        with tempfile.TemporaryDirectory() as directory, patch("welding_machine.ready_probe.WelderClient.tcp") as factory:
            report = Path(directory) / "preview.json"
            with redirect_stdout(StringIO()):
                self.assertEqual(main(args + ["--report", str(report)]), 0)
                self.assertEqual(main(args + ["--report", str(report), "--execute"]), 2)
                for duration in ("0", "6", "nan", "inf"):
                    self.assertEqual(main(args + ["--seconds", duration, "--execute"]), 2)
            self.assertEqual(json.loads(report.read_text())["result"], "preview")
            factory.assert_not_called()

    @unittest.skipUnless(MODBUS_AVAILABLE, "requires PyModbus")
    def test_actual_tcp_frames_write_only_one_control_word_e02_then_clear(self):
        replies = iter(bytes.fromhex(x) for x in (
            "03 08 00 00 00 03 12 34 56 78", "04 08 1f 60 09 00 00 00 00 00",
            "10 00 00 00 01", "03 02 00 02", "04 08 00 40 09 00 00 00 00 00",
            "10 00 00 00 01", "03 08 00 00 00 03 12 34 56 78",
            "04 08 1f 60 09 00 00 00 00 00",
        ))
        with tcp_device(replies) as (port, requests):
            with WelderClient.tcp("127.0.0.1", unit=255, port=port, timeout=0.2) as client:
                report, status = probe(client)
            self.assertEqual((report["result"], status), ("ready_observed", 0))
            self.assertEqual(requests, [(0, 255, bytes.fromhex(x)) for x in (
                "03 00 00 00 04", "04 00 00 00 04", "10 00 00 00 01 02 00 02",
                "03 00 00 00 01", "04 00 00 00 04", "10 00 00 00 01 02 00 00",
                "03 00 00 00 04", "04 00 00 00 04",
            )])
