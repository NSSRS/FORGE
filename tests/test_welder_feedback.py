"""Feedback contract, captured fault evidence, and read-only CLI wire checks."""

from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
import json
import unittest
from unittest.mock import patch

import source_paths
from welding_machine import decode_feedback_words
from welding_machine.cli import main
from test_welding_machine import tcp_device, MODBUS_AVAILABLE


class FeedbackTests(unittest.TestCase):
    def test_captured_fault_matches_operator_err31_and_preserves_unknown_bit(self):
        result = decode_feedback_words([0x1F60, 0x0900, 0, 0])
        self.assertEqual(result["fault_code"], 31)
        self.assertTrue(result["signals"]["power_source_fault"])
        self.assertTrue(result["signals"]["communication_ready"])
        self.assertFalse(result["signals"]["arc_established"])
        self.assertFalse(result["signals"]["welding"])
        self.assertTrue(result["signals"]["touch_success"])
        self.assertEqual(result["reserved_bits"], {"register_0": 0, "register_1": 0x0800})
        self.assertTrue(result["has_undocumented_bits"])
        self.assertFalse(result["physical_arc_off_verified"])

    def test_active_feedback_and_engineering_units_are_independent_of_command_map(self):
        words = [0x2A65, 0x8100, 234, 123]
        result = decode_feedback_words(words)
        self.assertTrue(all(result["signals"].values()))
        self.assertEqual(result["fault_code"], 42)
        self.assertEqual((result["voltage_v"], result["current_a"]), (23.4, 123))
        self.assertFalse(result["has_undocumented_bits"])
        self.assertEqual(words, [0x2A65, 0x8100, 234, 123])
        self.assertNotIn("ready_for_start", result)

    def test_partial_invalid_and_boolean_words_are_rejected(self):
        for words in (None, [], [0], [0, 0, 0], [0]*5, [True, 0, 0, 0],
                      [-1, 0, 0, 0], [0, 65536, 0, 0], [0, 0, 1.0, 0]):
            with self.subTest(words=words), self.assertRaises(ValueError):
                decode_feedback_words(words)

    def test_zero_feedback_does_not_establish_readiness_or_physical_stop(self):
        result = decode_feedback_words([0, 0, 0, 0])
        self.assertFalse(any(result["signals"].values()))
        self.assertFalse(result["physical_arc_off_verified"])
        self.assertNotIn("ready_for_start", result)

    def test_bad_cli_shape_rejected_before_transport_creation(self):
        for table, count in (("coils", "4"), ("discrete-inputs", "4"),
                             ("input-registers", "1"), ("holding-registers", "5")):
            with self.subTest(table=table, count=count), patch(
                    "welding_machine.cli.WelderClient.tcp") as factory, redirect_stderr(StringIO()):
                self.assertEqual(main(["tcp", "--host", "127.0.0.1", "--unit", "255",
                                       "--table", table, "--address", "0", "--count", count,
                                       "--decode-feedback"]), 2)
                factory.assert_not_called()

    @unittest.skipUnless(MODBUS_AVAILABLE, "requires PyModbus")
    def test_cli_decodes_real_loopback_fc04_without_any_writes(self):
        output = StringIO()
        with tcp_device(iter((bytes.fromhex("04 08 1f 60 09 00 00 00 00 00"),))) as (port, requests):
            with redirect_stdout(output):
                status = main(["tcp", "--host", "127.0.0.1", "--tcp-port", str(port),
                               "--unit", "255", "--table", "input-registers", "--address", "0",
                               "--count", "4", "--decode-feedback"])
            self.assertEqual(status, 0)
            self.assertEqual(requests, [(0, 255, bytes.fromhex("04 00 00 00 04"))])
        result = json.loads(output.getvalue())
        self.assertEqual(result["values"], [8032, 2304, 0, 0])
        self.assertEqual(result["decoded_feedback"]["fault_code"], 31)

    @unittest.skipUnless(MODBUS_AVAILABLE, "requires PyModbus")
    def test_failed_read_never_fabricates_zero_feedback(self):
        output, errors = StringIO(), StringIO()
        with tcp_device(iter((bytes.fromhex("84 02"),))) as (port, requests):
            with redirect_stdout(output), redirect_stderr(errors):
                status = main(["tcp", "--host", "127.0.0.1", "--tcp-port", str(port),
                               "--unit", "255", "--table", "input-registers", "--address", "0",
                               "--count", "4", "--decode-feedback"])
            self.assertEqual(status, 2)
            self.assertEqual(len(requests), 1)
        self.assertEqual(output.getvalue(), "")
        self.assertIn("exception 0x02", errors.getvalue())
