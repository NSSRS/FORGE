"""Supplied send-map encoding and real local Modbus write/cleanup exchanges."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
import json
import os
from pathlib import Path
import select
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from welding_machine import WelderClient, WelderError, WelderDeviceError, WelderWriteUncertain
from welding_machine.registers import ControlWord, SendImage, WorkMode, decode_send_words
from welding_machine.write_cli import main
from test_welding_machine import tcp_device, rtu_frame, MODBUS_AVAILABLE, SERIAL_AVAILABLE


class RegisterMapTests(unittest.TestCase):
    def test_each_signal_bit_and_all_supplied_modes(self):
        for name, expected in (('weld_start', 0x0001), ('robot_ready', 0x0002),
                               ('gas_test', 0x0100), ('wire_forward', 0x0200),
                               ('wire_reverse', 0x0400), ('fault_reset', 0x0800),
                               ('touch_sense', 0x1000)):
            word = ControlWord(WorkMode.DC_SYNERGIC, **{name: True}).word
            self.assertEqual(word, expected)
            self.assertTrue(decode_send_words([word])['signals'][name])
        for mode, expected in ((WorkMode.DC_SYNERGIC, 0), (WorkMode.PULSE_SYNERGIC, 4),
                               (WorkMode.JOB, 8), (WorkMode.INTERMITTENT, 12)):
            self.assertEqual(ControlWord(mode).word, expected)
        active = ControlWord(WorkMode.PULSE_SYNERGIC, weld_start=True, robot_ready=True)
        self.assertEqual(active.word, 7)
        self.assertEqual(active.cleared().word, 4)

    def test_normal_job_and_control_only_images_do_not_guess_scaling(self):
        self.assertEqual(SendImage(ControlWord(WorkMode.DC_SYNERGIC), primary_raw=30,
                                   secondary_raw=120).words, (0, 0, 30, 120))
        self.assertEqual(SendImage(ControlWord(WorkMode.DC_SYNERGIC), primary_raw=65535,
                                   secondary_raw=0).words, (0, 0, 65535, 0))
        self.assertEqual(SendImage(ControlWord(WorkMode.JOB), job=30).words, (8, 30))
        self.assertEqual(SendImage(ControlWord(WorkMode.JOB)).words, (8,))

    def test_invalid_modes_values_combinations_and_overflow(self):
        for call in (
            lambda: ControlWord(4), lambda: ControlWord(WorkMode.JOB, robot_ready=1),
            lambda: ControlWord(WorkMode.JOB, wire_forward=True, wire_reverse=True),
            lambda: SendImage(ControlWord(WorkMode.DC_SYNERGIC), job=1),
            lambda: SendImage(ControlWord(WorkMode.JOB), job=31),
            lambda: SendImage(ControlWord(WorkMode.JOB), job=True),
            lambda: SendImage(ControlWord(WorkMode.JOB), primary_raw=30, secondary_raw=120),
            lambda: SendImage(ControlWord(WorkMode.DC_SYNERGIC), primary_raw=30),
            lambda: SendImage(ControlWord(WorkMode.DC_SYNERGIC), primary_raw=30, secondary_raw=65536),
            lambda: SendImage(ControlWord(WorkMode.DC_SYNERGIC), primary_raw=True, secondary_raw=-1),
            lambda: SendImage(ControlWord(WorkMode.JOB), job=1).request(65535),
            lambda: SendImage(ControlWord(WorkMode.JOB), job=1).request(0, single=True),
        ):
            with self.assertRaises(ValueError):
                call()

    def test_readback_preserves_unknown_bits_without_inventing_status(self):
        decoded = decode_send_words([0xE0FC, 0xFFFF, 123, 456])
        self.assertEqual(decoded['mode_name'], 'unknown')
        self.assertEqual(decoded['reserved_control_bits'], 0xE0E0)
        self.assertEqual(decoded['reserved_register_1_bits'], 0xFFFF)
        self.assertEqual(decoded['primary_raw'], 123)
        self.assertNotIn('arc_on', decoded)

    def test_preview_never_constructs_a_transport_and_report_is_exclusive(self):
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder)/'preview.json'
            args = ['tcp', '--host', 'not-a-real-host', '--unit', '1', '--address', '0x100',
                    '--mode', 'job', '--job', '7', '--report', str(report)]
            with patch('welding_machine.write_cli.WelderClient.tcp') as factory, redirect_stdout(StringIO()):
                self.assertEqual(main(args), 0)
            factory.assert_not_called()
            self.assertEqual(json.loads(report.read_text())['request']['values'], [8, 7])
            before = report.read_text()
            with patch('welding_machine.write_cli.WelderClient.tcp') as factory, redirect_stderr(StringIO()):
                self.assertEqual(main(args + ['--execute']), 2)
            factory.assert_not_called()
            self.assertEqual(report.read_text(), before)

    def test_active_commands_require_bounded_hold_and_explicit_ready_for_start(self):
        for extra in (['--gas-test'], ['--gas-test', '--hold-seconds', 'nan'],
                      ['--gas-test', '--hold-seconds', '0'], ['--hold-seconds', '1'],
                      ['--weld-start', '--hold-seconds', '1']):
            with redirect_stderr(StringIO()):
                self.assertEqual(main(['preview', '--address', '0', '--mode', 'dc'] + extra), 2)


@unittest.skipUnless(MODBUS_AVAILABLE, 'requires PyModbus')
class WriteTransportTests(unittest.TestCase):
    def test_tcp_fc06_and_fc16_wire_bytes_and_acknowledgements(self):
        replies = iter((bytes.fromhex('06 01 00 01 02'), bytes.fromhex('10 01 00 00 04')))
        with tcp_device(replies) as (port, requests):
            with WelderClient.tcp('127.0.0.1', port=port, unit=7) as client:
                client.write_register(0x100, 0x0102)
                client.write_registers(0x100, [2, 0, 65535, 0x1234])
            self.assertEqual(requests, [(0, 7, bytes.fromhex(v)) for v in
                ('06 01 00 01 02', '10 01 00 00 04 08 00 02 00 00 ff ff 12 34')])

    def test_wrong_echo_count_function_and_disconnect_are_uncertain_without_retry(self):
        for single, reply in ((True, '06 00 01 00 02'), (True, '06 00 00 00 03'),
                              (False, '10 00 01 00 02'), (False, '10 00 00 00 01'),
                              (False, '06 00 00 00 02'), (False, None)):
            with self.subTest(single=single, reply=reply), tcp_device(
                    iter((bytes.fromhex(reply) if reply else None,))) as (port, requests):
                with WelderClient.tcp('127.0.0.1', port=port, unit=1, timeout=.15) as client:
                    with self.assertRaises(WelderWriteUncertain):
                        if single: client.write_register(0, 2)
                        else: client.write_registers(0, [2, 0])
                self.assertEqual(len(requests), 1)

    def test_device_exception_is_distinct_and_invalid_writes_never_reach_device(self):
        with tcp_device(iter((bytes.fromhex('90 02'), bytes.fromhex('10 00 00 00 01')))) as (port, requests):
            with WelderClient.tcp('127.0.0.1', port=port, unit=2) as client:
                for address, values in ((True, [1]), (65535, [0, 0]), (0, []),
                                        (0, [0]*124), (0, [True]), (0, [-1]), (0, [65536])):
                    with self.assertRaises(ValueError): client.write_registers(address, values)
                with self.assertRaises(WelderDeviceError) as caught:
                    client.write_registers(0, [0])
                self.assertEqual((caught.exception.function, caught.exception.code), (16, 2))
                client.write_registers(0, [0])
            self.assertEqual(len(requests), 2)

    @unittest.skipUnless(os.name == 'posix' and SERIAL_AVAILABLE, 'requires POSIX PTY and pyserial')
    def test_rtu_write_frames_crc_and_bad_crc_without_retry(self):
        import pty
        for single, corrupt in ((True, False), (False, False), (False, True)):
            with self.subTest(single=single, corrupt=corrupt):
                master, slave = pty.openpty()
                try:
                    with ThreadPoolExecutor(max_workers=1) as pool:
                        with WelderClient.rtu(os.ttyname(slave), unit=7, baudrate=19200,
                                               parity='N', stopbits=1, timeout=.2) as client:
                            if single:
                                result = pool.submit(client.write_register, 0x20, 0x0100)
                                expected = rtu_frame(bytes.fromhex('07 06 00 20 01 00'))
                                reply = expected
                            else:
                                result = pool.submit(client.write_registers, 0x20, [2, 0, 30, 120])
                                expected = rtu_frame(bytes.fromhex('07 10 00 20 00 04 08 00 02 00 00 00 1e 00 78'))
                                reply = rtu_frame(bytes.fromhex('07 10 00 20 00 04'))
                            received = b''
                            while len(received) < len(expected):
                                self.assertTrue(select.select([master], [], [], 2)[0])
                                received += os.read(master, len(expected)-len(received))
                            self.assertEqual(received, expected)
                            os.write(master, reply[:-1] + bytes([reply[-1] ^ int(corrupt)]))
                            if corrupt:
                                with self.assertRaises(WelderWriteUncertain): result.result(timeout=3)
                                self.assertFalse(select.select([master], [], [], .05)[0])
                            else:
                                self.assertIsNone(result.result(timeout=3))
                finally:
                    os.close(slave)
                    os.close(master)

    def test_cli_acknowledged_write_and_optional_command_readback(self):
        replies = iter((bytes.fromhex('10 00 00 00 04'), bytes.fromhex('03 08 00 00 00 00 00 1e 00 78')))
        with tcp_device(replies) as (port, requests), redirect_stdout(StringIO()) as output:
            status = main(['tcp', '--host', '127.0.0.1', '--tcp-port', str(port), '--unit', '1',
                           '--address', '0', '--mode', 'dc', '--primary-raw', '30', '--secondary-raw', '120',
                           '--execute', '--readback'])
        self.assertEqual(status, 0)
        evidence = json.loads(output.getvalue())
        self.assertEqual(evidence['result'], 'acknowledged')
        self.assertTrue(evidence['readback']['matches'])
        self.assertEqual(requests[-1][2], bytes.fromhex('03 00 00 00 04'))

    def test_action_releases_on_success_interrupt_and_uncertain_write(self):
        for behavior in ('success', 'interrupt', 'uncertain', 'release_failure'):
            first = None if behavior == 'uncertain' else bytes.fromhex('10 00 00 00 01')
            last = None if behavior == 'release_failure' else bytes.fromhex('10 00 00 00 01')
            with self.subTest(behavior=behavior), tcp_device(iter((first, last))) as (port, requests), \
                 patch('welding_machine.write_cli.time.sleep', side_effect=KeyboardInterrupt if behavior == 'interrupt' else None), \
                 redirect_stdout(StringIO()) as output:
                status = main(['tcp', '--host', '127.0.0.1', '--tcp-port', str(port), '--unit', '1',
                               '--address', '0', '--mode', 'pulse', '--gas-test', '--hold-seconds', '.01',
                               '--timeout', '.15', '--execute'])
            evidence = json.loads(output.getvalue())
            self.assertEqual(status, {'success': 0, 'interrupt': 130}.get(behavior, 2))
            self.assertEqual([r[2] for r in requests], [bytes.fromhex(v) for v in
                ('10 00 00 00 01 02 01 04', '10 00 00 00 01 02 00 04')])
            if behavior != 'release_failure': self.assertTrue(evidence['release_acknowledged'])
            else: self.assertIn('release_error', evidence)
