"""Offline commissioning state machine, failure injection and TCP wire checks."""

from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
import json
import signal
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from welding_machine.arc_test import (ArcConfig, ArcSession, main, parse_terminal_batch,
                                     status_key, status_line)
from welding_machine.synergic import SETUP_ID, SynergicSetpoints
from welding_machine.client import WelderClient
from welding_machine.ready_console import ReadySession
from test_welding_machine import tcp_device, MODBUS_AVAILABLE


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds=0.1):
        self.now += seconds


class Device:
    def __init__(self, clock, base=0):
        self.clock, self.base = clock, base
        self.words = [0, 0, 59618, 32768]
        self.calls = []
        self.override = None
        self.arc = True
        self.fail_word = None
        self.read_delay = 0
        self.fail_read = False

    def write_registers(self, address, values):
        self.calls.append(('write', address, list(values)))
        offset = address - self.base
        self.words[offset:offset + len(values)] = values
        if address == self.base and values[0] == self.fail_word:
            raise OSError('Lost acknowledgement after device applied write')

    def read(self, table, address, *, count=4):
        self.calls.append(('read', table, address, count))
        self.clock.advance(self.read_delay)
        if self.fail_read:
            raise OSError('Transport disconnected')
        if table == 'holding-registers':
            return tuple(self.words[:count])
        if self.override is not None:
            return self.override
        return (0x65, 0x0800, 240, 80) if self.words[0] == 3 and self.arc else (0x60, 0x0800, 0, 0)

    def close(self):
        pass

    @property
    def controls(self):
        return [c[2][0] for c in self.calls if c[0] == 'write' and c[1] == self.base]


class ArcTests(unittest.TestCase):
    def make(self, **kwargs):
        self.clock = Clock()
        self.device = Device(self.clock, kwargs.get('control_address', 0))
        self.events = []
        config = ArcConfig(SynergicSetpoints(80, -5), 2, 1,
                           **dict(auto_clear_err31=False, auto_clear_err28=False) | kwargs)
        self.owner = ArcSession(self.device, config, self.events.append, self.clock)
        self.owner.open()
        return self.owner

    def ticks(self, n=1, command=''):
        for _ in range(n):
            self.clock.advance()
            self.owner.tick(command)

    def armed(self):
        self.ticks(8)
        self.ticks(command='arm')
        self.ticks(8)
        self.assertEqual(self.owner.state, 'ARMED')

    def started(self):
        self.armed()
        self.ticks(6)
        self.ticks(command='start')
        self.assertEqual(self.owner.state, 'STARTING')

    def test_ready_is_first_request_and_initial_recipe_is_preserved(self):
        self.make()
        self.assertEqual(self.device.calls[0], ('write', 0, [2]))
        self.assertEqual(self.device.words, [2, 0, 59618, 32768])
        self.ticks(15)
        self.assertNotIn(3, self.device.controls)

    def test_full_success_keeps_ready_then_explicit_quit_clears_only_control(self):
        self.make()
        self.started()
        self.ticks()
        self.assertEqual(self.owner.state, 'WELDING')
        self.ticks(26)
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(self.device.words, [2, 0, 9539, 27306])
        self.assertTrue(self.owner.arc_observed and self.owner.output_observed and self.owner.off_observed)
        self.ticks(command='confirm-off')
        result = self.owner.close()
        self.assertTrue(result['operator_reported_arc_off'])
        self.assertFalse(result['physical_arc_off_verified'])
        self.assertEqual(self.device.words, [0, 0, 9539, 27306])
        self.assertEqual(set(self.device.controls), {0, 2, 3})

    def test_arm_writes_exact_pair_and_waits_for_echo_and_healthy_feedback(self):
        self.make()
        self.ticks(8)
        self.ticks(command='arm')
        self.assertFalse(self.owner.prepared)
        self.assertIn(('write', 2, [9539, 27306]), self.device.calls)
        self.ticks()
        self.assertEqual(self.owner.state, 'ARMING')
        self.assertFalse(self.owner.prepared)
        self.ticks(7)
        self.assertTrue(self.owner.prepared)
        self.assertEqual(self.owner.state, 'ARMED')

    def test_first_start_and_every_active_refresh_include_selected_setpoints(self):
        self.make(control_address=12, feedback_address=30)
        self.started()
        self.ticks(5)
        writes = [call for call in self.device.calls
                  if call[0] == 'write' and call[1] == 12 and call[2][0] == 3]
        self.assertEqual(len(writes), 6)
        self.assertTrue(all(call == ('write', 12, [3, 0, 9539, 27306]) for call in writes))
        self.ticks(command='stop')
        self.assertEqual(self.device.words, [2, 0, 9539, 27306])
        self.assertEqual([c for c in self.device.calls if c[0] == 'write'][-1], ('write', 12, [2]))

    def test_fifteen_second_trial_keeps_complete_frame_past_ten_seconds(self):
        self.make()
        self.owner.config = ArcConfig(SynergicSetpoints(200, 0), 15, 15, 15)
        self.device.arc = False
        self.started()
        self.ticks(145)
        self.assertEqual(self.owner.state, 'STARTING')
        self.assertEqual(self.device.words, [3, 0, 23847, 32768])
        self.ticks(7)
        self.assertEqual(self.owner.state, 'STOPPING')
        self.assertEqual(self.owner.failure, 'arc_feedback_timeout')
        self.assertEqual(self.device.words, [2, 0, 23847, 32768])
        stops = [e for e in self.events if e['event'] == 'stop_command_ack']
        self.assertGreaterEqual(stops[0]['monotonic'] - self.owner.started_at, 15)
        self.assertLess(stops[0]['monotonic'] - self.owner.started_at, 15.2)

    def test_long_stop_feedback_timeout_does_not_delay_operator_stop_or_fault(self):
        for fault in (False, True):
            with self.subTest(fault=fault):
                self.make(stop_timeout=15)
                self.started()
                self.ticks()
                before = len(self.device.calls)
                if fault:
                    self.device.override = (0x1F65, 0, 240, 80)
                self.ticks(command='' if fault else 'stop')
                self.assertEqual(self.owner.state, 'STOPPING')
                self.assertEqual(self.device.words[0], 2)
                if not fault:
                    self.assertEqual(self.device.calls[before], ('write', 0, [2]))

    def test_cyclic_setpoints_do_not_overwrite_an_unexpected_echo(self):
        self.make()
        self.started()
        self.device.words[2] += 1
        count = self.device.controls.count(3)
        with self.assertRaisesRegex(RuntimeError, 'echo mismatch'):
            self.ticks()
        self.assertEqual(self.device.controls.count(3), count)
        self.owner.close()
        self.assertEqual(self.device.controls[-1], 0)

    def test_start_requires_arm_and_stable_healthy_feedback(self):
        self.make()
        for command in ('start', 'arm', 'start', 'raw2 1', 'clear'):
            self.ticks(command=command)
        self.assertNotIn(3, self.device.controls)
        self.armed()
        self.ticks(command='start')
        self.assertNotIn(3, self.device.controls)

    def test_ready_continues_with_err28_err31_zero_image_without_auto_reset(self):
        for feedback in ((0, 0, 0, 0), (0x1C40, 0, 0, 0), (0x1F60, 0, 0, 0), (0x40, 0, 0, 0)):
            with self.subTest(feedback=feedback):
                self.make()
                self.device.override = feedback
                self.ticks(8)
                for command in ('prepare', 'arm', 'start', 'clear'):
                    self.ticks(command=command)
                self.assertEqual(set(self.device.controls), {2})
                self.assertFalse(self.owner.prepared)
                self.device.override = None
                self.ticks(8)
                self.assertFalse(self.owner.start_attempted)

    def test_arm_remains_after_long_wait_but_start_is_still_explicit(self):
        self.make()
        self.armed()
        self.ticks(1200)
        self.assertEqual(self.owner.state, 'ARMED')
        self.assertFalse(self.owner.start_attempted)
        self.assertNotIn(3, self.device.controls)
        self.ticks(command='start')
        self.assertEqual(self.owner.state, 'STARTING')
        self.assertTrue(self.owner.start_attempted)

    def test_no_arm_expiry_does_not_disable_refresh_guard(self):
        self.make()
        self.armed()
        self.clock.advance(0.51)
        with self.assertRaisesRegex(RuntimeError, 'refresh exceeded'):
            self.owner.tick('start')
        self.owner.close()
        self.assertNotIn(3, self.device.controls)
        self.assertEqual(self.device.controls[-1], 0)

    def test_fault_cancels_arm_without_automatic_rearm(self):
        self.make()
        self.armed()
        self.device.override = (0x1C40, 0, 0, 0)
        self.ticks()
        self.device.override = None
        self.ticks(8)
        self.ticks(command='start')
        self.assertFalse(self.owner.start_attempted)

    def test_all_active_fault_gates_stop_and_do_not_resume(self):
        for feedback in ((0x1C45, 0, 240, 80), (0x25, 0, 240, 80),
                         (0x45, 0, 240, 80), (0x65, 0x8000, 240, 80)):
            with self.subTest(feedback=feedback):
                self.make()
                self.started()
                self.device.override = feedback
                self.ticks()
                self.assertEqual(self.owner.state, 'STOPPING')
                self.assertEqual(self.device.words[0], 2)
                self.device.override = None
                self.ticks(6)
                for command in ('arm', 'start', 'prepare'):
                    self.ticks(command=command)
                self.assertEqual(self.owner.state, 'DONE')
                self.assertTrue(self.owner.failure)
                self.assertEqual(self.device.controls.count(3), 1)

    def test_operator_stop_precedes_reads_and_does_not_extend_deadline(self):
        self.make()
        self.started()
        self.device.override = (0x65, 0, 240, 80)
        self.device.calls.clear()
        self.ticks(command='stop')
        self.assertEqual(self.device.calls[0], ('write', 0, [2]))
        deadline = self.owner.stop_at
        self.ticks(command='stop')
        self.assertEqual(deadline, self.owner.stop_at)

    def test_stop_disarms_without_starting(self):
        self.make()
        self.armed()
        self.ticks(command='stop')
        self.ticks(command='start')
        self.assertFalse(self.owner.start_attempted)

    def test_no_arc_timeout_is_failed_and_no_retry(self):
        self.make()
        self.device.arc = False
        self.started()
        self.ticks(17)
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(self.owner.failure, 'arc_feedback_timeout')
        self.assertFalse(self.owner.arc_observed)
        self.ticks(command='start')
        self.assertEqual(self.device.words[0], 2)

    def test_partial_arc_flags_do_not_prove_arc(self):
        for raw in (0x61, 0x64):
            self.make()
            self.started()
            self.device.override = (raw, 0, 240, 80)
            self.ticks(11)
            self.assertFalse(self.owner.arc_observed)
            self.assertEqual(self.owner.state, 'STOPPING')

    def test_arc_loss_stops_instead_of_restarting(self):
        self.make()
        self.started()
        self.ticks()
        self.device.arc = False
        self.ticks()
        self.assertEqual(self.owner.failure, 'arc_feedback_lost')
        self.assertEqual(self.device.words[0], 2)

    def test_single_nonzero_analog_channel_is_recorded_without_proving_arc(self):
        for voltage, current in ((32899, 0), (0, 80)):
            with self.subTest(voltage=voltage, current=current):
                self.make()
                self.started()
                self.device.override = (0x64, 0x0900, voltage, current)
                self.ticks()
                result = self.owner.result()
                self.assertTrue(result['nonzero_output_feedback_observed'])
                self.assertEqual(result['nonzero_voltage_feedback_observed'], bool(voltage))
                self.assertEqual(result['nonzero_current_feedback_observed'], bool(current))
                self.assertEqual(result['peak_raw_voltage'], voltage)
                self.assertEqual(result['peak_raw_current'], current)
                self.assertFalse(result['arc_feedback_observed'])
                self.assertEqual(self.owner.state, 'STARTING')

    def test_first_failed_start_transients_are_retained_through_timeout(self):
        # Observed input transitions from the Dec 25 14:32:12 operator log.
        # This is a software regression, not a model of the weld process.
        self.make()
        self.owner.config = ArcConfig(SynergicSetpoints(200, 0), 4, 3)
        self.started()
        start = self.owner.started_at
        observations = ((0.102052, 0x60, 0), (0.204773, 0x64, 0),
                        (0.410213, 0x64, 32899), (0.820957, 0x60, 1179),
                        (0.922723, 0x60, 0))
        for elapsed, bits, voltage in observations:
            self.clock.now = start + elapsed
            self.device.override = (bits, 0x0900, voltage, 0)
            self.owner.tick()
            self.assertEqual(self.device.words[0], 3)
            self.assertEqual(self.owner.state, 'STARTING')
        while self.clock.now - start < 3.5:
            self.ticks()
        result = self.owner.result()
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(result['failure'], 'arc_feedback_timeout')
        self.assertTrue(result['welding_state_feedback_observed'])
        self.assertTrue(result['nonzero_voltage_feedback_observed'])
        self.assertFalse(result['nonzero_current_feedback_observed'])
        self.assertEqual(result['peak_raw_voltage'], 32899)
        self.assertFalse(result['arc_feedback_observed'])
        self.assertEqual(self.device.words, [2, 0, 23847, 32768])
        self.assertEqual(set(self.device.controls), {2, 3})

    def test_display_exposes_transient_feedback_without_state_transition(self):
        self.make()
        self.started()
        previous = status_key(self.owner.snapshot())
        for words in ((0x64, 0x0900, 0, 0), (0x64, 0x0900, 32899, 0),
                      (0x60, 0x0900, 1179, 0), (0x60, 0x0900, 0, 0)):
            self.device.override = words
            self.ticks()
            snap = self.owner.snapshot()
            key = status_key(snap)
            self.assertNotEqual(key, previous)
            self.assertEqual(snap['state'], 'STARTING')
            line = status_line(snap)
            self.assertIn(f'input_raw(V,I)={list(words[2:])}', line)
            self.assertIn('feedback(table,unverified)=', line)
            self.assertNotIn('actual=', line)
            previous = key
        self.ticks()
        self.assertEqual(status_key(self.owner.snapshot()), previous)

    def test_repeated_start_does_not_extend_command_window(self):
        self.make()
        self.started()
        start = self.owner.started_at
        self.ticks(25, command='start')
        self.assertEqual(start, self.owner.started_at)
        self.assertEqual(self.device.words[0], 2)
        self.assertTrue(self.owner.off_observed)

    def test_stop_timeout_all_off_cleanup_is_not_physical_confirmation(self):
        self.make(stop_timeout=0.5)
        self.started()
        self.device.override = (0x65, 0, 240, 80)
        self.ticks(command='stop')
        with self.assertRaisesRegex(RuntimeError, 'Stop feedback timeout'):
            self.ticks(6)
        result = self.owner.close()
        self.assertIn('error', result)
        self.assertFalse(result['physical_arc_off_verified'])
        self.assertEqual(self.device.controls[-1], 0)

    def test_missing_a07_after_stop_never_counts_as_inactive_confirmation(self):
        self.make(stop_timeout=0.5)
        self.started()
        self.device.override = (0, 0, 0, 0)
        self.ticks(command='stop')
        with self.assertRaises(RuntimeError):
            self.ticks(6)
        self.assertFalse(self.owner.off_observed)

    def test_unexpected_idle_output_fails(self):
        for raw in ((0x61, 0, 0, 0), (0x64, 0, 0, 0), (0x60, 0, 1, 0), (0x60, 0, 0, 1)):
            self.make()
            self.device.override = raw
            with self.assertRaisesRegex(RuntimeError, 'Unexpected output'):
                self.ticks()
            self.assertNotIn(3, self.device.controls)

    def test_reserved_send_register_is_not_overwritten_or_armed(self):
        self.make()
        self.device.words[1] = self.owner.expected[1] = 8
        self.ticks(8)
        self.ticks(command='arm')
        self.assertFalse(self.owner.prepared)
        self.assertEqual(self.device.words[1], 8)

    def test_every_changed_command_word_is_detected(self):
        for index in range(4):
            self.make()
            self.device.words[index] ^= 1
            with self.assertRaisesRegex(RuntimeError, 'echo mismatch'):
                self.ticks()

    def test_lost_start_ack_never_replays_start_and_clear_runs(self):
        self.make()
        self.armed()
        self.ticks(6)
        self.device.fail_word = 3
        with self.assertRaises(OSError):
            self.ticks(command='start')
        result = self.owner.close()
        self.assertEqual(self.device.controls[-2:], [3, 0])
        self.assertTrue(result['clear_readback'])
        self.assertFalse(result['physical_arc_off_verified'])

    def test_clear_failure_is_explicit_and_not_retried(self):
        self.make()
        self.device.fail_word = 0
        result = self.owner.close()
        self.assertIn('error', result)
        self.owner.close()
        self.assertEqual(self.device.controls.count(0), 1)

    def test_read_failure_during_arc_only_cleans_up(self):
        self.make()
        self.started()
        self.device.fail_read = True
        before = self.device.controls.count(3)
        with self.assertRaises(OSError):
            self.ticks()
        self.owner.close()
        self.assertEqual(self.device.controls.count(3), before)
        self.assertEqual(self.device.controls[-1], 0)

    def test_delayed_loop_does_not_send_a_late_active_refresh(self):
        self.make()
        self.started()
        self.clock.advance(0.51)
        before = self.device.controls.count(3)
        with self.assertRaisesRegex(RuntimeError, 'refresh exceeded'):
            self.owner.tick()
        self.owner.close()
        self.assertEqual(self.device.controls.count(3), before)

    def test_deadline_crossed_inside_reads_drops_start_before_refresh(self):
        self.make()
        self.started()
        self.ticks(18)
        self.device.read_delay = 0.11
        before = self.device.controls.count(3)
        self.ticks()
        self.assertEqual(self.device.controls.count(3), before)
        self.assertEqual(self.device.words[0], 2)

    def test_broken_journal_cannot_prevent_cleanup(self):
        self.make()
        self.started()
        self.owner.emit = lambda event: (_ for _ in ()).throw(OSError('disk full'))
        with self.assertRaises(OSError):
            self.ticks()
        self.assertTrue(self.owner.close()['clear_readback'])
        self.assertEqual(self.device.controls[-1], 0)

    def test_start_queued_immediately_after_arm_is_rejected(self):
        self.make()
        self.armed()
        self.ticks(command='start')
        self.assertFalse(self.owner.start_attempted)
        self.ticks(6)
        self.assertFalse(self.owner.start_attempted)

    def test_slow_journal_prevents_late_start_transmission(self):
        self.make()
        self.armed()
        self.ticks(6)
        def slow(event):
            if event['event'] == 'write_attempt' and event['values'][0] == 3:
                self.clock.advance(1)
        self.owner.emit = slow
        with self.assertRaises(RuntimeError):
            self.ticks(command='start')
        self.owner.close()
        self.assertNotIn(3, self.device.controls)

    def test_ack_log_delay_does_not_renew_the_command_timestamp(self):
        self.make()
        def slow(event):
            if event['event'] == 'write_ack':
                self.clock.advance(0.6)
        self.owner.emit = slow
        self.ticks()
        self.assertGreater(self.clock() - self.owner.last_write, 0.5)
        with self.assertRaisesRegex(RuntimeError, 'refresh exceeded'):
            self.owner.tick()
        self.assertTrue(self.owner.close()['clear_readback'])

    def test_configured_addresses_and_active_high_polarity(self):
        self.make(control_address=12, feedback_address=30, fault_active_level=1)
        self.device.override = (0x40, 0, 0, 0)
        self.armed()
        self.assertIn(('write', 14, [9539, 27306]), self.device.calls)
        self.assertIn(('read', 'input-registers', 30, 4), self.device.calls)
        self.assertFalse(self.owner.feedback['signals']['power_source_fault'])

    def test_services_reuse_working_ready_console_wire_transitions(self):
        for command, word in (('wire 1', 0x0202), ('gas 1', 0x0102)):
            with self.subTest(command=command):
                self.make()
                old_clock = Clock()
                old_device = Device(old_clock)
                old = ReadySession(old_device, lambda e: None, clock=old_clock,
                                   fault_active_level=0, auto_clear_err31=False, startup_mode='dc')
                old.open()
                for _ in range(8):
                    self.ticks(); old_clock.advance(); old.tick()
                self.ticks(command=command); old_clock.advance(); old.tick(command)
                self.assertEqual(self.device.words[0], word)
                self.assertEqual(self.owner.state, 'SERVICING')
                for _ in range(15):
                    self.ticks(); old_clock.advance(); old.tick()
                def transitions(values):
                    return [v for i, v in enumerate(values) if i == 0 or v != values[i - 1]]
                self.assertEqual(transitions(self.device.controls), [2, word, 2])
                self.assertEqual(transitions(self.device.controls), transitions(old_device.controls))
                self.assertEqual(self.device.words[1:], [0, 59618, 32768])
                self.assertEqual(self.owner.state, 'IDLE')
                self.assertFalse(self.owner.start_attempted)
                self.assertFalse(any(w & 1 for w in self.device.controls))

    def test_service_blocks_arc_and_other_service_without_queuing(self):
        self.make(); self.ticks(8)
        self.ticks(command='wire 1')
        for command in ('arm', 'start', 'prepare', 'gas 1', 'wire 5'):
            self.ticks(command=command)
        self.assertEqual(self.device.words[0], 0x0202)
        self.ticks(10)
        self.assertEqual(self.owner.state, 'IDLE')
        self.assertEqual(self.device.words[0], 2)
        self.assertNotIn(3, self.device.controls)
        self.assertNotIn(0x0102, self.device.controls)
        self.assertFalse(self.owner.start_attempted)

    def test_services_are_rejected_while_armed_or_starting(self):
        self.make(); self.armed()
        for command in ('wire 1', 'gas 1'):
            self.ticks(command=command)
            self.assertEqual(self.owner.state, 'ARMED')
        self.ticks(6); self.ticks(command='start')
        self.device.arc = False
        for command in ('wire 1', 'gas 1'):
            self.ticks(command=command)
        self.assertFalse(set(self.device.controls) & {0x0202, 0x0102})

    def test_service_stop_precedes_reads_and_never_resumes(self):
        self.make(); self.ticks(8); self.ticks(command='wire 5')
        self.device.calls.clear()
        self.ticks(command='stop')
        self.assertEqual(self.device.calls[0], ('write', 0, [2]))
        self.ticks(15)
        self.assertEqual(set(self.device.controls), {2})
        self.assertIsNone(self.owner.service)

    def test_unhealthy_feedback_cancels_service_and_blocks_new_one(self):
        for raw in ((0x1C40, 0, 0, 0), (0x1F60, 0, 0, 0), (0x20, 0, 0, 0),
                    (0x40, 0, 0, 0), (0x60, 0x8000, 0, 0)):
            with self.subTest(raw=raw):
                self.make(); self.ticks(8); self.ticks(command='wire 5')
                self.device.override = raw
                self.ticks()
                self.assertEqual(self.device.words[0], 2)
                self.ticks(command='gas 1')
                self.assertEqual(self.device.words[0], 2)
                self.device.override = None; self.ticks(8)
                self.assertIsNone(self.owner.service)
                self.assertEqual(self.device.words[0], 2)

    def test_done_allows_service_without_resetting_failed_arc_or_rearming(self):
        self.make(); self.device.arc = False; self.started(); self.ticks(20)
        self.assertEqual(self.owner.state, 'DONE')
        attempts = self.device.controls.count(3)
        failure = self.owner.failure
        self.ticks(command='wire 0.5'); self.ticks(12)
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(self.owner.failure, failure)
        self.ticks(command='arm'); self.ticks(command='start')
        self.assertEqual(self.device.controls.count(3), attempts)
        self.assertEqual(self.device.words[0], 2)

    def test_expired_service_during_read_is_not_refreshed(self):
        self.make(); self.ticks(8); self.ticks(command='wire 0.2')
        self.device.read_delay = 0.06
        count = self.device.controls.count(0x0202)
        self.ticks()
        self.assertEqual(self.device.controls.count(0x0202), count)
        self.assertEqual(self.device.words[0], 2)

    def test_service_duration_errors_do_not_send_any_service_word(self):
        self.make(); self.ticks(8)
        for command in ('wire nan', 'gas inf', 'wire 0', 'wire 5.1', 'gas 1 2', 'wire start'):
            self.ticks(command=command)
        self.assertEqual(set(self.device.controls), {2})

    def test_lost_service_ack_is_not_retried_and_cleanup_runs(self):
        self.make(); self.ticks(8)
        self.device.fail_word = 0x0202
        with self.assertRaises(OSError):
            self.ticks(command='wire 0.5')
        result = self.owner.close()
        self.assertEqual(self.device.controls[-2:], [0x0202, 0])
        self.assertTrue(result['clear_readback'])


class ArcRetryTests(unittest.TestCase):
    def make(self, **changes):
        self.clock = Clock()
        self.device = Device(self.clock, changes.get('control_address', 0))
        self.device.arc = False
        self.events = []
        options = dict(start_seconds=2, arc_timeout=1, stop_timeout=3,
                       start_attempts=5, retry_delay=1,
                       auto_clear_err28=False, auto_clear_err31=False)
        options.update(changes)
        self.owner = ArcSession(self.device, ArcConfig(SynergicSetpoints(200, 0), **options),
                                self.events.append, self.clock)
        self.owner.open()
        self.ticks(8)
        self.tick('arm')
        self.ticks(14)
        self.assertEqual(self.owner.state, 'ARMED')
        self.tick('start')
        return self.owner

    def tick(self, command=''):
        self.clock.advance()
        return self.owner.tick(command)

    def ticks(self, count):
        for _ in range(count):
            self.tick()

    def until(self, predicate, limit=1000):
        for _ in range(limit):
            if predicate():
                return
            self.tick()
        self.fail('State condition was not reached')

    def state(self, value):
        self.until(lambda: self.owner.state == value)

    def rises(self):
        return sum(word == 3 and previous != 3
                   for previous, word in zip([None] + self.device.controls, self.device.controls))

    def test_exactly_five_initial_attempts_with_verified_ready_gaps(self):
        self.make()
        self.state('DONE')
        self.ticks(30)
        self.assertEqual(self.rises(), 5)
        self.assertEqual(self.owner.failure, 'start_attempts_exhausted')
        self.assertFalse(self.owner.retry_pending)
        attempts = self.owner.result()['attempts']
        self.assertEqual([a['number'] for a in attempts], list(range(1, 6)))
        self.assertTrue(all(a['first_arc_at'] is None for a in attempts))
        for previous, following in zip(attempts, attempts[1:]):
            self.assertGreaterEqual(previous['finished_at'] - previous['stop_ack_at'], 0.3 - 1e-9)
            self.assertGreaterEqual(following['start_ack_at'] - previous['finished_at'], 1 - 1e-9)
        self.assertEqual(len([e for e in self.events if e['event'] == 'attempt_finished']), 5)
        self.assertEqual(len([e for e in self.events if e['event'] == 'trial_result']), 1)
        for command in ('arm', 'start'):
            self.tick(command)
        self.assertEqual(self.rises(), 5)

    def test_success_on_later_attempt_cancels_remaining_attempts(self):
        for successful in (1, 2, 5):
            with self.subTest(successful=successful):
                self.make()
                self.until(lambda: len(self.owner.attempts) == successful)
                self.device.arc = True
                self.tick()
                self.assertEqual(self.owner.state, 'WELDING')
                deadline = self.owner.started_at + self.owner.config.start_seconds
                self.state('DONE')
                self.ticks(30)
                self.assertEqual(self.rises(), successful)
                self.assertIsNone(self.owner.failure)
                self.assertTrue(self.owner.arc_observed)
                self.assertGreaterEqual(self.owner.attempts[-1]['stop_ack_at'], deadline)
                self.assertLess(self.owner.attempts[-1]['stop_ack_at'], deadline + 0.11)
                self.assertEqual(self.owner.attempts[-1]['stop_reason'], 'command_duration')

    def test_arc_loss_after_retry_success_never_restarts(self):
        self.make()
        self.until(lambda: len(self.owner.attempts) == 2)
        self.device.arc = True
        self.tick()
        self.assertEqual(self.owner.state, 'WELDING')
        self.device.arc = False
        self.tick()
        self.assertEqual(self.device.words[0], 2)
        self.state('DONE')
        self.ticks(40)
        self.assertEqual(self.rises(), 2)
        self.assertEqual(self.owner.failure, 'arc_feedback_lost')

    def test_stop_and_quit_cancel_active_stopping_and_retry_wait(self):
        for state in ('STARTING', 'STOPPING', 'RETRY_WAIT'):
            for command in ('stop', 's', 'quit', 'q'):
                with self.subTest(state=state, command=command):
                    self.make()
                    self.state(state)
                    self.tick(command)
                    self.state('DONE')
                    self.ticks(30)
                    self.assertEqual(self.rises(), 1)
                    self.assertFalse(self.owner.retry_pending)
                    self.assertTrue(self.owner.retries_cancelled)

    def test_stop_at_retry_deadline_precedes_reads_and_prevents_rising_edge(self):
        self.make()
        self.state('RETRY_WAIT')
        self.until(lambda: self.clock() >= self.owner.retry_ready_at - 0.15)
        before = len(self.device.calls)
        self.tick('stop')
        self.assertEqual(self.device.calls[before], ('write', 0, [2]))
        self.state('DONE')
        self.ticks(30)
        self.assertEqual(self.rises(), 1)

    def test_each_fault_gate_cancels_retry_even_after_feedback_recovers(self):
        for state in ('STARTING', 'STOPPING', 'RETRY_WAIT'):
            for feedback in ((0x40, 0, 0, 0), (0x20, 0, 0, 0),
                             (0x1C60, 0, 0, 0), (0x1F60, 0, 0, 0), (0x60, 0x8000, 0, 0)):
                with self.subTest(state=state, feedback=feedback):
                    self.make()
                    self.state(state)
                    self.device.override = feedback
                    self.tick()
                    self.device.override = None
                    self.state('DONE')
                    self.ticks(30)
                    self.assertEqual(self.rises(), 1)
                    self.assertTrue(self.owner.failure)

    def test_automatic_fault_clear_after_stop_cannot_restore_retry(self):
        self.make(auto_clear_err31=True)
        self.state('RETRY_WAIT')
        self.device.override = (0x1F60, 0, 0, 0)
        self.state('RESETTING')
        self.until(lambda: self.device.words[0] == 0x0802)
        self.device.override = None
        self.state('DONE')
        self.ticks(40)
        self.assertEqual(self.rises(), 1)
        self.assertTrue(self.owner.failure)
        self.assertFalse(self.owner.retry_pending)

    def test_any_a01_or_current_without_complete_arc_feedback_prevents_retry(self):
        for feedback in ((0x61, 0, 0, 0), (0x60, 0, 0, 1)):
            with self.subTest(feedback=feedback):
                self.make()
                self.device.override = feedback
                self.tick()
                self.assertEqual(self.owner.state, 'STARTING')
                self.device.override = None
                self.state('DONE')
                self.ticks(40)
                self.assertEqual(self.rises(), 1)
                self.assertFalse(self.owner.arc_observed)
                self.assertEqual(self.owner.failure, 'arc_feedback_timeout')

    def test_late_arc_or_current_during_retry_stop_cancels_remaining_attempts(self):
        for feedback in ((0x65, 0, 0, 0), (0x60, 0, 0, 10)):
            with self.subTest(feedback=feedback):
                self.make()
                self.state('STOPPING')
                self.device.override = feedback
                self.tick()
                self.device.override = None
                self.state('DONE')
                self.ticks(30)
                self.assertEqual(self.rises(), 1)
                self.assertEqual(self.owner.failure, 'arc_or_current_observed_during_retry_stop')

    def test_a03_and_voltage_only_do_not_prove_arc_or_prevent_retry_after_inactive(self):
        self.make()
        self.device.override = (0x64, 0, 32899, 0)
        self.ticks(2)
        self.device.override = None
        self.until(lambda: len(self.owner.attempts) == 2)
        self.assertEqual(self.rises(), 2)
        self.assertFalse(self.owner.arc_observed)
        self.assertEqual(self.owner.attempts[0]['peak_raw_voltage'], 32899)
        self.assertEqual(self.owner.attempts[0]['peak_raw_current'], 0)
        self.assertEqual(self.owner.attempts[1]['peak_raw_voltage'], 0)

    def test_tail_voltage_and_inactive_flap_restart_stop_dwell(self):
        self.make()
        self.state('STOPPING')
        self.device.override = (0x60, 0, 1, 0)
        self.ticks(8)
        self.assertEqual(self.owner.state, 'STOPPING')
        self.device.override = None
        self.ticks(2)
        self.device.override = (0x60, 0, 1, 0)
        self.tick()
        last_tail = self.clock()
        self.device.override = None
        self.state('RETRY_WAIT')
        self.assertGreaterEqual(self.clock() - last_tail, 0.3)
        self.assertEqual(self.rises(), 1)

    def test_stop_timeout_never_retries_and_cleanup_is_all_off(self):
        self.make(stop_timeout=0.5)
        self.device.override = (0x64, 0, 1, 0)
        self.state('STOPPING')
        with self.assertRaisesRegex(RuntimeError, 'Stop feedback timeout'):
            self.ticks(10)
        self.owner.close()
        self.assertEqual(self.rises(), 1)
        self.assertEqual(self.device.controls[-1], 0)
        self.assertFalse(self.owner.retry_pending)

    def test_output_reappearing_in_retry_wait_aborts_instead_of_starting(self):
        self.make()
        self.state('RETRY_WAIT')
        self.device.override = (0x64, 0, 1, 0)
        with self.assertRaisesRegex(RuntimeError, 'Unexpected output'):
            self.tick()
        self.owner.close()
        self.assertEqual(self.rises(), 1)

    def test_ready_echo_or_transport_error_aborts_retry(self):
        for failure in ('echo', 'read', 'gap', 'journal'):
            with self.subTest(failure=failure):
                self.make()
                self.state('RETRY_WAIT')
                if failure == 'echo':
                    self.device.words[0] = 0
                elif failure == 'read':
                    self.device.fail_read = True
                elif failure == 'gap':
                    self.clock.advance(0.51)
                else:
                    def broken(event):
                        raise OSError('Journal unavailable')
                    self.owner.emit = broken
                with self.assertRaises((RuntimeError, OSError)):
                    self.tick()
                self.owner.close()
                self.assertEqual(self.rises(), 1)
                self.assertEqual(self.device.controls[-1], 0)

    def test_lost_stop_ack_and_lost_second_start_ack_are_not_replayed(self):
        for word, count in ((2, 1), (3, 2)):
            with self.subTest(word=word):
                self.make()
                if word == 3:
                    self.state('RETRY_WAIT')
                self.device.fail_word = word
                with self.assertRaisesRegex(OSError, 'Lost acknowledgement'):
                    self.ticks(30)
                self.owner.close()
                self.assertEqual(self.rises(), count)
                self.assertFalse(self.owner.retry_pending)
                self.assertEqual(self.device.controls[-1], 0)
                with self.assertRaisesRegex(RuntimeError, 'closed'):
                    self.tick()
                self.assertEqual(self.rises(), count)

    def test_no_service_reset_rearm_or_extra_start_is_queued_during_retry(self):
        self.make(retry_delay=3)
        self.state('RETRY_WAIT')
        deadline = self.owner.retry_ready_at
        for command in ('arm', 'start', 'gas 1', 'wire 1', 'clear 1'):
            self.tick(command)
            self.assertEqual(self.owner.state, 'RETRY_WAIT')
            self.assertEqual(self.owner.retry_ready_at, deadline)
        self.assertEqual(len([e for e in self.events if e['event'] == 'command_rejected']), 5)
        self.assertEqual(set(self.device.controls), {2, 3})

    def test_all_attempts_refresh_full_selected_frame_without_extra_service_bits(self):
        self.make(control_address=12, feedback_address=30)
        self.state('DONE')
        writes = [c for c in self.device.calls if c[0] == 'write' and c[1] == 12]
        self.assertTrue(all(c[2] == [3, 0, 23847, 32768] if c[2][0] == 3 else c[2] == [2]
                            for c in writes))
        self.assertEqual(self.rises(), 5)

    def test_five_fifteen_second_windows_are_finite_and_not_renewed_by_status(self):
        self.make(start_seconds=15, arc_timeout=15, stop_timeout=15)
        for _ in range(900):
            if self.owner.state == 'DONE':
                break
            self.tick('status')
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(self.rises(), 5)
        for attempt in self.owner.attempts:
            elapsed = attempt['stop_ack_at'] - attempt['started_at']
            self.assertGreaterEqual(elapsed, 15)
            self.assertLess(elapsed, 15.11)
        self.assertLess(self.clock() - self.owner.sequence_started_at, 82)

    def test_read_crossing_no_arc_deadline_sends_ready_before_any_retry(self):
        self.make()
        self.until(lambda: self.clock() >= self.owner.started_at + 0.8)
        self.device.read_delay = 0.08
        self.tick()
        self.assertEqual(self.owner.state, 'STOPPING')
        self.assertTrue(self.owner.retry_pending)
        self.assertEqual(self.device.words[0], 2)
        self.assertEqual(self.rises(), 1)

    def test_saved_attempt_events_are_immutable_and_include_failure_then_success(self):
        self.make()
        self.state('RETRY_WAIT')
        first = next(e for e in self.events if e['event'] == 'attempt_finished')
        encoded = json.dumps(first)
        self.until(lambda: len(self.owner.attempts) == 2)
        self.device.arc = True
        self.state('DONE')
        self.assertEqual(json.dumps(first), encoded)
        self.assertEqual(first['attempt']['stop_reason'], 'arc_feedback_timeout')
        self.assertIsNone(first['attempt']['first_arc_at'])
        self.assertIsNotNone(self.owner.attempts[1]['first_arc_at'])
        self.assertIsNone(self.owner.failure)


class ArcResetTests(unittest.TestCase):
    ticks = ArcTests.ticks
    armed = ArcTests.armed
    started = ArcTests.started

    def make(self, **kwargs):
        return ArcTests.make(self, **({'auto_clear_err31': True, 'auto_clear_err28': True} | kwargs))

    def fault(self, code, bits=None, voltage=0, current=0):
        if bits is None:
            bits = 0x40 if code == 28 else 0x60
        self.device.override = ((code << 8) | bits, 0, voltage, current)

    def until(self, phase, steps=80):
        for _ in range(steps):
            self.ticks()
            if self.owner.reset_phase == phase:
                return
        self.fail(f'Reset phase stayed {self.owner.reset_phase}, expected {phase}')

    def events_named(self, name):
        return [e for e in self.events if e['event'] == name]

    def test_both_codes_get_one_pulse_then_release_echo_before_complete(self):
        for code in (28, 31):
            with self.subTest(code=code):
                self.make(); self.fault(code); self.until('pulse')
                self.assertEqual(self.device.calls[0], ('write', 0, [2]))
                self.assertEqual(self.device.words[0], 0x0802)
                self.fault(0); self.until('complete')
                self.assertEqual(self.device.words[0], 2)
                result = self.events_named('fault_reset_result')[-1]
                self.assertTrue(result['E12_release_echoed'])
                release_index = next(i for i, e in enumerate(self.events)
                                     if e['event'] == 'fault_reset_release_ack')
                result_index = self.events.index(result)
                self.assertTrue(any(e['event'] == 'command_echo' and e['words'][0] == 2
                                    for e in self.events[release_index + 1:result_index]))
                self.assertEqual(result['target_code'], code)
                pulse = self.events_named('fault_reset_pulse_ack')[0]['acknowledged_at']
                release = self.events_named('fault_reset_release_ack')[0]['acknowledged_at']
                self.assertGreaterEqual(release - pulse, 1.0)
                self.assertLess(release - pulse, 1.11)
                self.assertEqual(self.device.words[1:], [0, 59618, 32768])
                self.assertEqual(self.owner.state, 'IDLE')
                self.assertEqual(set(self.device.controls), {2, 0x0802})
                self.assertFalse(self.owner.prepared or self.owner.start_attempted)

    def test_persistent_fault_has_no_automatic_retry(self):
        for code in (28, 31):
            self.make(); self.fault(code); self.until('failed'); self.ticks(100)
            self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 1)
            self.assertEqual(self.owner.feedback['fault_code'], code)
            self.assertEqual(self.device.words[0], 2)

    def test_28_to_31_chain_is_bounded_even_when_codes_oscillate(self):
        self.make(); self.fault(28); self.until('pulse')
        self.fault(31); self.ticks()
        self.assertEqual(self.device.words[0], 2)
        self.until('pulse')
        self.assertEqual(self.owner.reset_target, 31)
        self.fault(28); self.ticks(80)
        self.fault(31); self.ticks(80)
        self.assertEqual([e['target_code'] for e in self.events_named('fault_reset_pulse_ack')], [28, 31])
        self.assertEqual(self.device.words[0], 2)

    def test_healthy_rearm_requires_two_continuous_seconds(self):
        self.make(); self.fault(31); self.until('failed')
        self.fault(0); self.ticks(19)
        self.assertEqual(self.owner.reset_attempted_codes, {31})
        self.fault(31); self.ticks(5)
        self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 1)
        self.fault(0); self.ticks(23)
        self.assertEqual(self.owner.reset_attempted_codes, set())
        self.fault(31); self.until('pulse')
        self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 2)

    def test_no_reset_with_unready_communication_or_other_fault(self):
        for raw in ((0, 0, 0, 0), (0x1F20, 0, 0, 0), (0x1C00, 0, 0, 0),
                    (0x1B60, 0, 0, 0), (0x1F60, 0x8000, 0, 0)):
            self.make(); self.device.override = raw; self.ticks(50)
            self.assertEqual(set(self.device.controls), {2})

    def test_lost_a07_or_other_fault_cancels_pending_pulse(self):
        for raw in ((0x1F20, 0, 0, 0), (0x1E60, 0, 0, 0), (0x1F60, 0x8000, 0, 0)):
            self.make(); self.fault(31); self.until('pulse')
            self.device.override = raw; self.ticks()
            self.assertEqual(self.owner.reset_phase, 'cancelled')
            self.assertEqual(self.device.words[0], 2)
            self.fault(31); self.ticks(50)
            self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 1)

    def test_stop_cancels_entire_episode_and_quit_disables_future_reset(self):
        for command in ('stop', 'quit'):
            self.make(); self.fault(31); self.until('pulse')
            self.device.calls.clear(); self.ticks(command=command)
            self.assertEqual(self.device.calls[0], ('write', 0, [2]))
            self.fault(28); self.ticks(50)
            self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 1)
            if command == 'quit':
                self.fault(0); self.ticks(30); self.fault(31); self.ticks(30)
                self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 1)

    def test_clear_before_pulse_skips_reset(self):
        self.make(); self.fault(31); self.ticks(); self.fault(0); self.ticks(25)
        self.assertEqual(set(self.device.controls), {2})
        self.assertEqual(self.events_named('fault_reset_result')[0]['result'], 'not_needed')

    def test_reset_blocks_commands_and_never_arms_after_recovery(self):
        self.make(); self.fault(31); self.ticks()
        for command in ('arm', 'start', 'wire 1', 'gas 1', 'prepare'):
            self.ticks(command=command)
        self.fault(0); self.ticks(40)
        self.assertEqual(self.owner.state, 'IDLE')
        self.assertFalse(self.owner.prepared or self.owner.start_attempted)
        self.assertFalse(set(self.device.controls) & {3, 0x0102, 0x0202})

    def test_fault_disarms_and_invalidates_pending_arm(self):
        for fully_armed in (False, True):
            self.make(); self.ticks(8); self.ticks(command='arm')
            if fully_armed:
                self.ticks(8)
            self.fault(31); self.until('pulse'); self.fault(0); self.until('complete')
            self.ticks(10); self.ticks(command='start')
            self.assertEqual(self.owner.state, 'IDLE')
            self.assertNotIn(3, self.device.controls)

    def test_arc_fault_stops_before_reset_and_failed_trial_stays_failed(self):
        self.make(); self.started(); self.ticks()
        self.fault(28, bits=0x45, voltage=240, current=80); self.ticks()
        self.assertEqual(self.owner.state, 'STOPPING')
        self.assertEqual(self.device.words[0], 2)
        self.ticks(4)
        self.assertNotIn(0x0802, self.device.controls)
        self.fault(28); self.until('pulse')
        self.assertTrue(self.owner.off_observed)
        count = self.device.controls.count(3)
        self.fault(0); self.until('complete'); self.ticks(10)
        self.assertEqual(self.owner.state, 'DONE')
        self.assertEqual(self.owner.failure, 'fault_or_communication_feedback')
        self.ticks(command='arm'); self.ticks(command='start')
        self.assertEqual(self.device.controls.count(3), count)
        self.assertFalse(any(w & 1 and w & 0x0800 for w in self.device.controls))

    def test_service_fault_cancels_service_before_reset_without_resume(self):
        self.make(); self.ticks(8); self.ticks(command='wire 5')
        self.fault(31); self.until('pulse')
        self.assertIsNone(self.owner.service)
        count = self.device.controls.count(0x0202)
        self.fault(0); self.until('complete'); self.ticks(20)
        self.assertEqual(self.device.controls.count(0x0202), count)
        self.assertFalse(any(w & 0x0800 and w & 0x0300 for w in self.device.controls))

    def test_manual_clear_works_with_auto_disabled_and_duplicate_does_not_extend(self):
        self.make(auto_clear_err31=False, auto_clear_err28=False)
        self.fault(28); self.ticks(20)
        self.assertEqual(set(self.device.controls), {2})
        self.ticks(command='clear 0.2'); self.until('pulse')
        asserted = self.owner.reset_asserted_at
        self.ticks(command='clear 2')
        self.assertEqual(self.owner.reset_asserted_at, asserted)
        self.assertEqual(self.owner.reset_duration, 0.2)
        self.fault(0); self.until('complete')
        self.assertEqual(self.events_named('fault_reset_result')[-1]['source'], 'operator')

    def test_manual_retry_after_failed_automatic_attempt_is_explicit(self):
        self.make(); self.fault(31); self.until('failed'); self.ticks(20)
        self.ticks(command='clear'); self.until('pulse')
        self.assertEqual(len(self.events_named('fault_reset_pulse_ack')), 2)
        self.assertEqual(self.owner.reset_source, 'operator')

    def test_zero_code_with_active_fault_input_is_not_reset_success(self):
        self.make(); self.fault(31); self.until('pulse')
        self.fault(0, bits=0x40); self.until('failed')
        self.assertFalse(any(e['result'] == 'complete' for e in self.events_named('fault_reset_result')))

    def test_reset_ack_loss_is_not_replayed(self):
        self.make(); self.fault(31); self.device.fail_word = 0x0802
        with self.assertRaises(OSError):
            self.ticks(20)
        self.owner.close()
        self.assertEqual(self.device.controls.count(0x0802), 1)
        self.assertEqual(self.device.controls[-1], 0)

    def test_unexpected_output_during_reset_cleans_up(self):
        self.make(); self.fault(31); self.until('pulse')
        self.fault(31, voltage=1)
        with self.assertRaisesRegex(RuntimeError, 'Unexpected output'):
            self.ticks()
        self.owner.close()
        self.assertEqual(self.device.controls[-1], 0)

    def test_read_crossing_reset_deadline_releases_before_refresh(self):
        self.make(); self.fault(31); self.until('pulse'); self.ticks(8)
        self.device.read_delay = 0.06
        count = self.device.controls.count(0x0802)
        self.ticks()
        self.assertEqual(self.device.controls.count(0x0802), count)
        self.assertEqual(self.device.words[0], 2)

    def test_release_echo_mismatch_cannot_report_success(self):
        self.make(); self.fault(31); self.until('pulse'); self.fault(0)
        original_write = self.device.write_registers
        def bad_release(address, values):
            original_write(address, values)
            if values == [2]:
                self.device.words[0] = 0x0802
        self.device.write_registers = bad_release
        with self.assertRaisesRegex(RuntimeError, 'echo mismatch'):
            self.ticks(20)
        self.owner.close()
        self.assertFalse(any(e['result'] == 'complete' for e in self.events_named('fault_reset_result')))

    def test_individual_auto_reset_switches(self):
        for code in (28, 31):
            self.make(**{f'auto_clear_err{code}': False}); self.fault(code); self.ticks(50)
            self.assertEqual(set(self.device.controls), {2})

    def test_journal_delay_cannot_send_reset_after_pulse_deadline(self):
        self.make(); self.fault(31); self.until('pulse'); self.ticks(8)
        def slow(event):
            if event['event'] == 'write_attempt' and event['values'] == [0x0802]:
                self.clock.advance(0.2)
        self.owner.emit = slow
        count = self.device.controls.count(0x0802)
        with self.assertRaisesRegex(RuntimeError, 'Reset deadline'):
            self.ticks()
        self.owner.close()
        self.assertEqual(self.device.controls.count(0x0802), count)
        self.assertEqual(self.device.controls[-1], 0)


class ArcInputTests(unittest.TestCase):
    def test_conversion_checked_points_and_profile_scope(self):
        for a, p, expected in ((30, 0, (3577, 32768)), (500, 0, (59618, 32768)),
                               (300, 0, (35771, 32768)), (80, -5, (9539, 27306)),
                               (80, -30, (9539, 0)), (80, 30, (9539, 65535))):
            self.assertEqual(SynergicSetpoints(a, p).words, expected)
        for a, p in ((29, 0), (501, 0), (80, -31), (80, 31), (float('nan'), 0),
                     (80, float('inf')), (True, 0), (80, False)):
            with self.assertRaises(ValueError):
                SynergicSetpoints(a, p)
        with self.assertRaises(ValueError):
            SynergicSetpoints(80, 0, 'separate-mode')

    def test_invalid_timing_and_addresses_are_rejected(self):
        for kwargs in ({'start_seconds': 0}, {'start_seconds': 15.1}, {'arc_timeout': 3},
                       {'arc_timeout': float('nan')}, {'stop_timeout': 0.2},
                       {'stop_timeout': 15.1},
                       {'start_attempts': 0}, {'start_attempts': 6}, {'start_attempts': True},
                       {'start_attempts': 1.5}, {'retry_delay': 0.49}, {'retry_delay': 15.1},
                       {'retry_delay': float('nan')},
                       {'fault_active_level': True}, {'control_address': -1}, {'feedback_address': 65533}):
            opts = {'start_seconds': 2, 'arc_timeout': 1, **kwargs}
            with self.assertRaises(ValueError):
                ArcConfig(SynergicSetpoints(80, 0), **opts)

    def test_preview_exposes_fifteen_second_limits_and_full_active_frame(self):
        args = self.args() + ['--amps', '200', '--trim-percent', '0',
                              '--start-seconds', '15', '--arc-timeout', '15', '--stop-timeout', '15']
        output = StringIO()
        with patch('welding_machine.arc_test.WelderClient.tcp') as factory, redirect_stdout(output):
            self.assertEqual(main(args), 0)
        factory.assert_not_called()
        plan = json.loads(output.getvalue())
        self.assertEqual([plan[k] for k in ('start_seconds', 'arc_timeout', 'stop_timeout')], [15, 15, 15])
        self.assertEqual(plan['active_write']['words'], [3, 0, 23847, 32768])
        self.assertEqual(plan['active_write']['count'], 4)
        self.assertEqual(plan['active_write']['period_seconds'], 0.1)
        self.assertEqual(plan['start_retry']['total_attempts'], 5)
        self.assertEqual(plan['start_retry']['delay_after_inactive_seconds'], 1)
        self.assertEqual(plan['start_retry']['configured_E01_window_sum_seconds'], 75)
        self.assertFalse(plan['start_retry']['physical_retry_sequence_verified'])

    def test_preview_single_attempt_switch_and_invalid_retry_limits_do_not_use_transport(self):
        with patch('welding_machine.arc_test.WelderClient.tcp') as factory:
            output = StringIO()
            with redirect_stdout(output):
                self.assertEqual(main(self.args() + ['--start-attempts', '1', '--retry-delay', '2']), 0)
            plan = json.loads(output.getvalue())
            self.assertEqual(plan['start_retry']['total_attempts'], 1)
            self.assertEqual(plan['start_retry']['delay_after_inactive_seconds'], 2)
            with redirect_stderr(StringIO()):
                for extra in (['--start-attempts', '6'], ['--retry-delay', '0'], ['--retry-delay', 'nan']):
                    self.assertEqual(main(self.args() + extra), 2)
            factory.assert_not_called()

    @unittest.skipUnless(MODBUS_AVAILABLE, 'requires PyModbus')
    def test_full_start_frame_uses_correct_tcp_function_address_count_and_byte_order(self):
        # Exercise the actual controller and PyModbus serialization against localhost only.
        clock, events = Clock(), []
        device = Device(clock)
        owner = ArcSession(device, ArcConfig(SynergicSetpoints(200, 0), 15, 15, 15), events.append, clock)
        owner.open()
        for _ in range(8):
            clock.advance(); owner.tick()
        owner.tick('arm')
        for _ in range(14):
            clock.advance(); owner.tick()
        owner.tick('start')
        self.assertEqual(device.calls[-1], ('write', 0, [3, 0, 23847, 32768]))
        # Two consecutive active commands, followed by a normal Stop.
        replies = iter(bytes.fromhex(x) for x in ('10 00 00 00 04', '10 00 00 00 04', '10 00 00 00 01'))
        with tcp_device(replies) as (port, requests):
            with WelderClient.tcp('127.0.0.1', unit=255, port=port, timeout=0.2) as client:
                owner.client = client
                owner._control(3)
                owner._control(3)
                owner._begin_stop('operator_stop')
        self.assertEqual(requests, [(0, 255, bytes.fromhex(x)) for x in (
            '10 00 00 00 04 08 00 03 00 00 5d 27 80 00',
            '10 00 00 00 04 08 00 03 00 00 5d 27 80 00',
            '10 00 00 00 01 02 00 02')])

    def test_pasted_commands_cannot_arm_and_start(self):
        self.assertEqual(parse_terminal_batch('arm\nstart\n'), '__rejected_command_batch__')
        self.assertEqual(parse_terminal_batch('start\nstop\n'), 'stop')
        self.assertEqual(parse_terminal_batch('start\nquit\n'), 'quit')
        self.assertEqual(parse_terminal_batch(' START \n'), 'start')

    @staticmethod
    def args():
        return ['--host', '192.168.9.9', '--unit', '255', '--control-address', '0',
                '--feedback-address', '0', '--fault-active-level', '0', '--setup-id', SETUP_ID,
                '--amps', '80', '--trim-percent', '-5', '--start-seconds', '2', '--arc-timeout', '1']

    def test_preview_and_rejected_execution_never_construct_transport(self):
        with patch('welding_machine.arc_test.WelderClient.tcp') as factory:
            stream = StringIO()
            with redirect_stdout(stream), redirect_stderr(StringIO()):
                self.assertEqual(main(self.args()), 0)
                self.assertEqual(main(self.args() + ['--execute']), 2)
                self.assertEqual(main(self.args() + ['--amps', 'nan']), 2)
                self.assertEqual(main(self.args() + ['--start-seconds', '100']), 2)
            preview = json.loads(stream.getvalue())
            self.assertFalse(preview['network_access'])
            self.assertEqual(preview['software_status'], 'experimental')
            self.assertFalse(preview['production_ready'])
            self.assertIsNone(preview['arm_timeout_seconds'])
            self.assertEqual(preview['arm_min_delay_seconds'], 0.5)
            self.assertFalse(preview['P64_preflow']['written_by_program'])
            self.assertIsNone(preview['P64_preflow']['device_readback'])
            self.assertTrue(preview['fault_reset']['auto_clear_err31'])
            self.assertTrue(preview['fault_reset']['auto_clear_err28'])
            self.assertFalse(preview['fault_reset']['automatic_arc_resume'])
            self.assertNotIn('prepare', preview['commands'])
            factory.assert_not_called()

    def test_preview_can_disable_both_automatic_clear_codes(self):
        with patch('welding_machine.arc_test.WelderClient.tcp') as factory:
            stream = StringIO()
            with redirect_stdout(stream):
                self.assertEqual(main(self.args() + ['--no-auto-clear-err31', '--no-auto-clear-err28']), 0)
            reset = json.loads(stream.getvalue())['fault_reset']
            self.assertFalse(reset['auto_clear_err31'] or reset['auto_clear_err28'])
            factory.assert_not_called()

    def test_noninteractive_and_existing_report_refuse_before_transport(self):
        args = self.args() + ['--execute', '--setup-confirmed', '--independent-stop-ready',
                              '--recipe-note', 'test fixture only']
        with patch('welding_machine.arc_test.WelderClient.tcp') as factory:
            with patch('sys.stdin.isatty', return_value=False), redirect_stderr(StringIO()):
                self.assertEqual(main(args), 2)
            with tempfile.TemporaryDirectory() as d, patch.dict('os.environ', {'XDG_STATE_HOME': d}):
                report = Path(d) / 'report.jsonl'
                report.write_text('existing')
                with patch('sys.stdin.isatty', return_value=True), redirect_stderr(StringIO()):
                    self.assertEqual(main(args + ['--report', str(report)]), 2)
                self.assertEqual(report.read_text(), 'existing')
            factory.assert_not_called()

    @unittest.skipUnless(MODBUS_AVAILABLE, 'requires PyModbus')
    def test_real_tcp_initial_ready_and_cleanup_wire_frames(self):
        replies = iter(bytes.fromhex(x) for x in (
            '10 00 00 00 01', '03 08 00 02 00 00 25 43 6a aa',
            '10 00 00 00 01', '03 08 00 00 00 00 25 43 6a aa',
            '04 08 00 60 08 00 00 00 00 00'))
        with tcp_device(replies) as (port, requests):
            with WelderClient.tcp('127.0.0.1', unit=255, port=port, timeout=0.2) as client:
                owner = ArcSession(client, ArcConfig(SynergicSetpoints(80, -5), 2, 1), lambda e: None)
                owner.open()
                self.assertTrue(owner.close()['clear_readback'])
            self.assertEqual(requests, [(0, 255, bytes.fromhex(x)) for x in (
                '10 00 00 00 01 02 00 02', '03 00 00 00 04',
                '10 00 00 00 01 02 00 00', '03 00 00 00 04', '04 00 00 00 04')])


class ArcConsoleTests(unittest.TestCase):
    def run_console(self, exit_kind, fail_read=False, retry_wait=False):
        clock = Clock()
        device = Device(clock)
        device.arc = not retry_wait
        schedule = [(0.8, 'arm'), (2.4, 'start')]
        if exit_kind == 'normal':
            schedule += [(5.0, 'confirm-off'), (5.2, 'quit')]
        else:
            schedule += [(4.1 if retry_wait else 2.8, exit_kind)]
        queue = []

        def select_fake(reads, writes, errors, timeout):
            clock.advance(max(timeout, 0.01))
            if clock.now > 15:
                raise AssertionError('Console failed to exit')
            if schedule and clock.now >= schedule[0][0] and reads:
                _, command = schedule.pop(0)
                if command in ('sigint', 'sigterm', 'sighup'):
                    sig = {'sigint': signal.SIGINT, 'sigterm': signal.SIGTERM, 'sighup': signal.SIGHUP}[command]
                    signal.getsignal(sig)(sig, None)
                    return [], [], []
                if fail_read and command == 'quit':
                    device.fail_read = True
                queue.append(command)
                return reads, [], []
            return [], [], []

        def read_fake(fd):
            command = queue.pop(0)
            return ('', True) if command == 'eof' else (command + '\n', False)

        args = ArcInputTests.args() + ['--execute', '--setup-confirmed', '--independent-stop-ready',
                                       '--recipe-note', 'offline fake workpiece']
        with tempfile.TemporaryDirectory() as directory, patch.dict('os.environ', {'XDG_STATE_HOME': directory}):
            with patch('welding_machine.arc_test.WelderClient.tcp', return_value=device), \
                    patch('welding_machine.arc_test.time.monotonic', clock), \
                    patch('welding_machine.arc_test.select.select', select_fake), \
                    patch('welding_machine.arc_test.read_terminal', read_fake), \
                    patch('sys.stdin.isatty', return_value=True), \
                    redirect_stdout(StringIO()), redirect_stderr(StringIO()):
                status = main(args)
            files = list(Path(directory).rglob('*.jsonl'))
            self.assertEqual(len(files), 1)
            events = [json.loads(line) for line in files[0].read_text().splitlines()]
        return status, device, events

    def test_interactive_single_trial_and_operator_confirmation(self):
        status, device, events = self.run_console('normal')
        self.assertEqual(status, 0)
        self.assertIn(3, device.controls)
        self.assertEqual(device.controls[-1], 0)
        result = events[-1]
        self.assertTrue(result['arc_feedback_observed'])
        self.assertTrue(result['inactive_feedback_observed'])
        self.assertTrue(result['operator_reported_arc_off'])
        self.assertFalse(result['physical_arc_off_verified'])

    def test_sigint_and_sigterm_stop_then_verify_before_clear(self):
        for kind in ('sigint', 'sigterm', 'sighup'):
            with self.subTest(kind=kind):
                status, device, events = self.run_console(kind)
                self.assertEqual(status, 130)
                self.assertTrue(events[-1]['inactive_feedback_observed'])
                last_active = len(device.controls) - 1 - device.controls[::-1].index(3)
                self.assertTrue(all(x == 2 for x in device.controls[last_active + 1:-1]))
                self.assertEqual(device.controls[-1], 0)

    def test_terminal_eof_stops_and_cleans_up(self):
        status, device, events = self.run_console('eof')
        self.assertEqual(status, 0)
        self.assertTrue(events[-1]['inactive_feedback_observed'])
        self.assertEqual(device.controls[-1], 0)

    def test_transport_failure_reports_error_and_no_start_retry(self):
        status, device, events = self.run_console('quit', fail_read=True)
        self.assertEqual(status, 2)
        self.assertEqual(device.controls[-2:], [2, 0])
        self.assertTrue(events[-1]['failure'])
        self.assertIn('error', events[-1])

    def test_signals_quit_and_eof_cancel_retry_wait_in_console(self):
        for kind in ('quit', 'eof', 'sigint', 'sigterm', 'sighup'):
            with self.subTest(kind=kind):
                status, device, events = self.run_console(kind, retry_wait=True)
                self.assertEqual(status, 130 if kind.startswith('sig') else 0)
                self.assertTrue(any(e['event'] == 'retry_wait_started' for e in events))
                self.assertTrue(any(e['event'] == 'retry_cancelled' for e in events))
                self.assertEqual(events[-1]['attempt_count'], 1)
                self.assertFalse(events[-1]['retry_pending'])
                self.assertEqual(device.controls[-1], 0)
