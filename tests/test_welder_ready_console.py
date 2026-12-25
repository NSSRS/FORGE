"""Offline Ready-session contracts. No real network or hardware access."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from welding_machine import ready_console as console


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds=0.1):
        self.now += seconds


class Device:
    def __init__(self, mode=0):
        self.words = [mode << 2, 3, 0x1234, 0x5678]
        self.status = [0x0040, 0x0900, 0, 0]
        self.writes = []
        self.lose_enable_ack = False
        self.lose_clear_ack = False
        self.closed = False

    def read(self, table, address, *, count=4):
        if table == 'holding-registers':
            return tuple(self.words[:count])
        return tuple(self.status[:count])

    def write_registers(self, address, words):
        self.writes.append((address, list(words)))
        self.words[0] = words[0]
        if (words[0] & 2 and self.lose_enable_ack) or (not words[0] & 2 and self.lose_clear_ack):
            raise OSError('Write applied, acknowledgement lost')

    def close(self):
        self.closed = True


def session(mode=0, fault_active_level=1, auto_clear_err31=False):
    device, events, clock = Device(mode), [], Clock()
    device.status[0] = 0x0040 if fault_active_level else 0x0060
    owner = console.ReadySession(device, events.append, clock=clock,
                                 fault_active_level=fault_active_level, auto_clear_err31=auto_clear_err31)
    owner.open()
    return owner, device, events, clock


class ReadySessionTests(unittest.TestCase):
    def test_periodic_ready_preserves_mode_and_recipe(self):
        for mode in range(4):
            owner, device, _, clock = session(mode)
            for _ in range(50):
                owner.tick()
                clock.advance()
            self.assertEqual([w for _, w in device.writes], [[(mode << 2) | 2]] * 50)
            result = owner.close()
            self.assertTrue(result['clear_readback'])
            self.assertEqual(device.words, [mode << 2, 3, 0x1234, 0x5678])
            self.assertFalse(result['physical_arc_off_verified'])

    def test_auxiliary_actions_end_at_ready_without_zero_between_them(self):
        owner, device, _, clock = session()
        owner.tick()
        for command, word, duration in [('g', 0x102, 2.0), ('w', 0x202, 0.5)]:
            clock.advance()
            self.assertEqual(owner.tick(command)['word'], word)
            deadline = clock.now + duration
            while clock.now + 0.1 < deadline - 0.00001:
                clock.advance()
                self.assertEqual(owner.tick()['word'], word)
            clock.now = deadline
            self.assertEqual(owner.tick()['word'], 2)
        self.assertTrue(all(w[0] & 2 and not w[0] & 1 for _, w in device.writes))
        owner.close()
        self.assertEqual(device.writes[-1], (0, [0]))

    def test_first_service_request_only_establishes_ready(self):
        owner, _, events, clock = session()
        self.assertEqual(owner.tick('g')['word'], 2)
        self.assertTrue(any(e['event'] == 'command_rejected' for e in events))
        clock.advance()
        self.assertEqual(owner.tick('g')['word'], 0x102)
        owner.close()

    def test_manual_service_stop_keeps_ready_and_actions_cannot_overlap(self):
        owner, device, _, clock = session()
        owner.tick()
        clock.advance()
        owner.tick('w')
        clock.advance()
        self.assertEqual(owner.tick('g')['word'], 0x202)
        clock.advance()
        self.assertEqual(owner.tick('s')['word'], 2)
        self.assertFalse(any(words[0] & 0x300 == 0x300 for _, words in device.writes))
        owner.close()

    def test_active_err31_allows_ready_only(self):
        owner, device, _, clock = session()
        for status in (0x1F60,):
            device.status[0] = status
            for command in ('g', 'w', ''):
                state = owner.tick(command)
                self.assertEqual(state['word'], 2)
                self.assertFalse(state['services_enabled'])
                clock.advance()
        result = owner.close()
        self.assertTrue(result['clear_readback'])
        self.assertEqual(result['feedback']['fault_code'], 31)
        self.assertNotIn('error', result)

    def test_active_err31_cancels_service_and_retains_ready(self):
        owner, device, _, clock = session()
        owner.tick()
        clock.advance()
        owner.tick('g')
        device.status[0] = 0x1F60
        clock.advance()
        self.assertEqual(owner.tick()['word'], 2)
        owner.close()

    def test_other_fault_active_output_or_range_error_aborts_and_clears(self):
        for status in ([0x0360, 0, 0, 0], [0x41, 0, 0, 0], [0x44, 0, 0, 0],
                       [0x40, 0, 1, 0], [0x40, 0, 0, 1], [0x40, 0x8000, 0, 0]):
            owner, device, _, clock = session()
            owner.tick()
            device.status = status
            clock.advance()
            with self.assertRaises(RuntimeError):
                owner.tick('g')
            owner.close()
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_initial_active_reserved_or_unknown_mode_refuses_all_writes(self):
        for word in (1, 2, 0x100, 0x200, 0x400, 0x800, 0x1000, 0x20, 16, 28):
            device = Device()
            device.words[0] = word
            owner = console.ReadySession(device, lambda event: None)
            with self.assertRaises(RuntimeError):
                owner.open()
            self.assertFalse(owner.close()['clear_attempted'])
            self.assertEqual(device.writes, [])

    def test_competing_writer_aborts_without_replaying_ready(self):
        owner, device, _, clock = session()
        owner.tick()
        device.words[0] = 0
        clock.advance()
        with self.assertRaises(RuntimeError):
            owner.tick()
        owner.close()
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_missed_refresh_aborts_instead_of_resuming(self):
        owner, device, _, clock = session()
        owner.tick()
        clock.advance(0.501)
        with self.assertRaises(RuntimeError):
            owner.tick()
        owner.close()
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_lost_enable_ack_never_repeats_enable_but_attempts_clear(self):
        owner, device, _, _ = session()
        device.lose_enable_ack = True
        with self.assertRaises(OSError):
            owner.tick()
        self.assertTrue(owner.close()['clear_readback'])
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_clear_failure_and_output_feedback_remain_explicit(self):
        for fail_ack in (True, False):
            owner, device, _, _ = session()
            owner.tick()
            if fail_ack:
                device.lose_clear_ack = True
            else:
                device.status = [0x41, 0, 1, 0]
            result = owner.close()
            self.assertIn('error', result)
            self.assertIn('independent welder power disconnect', result['operator_action'])
            self.assertFalse(result['physical_arc_off_verified'])

    def test_unknown_commands_cannot_enable_weld_or_fault_reset(self):
        owner, device, _, clock = session()
        for command in ('e01', 'arc', 'start', 'reset', '1', 'e12', 'wg'):
            self.assertEqual(owner.tick(command)['word'], 2)
            clock.advance()
        self.assertEqual({w[0] for _, w in device.writes}, {2})
        owner.close()

    def test_explicit_2_5_second_requests_return_to_ready(self):
        owner, device, events, clock = session(1)
        owner.tick()
        for name, word in [('gas', 0x106), ('wire', 0x206)]:
            clock.advance()
            self.assertEqual(owner.tick(name + ' 2.5')['word'], word)
            deadline = clock.now + 2.5
            for _ in range(24):
                clock.advance()
                self.assertEqual(owner.tick()['word'], word)
            clock.now = deadline
            self.assertEqual(owner.tick()['word'], 6)
        acks = [e for e in events if e['event'] == 'service_write_ack']
        self.assertEqual([e['word'] for e in acks], [0x106, 0x206])
        self.assertTrue(all(not e['physical_action_verified'] for e in acks))
        self.assertTrue(all(not w[0] & 1 for _, w in device.writes))
        owner.close()

    def test_invalid_duration_never_sets_a_service_bit(self):
        owner, device, events, clock = session()
        owner.tick()
        for command in ('gas nan', 'wire inf', 'gas 0', 'wire -1', 'wire 5.1',
                        'gas abc', 'gas 1 extra', 'stop 1', 'wire 0.09'):
            clock.advance()
            self.assertEqual(owner.tick(command)['word'], 2)
        rejected = [e for e in events if e['event'] == 'command_rejected']
        self.assertEqual(len(rejected), 9)
        self.assertTrue(all(e['action_sent'] is False for e in rejected))
        self.assertEqual({w[0] for _, w in device.writes}, {2})
        owner.close()

    def test_duplicate_service_does_not_extend_duration_or_report_new_ack(self):
        owner, _, events, clock = session()
        owner.tick()
        clock.advance()
        owner.tick('wire 0.5')
        deadline = owner.until
        clock.advance()
        owner.tick('wire 5')
        self.assertEqual(owner.until, deadline)
        self.assertEqual(len([e for e in events if e['event'] == 'service_write_ack']), 1)
        self.assertFalse([e for e in events if e['event'] == 'command_rejected'][-1]['action_sent'])
        clock.now = deadline
        self.assertEqual(owner.tick()['word'], 2)
        owner.close()

    def test_nonzero_error_cannot_be_hidden_by_either_polarity(self):
        for level in (0, 1):
            for raw_word in (0x0340, 0x0360):
                owner, device, events, clock = session(fault_active_level=level)
                owner.tick()
                device.status[0] = raw_word
                clock.advance()
                with self.assertRaises(RuntimeError):
                    owner.tick('gas 2.5')
                self.assertFalse(any(e['event'] == 'service_write_ack' for e in events))
                owner.close()
                self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_observed_normal_high_setup_runs_separate_auxiliary_requests(self):
        owner, device, events, clock = session(fault_active_level=0)
        device.status[0] = 0x1F60
        for command in ('', 'gas 2.5'):
            state = owner.tick(command)
            self.assertFalse(state['services_enabled'])
            self.assertEqual(state['word'], 2)
            self.assertEqual(state['feedback_condition'], 'robot_not_ready')
            clock.advance()
        # Operator pressed panel Clear: actual recorded raw status transition.
        device.status[0] = 0x0060
        state = owner.tick()
        self.assertTrue(state['services_enabled'])
        self.assertEqual(state['word'], 2)  # No queued gas request.
        self.assertEqual(state['feedback']['a06_raw'], 1)
        self.assertEqual(state['feedback']['a06_fault_active_level'], 0)
        self.assertFalse(state['feedback']['signals']['power_source_fault'])
        for command, word in (('gas 2.5', 0x102), ('wire 2.5', 0x202)):
            clock.advance()
            self.assertEqual(owner.tick(command)['word'], word)
            deadline = owner.until
            for _ in range(24):
                clock.advance()
                self.assertEqual(owner.tick()['word'], word)
            clock.now = deadline
            self.assertEqual(owner.tick()['word'], 2)
        self.assertEqual([e['hex'] for e in events if e['event'] == 'service_write_ack'],
                         ['0x0102', '0x0202'])
        self.assertEqual({w[0] for _, w in device.writes}, {2, 0x102, 0x202})
        result = owner.close()
        self.assertTrue(result['clear_readback'])
        self.assertEqual(result['feedback']['a06_raw'], 1)
        self.assertFalse(result['feedback']['signals']['power_source_fault'])
        self.assertEqual(device.words[1:], [3, 0x1234, 0x5678])

    def test_normal_high_fault_transition_cancels_and_never_auto_resumes(self):
        owner, device, _, clock = session(fault_active_level=0)
        owner.tick()
        clock.advance()
        self.assertEqual(owner.tick('wire 2.5')['word'], 0x202)
        device.status[0] = 0x0040  # Configured fault input asserted.
        clock.advance()
        state = owner.tick()
        self.assertFalse(state['services_enabled'])
        self.assertEqual(state['word'], 2)
        self.assertIsNone(owner.action)
        device.status[0] = 0x0060
        clock.advance()
        state = owner.tick()
        self.assertTrue(state['services_enabled'])
        self.assertEqual(state['word'], 2)
        owner.close()

    def test_normal_high_err31_cancels_even_with_inactive_fault_input(self):
        owner, device, _, clock = session(fault_active_level=0)
        owner.tick()
        clock.advance()
        owner.tick('gas 2.5')
        device.status[0] = 0x1F60
        clock.advance()
        state = owner.tick()
        self.assertFalse(state['services_enabled'])
        self.assertEqual(state['word'], 2)
        self.assertIsNone(owner.action)
        owner.close()

    def test_normal_high_keeps_output_and_range_guards(self):
        for invalid in ([0x61, 0x0900, 0, 0], [0x64, 0x0900, 0, 0],
                        [0x60, 0x0900, 1, 0], [0x60, 0x0900, 0, 1],
                        [0x60, 0x8900, 0, 0]):
            owner, device, _, clock = session(fault_active_level=0)
            owner.tick()
            device.status = invalid
            clock.advance()
            with self.assertRaises(RuntimeError):
                owner.tick('gas 2.5')
            owner.close()
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_active_err28_during_wire_cancels_wire_and_keeps_ready(self):
        owner, device, _, clock = session()
        owner.tick()
        clock.advance()
        self.assertEqual(owner.tick('wire 2.5')['word'], 0x202)
        device.status[0] = 0x1C60
        clock.advance()
        state = owner.tick()
        self.assertEqual(state['word'], 2)
        self.assertFalse(state['services_enabled'])
        self.assertIsNone(owner.action)
        owner.close()
        self.assertEqual(device.writes, [(0, [2]), (0, [0x202]), (0, [2]), (0, [0])])

    def test_lost_service_ack_is_not_reported_as_success(self):
        owner, device, events, clock = session()
        owner.tick()
        device.lose_enable_ack = True
        clock.advance()
        with self.assertRaises(OSError):
            owner.tick('gas 2.5')
        self.assertFalse(any(e['event'] == 'service_write_ack' for e in events))
        self.assertTrue(owner.close()['clear_readback'])
        self.assertEqual(device.writes, [(0, [2]), (0, [0x102]), (0, [0])])

    def test_fault_flag_without_code_keeps_ready_and_rejects_auxiliary_requests(self):
        device, events, clock = Device(), [], Clock()
        device.status = [0x0060, 0x0900, 0, 0]
        owner = console.ReadySession(device, events.append, clock=clock)
        owner.open()
        for command in ('', 'gas 2.5', 'wire 2.5', 'status', ''):
            state = owner.tick(command)
            self.assertEqual(state['word'], 2)
            self.assertEqual(state['feedback_condition'], 'fault_flag_no_code')
            self.assertFalse(state['services_enabled'])
            self.assertTrue(state['feedback']['signals']['power_source_fault'])
            clock.advance()
        conditions = [e for e in events if e['event'] == 'feedback_condition']
        self.assertEqual(len(conditions), 1)
        self.assertTrue(conditions[0]['auxiliary_requests_blocked'])
        self.assertEqual([w[0] for _, w in device.writes], [2] * 5)
        self.assertTrue(owner.close()['clear_readback'])

    def test_fault_code_clear_during_wire_cancels_without_auto_resume(self):
        owner, device, _, clock = session()
        owner.tick()
        clock.advance()
        owner.tick('wire 2.5')
        device.status = [0x0060, 0x0900, 0, 0]
        clock.advance()
        self.assertEqual(owner.tick()['word'], 2)
        self.assertIsNone(owner.action)
        device.status[0] = 0x0040
        clock.advance()
        state = owner.tick()
        self.assertEqual(state['word'], 2)
        self.assertTrue(state['services_enabled'])
        self.assertIsNone(owner.action)
        clock.advance()
        self.assertEqual(owner.tick('wire 0.5')['word'], 0x202)
        owner.close()

    def test_code_pending_does_not_mask_active_fault_or_output_checks(self):
        for invalid in ([0x0360, 0, 0, 0], [0x0061, 0, 0, 0], [0x0064, 0, 0, 0],
                        [0x0060, 0, 1, 0], [0x0060, 0, 0, 1],
                        [0x0060, 0x8000, 0, 0]):
            owner, device, _, clock = session()
            device.status[0] = 0x0060
            owner.tick()
            device.status = invalid
            clock.advance()
            with self.assertRaises(RuntimeError):
                owner.tick()
            owner.close()
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_recorded_err31_to_zero_code_session_replay_does_not_exit(self):
        import json
        path = Path(__file__).parent / 'fixtures/welder-feedback-20261224-162212.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        samples = [r for r in rows if r.get('event') == 'feedback']
        self.assertEqual(samples[0]['feedback']['raw_words'], [0x1F60, 0x0900, 0, 0])
        self.assertEqual(samples[-1]['feedback']['raw_words'], [0x0060, 0x0900, 0, 0])
        owner, device, _, clock = session()
        for sample in samples:
            device.status = sample['feedback']['raw_words']
            clock.now = sample['monotonic'] - samples[0]['monotonic']
            state = owner.tick()
            self.assertEqual(state['word'], 2)
            self.assertFalse(state['services_enabled'])
        self.assertEqual(state['feedback_condition'], 'fault_flag_no_code')
        self.assertEqual(len(device.writes), len(samples))
        self.assertTrue(owner.close()['clear_readback'])


class StartupResetTests(unittest.TestCase):
    def make(self, mode=0, status=0x1F60, level=0, enabled=True):
        device, events, clock = Device(mode), [], Clock()
        device.status[0] = status
        owner = console.ReadySession(device, events.append, clock=clock,
                                     fault_active_level=level, auto_clear_err31=enabled)
        owner.open()
        return owner, device, events, clock

    def start_pulse(self, owner, clock):
        for _ in range(10):
            state = owner.tick()
            if state['word'] & console.FAULT_RESET:
                return state
            clock.advance()
        self.fail('Startup reset did not begin after stable Ready')

    def release_pulse(self, owner, clock, command=''):
        for _ in range(15):
            clock.advance()
            state = owner.tick(command)
            if not state['word'] & console.FAULT_RESET:
                return state
        self.fail('Startup reset did not release')

    def test_ready_then_single_reset_then_readback_before_service(self):
        for mode in range(4):
            for level, healthy in ((0, 0x0060), (1, 0x0040)):
                owner, device, events, clock = self.make(mode=mode, level=level)
                state = self.start_pulse(owner, clock)
                self.assertGreaterEqual(clock.now - owner.ready_since, 0.5)
                self.assertEqual(state['word'], (mode << 2) | 0x802)
                self.assertFalse(state['services_enabled'])
                device.status[0] = healthy
                state = self.release_pulse(owner, clock, 'gas 2.5')
                self.assertEqual(state['startup_reset_phase'], 'verify_release')
                self.assertFalse(state['services_enabled'])
                self.assertEqual(state['word'], (mode << 2) | 2)
                clock.advance()
                state = owner.tick()
                self.assertEqual(state['startup_reset_phase'], 'complete')
                self.assertTrue(state['services_enabled'])
                self.assertIsNone(owner.action)  # Requests during recovery never queue.
                self.assertEqual([e['result'] for e in events if e['event'] == 'startup_reset_result'], ['cleared'])
                self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
                self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_release_ack']), 1)
                for _, words in device.writes:
                    self.assertTrue(words[0] & 2)
                    self.assertFalse(words[0] & 0x301)
                clock.advance()
                self.assertEqual(owner.tick('wire 0.5')['word'], (mode << 2) | 0x202)
                owner.close()
                self.assertEqual(device.words, [mode << 2, 3, 0x1234, 0x5678])

    def test_no_reset_when_startup_healthy_or_manually_cleared_early(self):
        for initial in (0x0060, 0x1F60):
            owner, device, events, clock = self.make(status=initial)
            owner.tick()
            device.status[0] = 0x0060
            for _ in range(15):
                clock.advance()
                self.assertEqual(owner.tick()['word'], 2)
            self.assertFalse(any(e['event'] == 'startup_reset_pulse_ack' for e in events))
            owner.close()

    def test_runtime_err31_after_healthy_start_gets_one_automatic_attempt(self):
        owner, device, events, clock = self.make(status=0x0060)
        owner.tick()
        device.status[0] = 0x1F60
        for _ in range(40):
            clock.advance()
            state = owner.tick('gas 0.5')
            self.assertIn(state['word'], (2, 0x802))
            self.assertFalse(state['services_enabled'])
        acks = [e for e in events if e['event'] == 'startup_reset_pulse_ack']
        self.assertEqual(len(acks), 1)
        self.assertEqual(acks[0]['source'], 'automatic')
        self.assertEqual(acks[0]['nominal_seconds'], 1.0)
        self.assertEqual(state['startup_reset_phase'], 'failed')
        owner.close()

    def test_failed_reset_releases_and_never_retries_but_manual_clear_can_recover(self):
        owner, device, events, clock = self.make()
        self.start_pulse(owner, clock)
        self.release_pulse(owner, clock)
        for _ in range(100):
            clock.advance()
            state = owner.tick()
            self.assertEqual(state['word'], 2)
            self.assertFalse(state['services_enabled'])
        self.assertEqual(state['startup_reset_phase'], 'failed')
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        self.assertEqual([e['result'] for e in events if e['event'] == 'startup_reset_result'], ['not_cleared'])
        device.status[0] = 0x0060
        clock.advance()
        state = owner.tick()
        self.assertTrue(state['services_enabled'])
        self.assertEqual(state['word'], 2)
        owner.close()

    def test_short_clear_after_success_does_not_allow_another_auto_attempt(self):
        owner, device, events, clock = self.make()
        self.start_pulse(owner, clock)
        device.status[0] = 0x0060
        self.release_pulse(owner, clock)
        clock.advance()
        self.assertEqual(owner.tick()['startup_reset_phase'], 'complete')
        device.status[0] = 0x1F60
        for _ in range(40):
            clock.advance()
            self.assertEqual(owner.tick()['word'], 2)
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        owner.close()

    def test_disabled_startup_reset_preserves_manual_clear_behavior(self):
        owner, device, events, clock = self.make(enabled=False)
        for _ in range(30):
            self.assertEqual(owner.tick()['word'], 2)
            clock.advance()
        self.assertFalse(any(e['event'].startswith('startup_reset_') for e in events))
        owner.close()

    def test_stop_cancels_waiting_or_active_pulse_without_later_retry(self):
        for active in (False, True):
            owner, device, events, clock = self.make()
            if active:
                self.start_pulse(owner, clock)
            else:
                owner.tick()
            clock.advance()
            self.assertEqual(owner.tick('stop')['word'], 2)
            for _ in range(30):
                clock.advance()
                self.assertEqual(owner.tick()['word'], 2)
            self.assertEqual(owner.reset_phase, 'cancelled')
            self.assertEqual([e['result'] for e in events if e['event'] == 'startup_reset_result'], ['cancelled'])
            owner.close()

    def test_other_fault_or_output_during_recovery_clears_without_reset_retry(self):
        for invalid in ([0x0360, 0x0900, 0, 0], [0x1F61, 0x0900, 0, 0],
                        [0x1F64, 0x0900, 0, 0],
                        [0x1F60, 0x8900, 0, 0], [0x1F60, 0x0900, 1, 0],
                        [0x1F60, 0x0900, 0, 1]):
            owner, device, _, clock = self.make()
            self.start_pulse(owner, clock)
            device.status = invalid
            clock.advance()
            with self.assertRaises(RuntimeError):
                owner.tick()
            owner.close()
            self.assertEqual(device.writes[-1], (0, [0]))

    def test_reset_ack_loss_not_retried_and_close_clears_all_flags(self):
        owner, device, events, clock = self.make()
        owner.tick()
        for _ in range(4):
            clock.advance()
            owner.tick()
        clock.advance(0.11)
        device.lose_enable_ack = True
        with self.assertRaises(OSError):
            owner.tick()
        self.assertEqual(device.writes[-1], (0, [0x802]))
        self.assertFalse(any(e['event'] == 'startup_reset_pulse_ack' for e in events))
        owner.close()
        self.assertEqual(device.writes[-1], (0, [0]))

    def test_missing_release_echo_never_reports_recovery_or_starts_service(self):
        owner, device, events, clock = self.make()
        self.start_pulse(owner, clock)
        self.release_pulse(owner, clock)
        device.status[0] = 0x0060
        device.words[0] = 0x802
        clock.advance()
        with self.assertRaises(RuntimeError):
            owner.tick('gas 0.5')
        self.assertFalse(any(e['event'] == 'startup_reset_result' and e['result'] == 'cleared' for e in events))
        self.assertFalse(any(e['event'] == 'service_write_ack' for e in events))
        owner.close()

    def test_missed_deadline_during_pulse_clears_instead_of_refreshing_reset(self):
        owner, device, _, clock = self.make()
        self.start_pulse(owner, clock)
        count = len(device.writes)
        clock.advance(0.501)
        with self.assertRaises(RuntimeError):
            owner.tick()
        owner.close()
        self.assertEqual(len(device.writes), count + 1)
        self.assertEqual(device.writes[-1], (0, [0]))


class AutomaticEpisodeTests(unittest.TestCase):
    def make(self, status=0x0060):
        device, events, clock = Device(), [], Clock()
        device.status[0] = status
        owner = console.ReadySession(device, events.append, clock=clock,
                                     fault_active_level=0, auto_clear_err31=True, startup_mode='dc')
        owner.open()
        return owner, device, events, clock

    def advance(self, owner, clock, count, command=''):
        for _ in range(count):
            clock.advance()
            state = owner.tick(command)
        return state

    def succeed(self, owner, device, clock):
        for _ in range(10):
            clock.advance()
            if owner.tick()['word'] & 0x800:
                break
        else:
            self.fail('Expected an automatic reset pulse')
        device.status[0] = 0x0060
        for _ in range(15):
            clock.advance()
            state = owner.tick()
            if state['startup_reset_phase'] == 'complete':
                return state
        self.fail('Expected reset completion after E12 release')

    def test_fault_during_either_service_stops_it_then_resets_without_resume(self):
        for service in ('wire 2.5', 'gas 2.5'):
            owner, device, events, clock = self.make()
            clock.advance()
            self.assertTrue(owner.tick(service)['word'] & 0x300)
            device.status[0] = 0x1F60
            clock.advance()
            detected = clock.now
            state = owner.tick()
            self.assertEqual(state['word'], 2)
            self.assertIsNone(owner.action)
            self.advance(owner, clock, 4, 'wire 0.5')
            self.assertEqual(device.words[0], 2)
            state = self.succeed(owner, device, clock)
            self.assertGreaterEqual(owner.reset_asserted_at - detected, 0.5)
            self.assertGreaterEqual(owner.reset_released_at - owner.reset_asserted_at, 1.0)
            self.assertLess(owner.reset_released_at - owner.reset_asserted_at, 1.11)
            self.assertEqual(state['word'], 2)
            self.assertIsNone(owner.action)
            self.assertEqual(len([e for e in events if e['event'] == 'service_write_ack']), 1)
            self.assertFalse(any(w[0] & 0x800 and w[0] & 0x301 for _, w in device.writes))
            owner.close()

    def test_new_err31_rearms_only_after_two_seconds_continuously_healthy(self):
        owner, device, events, clock = self.make(0x1F60)
        self.succeed(owner, device, clock)
        self.advance(owner, clock, 5)
        device.status[0] = 0x1F60
        self.advance(owner, clock, 40)
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        device.status[0] = 0x0060
        self.advance(owner, clock, 22)
        self.assertFalse(owner.err31_episode_consumed)
        self.assertEqual(len([e for e in events if e['event'] == 'err31_auto_rearmed']), 1)
        device.status[0] = 0x1F60
        self.succeed(owner, device, clock)
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 2)
        self.assertEqual(device.words[0], 2)
        owner.close()

    def test_short_zero_code_or_active_fault_input_does_not_rearm_failed_attempt(self):
        owner, device, events, clock = self.make(0x1F60)
        self.advance(owner, clock, 50)
        self.assertEqual(owner.reset_phase, 'failed')
        for _ in range(3):
            device.status[0] = 0x0060
            self.advance(owner, clock, 15)
            device.status[0] = 0x1F60
            self.advance(owner, clock, 2)
        device.status[0] = 0x0040
        self.advance(owner, clock, 30)
        device.status[0] = 0x1F60
        self.advance(owner, clock, 40)
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        self.assertFalse(any(e['event'] == 'err31_auto_rearmed' for e in events))
        owner.close()

    def test_stop_on_first_detection_cancels_auto_attempt_for_that_episode(self):
        owner, device, events, clock = self.make()
        device.status[0] = 0x1F60
        clock.advance()
        owner.tick('stop')
        self.advance(owner, clock, 40)
        self.assertEqual(device.words[0], 2)
        self.assertFalse(any(e['event'] == 'startup_reset_pulse_ack' for e in events))
        owner.close()


class ReadyFirstTests(unittest.TestCase):
    class TraceDevice(Device):
        def __init__(self):
            super().__init__()
            self.status[0] = 0x0060
            self.requests = []
            self.fail_first_read = False

        def read(self, table, address, *, count=4):
            self.requests.append(('read', table, address, count))
            if self.fail_first_read:
                self.fail_first_read = False
                raise OSError('Post-write read failed')
            return super().read(table, address, count=count)

        def write_registers(self, address, words):
            self.requests.append(('write', address, list(words)))
            super().write_registers(address, words)

    def test_first_request_is_ready_write_with_explicit_mode_and_no_zero_preamble(self):
        for mode, value in (('dc', 2), ('pulse', 6), ('job', 10), ('intermittent', 14)):
            device, events, clock = self.TraceDevice(), [], Clock()
            # Read-first behavior must remain optional, not silently mixed in.
            owner = console.ReadySession(device, events.append, clock=clock,
                                         startup_mode=mode, fault_active_level=0)
            owner.open()
            self.assertEqual(device.requests[:3], [('write', 0, [value]),
                                                  ('read', 'holding-registers', 0, 4),
                                                  ('read', 'input-registers', 0, 4)])
            self.assertEqual(device.writes, [(0, [value])])
            self.assertEqual(events[0]['event'], 'write_attempt')
            self.assertEqual(events[1]['event'], 'write_ack')
            self.assertEqual(owner.write_count, 1)
            self.assertIsNotNone(owner.ready_since)
            self.assertEqual(owner.initial[1:], [3, 0x1234, 0x5678])
            clock.advance()
            self.assertTrue(owner.tick()['services_enabled'])
            self.assertTrue(owner.close()['clear_readback'])
            self.assertEqual(device.words, [value & console.MODE_MASK, 3, 0x1234, 0x5678])

    def test_no_explicit_mode_preserves_legacy_no_write_open(self):
        device = self.TraceDevice()
        owner = console.ReadySession(device, lambda event: None, fault_active_level=0)
        owner.open()
        self.assertEqual(device.requests[0], ('read', 'holding-registers', 0, 4))
        self.assertEqual(device.writes, [])
        owner.close()

    def test_failed_first_write_or_post_write_read_still_clears_without_replay(self):
        for fail_write in (True, False):
            device = self.TraceDevice()
            device.lose_enable_ack = fail_write
            device.fail_first_read = not fail_write
            owner = console.ReadySession(device, lambda event: None,
                                         startup_mode='dc', fault_active_level=0)
            with self.assertRaises(OSError):
                owner.open()
            result = owner.close()
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])
            self.assertTrue(result['clear_readback'])
            self.assertIsNone(result['recipe_unchanged'])

    def test_ready_echo_conflict_aborts_initialization(self):
        device = self.TraceDevice()
        original = device.read
        def conflicting_read(table, address, *, count=4):
            values = original(table, address, count=count)
            return (0, *values[1:]) if table == 'holding-registers' else values
        device.read = conflicting_read
        owner = console.ReadySession(device, lambda event: None, startup_mode='dc', fault_active_level=0)
        with self.assertRaisesRegex(RuntimeError, 'Initial Ready readback mismatch'):
            owner.open()
        owner.close()
        self.assertEqual(device.writes, [(0, [2]), (0, [0])])

    def test_invalid_mode_rejected_before_any_io(self):
        device = self.TraceDevice()
        with self.assertRaises(ValueError):
            console.ReadySession(device, lambda event: None, startup_mode='automatic')
        self.assertEqual(device.requests, [])

    def test_bad_feedback_after_first_ready_prevents_all_services(self):
        for status in ([0x60, 0x0900, 1, 0], [0x61, 0x0900, 0, 0],
                       [0x0360, 0x0900, 0, 0], [0x60, 0x8900, 0, 0]):
            device = self.TraceDevice()
            device.status = status
            owner = console.ReadySession(device, lambda event: None, startup_mode='dc', fault_active_level=0)
            with self.assertRaises(RuntimeError):
                owner.open()
            owner.close()
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])


class ManualClearTests(unittest.TestCase):
    def make(self):
        device, events, clock = Device(), [], Clock()
        device.status[0] = 0x1F60
        owner = console.ReadySession(device, events.append, clock=clock,
                                     fault_active_level=0, auto_clear_err31=False, startup_mode='dc')
        owner.open()
        for _ in range(6):
            clock.advance()
            owner.tick()
        return owner, device, events, clock

    def test_operator_clear_is_bounded_ready_retained_and_services_not_queued(self):
        owner, device, events, clock = self.make()
        clock.advance()
        state = owner.tick('clear 1')
        self.assertEqual(state['word'], 0x802)
        self.assertEqual(state['reset_source'], 'operator')
        deadline = owner.reset_asserted_at + 1.0
        for _ in range(9):
            clock.advance()
            self.assertEqual(owner.tick()['word'], 0x802)
        device.status[0] = 0x0060
        clock.now = deadline
        self.assertEqual(owner.tick('gas 0.5')['word'], 2)
        clock.advance()
        state = owner.tick()
        self.assertEqual(state['startup_reset_phase'], 'complete')
        self.assertTrue(state['services_enabled'])
        self.assertIsNone(owner.action)
        results = [e for e in events if e['event'] == 'startup_reset_result']
        self.assertEqual([(e['source'], e['result']) for e in results], [('operator', 'cleared')])
        self.assertTrue(all(not w[0] & 0x301 for _, w in device.writes))
        self.assertTrue(all(w[0] & 2 for _, w in device.writes))
        owner.close()

    def test_duplicate_clear_does_not_extend_pulse_or_replay_when_unsuccessful(self):
        owner, device, events, clock = self.make()
        owner.tick('clear 0.2')
        original_start = owner.reset_asserted_at
        clock.advance()
        owner.tick('clear 2')
        self.assertEqual(owner.reset_asserted_at, original_start)
        self.assertEqual(owner.reset_duration, 0.2)
        for _ in range(45):
            clock.advance()
            owner.tick()
        self.assertEqual(owner.reset_phase, 'failed')
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        self.assertEqual(device.words[0], 2)
        owner.close()

    def test_new_manual_request_after_failed_attempt_requires_a_fresh_command(self):
        owner, device, events, clock = self.make()
        owner.tick('clear 0.2')
        for _ in range(30):
            clock.advance()
            owner.tick()
        self.assertEqual(owner.reset_phase, 'failed')
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 1)
        clock.advance()
        self.assertEqual(owner.tick('clear 1')['word'], 0x802)
        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), 2)
        clock.advance()
        self.assertEqual(owner.tick('stop')['word'], 2)
        owner.close()

    def test_invalid_clear_or_no_error_never_asserts_e12(self):
        owner, device, events, clock = self.make()
        for command in ('clear nan', 'clear inf', 'clear 0', 'clear 2.1', 'clear -1', 'clear abc', 'clear 1 extra'):
            clock.advance()
            self.assertEqual(owner.tick(command)['word'], 2)
        device.status[0] = 0x0060
        clock.advance()
        self.assertEqual(owner.tick('clear')['word'], 2)
        self.assertFalse(any(e['event'] == 'startup_reset_pulse_ack' for e in events))
        owner.close()


class SetpointTests(unittest.TestCase):
    class RegisterDevice(Device):
        def __init__(self, base=0, mode=0):
            super().__init__(mode)
            self.base = base
            self.status[0] = 0x0060
            self.fail_recipe_ack = False

        def read(self, table, address, *, count=4):
            if table == 'holding-registers':
                offset = address - self.base
                return tuple(self.words[offset:offset + count])
            return tuple(self.status[:count])

        def write_registers(self, address, words):
            self.writes.append((address, list(words)))
            offset = address - self.base
            self.words[offset:offset + len(words)] = words
            if offset >= 2 and self.fail_recipe_ack:
                raise OSError('Setpoint may be applied; acknowledgement lost')

    def make(self, base=0, mode=0, n08='cre', n11='on'):
        device, events, clock = self.RegisterDevice(base, mode), [], Clock()
        owner = console.ReadySession(device, events.append, control=base, clock=clock,
                                     fault_active_level=0, auto_clear_err31=False,
                                     n08=n08, n11=n11)
        owner.open()
        owner.tick()
        return owner, device, events, clock

    def test_separate_raw_writes_use_correct_addresses_and_keep_ready_recipe_and_mode(self):
        for mode in (0, 1, 3):
            owner, device, events, clock = self.make(base=10, mode=mode)
            clock.advance()
            state = owner.tick('raw2 100')
            self.assertFalse(state['services_enabled'])
            self.assertTrue(state['setpoint_pending'])
            self.assertEqual(device.writes[-2:], [(10, [(mode << 2) | 2]), (12, [100])])
            self.assertEqual(device.words, [(mode << 2) | 2, 3, 100, 0x5678])
            self.assertFalse(any(e['event'] == 'setpoint_verified' for e in events))
            clock.advance()
            self.assertFalse(owner.tick()['setpoint_pending'])
            self.assertEqual([e['command_words'] for e in events if e['event'] == 'setpoint_verified'],
                             [[(mode << 2) | 2, 3, 100, 0x5678]])
            clock.advance()
            owner.tick('raw3 0x00f0')
            self.assertEqual(device.writes[-1], (13, [240]))
            clock.advance()
            owner.tick()
            result = owner.close()
            self.assertTrue(result['clear_readback'])
            self.assertTrue(result['recipe_matches_expected'])
            self.assertFalse(result['recipe_unchanged'])
            self.assertEqual(result['setpoints_retained'], [100, 240])
            self.assertEqual(device.words, [mode << 2, 3, 100, 240])

    def test_restore_writes_only_initial_r2_r3_and_verifies_on_next_cycle(self):
        owner, device, events, clock = self.make()
        clock.advance()
        owner.tick('raw2 100')
        clock.advance()
        owner.tick('raw3 240')
        clock.advance()
        owner.tick('restore')
        self.assertEqual(device.writes[-1], (2, [0x1234, 0x5678]))
        clock.advance()
        owner.tick()
        self.assertEqual(device.words, [2, 3, 0x1234, 0x5678])
        self.assertTrue(owner.close()['recipe_unchanged'])

    def test_matching_readback_required_after_write(self):
        owner, device, events, clock = self.make()
        clock.advance()
        owner.tick('raw2 100')
        device.words[2] = 101
        clock.advance()
        with self.assertRaises(RuntimeError):
            owner.tick('wire 0.5')
        self.assertFalse(any(e['event'] in ('setpoint_verified', 'service_write_ack') for e in events))
        result = owner.close()
        self.assertTrue(result['clear_readback'])
        self.assertFalse(result['recipe_matches_expected'])
        self.assertIn('setpoint_warning', result)

    def test_lost_setpoint_ack_not_retried_and_control_clear_is_reported_separately(self):
        owner, device, events, clock = self.make()
        device.fail_recipe_ack = True
        clock.advance()
        with self.assertRaises(OSError):
            owner.tick('raw3 240')
        result = owner.close()
        self.assertEqual([x for x in device.writes if x[0] == 3], [(3, [240])])
        self.assertFalse(any(e['event'] == 'setpoint_write_ack' for e in events))
        self.assertTrue(result['clear_readback'])
        self.assertFalse(result['recipe_matches_expected'])
        self.assertEqual(device.words[0], 0)

    def test_setpoints_rejected_during_service_fault_or_job_mode(self):
        for scenario in ('service', 'fault', 'job'):
            owner, device, events, clock = self.make(mode=2 if scenario == 'job' else 0)
            if scenario == 'service':
                clock.advance()
                owner.tick('wire 2.5')
            elif scenario == 'fault':
                device.status[0] = 0x1F60
            for command in ('raw2 100', 'raw3 240', 'restore', 'sample 100 24'):
                clock.advance()
                owner.tick(command)
            self.assertFalse(any(address in (2, 3) for address, _ in device.writes))
            self.assertFalse(any(e['event'] == 'panel_sample' for e in events))
            owner.close()

    def test_invalid_raw_words_and_samples_never_change_setpoints(self):
        owner, device, events, clock = self.make()
        for command in ('raw2 -1', 'raw3 65536', 'raw2 1.5', 'raw2 nan', 'raw3 1 2',
                        'raw2', 'raw3 abc', 'sample nan 24', 'sample 100 inf',
                        'sample 100', 'sample 1 2 3', 'sample 1e20 2'):
            clock.advance()
            owner.tick(command)
        self.assertEqual(device.words, [2, 3, 0x1234, 0x5678])
        self.assertFalse(any(address in (2, 3) for address, _ in device.writes))
        self.assertFalse(any(e['event'] == 'panel_sample' for e in events))
        owner.close()

    def test_sample_pairs_actual_command_echo_with_operator_panel_values_and_settings(self):
        owner, device, events, clock = self.make()
        clock.advance()
        owner.tick('raw2 100')
        clock.advance()
        owner.tick()
        for _ in range(15):
            clock.advance()
            owner.tick()
        owner.tick('sample 30 12.5')
        sample = [e for e in events if e['event'] == 'panel_sample'][-1]
        self.assertEqual(sample['command_words'], [2, 3, 100, 0x5678])
        self.assertEqual((sample['panel_left'], sample['panel_right']), (30, 12.5))
        self.assertEqual((sample['n08'], sample['n11'], sample['left_unit'], sample['right_unit']),
                         ('cre', 'on', 'A', 'V'))
        self.assertGreaterEqual(sample['seconds_since_setpoint_verification'], 1.5)
        self.assertEqual(sample['source'], 'operator_panel_reading')
        self.assertFalse(sample['physical_output_calibration'])
        self.assertEqual(sample['E01'], 0)
        owner.close()

    def test_unknown_panel_settings_remain_unconfirmed(self):
        owner, _, events, clock = self.make(n08='unknown', n11='unknown')
        clock.advance()
        owner.tick('sample 30 12')
        sample = [e for e in events if e['event'] == 'panel_sample'][-1]
        self.assertEqual((sample['left_unit'], sample['right_unit']), ('unconfirmed', 'unconfirmed'))
        owner.close()


class ContinuousReadyDiagnosisTests(unittest.TestCase):
    def make(self, status, *, mode='dc', level=0):
        device, events, clock = Device(), [], Clock()
        device.status = list(status)
        owner = console.ReadySession(device, events.append, clock=clock,
                                     startup_mode=mode, fault_active_level=level)
        owner.open()
        return owner, device, events, clock

    def test_unready_startup_and_err28_keep_ready_with_all_requests_blocked(self):
        statuses = ([0, 0, 0, 0], [0x20, 0x0900, 0, 0],
                    [0x1C40, 0x0900, 0, 0], [0x1C60, 0x0900, 0, 0])
        commands = ('gas', 'wire', 'raw2 100', 'raw3 240', 'restore',
                    'sample 100 24', 'amps 100', 'volts 24', 'set 100 24', 'clear')
        for mode, base in console.MODES.items():
            for level in (0, 1):
                for status in statuses:
                    with self.subTest(mode=mode, level=level, status=status):
                        owner, device, events, clock = self.make(status, mode=mode, level=level)
                        ready = (base << 2) | 2
                        for command in commands:
                            clock.advance()
                            state = owner.tick(command)
                            self.assertEqual(state['word'], ready)
                            self.assertFalse(state['services_enabled'])
                        for _ in range(30):
                            clock.advance()
                            self.assertEqual(owner.tick()['word'], ready)
                        self.assertEqual({(a, tuple(w)) for a, w in device.writes}, {(0, (ready,))})
                        self.assertEqual(device.words[1:], [3, 0x1234, 0x5678])
                        self.assertFalse(any(e['event'] in ('panel_sample', 'setpoint_write_attempt',
                                                          'startup_reset_pulse_ack') for e in events))
                        self.assertTrue(all(e['auxiliary_requests_blocked'] for e in events
                                            if e['event'] == 'feedback_condition'))
                        device.status = [0x60 if level == 0 else 0x40, 0x0900, 0, 0]
                        clock.advance()
                        state = owner.tick()
                        self.assertTrue(state['services_enabled'])
                        self.assertEqual(state['word'], ready)  # No queued action or setpoint.
                        self.assertTrue(owner.close()['clear_readback'])
                        self.assertEqual(device.writes[-1], (0, [base << 2]))

    def test_runtime_a07_loss_cancels_service_without_dropping_ready(self):
        for command in ('gas 2.5', 'wire 2.5'):
            owner, device, events, clock = self.make([0x60, 0x0900, 0, 0])
            clock.advance()
            owner.tick(command)
            device.status = [0x20, 0x0900, 0, 0]  # A06 is inactive for this polarity; A07 is absent.
            clock.advance()
            state = owner.tick()
            self.assertEqual(state['word'], 2)
            self.assertFalse(state['services_enabled'])
            self.assertIsNone(owner.action)
            self.assertEqual(state['feedback_condition'], 'communication_not_ready')
            device.status = [0x60, 0x0900, 0, 0]
            clock.advance()
            self.assertEqual(owner.tick()['word'], 2)
            self.assertEqual([e['reason'] for e in events if e['event'] == 'action_end'], ['feedback'])
            owner.close()

    def test_err31_reset_waits_for_a07_before_its_settle_period(self):
        owner, device, events, clock = self.make([0x1F20, 0x0900, 0, 0])
        for _ in range(20):
            clock.advance()
            self.assertEqual(owner.tick('clear')['word'], 2)
        self.assertFalse(owner.err31_episode_consumed)
        self.assertFalse(any(e['event'] == 'startup_reset_pending' for e in events))
        device.status[0] = 0x1F60
        clock.advance()
        self.assertEqual(owner.tick()['word'], 2)
        for _ in range(4):
            clock.advance()
            self.assertEqual(owner.tick()['word'], 2)
        clock.advance(0.11)
        self.assertEqual(owner.tick()['word'], 0x802)
        owner.close()

    def test_pending_reset_is_cancelled_on_err28_or_a07_loss_without_retry(self):
        for phase in ('waiting_ready', 'pulse', 'verify_release'):
            for bad in (0x1C60, 0x1F20):
                with self.subTest(phase=phase, bad=bad):
                    owner, device, events, clock = self.make([0x1F60, 0x0900, 0, 0])
                    for _ in range(30):
                        if owner.reset_phase == phase:
                            break
                        clock.advance()
                        owner.tick()
                    self.assertEqual(owner.reset_phase, phase)
                    had_pulse = owner.reset_asserted_at is not None
                    device.status[0] = bad
                    clock.advance()
                    state = owner.tick()
                    self.assertEqual(state['word'], 2)
                    self.assertEqual(state['startup_reset_phase'], 'cancelled')
                    self.assertFalse(state['services_enabled'])
                    if had_pulse:
                        self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_release_ack']), 1)
                    device.status[0] = 0x1F60
                    for _ in range(30):
                        clock.advance()
                        self.assertEqual(owner.tick()['word'], 2)
                    self.assertEqual(len([e for e in events if e['event'] == 'startup_reset_pulse_ack']), int(had_pulse))
                    self.assertTrue(all(words[0] & 2 and not words[0] & 1 for _, words in device.writes))
                    owner.close()

    def test_a07_absent_code_zero_cannot_rearm_a_consumed_err31_episode(self):
        owner, device, _, clock = self.make([0x1F60, 0x0900, 0, 0])
        device.status[0] = 0x1C60
        clock.advance()
        owner.tick()  # Cancel the queued Err31 reset.
        device.status[0] = 0x20
        for _ in range(30):
            clock.advance()
            self.assertEqual(owner.tick()['word'], 2)
        self.assertTrue(owner.err31_episode_consumed)
        device.status[0] = 0x1F60
        for _ in range(10):
            clock.advance()
            self.assertEqual(owner.tick()['word'], 2)
        device.status[0] = 0x60
        for _ in range(23):
            clock.advance()
            owner.tick()
        self.assertFalse(owner.err31_episode_consumed)
        owner.close()

    def test_err28_ack_loss_still_exits_without_replaying_ready(self):
        owner, device, _, clock = self.make([0x1C60, 0x0900, 0, 0])
        device.lose_enable_ack = True
        clock.advance()
        with self.assertRaises(OSError):
            owner.tick()
        self.assertTrue(owner.close()['clear_readback'])
        self.assertEqual(device.writes, [(0, [2]), (0, [2]), (0, [0])])

    def test_console_survives_zero_err28_err31_transition_until_operator_quits(self):
        import json
        device, clock, output = Device(), Clock(), StringIO()
        device.status = [0, 0, 0, 0]
        sequence = iter(([0, 0, 0, 0], [0x1C60, 0x0900, 0, 0],
                         [0x1F60, 0x0900, 0, 0], [0x60, 0x0900, 0, 0]))
        def select_input(*args):
            clock.advance()
            status = next(sequence, None)
            if status is None:
                return [console.sys.stdin], [], []
            device.status = status
            return [], [], []
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(console.WelderClient, 'tcp', return_value=device), \
                patch.object(console.sys.stdin, 'isatty', return_value=True), \
                patch.object(console.sys.stdin, 'readline', return_value='quit\n'), \
                patch.object(console.select, 'select', side_effect=select_input), \
                patch.object(console.time, 'monotonic', side_effect=clock), \
                redirect_stdout(output):
            path = Path(directory) / 'session.jsonl'
            code = console.main(MainTests.args + ['--startup-mode', 'dc', '--fault-active-level', '0',
                                                 '--execute', '--report', str(path)])
            events = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertEqual(code, 0)
        self.assertEqual([w[0] for _, w in device.writes], [2, 2, 2, 2, 2, 0])
        self.assertFalse(any(e['event'] == 'session_error' for e in events))
        self.assertIn('external_communication_fault', output.getvalue())
        self.assertIn('communication_not_ready', output.getvalue())
        self.assertIn('services=available', output.getvalue())


class ReportLocationTests(unittest.TestCase):
    def test_absolute_xdg_state_path_does_not_create_files(self):
        from datetime import datetime
        with tempfile.TemporaryDirectory() as directory, patch.dict(console.os.environ, {'XDG_STATE_HOME': directory}):
            path = console.default_report_path(datetime(2026, 12, 24, 17, 0, 0))
            self.assertEqual(path, Path(directory) / 'forge/welder/welder-ready-session-20261224-170000-000000.jsonl')
            self.assertFalse(path.parent.exists())

    def test_missing_or_relative_xdg_uses_user_state(self):
        from datetime import datetime
        for configured in ('', 'relative-state'):
            with patch.dict(console.os.environ, {'XDG_STATE_HOME': configured}), patch.object(Path, 'home', return_value=Path('/test-user')):
                path = console.default_report_path(datetime(2026, 12, 24))
                self.assertEqual(path.parent, Path('/test-user/.local/state/forge/welder'))


class MainTests(unittest.TestCase):
    args = ['--host', 'example.invalid', '--unit', '255', '--control-address', '0', '--feedback-address', '0']

    def test_auto_clear_cli_default_and_disable_aliases_are_explicit_in_preview(self):
        import json
        for extra, enabled in (([], True), (['--auto-clear-err31'], True),
                               (['--no-auto-clear-err31'], False), (['--no-startup-reset'], False)):
            output = StringIO()
            with patch.object(console.WelderClient, 'tcp') as factory, redirect_stdout(output):
                self.assertEqual(console.main(self.args + ['--startup-mode', 'dc'] + extra), 0)
                factory.assert_not_called()
            preview = json.loads(output.getvalue())
            self.assertEqual(preview['auto_clear_err31'], enabled)
            self.assertEqual(preview['reset_pulse_seconds'], 1.0)
            self.assertEqual(preview['auto_rearm_healthy_seconds'], 2.0)
            self.assertEqual(preview['first_modbus_request'], 'FC16 Ready')

    def test_preview_and_noninteractive_execute_never_open_transport(self):
        with patch.object(console.WelderClient, 'tcp') as factory, redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            self.assertEqual(console.main(self.args), 0)
            with patch.object(console.sys.stdin, 'isatty', return_value=False), self.assertRaises(SystemExit):
                console.main(self.args + ['--execute'])
            factory.assert_not_called()

    def test_polarity_cli_reaches_session_and_raw_feedback_stays_visible(self):
        import json
        device, output = Device(), StringIO()
        device.status[0] = 0x0060
        with tempfile.TemporaryDirectory() as directory, patch.object(console.WelderClient, 'tcp', return_value=device), \
                patch.object(console.sys.stdin, 'isatty', return_value=True), \
                patch.object(console.sys.stdin, 'readline', side_effect=['gas 0.5\n', 'quit\n']), \
                patch.object(console.select, 'select', side_effect=[([], [], []), ([console.sys.stdin], [], []), ([console.sys.stdin], [], [])]), \
                redirect_stdout(output):
            path = Path(directory) / 'session.jsonl'
            code = console.main(self.args + ['--fault-active-level', '0', '--execute', '--report', str(path)])
            rows = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertEqual(code, 0)
        self.assertEqual(device.writes, [(0, [2]), (0, [0x102]), (0, [0])])
        self.assertEqual(rows[0]['a06_fault_active_level'], 0)
        self.assertIn('A06(raw)=1 fault(active=0)=0', output.getvalue())
        self.assertIn('services=available', output.getvalue())

    def test_invalid_polarity_refuses_before_transport(self):
        with patch.object(console.WelderClient, 'tcp') as factory, redirect_stderr(StringIO()):
            with self.assertRaises(SystemExit):
                console.main(self.args + ['--fault-active-level', '2', '--execute'])
            factory.assert_not_called()

    def test_interruption_and_eof_clear_without_rearming(self):
        for ending in ('interrupt', 'eof', 'quit', 'quit_alias'):
            device = Device()
            calls = 0
            def select_input(*args):
                nonlocal calls
                calls += 1
                if calls == 1:
                    return [], [], []
                if ending == 'interrupt':
                    raise KeyboardInterrupt
                return [console.sys.stdin], [], []
            with tempfile.TemporaryDirectory() as directory, patch.object(console.WelderClient, 'tcp', return_value=device), \
                    patch.object(console.sys.stdin, 'isatty', return_value=True), \
                    patch.object(console.sys.stdin, 'readline', return_value={'quit': 'q\n', 'quit_alias': 'quit\n'}.get(ending, '')), \
                    patch.object(console.select, 'select', side_effect=select_input), redirect_stdout(StringIO()):
                code = console.main(self.args + ['--execute', '--report', str(Path(directory) / 'session.jsonl')])
            self.assertEqual(code, 130 if ending == 'interrupt' else 0)
            self.assertEqual(device.writes, [(0, [2]), (0, [0])])
            self.assertTrue(device.closed)

    def test_idle_console_keeps_writing_without_periodic_status_spam(self):
        device, clock, output = Device(), Clock(), StringIO()
        calls = 0
        def select_input(*args):
            nonlocal calls
            calls += 1
            clock.advance(2)
            return ([console.sys.stdin] if calls in (13, 15) else []), [], []
        with tempfile.TemporaryDirectory() as directory, patch.object(console.WelderClient, 'tcp', return_value=device), \
                patch.object(console.sys.stdin, 'isatty', return_value=True), \
                patch.object(console.sys.stdin, 'readline', side_effect=['status\n', 'quit\n']), \
                patch.object(console.select, 'select', side_effect=select_input), \
                patch.object(console.time, 'monotonic', side_effect=clock), redirect_stdout(output):
            code = console.main(self.args + ['--execute', '--report', str(Path(directory) / 'session.jsonl')])
        self.assertEqual(code, 0)
        self.assertEqual(len(device.writes), 15)
        self.assertEqual(output.getvalue().count('E02 command=1 (ACK)'), 3)
        self.assertNotIn('E02 held', output.getvalue())
        self.assertIn('services=available', output.getvalue())
        self.assertIn('code(raw)=0', output.getvalue())


if __name__ == '__main__':
    unittest.main()
