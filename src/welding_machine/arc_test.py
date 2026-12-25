"""Experimental DC synergic arc commissioning with bounded no-arc retries.

No I/O in preview. Normal stop releases E01 and retains E02. Fatal failure
attempts a distinct all-control-off write; this is not physical isolation.
Gas/jog/reset requests are E01-off only. No restart after an arc, fault or Stop.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import sys
import time
from zoneinfo import ZoneInfo

from .client import WelderClient, _require_int
from .feedback import decode_feedback_words
from .ready_console import (ACTIONS, AUTO_REARM_HEALTHY_SECONDS, FAULT_RESET,
                            READY_SETTLE_SECONDS, RESET_PENDING, RESET_PULSE_SECONDS,
                            RESET_VERIFY_SECONDS, ReadySession,
                            parse_command as parse_ready_command)
from .synergic import SETUP_ID, SynergicSetpoints, bounded

VERSION = '2026-12-25-arc-test-v7-bounded-start-retries'
READY, START = 2, 3
RESET = READY | FAULT_RESET
PERIOD, MAX_GAP = 0.1, 0.5
HEALTHY_DWELL, OFF_DWELL = 0.5, 0.3
ARM_MIN_DELAY = 0.5
MAX_TRIAL_SECONDS = 15.0
ACTIVE = frozenset(('STARTING', 'WELDING'))
HELP = ('gas [seconds] / wire [seconds] (E01 off only); '
        'clear [seconds] (Err28/31 only); '
        'arm / start / stop (or s) / status / confirm-off / quit (or q). '
        'One command per Enter; one explicit start sequence per session.')
SERVICE_WORDS = frozenset(READY | value[0] for value in ACTIONS.values())


@dataclass(frozen=True)
class ArcConfig:
    setpoints: SynergicSetpoints
    start_seconds: float
    arc_timeout: float
    stop_timeout: float = 3.0
    fault_active_level: int = 0
    control_address: int = 0
    feedback_address: int = 0
    auto_clear_err31: bool = True
    auto_clear_err28: bool = True
    start_attempts: int = 1
    retry_delay: float = 1.0

    def __post_init__(self):
        if not isinstance(self.setpoints, SynergicSetpoints):
            raise ValueError('DC/Cre/OFF measured setpoints are required')
        bounded(self.start_seconds, 'E01 command duration (s)', 0.1, MAX_TRIAL_SECONDS)
        bounded(self.arc_timeout, 'Arc feedback timeout (s)', 0.1, self.start_seconds)
        bounded(self.stop_timeout, 'Stop feedback timeout (s)', 0.5, MAX_TRIAL_SECONDS)
        _require_int(self.start_attempts, 'Total start attempts', 1, 5)
        bounded(self.retry_delay, 'Delay after verified inactive feedback (s)', 0.5, 15)
        _require_int(self.fault_active_level, 'A06 fault-active level', 0, 1)
        _require_int(self.control_address, 'Control address', 0, 65532)
        _require_int(self.feedback_address, 'Feedback address', 0, 65532)
        if type(self.auto_clear_err31) is not bool or type(self.auto_clear_err28) is not bool:
            raise ValueError('Automatic clear options must be boolean')


class ArcSession:
    """One synchronous transport owner; clock and journal are injectable for tests."""

    def __init__(self, client, config, emit, clock=time.monotonic):
        self.client, self.config, self.emit, self.clock = client, config, emit, clock
        self.state = 'NEW'
        self.expected = None
        self.last_write = None
        self.feedback = None
        self.healthy_since = None
        self.prepared = False
        self.armed_at = None
        self.start_attempted = False
        self.started_at = None
        self.sequence_started_at = None
        self.attempts = []
        self.retry_pending = False
        self.retry_ready_at = None
        self.retries_cancelled = False
        self.arc_signal_observed = False
        self.stop_ack_at = None
        self.stop_at = None
        self.off_since = None
        self.arc_observed = False
        self.output_observed = False
        self.welding_feedback_observed = False
        self.voltage_raw_peak = 0
        self.current_raw_peak = 0
        self.off_observed = False
        self.operator_off_reported = False
        self.failure = None
        self.io_attempted = False
        self.closed = False
        self.service = None
        self.service_until = None
        self.service_return_state = None
        self.last_echo = None
        self.last_echo_at = None
        self.reset_phase = 'idle'
        self.reset_target = None
        self.reset_source = None
        self.reset_duration = RESET_PULSE_SECONDS
        self.reset_requested_at = None
        self.reset_asserted_at = None
        self.reset_released_at = None
        self.reset_attempted_codes = set()
        self.reset_healthy_since = None
        self.reset_disabled_for_exit = False

    def record(self, event, **fields):
        self.emit({'event': event, 'monotonic': self.clock(), 'state': self.state, **fields})

    def _transition(self, state, reason):
        previous, self.state = self.state, state
        self.record('state', previous=previous, reason=reason)

    def _guard_timing(self):
        if self.last_write is not None and self.clock() - self.last_write > MAX_GAP:
            raise RuntimeError('Command refresh exceeded 0.5 s; no active command replay')

    def _write(self, address, values):
        self._guard_timing()
        self.record('write_attempt', address=address, values=list(values))
        self._guard_timing()  # Journaling may itself have delayed this request.
        if (address == self.config.control_address and values and values[0] == START
                and self.clock() >= self.started_at + self.config.start_seconds):
            raise RuntimeError('Start deadline passed before transmission; refusing late E01')
        if (address == self.config.control_address and len(values) == 1
                and values[0] in SERVICE_WORDS and self.clock() >= self.service_until):
            raise RuntimeError('Service deadline passed before transmission; refusing late gas/wire')
        if (address == self.config.control_address and list(values) == [RESET]
                and self.reset_asserted_at is not None
                and self.clock() >= self.reset_asserted_at + self.reset_duration):
            raise RuntimeError('Reset deadline passed before transmission; refusing late E12')
        before = self.clock()
        self.io_attempted = True
        self.client.write_registers(address, list(values))
        acknowledged = self.clock()
        if acknowledged - before > MAX_GAP:
            raise RuntimeError('Write acknowledgement arrived too late')
        self._guard_timing()
        self.record('write_ack', address=address, values=list(values), acknowledged_at=acknowledged)
        return acknowledged

    def _control(self, word):
        if self.closed:
            raise RuntimeError('Session is closed; no command replay')
        if word not in {READY, START, RESET} | SERVICE_WORDS:
            raise RuntimeError('Unsupported control word')
        if word == RESET:
            if self.state != 'RESETTING' or self.reset_phase != 'pulse' or self.service is not None:
                raise RuntimeError('E12 requires an E01-off reset pulse')
            if self._release_due_reset():
                return
        if word in SERVICE_WORDS:
            if (self.state != 'SERVICING' or self.service not in ACTIONS
                    or word != READY | ACTIONS[self.service][0]):
                raise RuntimeError('Gas/wire requires an explicit E01-off service request')
            if self.clock() >= self.service_until:
                self._end_service('elapsed')
                return
        if word == START:
            if self.state not in ACTIVE or not self.start_attempted:
                raise RuntimeError('E01 requires an explicit accepted start')
            if self.clock() >= self.started_at + self.config.start_seconds:
                self._begin_stop('command_duration', failed=not self.arc_observed)
                return
        previous = None if self.expected is None else self.expected[0]
        # Refresh the complete selected recipe in the first and every later
        # E01 transaction. Ready/Stop/reset keep their one-word control path.
        values = [START, 0, *self.config.setpoints.words] if word == START else [word]
        acknowledged = self._write(self.config.control_address, values)
        self.last_write = acknowledged
        if self.expected is not None:
            self.expected[:len(values)] = values
        if word == RESET and self.reset_asserted_at is None:
            self.reset_asserted_at = acknowledged
            self.record('fault_reset_pulse_ack', source=self.reset_source,
                        target_code=self.reset_target, acknowledged_at=acknowledged,
                        nominal_seconds=self.reset_duration, E01=0, E02=1, E12=1)
        elif previous == RESET and word != RESET and self.reset_released_at is None:
            self.reset_released_at = acknowledged
            self.record('fault_reset_release_ack', source=self.reset_source,
                        target_code=self.reset_target, acknowledged_at=acknowledged,
                        E01=0, E02=int(bool(word & READY)), E12=0)

    def _decode(self, words):
        f = decode_feedback_words(words)
        f['a06_raw'] = int(bool(words[0] & 0x20))
        f['a06_fault_active_level'] = self.config.fault_active_level
        f['a06_polarity_source'] = 'operator_configuration_not_vendor_validated'
        f['signals']['power_source_fault'] = f['a06_raw'] == self.config.fault_active_level
        f['analog_scaling_source'] = 'supplied_table_not_validated_on_installed_firmware'
        return f

    @staticmethod
    def inactive(f):
        s = f['signals']
        return not (s['arc_established'] or s['welding'] or f['current_a'] or f['voltage_v'])

    @staticmethod
    def healthy(f):
        s = f['signals']
        return (s['communication_ready'] and not s['power_source_fault']
                and not s['setpoint_out_of_range'] and f['fault_code'] == 0)

    def open(self):
        if self.state != 'NEW':
            raise RuntimeError('Session already opened')
        # First Modbus request retains Ready; never preflight with a zero write/read.
        self._control(READY)
        words = list(self.client.read('holding-registers', self.config.control_address, count=4))
        self._guard_timing()
        if words[0] != READY:
            raise RuntimeError('Initial Ready echo mismatch; close all other writers')
        self.expected = words
        self.last_echo, self.last_echo_at = tuple(words), self.clock()
        self.record('initial_ready_echo', words=words, recipe_changed=False)
        self._transition('IDLE', 'ready_first_no_arc')

    def _reject(self, command, reason):
        self.record('command_rejected', command=command, reason=reason, action_sent=False)

    def _cancel_retries(self, reason):
        pending = self.retry_pending
        self.retry_pending = False
        self.retry_ready_at = None
        self.retries_cancelled = True
        if pending:
            self.record('retry_cancelled', reason=reason, attempt=len(self.attempts))

    def _start_attempt(self, source):
        if source == 'operator':
            self.retries_cancelled = False
            self.sequence_started_at = self.clock()
        elif (self.state != 'RETRY_WAIT' or not self.retry_pending or self.retries_cancelled
              or self.arc_signal_observed or self.arc_observed or self.current_raw_peak
              or len(self.attempts) >= self.config.start_attempts):
            raise RuntimeError('No authorization for another start attempt')
        self.retry_pending = False
        self.retry_ready_at = None
        self.start_attempted, self.started_at = True, self.clock()
        self.armed_at = None
        self.stop_at = self.stop_ack_at = self.off_since = None
        self.off_observed = False
        attempt = {'number': len(self.attempts) + 1, 'started_at': self.started_at,
                   'start_ack_at': None, 'first_arc_at': None, 'stop_ack_at': None,
                   'stop_reason': None, 'finished_at': None,
                   'peak_raw_voltage': 0, 'peak_raw_current': 0}
        self.attempts.append(attempt)
        self._transition('STARTING', 'explicit_operator_start' if source == 'operator'
                         else 'bounded_no_arc_retry')
        self._control(START)
        attempt['start_ack_at'] = self.last_write
        self.record('start_command_ack', E01=1, E02=1, attempt=attempt['number'],
                    attempts_limit=self.config.start_attempts, source=source,
                    command_deadline=self.started_at + self.config.start_seconds)

    def _finish_attempt(self):
        if self.attempts and self.attempts[-1]['finished_at'] is None:
            self.attempts[-1]['finished_at'] = self.clock()
            self.record('attempt_finished', attempt=dict(self.attempts[-1]),
                        retry_pending=self.retry_pending)

    def _no_arc_timeout(self):
        eligible = (not self.retries_cancelled and not self.arc_observed
                    and not self.arc_signal_observed and not self.current_raw_peak)
        retry = eligible and len(self.attempts) < self.config.start_attempts
        reason = ('start_attempts_exhausted' if eligible and not retry
                  and self.config.start_attempts > 1 else 'arc_feedback_timeout')
        self._begin_stop(reason, failed=not retry, retry=retry)
        if retry:
            self.record('retry_scheduled', completed_attempt=len(self.attempts),
                        next_attempt=len(self.attempts) + 1,
                        delay_after_inactive_seconds=self.config.retry_delay)

    def _begin_stop(self, reason, *, failed=False, retry=False):
        if retry:
            self.retry_pending = True
        else:
            self._cancel_retries(reason)
        if reason.startswith('operator_'):
            self.reset_attempted_codes.update((28, 31))
            self.reset_healthy_since = None
            if reason in ('operator_quit', 'operator_q'):
                self.reset_disabled_for_exit = True
            if self.reset_phase in RESET_PENDING:
                self._finish_reset('cancelled', reason)
        if self.service is not None:
            self._end_service(reason)
        if failed and self.failure is None:
            self.failure = reason
        self.armed_at = None
        if self.state == 'STOPPING':
            return  # Repeated Stop must not extend the verification deadline.
        if self.start_attempted and self.state != 'DONE':
            self.stop_at, self.off_since = self.clock(), None
            self._transition('STOPPING', reason)
        elif self.state != 'DONE':
            self.prepared = False
            self._transition('IDLE', reason)
        self._control(READY)
        self.stop_ack_at = self.last_write
        if self.attempts and self.attempts[-1]['stop_ack_at'] is None:
            self.attempts[-1]['stop_ack_at'] = self.stop_ack_at
            self.attempts[-1]['stop_reason'] = reason
        self.record('stop_command_ack', reason=reason, E01=0, E02=1,
                    physical_arc_off_verified=False)

    def _deadlines(self):
        now = self.clock()
        self._release_due_reset()
        if self.service is not None and now >= self.service_until:
            self._end_service('elapsed')
        if self.state in ACTIVE:
            if self.state == 'STARTING' and now >= self.started_at + self.config.arc_timeout:
                self._no_arc_timeout()
            elif now >= self.started_at + self.config.start_seconds:
                self._begin_stop('command_duration', failed=not self.arc_observed)
        if self.state == 'STOPPING' and now >= self.stop_at + self.config.stop_timeout:
            raise RuntimeError('Stop feedback timeout: use the independent physical stop')

    def _release_due_reset(self):
        if (self.reset_phase == 'pulse' and self.reset_asserted_at is not None
                and self.clock() >= self.reset_asserted_at + self.reset_duration):
            self.reset_phase = 'verify_release'
            self._control(READY)
            return True
        return False

    @classmethod
    def _reset_feedback_ok(cls, f):
        s = f['signals']
        return (cls.inactive(f) and s['communication_ready']
                and not s['setpoint_out_of_range'] and f['fault_code'] in (0, 28, 31))

    def _queue_reset(self, code, source, duration):
        self._cancel_retries('fault_reset')
        self.reset_target, self.reset_source, self.reset_duration = code, source, duration
        self.reset_requested_at = self.clock()
        self.reset_asserted_at = self.reset_released_at = None
        self.reset_attempted_codes.add(code)
        self.reset_healthy_since = self.healthy_since = self.armed_at = None
        self.prepared = False
        self.reset_phase = 'waiting_ready'
        self._transition('RESETTING', 'automatic_clear' if source == 'automatic' else 'operator_clear')
        self.record('fault_reset_pending', target_code=code, source=source,
                    nominal_seconds=duration, ready_settle_seconds=READY_SETTLE_SECONDS)

    def _reset_release_echoed(self):
        return (self.reset_released_at is not None and self.last_echo_at is not None
                and self.last_echo_at >= self.reset_released_at and self.last_echo[0] == READY)

    def _finish_reset(self, result, reason):
        release_echoed = self._reset_release_echoed()
        self.reset_phase = result
        self._control(READY)
        self.healthy_since = self.reset_healthy_since = None
        self.record('fault_reset_result', result=result, reason=reason,
                    target_code=self.reset_target, source=self.reset_source,
                    fault_code=None if self.feedback is None else self.feedback['fault_code'],
                    E12_release_echoed=release_echoed, ready_retained=True,
                    automatic_same_code_retry=False)
        self._transition('DONE' if self.start_attempted else 'IDLE', 'reset_' + result)

    def _process_reset(self, f, command):
        """One attempt per code until 2 s healthy; allow a bounded 28 -> 31 chain."""
        clear = command.split()[0] in ('clear', 'reset') if command else False
        duration = None
        if clear:
            requested, command = command, ''
            try:
                _, duration = parse_ready_command(requested)
            except ValueError as exc:
                self._reject(requested, str(exc))
                clear = False
        if self.reset_phase in RESET_PENDING:
            if clear:
                self._reject(requested, 'A reset is pending; its pulse is not extended')
            if not self._reset_feedback_ok(f):
                self._finish_reset('cancelled', 'feedback_not_ready_or_other_fault')
            elif self.reset_phase == 'waiting_ready':
                if f['fault_code'] == 0:
                    self._finish_reset('not_needed', 'code_cleared_before_pulse')
                elif f['fault_code'] != self.reset_target:
                    self._finish_reset('code_changed', 'fault_changed_before_pulse')
                elif (self.clock() - self.reset_requested_at >= READY_SETTLE_SECONDS
                      and self.expected[0] == READY and self.last_echo[0] == READY):
                    self.reset_phase = 'pulse'
            elif self.reset_phase == 'pulse':
                if f['fault_code'] not in (0, self.reset_target):
                    self._finish_reset('code_changed', 'fault_changed_during_pulse')
            elif self.reset_phase == 'verify_release' and self._reset_release_echoed():
                if self.healthy(f):
                    self._finish_reset('complete', 'code_zero_and_healthy_after_release_echo')
                elif f['fault_code'] not in (0, self.reset_target):
                    self._finish_reset('code_changed', 'different_fault_after_release')
                elif self.clock() - self.reset_released_at >= RESET_VERIFY_SECONDS:
                    self._finish_reset('failed', 'fault_did_not_clear')
            return command

        stopped = command in ('stop', 's', 'quit', 'q') or self.reset_disabled_for_exit
        context_ok = (not stopped and self.state in ('IDLE', 'DONE')
                      and self.service is None and self.expected[0] == READY
                      and self.last_echo[0] == READY)
        if (not stopped and self.healthy(f) and self.inactive(f)
                and self.expected[0] == READY and self.service is None):
            if self.reset_healthy_since is None:
                self.reset_healthy_since = self.clock()
            elif (self.reset_attempted_codes and self.clock() - self.reset_healthy_since
                  >= AUTO_REARM_HEALTHY_SECONDS):
                self.reset_attempted_codes.clear()
                self.reset_phase = 'idle'
                self.record('fault_reset_rearmed', healthy_seconds=AUTO_REARM_HEALTHY_SECONDS)
        else:
            self.reset_healthy_since = None
        eligible = context_ok and self._reset_feedback_ok(f) and f['fault_code'] in (28, 31)
        if clear:
            if not eligible:
                self._reject(requested, 'Clear requires disarmed inactive Ready, A07=1 and Err28/31')
            else:
                self._queue_reset(f['fault_code'], 'operator', duration)
        elif eligible:
            enabled = self.config.auto_clear_err28 if f['fault_code'] == 28 else self.config.auto_clear_err31
            if enabled and f['fault_code'] not in self.reset_attempted_codes:
                self._queue_reset(f['fault_code'], 'automatic', RESET_PULSE_SECONDS)
        return command

    def _end_service(self, reason):
        action = ACTIONS[self.service][2]
        return_state = self.service_return_state
        self.service = self.service_until = self.service_return_state = None
        self.healthy_since = None
        self._control(READY)
        self.record('action_end', action=action, reason=reason, E01=0, E02=1)
        self._transition(return_state, 'service_' + reason)

    def _start_service(self, key, seconds):
        self.armed_at = None
        self.service_return_state = self.state
        self.service, self.service_until = key, self.clock() + seconds
        self.healthy_since = None
        self._transition('SERVICING', 'explicit_operator_' + ACTIONS[key][2])
        self.record('action_start', action=ACTIONS[key][2], nominal_seconds=seconds)
        word = READY | ACTIONS[key][0]
        self._control(word)
        self.record('service_write_ack', action=ACTIONS[key][2], word=word,
                    hex=f'0x{word:04X}', E01=0, E02=1, physical_action_verified=False)

    def tick(self, command=''):
        if self.closed:
            raise RuntimeError('Session is closed; no command replay')
        command = command.strip().lower()
        self._guard_timing()
        # A requested stop is sent before any potentially slow status read.
        if command in ('stop', 's', 'quit', 'q'):
            self._begin_stop('operator_' + command)
        self._deadlines()
        words = list(self.client.read('holding-registers', self.config.control_address, count=4))
        self._guard_timing()
        if words != self.expected:
            raise RuntimeError('Full command echo mismatch; competing writer or process timeout')
        self.last_echo, self.last_echo_at = tuple(words), self.clock()
        self.record('command_echo', words=words)
        self._deadlines()
        raw = self.client.read('input-registers', self.config.feedback_address, count=4)
        self._guard_timing()
        self.feedback = f = self._decode(raw)
        self.record('feedback', feedback=f)
        if self.start_attempted:
            # Evidence only: neither nonzero analog data nor A03 alone proves an arc.
            self.welding_feedback_observed |= f['signals']['welding']
            self.voltage_raw_peak = max(self.voltage_raw_peak, raw[2])
            self.current_raw_peak = max(self.current_raw_peak, raw[3])
            self.output_observed |= bool(raw[2] or raw[3])
            self.arc_signal_observed |= f['signals']['arc_established']
            if self.attempts and self.attempts[-1]['finished_at'] is None:
                attempt = self.attempts[-1]
                attempt['peak_raw_voltage'] = max(attempt['peak_raw_voltage'], raw[2])
                attempt['peak_raw_current'] = max(attempt['peak_raw_current'], raw[3])
        self._deadlines()
        now = self.clock()
        healthy = self.healthy(f)
        inactive = self.inactive(f)
        if healthy and inactive:
            if self.healthy_since is None:
                self.healthy_since = now
        else:
            self.healthy_since = None

        if self.state in ACTIVE:
            if not healthy:
                self._begin_stop('fault_or_communication_feedback', failed=True)
            elif self.state == 'STARTING' and f['signals']['arc_established'] and f['signals']['welding']:
                self.arc_observed = True
                self.attempts[-1]['first_arc_at'] = now
                self._cancel_retries('arc_established')
                self._transition('WELDING', 'A01_and_A03_observed')
            elif self.state == 'WELDING' and not (f['signals']['arc_established'] and f['signals']['welding']):
                self._begin_stop('arc_feedback_lost', failed=True)
        elif self.state == 'STOPPING':
            if self.retry_pending and (not healthy or self.arc_signal_observed or self.current_raw_peak):
                reason = ('fault_or_communication_feedback_during_stop' if not healthy
                          else 'arc_or_current_observed_during_retry_stop')
                self._cancel_retries(reason)
                self.failure = self.failure or reason
            if not healthy and self.failure is None:
                self.failure = 'fault_or_communication_feedback_during_stop'
            # This is feedback evidence, not an independent electrical isolation test.
            if inactive and f['signals']['communication_ready']:
                if self.off_since is None:
                    self.off_since = now
                elif now - self.off_since >= OFF_DWELL:
                    self.off_observed = True
                    self._finish_attempt()
                    if self.retry_pending:
                        if (healthy and self.last_echo == tuple(self.expected)
                                and self.last_echo[0] == READY and self.last_echo_at >= self.stop_ack_at):
                            self.retry_ready_at = now + self.config.retry_delay
                            self._transition('RETRY_WAIT', 'healthy_inactive_and_ready_echoed')
                            self.record('retry_wait_started', attempt=len(self.attempts),
                                        next_attempt=len(self.attempts) + 1,
                                        earliest_start_at=self.retry_ready_at)
                    else:
                        self._transition('DONE', 'inactive_feedback_stable')
                        self.record('trial_result', **self.result())
            else:
                self.off_since = None
        else:
            if not inactive:
                self._cancel_retries('unexpected_output_while_E01_off')
                raise RuntimeError('Unexpected output while E01 is off; use the independent physical stop')
            if self.state == 'RETRY_WAIT' and not healthy:
                self._begin_stop('fault_or_communication_feedback_during_retry_wait', failed=True)
            if self.service is not None and not ReadySession.auxiliary_feedback_ok(f):
                self._end_service('feedback')
            if not healthy and self.state in ('ARMING', 'ARMED'):
                self.armed_at = None
                self.prepared = False
                self._transition('IDLE', 'feedback_unhealthy_disarmed')
            if (self.state == 'ARMING' and self.healthy_since is not None
                    and now - self.healthy_since >= HEALTHY_DWELL):
                self.prepared = True
                self.armed_at = now
                self._transition('ARMED', 'setpoints_echoed_and_healthy_after_operator_arm')

        command = self._process_reset(f, command)
        if self.state == 'RESETTING' and command not in ('', 'status', 'stop', 's', 'quit', 'q'):
            self._reject(command, 'Fault reset is pending; arm/start/gas/wire are not queued')
            command = ''
        stable = (self.healthy_since is not None and now - self.healthy_since >= HEALTHY_DWELL)
        service_command = command.split()[0] if command else ''
        if service_command in ('gas', 'g', 'wire', 'w'):
            try:
                key, seconds = parse_ready_command(command)
            except ValueError as exc:
                self._reject(command, str(exc))
            else:
                if (self.state not in ('IDLE', 'DONE') or not stable
                        or self.expected[0] != READY or not ReadySession.auxiliary_feedback_ok(f)):
                    self._reject(command, 'Gas/wire requires disarmed, healthy inactive Ready; no arc or other service')
                else:
                    self._start_service(key, seconds)
                    return self.snapshot()
            command = ''
        if self.service is not None and command in ('arm', 'start'):
            self._reject(command, 'Finish or stop the E01-off service before arm/start; not queued')
            command = ''
        if command == 'arm':
            if self.start_attempted or self.state != 'IDLE' or not stable:
                self._reject(command, 'Arm requires stable healthy idle feedback before the start sequence')
            elif self.expected[1] != 0:
                self._reject(command, 'Reserved register 1 must be zero; investigate without overwriting it')
            else:
                self._control(READY)
                self._write(self.config.control_address + 2, self.config.setpoints.words)
                self.expected[2:] = self.config.setpoints.words
                self.prepared = False
                self.healthy_since = self.armed_at = None
                self._transition('ARMING', 'operator_arm_wrote_setpoints_waiting_for_echo_and_healthy_feedback')
        elif command == 'start':
            if self.state != 'ARMED' or not stable or self.start_attempted:
                self._reject(command, 'Requires an armed session; one explicit start sequence per session')
            elif now < self.armed_at + ARM_MIN_DELAY:
                self._reject(command, 'Wait at least 0.5 s after arm; pasted or queued starts are not accepted')
            else:
                self._start_attempt('operator')
                return self.snapshot()
        elif command == 'confirm-off':
            if self.state != 'DONE' or not self.off_observed:
                self._reject(command, 'Wait for DONE and independently observe the arc has stopped')
            else:
                self.operator_off_reported = True
                self.record('operator_reported_arc_off', independent_sensor_verified=False)
        elif command not in ('', 'status', 'stop', 's', 'quit', 'q'):
            self._reject(command, HELP)

        self._deadlines()
        if (self.state == 'RETRY_WAIT' and self.retry_pending
                and self.clock() >= self.retry_ready_at):
            if (not healthy or not inactive or not stable or self.last_echo != tuple(self.expected)
                    or self.expected[0] != READY or self.last_echo_at < self.stop_ack_at):
                self._begin_stop('retry_feedback_not_ready', failed=True)
            else:
                self._start_attempt('automatic_no_arc_retry')
                return self.snapshot()
        self._control(RESET if self.reset_phase == 'pulse' else START if self.state in ACTIVE else
                      READY | ACTIONS[self.service][0] if self.service is not None else READY)
        return self.snapshot()

    def snapshot(self):
        return {'state': self.state, 'command_words': list(self.expected),
                'feedback': self.feedback, 'prepared': self.prepared,
                'service': ACTIONS[self.service][2] if self.service is not None else None,
                'reset_phase': self.reset_phase, 'reset_target_code': self.reset_target,
                'attempt': len(self.attempts), 'attempts_limit': self.config.start_attempts,
                'retry_pending': self.retry_pending,
                'start_attempted': self.start_attempted, 'failure': self.failure}

    def result(self):
        return {'start_attempted': self.start_attempted, 'arc_feedback_observed': self.arc_observed,
                'sequence_started_at': self.sequence_started_at,
                'attempt_count': len(self.attempts), 'attempts_limit': self.config.start_attempts,
                'attempts': [dict(attempt) for attempt in self.attempts],
                'retry_pending': self.retry_pending, 'retries_cancelled': self.retries_cancelled,
                'any_A01_observed': self.arc_signal_observed,
                'nonzero_output_feedback_observed': self.output_observed,
                'nonzero_output_feedback_criterion': 'either_raw_voltage_or_raw_current',
                'welding_state_feedback_observed': self.welding_feedback_observed,
                'nonzero_voltage_feedback_observed': self.voltage_raw_peak > 0,
                'nonzero_current_feedback_observed': self.current_raw_peak > 0,
                'peak_raw_voltage': self.voltage_raw_peak, 'peak_raw_current': self.current_raw_peak,
                'analog_scaling_source': 'supplied_table_not_validated_on_installed_firmware',
                'inactive_feedback_observed': self.off_observed,
                'operator_reported_arc_off': self.operator_off_reported,
                'physical_arc_off_verified': False, 'failure': self.failure}

    def close(self):
        """One all-flags-off attempt, independent of journal health or timing guards."""
        if self.closed:
            return {'event': 'shutdown', 'already_closed': True, **self.result()}
        self.closed = True
        # Cleanup must not depend on another journal write succeeding.
        self.retry_pending = False
        self.retry_ready_at = None
        self.retries_cancelled = True
        report = {'event': 'shutdown', 'clear_attempted': self.io_attempted, **self.result()}
        if self.io_attempted:
            try:
                # Never replay START after a missing ACK, even when closing reconnects TCP.
                self.client.write_registers(self.config.control_address, [0])
                report['clear_acknowledged'] = True
                echo = list(self.client.read('holding-registers', self.config.control_address, count=4))
                report['clear_echo'] = echo
                if echo[0] != 0 or (self.expected is not None and echo[1:] != self.expected[1:]):
                    raise RuntimeError('Final clear/recipe echo mismatch')
                report['clear_readback'] = True
                report['final_feedback'] = self._decode(self.client.read(
                    'input-registers', self.config.feedback_address, count=4))
                if not self.inactive(report['final_feedback']):
                    raise RuntimeError('Final feedback still reports output')
            except BaseException as exc:
                report['error'] = f'{type(exc).__name__}: {exc}'
                report['operator_action'] = 'Use the independent physical stop; do not restart'
        return report


def status_key(snap):
    """Include short feedback transitions even when the application state is unchanged."""
    return (snap['state'], tuple(snap['command_words']), tuple(snap['feedback']['raw_words']),
            snap['reset_phase'], snap['reset_target_code'], snap['attempt'], snap['retry_pending'])


def status_line(snap):
    f, words = snap['feedback'], snap['command_words']
    return (f"state={snap['state']} E01={words[0] & 1} E02={int(bool(words[0] & 2))} "
            f"attempt={snap['attempt']}/{snap['attempts_limit']} "
            f"A01={int(f['signals']['arc_established'])} A03={int(f['signals']['welding'])} "
            f"A06(raw)={f['a06_raw']} code={f['fault_code']} "
            f"A07={int(f['signals']['communication_ready'])} "
            f"E12={int(bool(words[0] & FAULT_RESET))} reset={snap['reset_phase']} "
            f"feedback(table,unverified)={f['current_a']}A/{f['voltage_v']}V "
            f"input_raw(V,I)={f['raw_words'][2:]} R2/R3={words[2:]}")


def parse_terminal_batch(data):
    """Never execute pasted arm/start sequences; prioritize Stop over other text."""
    lines = [line.strip().lower() for line in data.splitlines() if line.strip()]
    if any(line in ('quit', 'q') for line in lines):
        return 'quit'
    if any(line in ('stop', 's') for line in lines):
        return 'stop'
    if len(lines) != 1:
        return '__rejected_command_batch__' if lines else ''
    return lines[0]


def read_terminal(fd):
    """Drain currently queued complete terminal lines without blocking on a partial line."""
    data = os.read(fd, 4096)
    if not data:
        return '', True
    while len(data) <= 4096 and select.select([fd], [], [], 0)[0]:
        chunk = os.read(fd, 4096)
        if not chunk:
            return data.decode('utf-8', errors='replace'), True
        data += chunk
    return data.decode('utf-8', errors='replace'), False


def _parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', required=True)
    p.add_argument('--tcp-port', type=int, default=502)
    p.add_argument('--unit', type=int, required=True)
    p.add_argument('--control-address', type=int, required=True)
    p.add_argument('--feedback-address', type=int, required=True)
    p.add_argument('--fault-active-level', type=int, choices=(0, 1), required=True)
    p.add_argument('--setup-id', choices=(SETUP_ID,), required=True)
    p.add_argument('--amps', type=float, required=True)
    p.add_argument('--trim-percent', type=float, required=True)
    p.add_argument('--start-seconds', type=float, required=True,
                   help='E01 command window including preflow, not guaranteed physical arc duration; 0.1..15 s')
    p.add_argument('--arc-timeout', type=float, required=True,
                   help='Timeout for A01+A03 feedback; must not exceed --start-seconds')
    p.add_argument('--stop-timeout', type=float, default=3.0,
                   help='Wait for inactive feedback after immediately releasing E01; 0.5..15 s')
    p.add_argument('--start-attempts', type=int, default=5,
                   help='Total initial ignition attempts per explicit start, including the first; 1..5, default 5')
    p.add_argument('--retry-delay', type=float, default=1.0,
                   help='Additional E01-off delay after stable inactive feedback and Ready echo; 0.5..15 s')
    p.add_argument('--auto-clear-err31', action=argparse.BooleanOptionalAction, default=True)
    p.add_argument('--auto-clear-err28', action=argparse.BooleanOptionalAction, default=True)
    p.add_argument('--timeout', type=float, default=0.15, help='Per-request timeout, 0.01..0.2 s; no retry')
    p.add_argument('--recipe-note', help='Record actual material/thickness/wire/gas and selected weld recipe')
    p.add_argument('--setup-confirmed', action='store_true',
                   help='Operator checked DC/Cre/OFF, P02=DF, P05=ON, N00=Fne, feedback settings and sole writer')
    p.add_argument('--independent-stop-ready', action='store_true')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--report', type=Path)
    return p


def main(argv=None):
    p = _parser()
    args = p.parse_args(argv)
    try:
        config = ArcConfig(SynergicSetpoints(args.amps, args.trim_percent, args.setup_id),
                           args.start_seconds, args.arc_timeout, args.stop_timeout,
                           args.fault_active_level, args.control_address, args.feedback_address,
                           args.auto_clear_err31, args.auto_clear_err28,
                           args.start_attempts, args.retry_delay)
        bounded(args.timeout, 'I/O timeout', 0.01, 0.2)
        _require_int(args.unit, 'Unit', 0, 255)
        _require_int(args.tcp_port, 'TCP port', 1, 65535)
        if not args.host.strip():
            raise ValueError('Host is required')
        if args.execute and not (args.setup_confirmed and args.independent_stop_ready
                                 and args.recipe_note and args.recipe_note.strip()):
            raise ValueError('--execute requires --setup-confirmed, --independent-stop-ready and --recipe-note')
        if args.execute and not sys.stdin.isatty():
            raise ValueError('--execute requires a local interactive operator terminal')
    except ValueError as exc:
        print(f'Arc test rejected before I/O: {exc}', file=sys.stderr)
        return 2
    plan = {'version': VERSION, 'result': 'execution_plan' if args.execute else 'preview',
            'software_status': 'experimental', 'production_ready': False,
            'network_access': bool(args.execute),
            'endpoint': f'{args.host}:{args.tcp_port}', 'unit': args.unit,
            'control_address': args.control_address, 'feedback_address': args.feedback_address,
            'setpoints': config.setpoints.summary(), 'start_seconds': config.start_seconds,
            'arc_timeout': config.arc_timeout, 'stop_timeout': config.stop_timeout,
            'start_retry': {'total_attempts': config.start_attempts,
                            'delay_after_inactive_seconds': config.retry_delay,
                            'inactive_dwell_seconds': OFF_DWELL,
                            'scope': 'initial_no_arc_timeout_only',
                            'requires_fresh_healthy_inactive_feedback_and_ready_echo': True,
                            'cancel_on_any_A01_or_nonzero_raw_current': True,
                            'restart_after_established_arc_loss': False,
                            'resume_after_stop_fault_or_io_error': False,
                            'configured_E01_window_sum_seconds': config.start_attempts * config.start_seconds,
                            'physical_retry_sequence_verified': False},
            'arm_timeout_seconds': None, 'arm_min_delay_seconds': ARM_MIN_DELAY,
            'a06_fault_active_level': config.fault_active_level,
            'a06_polarity_vendor_validated': False, 'recipe_note': args.recipe_note,
            'normal_control_words': [READY, START, READY], 'exit_control_word': 0,
            'active_write': {'function': 'FC16', 'address': args.control_address,
                             'count': 4, 'words': [START, 0, *config.setpoints.words],
                             'period_seconds': PERIOD, 'includes_first_start': True},
            'auxiliary_control_words': {value[2]: READY | value[0] for value in ACTIONS.values()},
            'auxiliary_scope': 'explicit_disarmed_E01_off_only; same commands as Ready console',
            'fault_reset': {'auto_clear_err31': config.auto_clear_err31,
                            'auto_clear_err28': config.auto_clear_err28,
                            'control_word': RESET, 'pulse_seconds': RESET_PULSE_SECONDS,
                            'max_auto_attempts_per_code_per_episode': 1,
                            'healthy_rearm_seconds': AUTO_REARM_HEALTHY_SECONDS,
                            'err28_E12_hardware_verified': False,
                            'automatic_arc_resume': False},
            'first_request': 'FC16 Ready only', 'commands': HELP,
            'P64_preflow': {'written_by_program': False, 'device_readback': None,
                            'configuration': 'set_and_check_on_welder_panel'},
            'analog_scaling_source': 'supplied_table_not_validated_on_installed_firmware',
            'physical_timing_guaranteed': False}
    if not args.execute:
        print(json.dumps(plan, indent=2))
        return 0
    root = Path(os.environ.get('XDG_STATE_HOME') or Path.home() / '.local/state') / 'forge/welder'
    now = datetime.now(ZoneInfo('Asia/Shanghai'))
    report_path = args.report or root / f'welder-arc-session-{now:%Y%m%d-%H%M%S-%f}.jsonl'
    client = owner = journal = lock = None
    previous_handlers = {}
    interrupted = []
    status, exiting = 0, False
    shutdown = None
    try:
        root.mkdir(parents=True, exist_ok=True)
        # This lock excludes other copies of this tool only, not external PLCs/legacy tools.
        key = hashlib.sha256(f'{args.host}:{args.tcp_port}:{args.unit}'.encode()).hexdigest()[:24]
        lock = (root / f'arc-owner-{key}.lock').open('a')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        report_path.parent.mkdir(parents=True, exist_ok=True)
        journal = report_path.open('x', encoding='utf-8')

        def emit(event):
            journal.write(json.dumps(event) + '\n')
            journal.flush()
            if event['event'] in ('state', 'command_rejected', 'trial_result', 'operator_reported_arc_off',
                                  'action_start', 'action_end', 'service_write_ack', 'start_command_ack',
                                  'attempt_finished') or event['event'].startswith(('fault_reset_', 'retry_')):
                print(json.dumps(event), flush=True)

        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous_handlers[sig] = signal.signal(sig, lambda signum, frame: interrupted.append(signum))
        emit({'event': 'session_start', 'time': now.isoformat(), 'plan': plan,
              'result': 'operator_session', 'setup_confirmation': 'operator_report_not_device_readback',
              'independent_stop_ready_operator_reported': True})
        print(f'Version: {VERSION}\nLog: {report_path}\nDC / N08=Cre / N11=OFF. Explicit arm/start required.\n'
              'EXPERIMENTAL commissioning tool. V7 retry sequence has not been physically validated.\n'
              f'Auto clear: Err31={config.auto_clear_err31}, Err28={config.auto_clear_err28}. '
              'One nominal 1 s E12 attempt per code; requires inactive Ready and A07.\n'
              'Err28 E12 recovery is not hardware-verified. Failure stays visible; no repeated reset loop.\n'
              'P64 preflow is NOT written/read by this program. Set and check it on the welder panel.\n'
              'Arm writes the recipe and checks its echo. Wait for ARMED, confirm the panel, then wait 0.5 s before start.\n'
              'Arm has no time expiry; Stop or unhealthy feedback cancels it.\n'
              'Start and every active refresh write all four words: E01+E02, reserved zero, current, correction.\n'
              f'E01 window={config.start_seconds:g}s; arc timeout={config.arc_timeout:g}s; '
              f'stop feedback timeout={config.stop_timeout:g}s (E01 is released immediately).\n'
              f'Up to {config.start_attempts} TOTAL initial attempts per start; after no-arc timeout, '
              f'verify inactive Ready then wait {config.retry_delay:g}s before retry.\n'
              'Any A01 or nonzero raw current prevents further retries. No restart after arc loss, Stop or fault.\n'
              f'Configured E01 windows total at most {config.start_attempts * config.start_seconds:g}s; '
              'stop-verification and retry gaps are additional. Physical timing is not guaranteed.\n'
              'Gas/wire checks reuse the Ready console commands with E01 off; unavailable while armed or welding.\n'
              'Stop keeps Ready. Quit clears Ready. Setpoints remain after exit.\n'
              'Feedback A/V uses the supplied table; installed scaling is unverified. Raw input V/I is shown.\n'
              'Timing is best effort; physical stop must work without this computer.\n' + HELP, flush=True)
        client = WelderClient.tcp(args.host, unit=args.unit, port=args.tcp_port, timeout=args.timeout)
        owner = ArcSession(client, config, emit, clock=time.monotonic)
        owner.open()
        next_tick, partial, previous_display = time.monotonic(), '', None
        while True:
            if len(interrupted) > 1:
                raise RuntimeError('Repeated interrupt; attempting all-control-off')
            readable, _, _ = select.select([] if exiting else [sys.stdin], [], [],
                                           max(0.0, min(PERIOD, next_tick - time.monotonic())))
            command = ''
            if interrupted and not exiting:
                command, exiting, status = 'quit', True, 130
            elif readable:
                chunk, eof = read_terminal(sys.stdin.fileno())
                if eof:
                    command, exiting = 'quit', True
                else:
                    partial += chunk
                    if len(partial) > 4096:
                        partial, command = '', '__rejected_oversized_input__'
                    elif '\n' in partial:
                        complete, partial = partial.rsplit('\n', 1)
                        command = parse_terminal_batch(complete)
                        if command == 'quit':
                            exiting = True
            if command or time.monotonic() >= next_tick:
                snap = owner.tick(command)
                display = status_key(snap)
                if display != previous_display or command == 'status':
                    print(status_line(snap), flush=True)
                    previous_display = display
                next_tick = time.monotonic() + PERIOD
                if exiting and owner.state not in ACTIVE | {'STOPPING'}:
                    break
    except BaseException as exc:
        status = 130 if isinstance(exc, KeyboardInterrupt) else 2
        # Cleanup is deliberately done before any error printing/journaling.
        if owner is not None:
            owner.failure = owner.failure or f'{type(exc).__name__}: {exc}'
            shutdown = owner.close()
        if journal:
            try:
                journal.write(json.dumps({'event': 'session_error', 'error': f'{type(exc).__name__}: {exc}'}) + '\n')
                journal.flush()
            except OSError:
                pass
        print(f'Arc session ended: {type(exc).__name__}: {exc}', file=sys.stderr)
        print('If output has not stopped, use the independent physical stop.', file=sys.stderr)
    finally:
        if owner is not None:
            shutdown = shutdown or owner.close()
            if shutdown.get('error') or owner.failure:
                status = 2
            try:
                if journal:
                    journal.write(json.dumps(shutdown) + '\n')
                    journal.flush()
                print(json.dumps(shutdown), flush=True)
            except OSError:
                status = 2
        if client is not None:
            client.close()
        for sig, old in previous_handlers.items():
            signal.signal(sig, old)
        if journal:
            journal.close()
        if lock:
            lock.close()
    return status
