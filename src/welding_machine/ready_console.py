#!/usr/bin/env python3
"""One operator-controlled Ready/gas/wire session. E01 is never available."""

import argparse
from datetime import datetime
from zoneinfo import ZoneInfo
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import time

from .client import WelderClient
from .feedback import decode_feedback_words
from .linearization import SetpointCalibration, raw_word

MODE_MASK = 0x001C
MODES = {'dc': 0, 'pulse': 1, 'job': 2, 'intermittent': 3}
READY = 0x0002
FAULT_RESET = 0x0800
ACTIONS = {'g': (0x0100, 2.0, 'gas'), 'w': (0x0200, 0.5, 'wire_forward')}
PERIOD = 0.1
# Commissioning timings, not manufacturer-specified minimums.
READY_SETTLE_SECONDS = 0.5
RESET_PULSE_SECONDS = 1.0
MANUAL_RESET_SECONDS = 1.0
MAX_MANUAL_RESET_SECONDS = 2.0
RESET_VERIFY_SECONDS = 2.0
AUTO_REARM_HEALTHY_SECONDS = 2.0
RESET_PENDING = frozenset(('waiting_ready', 'pulse', 'verify_release'))
VERSION = '2026-12-25-continuous-ready-v11'
COMMAND_HELP = ('gas [seconds] / g [seconds] (default 2s); '
                'wire [seconds] / w [seconds] (default 0.5s); '
                'clear [seconds] (Err31 E12 pulse, default 1s, max 2s); '
                'raw2 WORD / raw3 WORD (0..65535, not A/V); '
                'amps A / volts V / set A V (requires matching calibration); '
                'sample LEFT RIGHT (stable panel readings); restore (initial R2/R3); '
                'stop / s (keep Ready); status; quit / q / x (clear and exit)')


def parse_command(command):
    """Return an action and bounded request duration; no physical I/O."""
    parts = command.strip().lower().split()
    if not parts:
        return '', None
    key = {'gas': 'g', 'wire': 'w', 'stop': 's', 'quit': 'q', 'reset': 'clear'}.get(parts[0], parts[0])
    if key in ('raw2', 'raw3'):
        if len(parts) != 2:
            raise ValueError('Use raw2 WORD or raw3 WORD; a word is not an amp/volt value')
        value = int(parts[1], 16 if parts[1].startswith('0x') else 10)
        if not 0 <= value <= 65535:
            raise ValueError('Setpoint word must be 0..65535')
        return key, value
    if key in ('amps', 'volts', 'set'):
        if len(parts) != (3 if key == 'set' else 2):
            raise ValueError('Use amps A, volts V, or set A V')
        values = tuple(float(part) for part in parts[1:])
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('Current and voltage requests must be finite positive numbers')
        return key, values if key == 'set' else values[0]
    if key == 'sample':
        if len(parts) != 3:
            raise ValueError('Use sample LEFT RIGHT after the panel readings stabilize')
        readings = tuple(float(part) for part in parts[1:])
        if not all(math.isfinite(value) and abs(value) <= 1e6 for value in readings):
            raise ValueError('Panel readings must be finite numbers within +/-1000000')
        return key, readings
    if key == 'clear':
        if len(parts) > 2:
            raise ValueError('Use clear [seconds]')
        duration = float(parts[1]) if len(parts) == 2 else MANUAL_RESET_SECONDS
        if not math.isfinite(duration) or not 0.1 <= duration <= MAX_MANUAL_RESET_SECONDS:
            raise ValueError('Clear request duration must be 0.1 to 2 seconds')
        return key, duration
    if key in ACTIONS:
        if len(parts) > 2:
            raise ValueError('Use gas [seconds] or wire [seconds]')
        duration = float(parts[1]) if len(parts) == 2 else ACTIONS[key][1]
        if not math.isfinite(duration) or not 0.1 <= duration <= 5.0:
            raise ValueError('Service request duration must be 0.1 to 5 seconds')
        return key, duration
    if key in ('s', 'q', 'x', 'status', 'restore') and len(parts) == 1:
        return key, None
    raise ValueError(f'Unknown command. {COMMAND_HELP}. E01 is unavailable')


class ReadySession:
    def __init__(self, client, emit, control=0, feedback=0, clock=time.monotonic,
                 *, fault_active_level=1, auto_clear_err31=True, startup_mode=None,
                 n08='unknown', n11='unknown', calibration=None, setup_id=None):
        if type(fault_active_level) is not int or fault_active_level not in (0, 1):
            raise ValueError('A06 fault-active level must be 0 or 1')
        if startup_mode is not None and startup_mode not in MODES:
            raise ValueError('Startup mode must be dc, pulse, job or intermittent')
        if n08 not in ('unknown', 'cre', 'spd') or n11 not in ('unknown', 'on', 'off'):
            raise ValueError('Invalid operator-reported N08/N11 setting')
        if calibration is not None:
            if not isinstance(calibration, SetpointCalibration):
                raise ValueError('Invalid setpoint calibration')
            calibration.require_context(setup_id, MODES.get(startup_mode), n08, n11)
        self.calibration, self.setup_id = calibration, setup_id
        self.client, self.emit, self.clock = client, emit, clock
        self.startup_mode = startup_mode
        self.n08, self.n11 = n08, n11
        self.fault_active_level = fault_active_level
        self.auto_clear_err31 = auto_clear_err31
        self.err31_episode_consumed = False
        self.healthy_since = None
        self.reset_requested_at = None
        self.reset_phase = 'disabled'
        self.reset_source = 'automatic'
        self.reset_duration = RESET_PULSE_SECONDS
        self.ready_since = None
        self.reset_asserted_at = None
        self.reset_released_at = None
        self.control, self.feedback_address = control, feedback
        self.initial = None
        self.recipe_expected = None
        self.setpoint_pending = None
        self.last_setpoint_verified = None
        self.sample_count = 0
        self.base = None
        self.expected = None
        self.attempted = False
        self.action = None
        self.until = 0.0
        self.last_write = None
        self.write_count = 0
        self.feedback_condition = None

    def decode(self, words):
        """Apply an explicit commissioning polarity without changing the shared decoder.

        The supplied table names A06 but leaves its effective level blank.
        Preserve that raw bit separately; this selection is not vendor validation
        and is never permission to start an arc.
        """
        f = decode_feedback_words(words)
        f['a06_raw'] = int(bool(words[0] & 0x0020))
        f['a06_fault_active_level'] = self.fault_active_level
        f['a06_polarity_source'] = 'console_configuration_not_vendor_validated'
        f['signals']['power_source_fault'] = f['a06_raw'] == self.fault_active_level
        return f

    def feedback(self):
        f = self.decode(self.client.read('input-registers', self.feedback_address, count=4))
        self.emit({'event': 'feedback', 'monotonic': self.clock(), 'feedback': f})
        s = f['signals']
        if s['arc_established'] or s['welding'] or f['voltage_v'] or f['current_a']:
            raise RuntimeError('Unexpected arc/welding/nonzero output in an E01-disabled session')
        if s['setpoint_out_of_range']:
            raise RuntimeError('Setpoint out of range')
        # Keep the session's E02 refresh alive while the application reports
        # unavailable feedback or Err28/31. This does not authorize any service,
        # recipe change or Err28 reset, and does not retry a failed transport.
        if f['fault_code'] not in (0, 28, 31):
            raise RuntimeError(f"Power-source fault {f['fault_code']}; stopping the session")
        if f['fault_code'] == 28:
            condition = 'external_communication_fault'
        elif not s['communication_ready']:
            condition = 'communication_not_ready'
        elif f['fault_code'] == 31:
            condition = 'robot_not_ready'
        elif s['power_source_fault']:
            condition = 'fault_flag_no_code'
        else:
            condition = 'fault_input_inactive_code_zero'
        if condition != self.feedback_condition:
            self.feedback_condition = condition
            self.emit({'event': 'feedback_condition', 'condition': condition,
                       'power_source_fault': s['power_source_fault'], 'raw_fault_code': f['fault_code'],
                       'a06_raw': f['a06_raw'],
                       'a06_fault_active_level': self.fault_active_level,
                       'communication_ready': s['communication_ready'],
                       'auxiliary_requests_blocked': not self.auxiliary_feedback_ok(f),
                       'raw_words': f['raw_words'],
                       'note': ('A06 matches the configured fault-active level, with code zero. '
                                'Ready-only diagnosis; confirm installed feedback polarity.'
                                if condition == 'fault_flag_no_code' else '')})
        return f

    @staticmethod
    def reset_feedback_ok(f):
        """Only fresh, ready feedback may authorize the existing Err31 reset."""
        s = f['signals']
        return (s['communication_ready'] and not s['setpoint_out_of_range']
                and not s['arc_established'] and not s['welding']
                and not f['voltage_v'] and not f['current_a']
                and f['fault_code'] in (0, 31))

    @staticmethod
    def auxiliary_feedback_ok(f):
        return (ReadySession.reset_feedback_ok(f) and f['fault_code'] == 0
                and not f['signals']['power_source_fault'])

    def open(self):
        if self.startup_mode is not None:
            # Any Modbus request may activate the module's process state.
            # With an explicit mode, make the FIRST request an E02-only write;
            # do not send discovery, a zero write, or a preflight read first.
            self.base = MODES[self.startup_mode] << 2
            self.write_control(self.base | READY)
            words = list(self.client.read('holding-registers', self.control, count=4))
            if words[0] != self.expected:
                raise RuntimeError('Initial Ready readback mismatch; another writer or a timeout may be present')
            self.initial = [self.base, *words[1:]]
            self.emit({'event': 'initial_ready_echo', 'words': words,
                       'first_modbus_request': 'FC16', 'mode': self.startup_mode,
                       'recipe_baseline': 'sampled_after_ready_write'})
        else:
            self.initial = list(self.client.read('holding-registers', self.control, count=4))
            self.base = self.initial[0]
            if self.base & ~MODE_MASK or (self.base >> 2) > 3:
                raise RuntimeError('Initial control must have E01/E02 and service/reserved bits off, with a known mode')
            self.expected = self.base
        self.recipe_expected = list(self.initial[1:])
        f = self.feedback()
        self.emit({'event': 'initial', 'words': self.initial, 'feedback': f,
                   'feedback_sample_phase': 'after_initial_ready' if self.startup_mode else 'before_initial_ready'})
        if self.last_write is not None and self.clock() - self.last_write > 0.5:
            raise RuntimeError('Initial Ready validation exceeded 0.5 seconds; stopping, not replaying')
        if self.auto_clear_err31:
            self.reset_phase = 'idle'
            self.observe_err31(f, self.clock())

    def queue_reset(self, source, duration, now):
        self.reset_source = source
        self.reset_duration = duration
        self.reset_requested_at = now
        self.reset_asserted_at = None
        self.reset_released_at = None
        self.reset_phase = 'waiting_ready'
        self.err31_episode_consumed = True
        self.healthy_since = None
        self.emit({'event': 'startup_reset_pending', 'source': source,
                   'reason': 'detected_err31' if source == 'automatic' else 'explicit_err31_clear',
                   'nominal_seconds': duration, 'phase': self.reset_phase})

    def observe_err31(self, f, now, command=''):
        """One automatic attempt per Err31 episode, not one attempt per sample.

        A fresh episode is eligible only after stable healthy feedback with E12
        released. The existing I/O/output guards run before this observation.
        """
        if not self.auto_clear_err31:
            return
        if not self.reset_feedback_ok(f):
            self.healthy_since = None
            return
        if f['fault_code'] == 31:
            self.healthy_since = None
            if command == 's':
                self.err31_episode_consumed = True
            elif not self.err31_episode_consumed and self.reset_phase not in RESET_PENDING:
                self.queue_reset('automatic', RESET_PULSE_SECONDS, now)
        elif (f['signals']['power_source_fault'] or self.reset_phase in RESET_PENDING
              or not self.expected & READY or self.expected & FAULT_RESET):
            self.healthy_since = None
        elif self.err31_episode_consumed:
            if self.healthy_since is None:
                self.healthy_since = now
            elif now - self.healthy_since >= AUTO_REARM_HEALTHY_SECONDS:
                self.err31_episode_consumed = False
                self.healthy_since = None
                self.emit({'event': 'err31_auto_rearmed',
                           'healthy_seconds': AUTO_REARM_HEALTHY_SECONDS,
                           'note': 'A later Err31 may receive one new attempt; services are not resumed.'})

    def write_control(self, word):
        if (word & ~(MODE_MASK | READY | FAULT_RESET | 0x0300) or word & 1
                or (word & 0x0300) == 0x0300 or (word & FAULT_RESET and word & 0x0300)):
            raise RuntimeError('Invalid output word')
        self.attempted = True
        self.emit({'event': 'write_attempt', 'monotonic': self.clock(), 'word': word})
        self.client.write_registers(self.control, [word])
        acknowledged = self.clock()
        gap = None if self.last_write is None else acknowledged - self.last_write
        self.last_write = acknowledged
        self.expected = word
        self.write_count += 1
        self.emit({'event': 'write_ack', 'monotonic': acknowledged, 'word': word,
                   'count': self.write_count, 'gap_seconds': gap})
        if gap is not None and gap > 0.5:
            raise RuntimeError('Acknowledged command refresh exceeded 0.5 seconds')
        if self.ready_since is None:
            self.ready_since = acknowledged
        return acknowledged

    def reset_word_for_feedback(self, f, now, command, duration=None):
        """Bounded Err31 reset after acknowledged and echoed Ready.

        Keep E02 set; E01 and both service bits remain off throughout. A failed
        persistent episode is not automatically retried. Manual attempts require
        an explicit operator command and no active auxiliary action.
        """
        if not self.reset_feedback_ok(f):
            self.healthy_since = None
            if self.reset_phase in RESET_PENDING:
                self.reset_phase = 'cancelled'
                self.emit({'event': 'startup_reset_result', 'result': 'cancelled',
                           'source': self.reset_source, 'reason': 'feedback_not_ready',
                           'raw_fault_code': f['fault_code'],
                           'communication_ready': f['signals']['communication_ready'],
                           'ready_retained': True, 'automatic_retry': False})
            if command == 'clear':
                self.emit({'event': 'command_rejected', 'command': 'clear',
                           'reason': 'Err31 clear requires A07 ready and no other fault; Err28 is not reset',
                           'action_sent': False, 'ready_retained': True})
            return 0
        if command == 'clear':
            reason = None
            if self.reset_phase in RESET_PENDING:
                reason = 'A reset is already pending; its pulse is not extended'
            elif self.action is not None:
                reason = 'Stop the auxiliary action before requesting Err31 clear'
            elif f['fault_code'] != 31:
                reason = 'This console only clears Err31; no Err31 is currently reported'
            elif not self.write_count or not self.expected & READY:
                reason = 'Establish acknowledged/read-back E02 before requesting clear'
            if reason:
                self.emit({'event': 'command_rejected', 'command': 'clear',
                           'reason': reason, 'action_sent': False, 'ready_retained': True})
            else:
                self.queue_reset('operator', duration, now)
        else:
            self.observe_err31(f, now, command)
        if command == 's' and self.reset_phase in RESET_PENDING:
            self.reset_phase = 'cancelled'
            self.emit({'event': 'startup_reset_result', 'result': 'cancelled',
                       'source': self.reset_source,
                       'reason': 'operator_stop', 'ready_retained': True})
            return 0
        if self.reset_phase == 'waiting_ready':
            settle_since = self.ready_since
            if settle_since is not None and self.reset_source == 'automatic':
                settle_since = max(settle_since, self.reset_requested_at)
            if f['fault_code'] == 0:
                self.reset_phase = 'not_needed'
                self.emit({'event': 'startup_reset_skipped', 'source': self.reset_source,
                           'reason': 'code_cleared_before_pulse'})
            elif (settle_since is not None and self.expected == (self.base | READY)
                  and now - settle_since >= READY_SETTLE_SECONDS):
                self.reset_phase = 'pulse'
        if self.reset_phase == 'pulse':
            if self.reset_asserted_at is None or now - self.reset_asserted_at < self.reset_duration:
                return FAULT_RESET
            self.reset_phase = 'verify_release'
        elif self.reset_phase == 'verify_release' and self.reset_released_at is not None:
            # tick() has already checked that the E12-off word was read back.
            if f['fault_code'] == 0 and not f['signals']['power_source_fault']:
                self.reset_phase = 'complete'
                self.emit({'event': 'startup_reset_result', 'result': 'cleared',
                           'source': self.reset_source,
                           'fault_code': 0, 'raw_words': f['raw_words'],
                           'E12_clear_readback': True, 'ready_retained': True})
            elif now - self.reset_released_at >= RESET_VERIFY_SECONDS:
                self.reset_phase = 'failed'
                self.emit({'event': 'startup_reset_result', 'result': 'not_cleared',
                           'source': self.reset_source,
                           'fault_code': f['fault_code'], 'raw_words': f['raw_words'],
                           'E12_clear_readback': True, 'ready_retained': True,
                           'automatic_retry': False,
                           'note': 'No automatic retry. Inspect the panel; use manual Clear if appropriate.'})
        return 0

    def tick(self, command=''):
        words = list(self.client.read('holding-registers', self.control, count=4))
        if words != [self.expected, *self.recipe_expected]:
            raise RuntimeError('Command image changed unexpectedly; another writer or a timeout may be present')
        f = self.feedback()
        now = self.clock()
        if self.last_write is not None and now - self.last_write > 0.5:
            raise RuntimeError('Command refresh exceeded 0.5 seconds; stopping, not replaying')
        if self.setpoint_pending is not None:
            self.last_setpoint_verified = now
            self.emit({'event': 'setpoint_verified', 'monotonic': now,
                       'request': self.setpoint_pending, 'command_words': words,
                       'panel_value_verified': False})
            self.setpoint_pending = None
        new_action = False
        setpoint_request = None
        panel_readings = None
        requested = command
        try:
            command, duration = parse_command(command)
        except ValueError as exc:
            self.emit({'event': 'command_rejected', 'command': requested,
                       'reason': str(exc), 'action_sent': False})
            command, duration = '', None
        reset_word = self.reset_word_for_feedback(f, now, command, duration)
        service_feedback_ok = self.auxiliary_feedback_ok(f)
        services_enabled = (service_feedback_ok and self.write_count > 0
                            and bool(self.expected & READY)
                            and self.reset_phase not in RESET_PENDING)
        if self.action and (now >= self.until or not service_feedback_ok):
            self.emit({'event': 'action_end', 'action': ACTIONS[self.action][2],
                       'reason': 'elapsed' if now >= self.until else 'feedback', 'ready_retained': True})
            self.action = None
        if command == 's':
            self.action = None
            self.emit({'event': 'service_stop', 'ready_retained': True})
        elif command in ACTIONS:
            if not services_enabled:
                self.emit({'event': 'command_rejected', 'command': requested,
                           'reason': ('Err31 clear is in progress; request was not queued'
                                      if self.reset_phase in RESET_PENDING else
                                      'Gas/wire requires prior E02 ACK/readback, inactive configured A06 fault input and code=0; A07/output checks must pass'),
                           'power_source_fault': f['signals']['power_source_fault'],
                           'a06_raw': f['a06_raw'],
                           'a06_fault_active_level': self.fault_active_level,
                           'fault_code': f['fault_code'], 'ready_retained': True,
                           'action_sent': False})
            elif self.action:
                self.emit({'event': 'command_rejected', 'command': requested,
                           'reason': 'An action is already active; use stop first', 'action_sent': False})
            else:
                self.action = command
                new_action = True
                self.until = now + duration
                self.emit({'event': 'action_start', 'action': ACTIONS[command][2],
                           'nominal_seconds': duration})
        elif command in ('raw2', 'raw3', 'restore', 'sample', 'amps', 'volts', 'set'):
            reason = None
            if not services_enabled or self.action is not None or self.expected != (self.base | READY):
                reason = 'Setpoint work requires healthy Ready-only state, with gas/wire/reset off'
            elif self.base >> 2 == 2:
                reason = 'Registers 2/3 are not defined for JOB mode in the supplied map'
            if reason:
                self.emit({'event': 'command_rejected', 'command': requested,
                           'reason': reason, 'action_sent': False})
            elif command == 'sample':
                panel_readings = duration
            elif command in ('amps', 'volts', 'set'):
                try:
                    if self.calibration is None:
                        raise ValueError('Load a measured --calibration and matching --setup-id first')
                    self.calibration.require_context(self.setup_id, self.base >> 2, self.n08, self.n11)
                    converted, value = self.calibration.convert(command, duration)
                    metadata = {'command': command, 'requested': duration,
                                'setup_id': self.setup_id, 'calibration_sha256': self.calibration.fingerprint,
                                'physical_scaling': 'measured_panel_affine',
                                'physical_output_calibration': False}
                    setpoint_request = (converted, value, metadata)
                except ValueError as exc:
                    self.emit({'event': 'command_rejected', 'command': requested,
                               'reason': str(exc), 'action_sent': False})
            else:
                setpoint_request = (command, duration)
        elif command and command not in ('status', 'clear'):
            self.emit({'event': 'command_rejected', 'command': requested,
                       'reason': 'Exit commands are handled by the terminal loop', 'action_sent': False})
        word = self.base | READY | reset_word | (ACTIONS[self.action][0] if self.action else 0)
        acknowledged = self.write_control(word)
        if reset_word and self.reset_asserted_at is None:
            self.reset_asserted_at = acknowledged
            self.emit({'event': 'startup_reset_pulse_ack', 'word': word, 'hex': f'0x{word:04X}',
                       'source': self.reset_source,
                       'E01': 0, 'E02': 1, 'E12': 1,
                       'nominal_seconds': self.reset_duration})
        elif not reset_word and self.reset_asserted_at is not None and self.reset_released_at is None:
            self.reset_released_at = acknowledged
            self.emit({'event': 'startup_reset_release_ack', 'word': word, 'hex': f'0x{word:04X}',
                       'source': self.reset_source,
                       'E01': 0, 'E02': 1, 'E12': 0})
        if new_action:
            self.emit({'event': 'service_write_ack', 'action': ACTIONS[self.action][2],
                       'word': word, 'hex': f'0x{word:04X}', 'E01': 0, 'E02': 1,
                       'raw_fault_code': f['fault_code'],
                       'physical_action_verified': False})
        if setpoint_request is not None:
            self.write_setpoint(*setpoint_request)
        if panel_readings is not None:
            self.sample_count += 1
            self.emit({'event': 'panel_sample', 'sample_id': self.sample_count,
                       'monotonic': self.clock(), 'command_words': words,
                       'mode': self.base >> 2, 'n08': self.n08, 'n11': self.n11,
                       'setup_id': self.setup_id,
                       'settings_source': 'operator_reported_not_device_read',
                       'panel_left': panel_readings[0], 'panel_right': panel_readings[1],
                       'left_unit': {'cre': 'A', 'spd': 'm/min'}.get(self.n08, 'unconfirmed'),
                       'right_unit': {'on': 'V', 'off': '%'}.get(self.n11, 'unconfirmed'),
                       'seconds_since_setpoint_verification': None if self.last_setpoint_verified is None
                           else now - self.last_setpoint_verified,
                       'source': 'operator_panel_reading', 'E01': 0,
                       'physical_output_calibration': False})
        return {'word': word, 'feedback': f, 'services_enabled': services_enabled and self.setpoint_pending is None,
                'feedback_condition': self.feedback_condition,
                'startup_reset_phase': self.reset_phase,
                'reset_source': self.reset_source,
                'setpoints_raw': list(self.recipe_expected[1:]),
                'setpoint_pending': self.setpoint_pending is not None,
                'action': ACTIONS[self.action][2] if self.action else 'none', 'writes': self.write_count}

    def write_setpoint(self, command, value, conversion=None):
        """Write only the requested recipe words after refreshing Ready.

        The next normal cycle checks the full image and confirms readback.
        A missing ACK is never retried. Conversion, if requested, is checked before I/O.
        """
        if command not in ('raw2', 'raw3', 'restore', 'pair'):
            raise ValueError('Unknown setpoint command')
        recipe = list(self.recipe_expected)
        if command == 'restore':
            offset, values = 2, list(self.initial[2:4])
            recipe[1:] = values
        elif command == 'pair':
            offset, values = 2, [raw_word(v) for v in value]
            if len(values) != 2:
                raise ValueError('A calibrated pair needs two raw words')
            recipe[1:] = values
        else:
            offset = 2 if command == 'raw2' else 3
            values = [raw_word(value)]
            recipe[offset - 1] = value
        request = {'command': command, 'address': self.control + offset,
                   'values': values, 'hex': [f'0x{v:04X}' for v in values],
                   'previous_recipe': list(self.recipe_expected), 'physical_scaling': 'unconfirmed'}
        if conversion is not None:
            request['conversion'] = conversion
            request['physical_scaling'] = 'measured_panel_affine'
        self.emit({'event': 'setpoint_write_attempt', 'monotonic': self.clock(), **request})
        self.client.write_registers(self.control + offset, values)
        self.recipe_expected = recipe
        self.setpoint_pending = request
        self.emit({'event': 'setpoint_write_ack', 'monotonic': self.clock(), **request,
                   'readback_verified': False, 'E01': 0, 'E02': 1})
        if self.clock() - self.last_write > 0.5:
            raise RuntimeError('Setpoint write exceeded the Ready refresh limit')

    def close(self):
        result = {'event': 'shutdown', 'clear_attempted': self.attempted,
                  'physical_arc_off_verified': False}
        if not self.attempted:
            return result
        try:
            self.client.write_registers(self.control, [self.base])
            result['clear_acknowledged'] = True
            words = list(self.client.read('holding-registers', self.control, count=4))
            result['command_words'] = words
            result['recipe_unchanged'] = None if self.initial is None else words[1:] == self.initial[1:]
            result['recipe_matches_expected'] = None if self.recipe_expected is None else words[1:] == self.recipe_expected
            result['clear_readback'] = words[0] == self.base
            result['setpoints_retained'] = words[2:4]
            if result['recipe_matches_expected'] is False:
                result['setpoint_warning'] = 'Recipe differs from expected values; inspect before further use'
            f = self.decode(self.client.read('input-registers', self.feedback_address, count=4))
            result['feedback'] = f
            result['inactive_feedback_observed'] = not (
                f['signals']['arc_established'] or f['signals']['welding'] or f['voltage_v'] or f['current_a'])
            # Report fault-code fields separately from clear acknowledgement.
            if not result['clear_readback'] or not result['inactive_feedback_observed']:
                result['error'] = 'Clear readback mismatch or output still reported active'
        except BaseException as exc:
            result['error'] = f'{type(exc).__name__}: {exc}'
        if 'error' in result:
            result['operator_action'] = 'Use the independent welder power disconnect; do not restart'
        return result


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def default_report_path(now):
    """Choose per-user logs without creating anything or accessing hardware."""
    configured = os.environ.get('XDG_STATE_HOME', '')
    state = Path(configured) if configured and Path(configured).is_absolute() else Path.home() / '.local/state'
    return state / 'forge/welder' / ('welder-ready-session-' + now.strftime('%Y%m%d-%H%M%S-%f') + '.jsonl')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', required=True)
    parser.add_argument('--tcp-port', type=int, default=502)
    parser.add_argument('--unit', type=int, required=True)
    parser.add_argument('--control-address', type=int, required=True)
    parser.add_argument('--feedback-address', type=int, required=True)
    parser.add_argument('--n08', choices=('unknown', 'cre', 'spd'), default='unknown',
                        help='Operator-reported panel setting for sample labels; does not modify N08')
    parser.add_argument('--n11', choices=('unknown', 'on', 'off'), default='unknown',
                        help='Operator-reported panel setting for sample labels; does not modify N11')
    parser.add_argument('--startup-mode', choices=tuple(MODES),
                        help='Explicit mode for Ready-first startup: FIRST Modbus request writes '
                             'E02 with this mode and all action bits off. Without this option, '
                             'read the existing mode before enabling Ready (legacy behavior).')
    parser.add_argument('--fault-active-level', type=int, choices=(0, 1), default=1,
                        help='Raw A06 level interpreted as fault for this E01-disabled test only; '
                             'default 1 preserves the previous interpretation. '
                             'Select 0 only for the observed/confirmed normal-high setup.')
    parser.add_argument('--auto-clear-err31', '--startup-reset', dest='auto_clear_err31',
                        action=argparse.BooleanOptionalAction, default=True,
                        help='Automatically send one 1 s E12 pulse per Err31 episode (default on); '
                             'rearm only after 2 s healthy feedback. --no-auto-clear-err31 disables it. '
                             '--startup-reset/--no-startup-reset are compatibility aliases.')
    parser.add_argument('--calibration', type=Path, help='Measured panel calibration JSON; no default coefficients')
    parser.add_argument('--setup-id', help='Machine/interface/wire/gas/recipe identity; must match calibration')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args(argv)
    if (not args.host.strip() or not 1 <= args.tcp_port <= 65535 or not 0 <= args.unit <= 255 or
            not 0 <= args.control_address <= 65532 or not 0 <= args.feedback_address <= 65532):
        parser.error('Invalid host, port, unit or four-register address range')
    calibration = None
    if args.calibration is not None:
        try:
            calibration = SetpointCalibration.load(args.calibration)
            calibration.require_context(args.setup_id, MODES.get(args.startup_mode), args.n08, args.n11)
        except (OSError, ValueError, TypeError) as exc:
            parser.error(f'Calibration rejected before I/O: {exc}')
    if not args.execute:
        print(json.dumps({'result': 'preview', 'version': VERSION, 'network_access': False, 'E01': 0,
                          'a06_fault_active_level': args.fault_active_level,
                          'a06_polarity_vendor_validated': False,
                          'startup_mode': args.startup_mode,
                          'panel_settings': {'n08': args.n08, 'n11': args.n11},
                          'setup_id': args.setup_id,
                          'calibration': calibration.summary() if calibration else None,
                          'first_modbus_request': 'FC16 Ready' if args.startup_mode else 'FC03 read (legacy)',
                          'auto_clear_err31': args.auto_clear_err31,
                          'reset_sequence': ['E02', 'E02+E12', 'E02'] if args.auto_clear_err31 else None,
                          'auto_rearm_healthy_seconds': AUTO_REARM_HEALTHY_SECONDS,
                          'reset_pulse_seconds': RESET_PULSE_SECONDS,
                          'manual_clear_default_seconds': MANUAL_RESET_SECONDS,
                          'manual_clear_max_seconds': MAX_MANUAL_RESET_SECONDS,
                          'period_seconds': PERIOD, 'commands': COMMAND_HELP,
                          'ready_policy': 'Refresh E02 through A07=0/Err28/Err31; block services and setpoints until healthy; clear on exit/fatal error'}))
        return 0
    if not sys.stdin.isatty():
        parser.error('--execute requires an interactive operator terminal')
    now = datetime.now(ZoneInfo('Asia/Shanghai'))
    path = args.report or default_report_path(now)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        journal = path.open('x', encoding='utf-8')
    except OSError as exc:
        print(f'Report unavailable before I/O: {exc}', file=sys.stderr)
        return 2
    def emit(event):
        journal.write(json.dumps(event) + '\n')
        journal.flush()
        if (event['event'].startswith('startup_reset_') or event['event'] in
                ('command_rejected', 'action_start', 'action_end', 'service_stop', 'service_write_ack', 'feedback_condition', 'initial_ready_echo', 'err31_auto_rearmed',
                 'setpoint_write_ack', 'setpoint_verified', 'panel_sample')):
            print(json.dumps(event), flush=True)
    client = None
    owner = None
    prior_term = signal.signal(signal.SIGTERM, interrupt)
    status = 0
    try:
        emit({'event': 'session_start', 'version': VERSION, 'time': now.isoformat(), 'host': args.host,
              'unit': args.unit, 'period_seconds': PERIOD, 'E01_available': False,
              'a06_fault_active_level': args.fault_active_level,
              'auto_clear_err31': args.auto_clear_err31,
              'reset_pulse_seconds': RESET_PULSE_SECONDS,
              'auto_rearm_healthy_seconds': AUTO_REARM_HEALTHY_SECONDS,
              'startup_mode': args.startup_mode,
              'panel_settings': {'n08': args.n08, 'n11': args.n11},
              'setup_id': args.setup_id,
              'calibration': calibration.summary() if calibration else None,
              'first_modbus_request': 'FC16 Ready' if args.startup_mode else 'FC03 read (legacy)',
              'a06_polarity_source': 'console_configuration_not_vendor_validated'})
        print(f'Version: {VERSION}\nLog: {path}\nKeep other welder writers closed. E01 stays OFF.\n'
              f'Startup: {"Ready is the first Modbus request; explicit mode=" + args.startup_mode if args.startup_mode else "legacy read-before-Ready (use --startup-mode for Ready-first)"}.\n'
              'E02 command is refreshed during the session; welder recognition is not verified by the ACK.\n'
              f'A06 configured fault-active level: {args.fault_active_level}; raw A06 is shown separately.\n'
              'This is an auxiliary commissioning configuration, not a validated arc interlock.\n'
              'A07=0/Err28 retains E02-only diagnosis; gas/wire/setpoints are blocked, and Err28 is never reset.\n'
              'Err31 clear requires A07 ready. Gas/wire/setpoints require code=0 and an inactive configured fault input.\n'
              f'Automatic Err31 clear: {"ON; one 1 s E12 pulse per episode, rearm after 2 s healthy feedback" if args.auto_clear_err31 else "OFF; operator clear command available"}.\n'
              f'Type a command then Enter: {COMMAND_HELP}.\n'
              'service_write_ack confirms a command ACK, not physical gas flow or wire motion.\n'
              'Auxiliary tests use A06/A07 and inactive-output checks; raw fault codes stay visible.\n'
              'raw2/raw3 write raw words, not A/V; sample records your stable panel readings.\n'
              'Setpoints remain after exit. Use restore before exit to restore initial R2/R3.\n'
              f'Operator-reported settings: N08={args.n08}, N11={args.n11}; unknown labels stay unconfirmed.\n'
              'Status prints on changes or on the status command; cyclic I/O continues silently.', flush=True)
        client = WelderClient.tcp(args.host, unit=args.unit, port=args.tcp_port, timeout=0.2)
        owner = ReadySession(client, emit, args.control_address, args.feedback_address,
                             fault_active_level=args.fault_active_level,
                             auto_clear_err31=args.auto_clear_err31, startup_mode=args.startup_mode,
                             n08=args.n08, n11=args.n11, calibration=calibration, setup_id=args.setup_id)
        owner.open()
        next_tick = time.monotonic()
        prior_state = None
        while True:
            readable, _, _ = select.select([sys.stdin], [], [], max(0.0, next_tick - time.monotonic()))
            command = ''
            if readable:
                line = sys.stdin.readline()
                if not line:
                    break
                command = line.strip().lower()
                if command in ('q', 'x', 'quit'):
                    break
            if command or time.monotonic() >= next_tick:
                state = owner.tick(command)
                f = state['feedback']
                key = (state['word'], tuple(f['raw_words']), state['services_enabled'], state['startup_reset_phase'],
                       tuple(state['setpoints_raw']), state['setpoint_pending'])
                if key != prior_state or command == 'status':
                    print(f"E02 command=1 (ACK) | E01 OFF | word=0x{state['word']:04X} | A06(raw)={f['a06_raw']} "
                          f"fault(active={args.fault_active_level})={int(f['signals']['power_source_fault'])} "
                          f"code(raw)={f['fault_code']} A07={int(f['signals']['communication_ready'])} | "
                          f"feedback={state['feedback_condition']} | "
                          f"reset={state['reset_source']}/{state['startup_reset_phase']} | "
                          f"R2/R3(raw)={state['setpoints_raw']} ({'pending echo' if state['setpoint_pending'] else 'echo matched'}) | "
                          f"services={'available' if state['services_enabled'] else 'blocked by feedback or awaiting initial E02 echo'} | writes={state['writes']}", flush=True)
                    prior_state = key
                next_tick = time.monotonic() + PERIOD
    except KeyboardInterrupt:
        status = 130
        print('Interrupted; clearing command flags.', flush=True)
    except Exception as exc:
        status = 2
        print(f'Session stopped: {type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        try:
            emit({'event': 'session_error', 'type': type(exc).__name__, 'message': str(exc)})
        except OSError:
            pass
    finally:
        previous = {s: signal.signal(s, signal.SIG_IGN) for s in (signal.SIGINT, signal.SIGTERM)}
        try:
            if owner is not None:
                result = owner.close()
                print(json.dumps(result), flush=True)
                if 'error' in result:
                    status = 2
                try:
                    emit(result)
                except OSError as exc:
                    print(f'Report write failed: {exc}', file=sys.stderr)
                    status = 2
        finally:
            try:
                if client is not None:
                    client.close()
            finally:
                signal.signal(signal.SIGINT, previous[signal.SIGINT])
                signal.signal(signal.SIGTERM, prior_term)
                journal.close()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
