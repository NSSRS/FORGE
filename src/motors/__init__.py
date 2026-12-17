"""Chassis-only ENCOS commands; units are output-shaft degrees, RPM and phase A.

No implicit heartbeat: callers must renew EVERY active motor within 250 ms.
One MotorBus owns one bridge with 1-4 explicitly identified motors. By default, configuration
entries 1-3 use CAN1 (slots 0-2); entry 4 uses CAN2 (slot 3).
Override with motor_slots: explicit zero-based slots 0-2 CAN1, 3-5 CAN2.
"""
from __future__ import annotations

import ctypes as ct
from dataclasses import dataclass
from copy import deepcopy
import math
import os
from pathlib import Path
import threading
import time

__all__ = ["MotorBus", "MotorConfig", "MotorState", "MotorError"]
_VELOCITY_SLEW_RPM_S = 60.0


class MotorError(RuntimeError):
    pass


@dataclass(frozen=True)
class MotorConfig:
    motor_id: int
    min_position_deg: float
    max_position_deg: float
    max_velocity_rpm: float
    max_current_a: float

    def __post_init__(self):
        if type(self.motor_id) is not int or not 1 <= self.motor_id < 0x7FF:
            raise ValueError("motor_id must be an integer from 1 through 2046")
        values = (self.min_position_deg, self.max_position_deg,
                  self.max_velocity_rpm, self.max_current_a)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("limits must be finite")
        if not self.min_position_deg < self.max_position_deg:
            raise ValueError("minimum position must be below maximum")
        if not 0 < self.max_velocity_rpm <= 3276.7 or not 0.1 <= self.max_current_a <= 409.5:
            raise ValueError("speed/current limits exceed the shared position/velocity codec range")
        # Prevent finite Python doubles overflowing the C float ABI.
        if any(not math.isfinite(ct.c_float(v).value) for v in values):
            raise ValueError("limits must fit float32")


@dataclass(frozen=True)
class MotorState:
    position_deg: float | None
    velocity_rpm: float | None
    current_a: float | None
    temperature_c: float | None
    observed_monotonic_s: float
    error: int


class _Config(ct.Structure):
    _fields_ = [("motor_id", ct.c_uint16)] + [(name, ct.c_float) for name in (
        "min_position_deg", "max_position_deg", "max_velocity_rpm", "max_current_a")]


class _State(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in (
        "position_deg", "velocity_rpm", "current_a", "temperature_c")]
    _fields_ += [("observed_monotonic_s", ct.c_double), ("flags", ct.c_uint32), ("error", ct.c_uint32)]


class _MotorTelemetry(ct.Structure):
    _fields_ = [("state", _State), ("position_observed_s", ct.c_double),
                ("velocity_observed_s", ct.c_double), ("electrical_observed_s", ct.c_double),
                ("motor_id", ct.c_uint32), ("slot", ct.c_uint32)]


class _Snapshot(ct.Structure):
    _fields_ = [(name, ct.c_uint32) for name in ('api_version', 'motor_count', 'fault', 'reserved')]
    _fields_ += [("exchanges", ct.c_uint64), ("failed_exchanges", ct.c_uint64),
                 ("last_wkc", ct.c_int32), ("expected_wkc", ct.c_int32),
                 ("captured_monotonic_s", ct.c_double), ("max_cycle_gap_s", ct.c_double),
                 ("motors", _MotorTelemetry * 4)]


class _Native:
    def __init__(self, interface, configs, library, motor_slots=None, *, ramp_trip_7=False,
                 weld_trip_6=False):
        path = library or os.environ.get("FORGE_MOTORS_LIBRARY") or (
            Path(__file__).resolve().parents[2] / "build/encos_driver/libencos_driver.so")
        try:
            self.lib = ct.CDLL(str(path))
        except OSError as e:
            raise MotorError("Build with ./scripts/build.sh on Ubuntu, then set FORGE_MOTORS_LIBRARY "
                             "to the absolute libencos_driver.so path if needed") from e
        signatures = {
            "open": ([ct.c_char_p, ct.POINTER(_Config), ct.c_size_t], ct.c_void_p),
            "command": ([ct.c_void_p, ct.c_uint16, ct.c_int, ct.c_float], ct.c_int),
            "read": ([ct.c_void_p, ct.c_uint16, ct.POINTER(_State)], ct.c_int),
            "status": ([ct.c_void_p], ct.c_int),
            "close": ([ct.c_void_p], None),
        }
        for name, (args, result) in signatures.items():
            f = getattr(self.lib, "encos_driver_" + name)
            f.argtypes, f.restype = args, result
        self._snapshot_reader = getattr(self.lib, 'encos_driver_snapshot', None)
        if self._snapshot_reader is not None:
            self._snapshot_reader.argtypes = [ct.c_void_p, ct.POINTER(_Snapshot), ct.c_size_t]
            self._snapshot_reader.restype = ct.c_int
        array = (_Config * len(configs))(*(_Config(**vars(c)) for c in configs))
        if motor_slots is None:
            self.handle = self.lib.encos_driver_open(interface.encode(), array, len(array))
        else:
            feature = 'm1_weld_trip_6' if weld_trip_6 else 'ramp_trip_7' if ramp_trip_7 else 'mapped'
            try:
                opener = getattr(self.lib, 'encos_driver_open_' + feature)
            except AttributeError as error:
                raise MotorError(f"Rebuild native driver with ./scripts/build.sh for {feature}") from error
            opener.argtypes = [ct.c_char_p, ct.POINTER(_Config), ct.c_size_t, ct.POINTER(ct.c_uint8)]
            opener.restype = ct.c_void_p
            slots = (ct.c_uint8 * len(motor_slots))(*motor_slots)
            self.handle = opener(interface.encode(), array, len(array), slots)
        if not self.handle:
            raise MotorError("Cannot open bridge: check interface/permissions, exclusive ownership, "
                             "one-slave topology and 86-byte OUT / 92-byte IN PDO layout")

    def status(self):
        return self.lib.encos_driver_status(self.handle)

    def command(self, motor_id, mode, target):
        if self.lib.encos_driver_command(self.handle, motor_id, mode, target):
            raise MotorError("Command rejected: wait for initial position, check limits and fault status")

    def state(self, motor_id):
        state = _State()
        if self.lib.encos_driver_read(self.handle, motor_id, ct.byref(state)):
            raise MotorError("Unknown motor")
        return MotorState(state.position_deg if state.flags & 1 else None,
                          state.velocity_rpm if state.flags & 2 else None,
                          state.current_a if state.flags & 4 else None,
                          state.temperature_c if state.flags & 4 else None,
                          state.observed_monotonic_s, state.error)

    def close(self):
        self.lib.encos_driver_close(self.handle)
        self.handle = None

    def snapshot(self):
        # Optional additive symbol: old libraries still support the old API,
        # but telemetry consumers must rebuild instead of fabricating ages.
        reader = self._snapshot_reader
        if reader is None:
            raise MotorError('Rebuild native driver for cached telemetry snapshots')
        value = _Snapshot()
        if reader(self.handle, ct.byref(value), ct.sizeof(value)):
            raise MotorError('ENCOS telemetry ABI mismatch')
        if value.api_version != 1 or not 1 <= value.motor_count <= 4:
            raise MotorError('Unsupported ENCOS telemetry snapshot')
        rows = []
        for m in value.motors[:value.motor_count]:
            s = m.state
            rows.append(dict(motor_id=m.motor_id, slot=m.slot, error=s.error,
                position_deg=s.position_deg if s.flags & 1 else None,
                velocity_rpm=s.velocity_rpm if s.flags & 2 else None,
                current_a=s.current_a if s.flags & 4 else None,
                temperature_c=s.temperature_c if s.flags & 4 else None,
                position_observed_s=m.position_observed_s if s.flags & 1 else None,
                velocity_observed_s=m.velocity_observed_s if s.flags & 2 else None,
                electrical_observed_s=m.electrical_observed_s if s.flags & 4 else None))
        return dict(api_version=1, simulated=False, fault=value.fault,
            captured_monotonic_s=value.captured_monotonic_s,
            timestamp_basis='host_pdo_observation', can_freshness_verified=False,
            exchanges=value.exchanges, failed_exchanges=value.failed_exchanges,
            last_wkc=value.last_wkc, expected_wkc=value.expected_wkc,
            max_cycle_gap_s=value.max_cycle_gap_s, motors=rows)


class _Sim:
    """Ideal kinematic model, not a model of torque, traction or ENCOS firmware."""
    def __init__(self, configs, clock=time.monotonic, motor_slots=None):
        self.clock, self.last, self.fault = clock, clock(), 0
        self.configs = {c.motor_id: c for c in configs}
        self.positions = {c.motor_id: min(max(0., c.min_position_deg), c.max_position_deg) for c in configs}
        self.velocities = dict.fromkeys(self.configs, 0.)
        self.commands = {}
        self.slots = dict(zip(self.configs, motor_slots if motor_slots is not None else range(len(configs))))

    def _advance(self):
        now = self.clock()
        # Integrate in small steps, stopping at a missed command deadline.
        while self.last < now and not self.fault:
            dt = min(0.01, now - self.last)
            self.last += dt
            if any(self.last - stamp > 0.25 for _, _, stamp in self.commands.values()):
                self.fault = 1
                break
            for motor_id, (mode, target, _) in self.commands.items():
                c, p = self.configs[motor_id], self.positions[motor_id]
                if mode == 2:
                    step = _VELOCITY_SLEW_RPM_S * dt
                    velocity = self.velocities[motor_id]
                    velocity += max(-step, min(step, target - velocity))
                else:
                    velocity = max(-c.max_velocity_rpm, min(c.max_velocity_rpm, (target-p)/(6*dt)))
                p += velocity * 6 * dt
                self.positions[motor_id], self.velocities[motor_id] = p, velocity
                if mode == 1 and not c.min_position_deg <= p <= c.max_position_deg:
                    self.fault = 3
                    break
        self.last = now
        if self.fault:
            self.velocities = dict.fromkeys(self.configs, 0.)

    def status(self):
        self._advance()
        return self.fault

    def command(self, motor_id, mode, target):
        self._advance()
        if self.fault:
            raise MotorError("Simulation fault is latched")
        self.commands[motor_id] = (mode, target, self.clock())

    def state(self, motor_id):
        self._advance()
        return MotorState(self.positions[motor_id], self.velocities[motor_id], 0., 25., self.last, 0)

    def snapshot(self):
        self._advance()
        return dict(api_version=1, simulated=True, fault=self.fault,
            captured_monotonic_s=self.last, timestamp_basis='simulation',
            can_freshness_verified=False, exchanges=None, failed_exchanges=None,
            last_wkc=None, expected_wkc=None, max_cycle_gap_s=None,
            motors=[dict(motor_id=i, slot=self.slots[i], error=0,
                position_deg=self.positions[i], velocity_rpm=self.velocities[i],
                current_a=0., temperature_c=25., position_observed_s=self.last,
                velocity_observed_s=self.last, electrical_observed_s=self.last)
                for i in self.configs])

    def close(self):
        self.fault = 4
        self.velocities = dict.fromkeys(self.configs, 0.)


class MotorBus:
    """Explicitly owned bridge session. Use as a context manager.

    Hardware requires execute=True. Opening is query-only; each first command
    activates its motor. Commands for one motor never refresh another's lease.
    Public methods are serialized so close cannot race a ctypes call.
    """
    def __init__(self, configs, *, interface=None, simulate=False, execute=False,
                 library=None, motor_slots=None, ramp_trip_7=False, weld_trip_6=False):
        configs = tuple(configs)
        if not 1 <= len(configs) <= 4 or not all(isinstance(c, MotorConfig) for c in configs):
            raise ValueError("Supply 1-4 MotorConfig objects")
        if motor_slots is not None:
            motor_slots = tuple(motor_slots)
            if (len(motor_slots) != len(configs)
                    or any(type(s) is not int or not 0 <= s < 6 for s in motor_slots)
                    or len(set(motor_slots)) != len(motor_slots)):
                raise ValueError("motor_slots must contain one unique integer 0-5 per motor")
        self.configs = {c.motor_id: c for c in configs}
        if len(self.configs) != len(configs):
            raise ValueError("Motor IDs must be unique")
        if ramp_trip_7 and (motor_slots != (0, 1, 3, 4) or tuple(self.configs) != (1, 2, 3, 4)
                            or any(c.max_velocity_rpm != 5 or c.max_current_a != 2 for c in configs)):
            raise ValueError("7 RPM feedback trip requires the four-motor 5 RPM, 2 A ramp bench")
        if weld_trip_6 and (motor_slots != (0,) or tuple(self.configs) != (1,)
                                or configs[0].max_velocity_rpm != 2.865 or configs[0].max_current_a != 2):
            raise ValueError("6 RPM trip requires motor 1 in slot 0 at 2.865 RPM, 2 A")
        self._ramp_trip_7 = ramp_trip_7
        self._weld_trip_6 = weld_trip_6
        if not simulate and (not execute or not isinstance(interface, str) or not interface):
            raise ValueError("Hardware requires interface='...' and execute=True")
        self._lock = threading.RLock()
        self._closed = False
        self._active = set()
        self._estopped = False
        self._backend_closed = False
        self._stopped_snapshot = None
        self._backend_factory = (lambda: _Sim(configs, motor_slots=motor_slots)) if simulate else (
            lambda: _Native(interface, configs, library, motor_slots, ramp_trip_7=ramp_trip_7,
                            weld_trip_6=weld_trip_6))
        self._backend = self._backend_factory()

    def _check(self):
        if self._closed:
            raise MotorError("MotorBus is closed")
        if self._estopped:
            raise MotorError("E-stop is latched; explicit reconnect is required")
        fault = self._backend.status()
        if fault:
            reason = {1: "command deadline missed", 2: "EtherCAT/timing failure",
                      3: "feedback/limit failure", 4: "closing"}.get(fault, "unknown failure")
            raise MotorError(f"Latched motor fault: {reason}; close and investigate before reopening")

    def _command(self, motor_id, mode, target):
        with self._lock:
            self._check()
            if type(motor_id) is not int or motor_id not in self.configs:
                raise ValueError("Unknown motor ID")
            c = self.configs[motor_id]
            if not math.isfinite(target):
                raise ValueError("Target must be finite")
            if (self._ramp_trip_7 or self._weld_trip_6) and mode != 2:
                raise ValueError("Ramp bench allows velocity commands only")
            if mode == 1 and not c.min_position_deg <= target <= c.max_position_deg:
                raise ValueError("Position outside configured limits")
            if mode == 2 and abs(target) > c.max_velocity_rpm:
                raise ValueError("Velocity outside configured limits")
            self._backend.command(motor_id, mode, target)
            self._active.add(motor_id)

    def velocity(self, motor_id: int, rpm: float):
        """Mode 2, signed output RPM with a fixed protective slew."""
        self._command(motor_id, 2, rpm)

    def position(self, motor_id: int, degrees: float):
        """Mode 1, absolute output angle; speed/current use MotorConfig ceilings.

        Acceleration here is firmware-controlled, not the Python velocity ramp.
        """
        self._command(motor_id, 1, degrees)

    def state(self, motor_id: int) -> MotorState:
        """Read even after a fault. Timestamp is observation time, not CAN freshness."""
        with self._lock:
            if self._closed:
                raise MotorError("MotorBus is closed")
            if type(motor_id) is not int or motor_id not in self.configs:
                raise ValueError("Unknown motor ID")
            if self._estopped and self._backend_closed:
                if self._stopped_snapshot is None:
                    raise MotorError("No cached telemetry is available after E-stop")
                row = next(m for m in self._stopped_snapshot['motors'] if m['motor_id'] == motor_id)
                return MotorState(row['position_deg'], row['velocity_rpm'], row['current_a'],
                                  row['temperature_c'], self._stopped_snapshot['captured_monotonic_s'],
                                  row['error'])
            return self._backend.state(motor_id)

    def check(self):
        """Raise on a latched fault, including during otherwise idle application work."""
        with self._lock:
            self._check()

    def snapshot(self):
        """Passive whole-bridge cache copy, also readable after a latched fault.

        Per-field times are PDO observation times, not proven CAN freshness.
        No commands, bus exchanges, fault reset or motion lease renewal.
        """
        with self._lock:
            if self._closed:
                raise MotorError('MotorBus is closed')
            if self._estopped and self._backend_closed:
                if self._stopped_snapshot is None:
                    raise MotorError("No cached telemetry is available after E-stop")
                sample = deepcopy(self._stopped_snapshot)
                # Retain observation ages and original faults; this is historical data.
                sample.update(estopped=True, output_shutdown=True)
                sample['fault'] = sample['fault'] or 5
                return sample
            return self._backend.snapshot()

    def wait_ready(self, timeout=2.0):
        """Wait for initial positions; does not activate or refresh motors."""
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        deadline = time.monotonic() + timeout
        while True:
            self.check()
            if isinstance(self._backend, _Native) and self._backend._snapshot_reader is None:
                # Keep the legacy read ABI usable when opening an older library.
                states = {i: self.state(i) for i in self.configs}
                times = {i: s.observed_monotonic_s for i, s in states.items() if s.position_deg is not None}
                now = time.monotonic()
            else:
                snapshot = self.snapshot()
                times = {m['motor_id']: m['position_observed_s'] for m in snapshot['motors']
                         if m['position_observed_s'] is not None}
                now = snapshot['captured_monotonic_s']
            missing = [i for i in self.configs if i not in times or not 0 <= now - times[i] <= 0.25]
            if not missing:
                return
            if time.monotonic() >= deadline:
                break
            time.sleep(0.01)
        raise MotorError(f"Initial position feedback timed out; missing motor IDs: {missing}")

    def stop(self):
        """Request zero speed on all active motors.

        This does not disarm, engage a brake, or hold chassis position.
        """
        with self._lock:
            self._check()
            for motor_id in self._active:
                self.velocity(motor_id, 0.)

    def emergency_stop(self):
        """Latch command inhibition and shut down the existing bridge owner.

        Native close sends immediate zero speed for 0.5 s, then clears outputs.
        The available ENCOS protocol does NOT verify torque-disable or a brake;
        a verified hardware power/enable interlock is still required for that.
        Telemetry after shutdown is an explicitly faulted historical snapshot.
        """
        with self._lock:
            if self._closed:
                return
            self._estopped = True  # Inhibit even if telemetry/cleanup fails.
            self._active.clear()
            if not self._backend_closed:
                try:
                    self._stopped_snapshot = self._backend.snapshot()
                except Exception:
                    pass
                self._backend.close()
                self._backend_closed = True

    def reconnect(self, timeout=3.0):
        """Explicit query-only reconnection; never replay commands or activate motors.

        Failure preserves the E-stop latch. A normal close remains final.
        """
        with self._lock:
            if self._closed:
                raise MotorError("MotorBus is closed")
            if not self._estopped:
                return
            if not self._backend_closed:
                raise MotorError("Previous owner shutdown failed; reconnect is inhibited")
            previous = self._backend
            candidate = self._backend_factory()
            if isinstance(previous, _Sim) and isinstance(candidate, _Sim):
                candidate.positions = dict(previous.positions)
            self._backend = candidate
            self._backend_closed = False
            # Only this serialized query-only readiness check bypasses the latch.
            self._estopped = False
            try:
                self.wait_ready(timeout)
                self._backend.snapshot()
            except Exception:
                self._estopped = True
                try:
                    candidate.close()
                    self._backend_closed = True
                finally:
                    self._active.clear()
                raise
            self._active.clear()
            self._stopped_snapshot = None

    def close(self):
        """Best-effort immediate zero speed for 0.5 s then clear outputs/release bridge."""
        with self._lock:
            if not self._closed:
                if not self._backend_closed:
                    self._backend.close()
                    self._backend_closed = True
                self._closed = True

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
