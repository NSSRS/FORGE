"""Measured panel-setpoint conversion. No transport, arc control or default fit."""

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean


MODES = {'dc': 0, 'pulse': 1, 'intermittent': 3}
LIMITS = {'current_a': (30.0, 500.0), 'voltage_v': (12.0, 45.0)}


def number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return float(value)


def raw_word(value):
    if type(value) is not int or not 0 <= value <= 65535:
        raise ValueError('Raw register value must be an integer in 0..65535')
    return value


@dataclass(frozen=True)
class LinearAxis:
    quantity: str
    points: tuple
    tolerance: float
    slope: float
    intercept: float
    max_error: float
    rms_error: float

    @classmethod
    def fit(cls, quantity, points, tolerance):
        if quantity not in LIMITS:
            raise ValueError('Only current_a and separate voltage_v are supported')
        tolerance = number(tolerance, 'Panel tolerance')
        if tolerance <= 0:
            raise ValueError('Panel tolerance must be positive')
        low, high = LIMITS[quantity]
        samples = tuple((raw_word(p[0]), number(p[1], quantity)) for p in points)
        if any(not low <= y <= high for _, y in samples):
            raise ValueError(f'{quantity} panel observations must be within {low}..{high}')
        grouped = {}
        for x, y in samples:
            grouped.setdefault(x, []).append(y)
        if len(grouped) < 3:
            raise ValueError(f'{quantity} needs at least three distinct raw settings')
        means = sorted((x, fmean(ys)) for x, ys in grouped.items())
        if any(b[1] <= a[1] for a, b in zip(means, means[1:])):
            raise ValueError(f'{quantity} is flat/decreasing; inspect clamping or panel readings')
        # Equal weight per raw setting; repeated samples still contribute to residual checks.
        mx, my = fmean(x for x, _ in means), fmean(y for _, y in means)
        slope = sum((x - mx) * (y - my) for x, y in means) / sum((x - mx)**2 for x, _ in means)
        intercept = my - slope * mx
        errors = [abs(slope * x + intercept - y) for x, y in samples]
        max_error = max(errors)
        if max_error > tolerance + 1e-9:
            raise ValueError(f'{quantity} linear-fit error {max_error:g} exceeds tolerance {tolerance:g}')
        if slope / 2 > tolerance:
            raise ValueError(f'{quantity} raw-word resolution exceeds the panel tolerance')
        return cls(quantity, samples, tolerance, slope, intercept, max_error,
                   math.sqrt(fmean(e * e for e in errors)))

    @property
    def raw_range(self):
        return min(x for x, _ in self.points), max(x for x, _ in self.points)

    @property
    def panel_range(self):
        lo, hi = self.raw_range
        return (max(LIMITS[self.quantity][0], min(y for _, y in self.points), self.slope * lo + self.intercept),
                min(LIMITS[self.quantity][1], max(y for _, y in self.points), self.slope * hi + self.intercept))

    def encode(self, target):
        target = number(target, self.quantity)
        low, high = self.panel_range
        if not low <= target <= high:
            raise ValueError(f'{self.quantity} must be in the measured interval {low:g}..{high:g}; no extrapolation')
        # Positive values: deterministic nearest word with half rounded upward.
        word = math.floor((target - self.intercept) / self.slope + 0.5)
        raw_word(word)
        if not self.raw_range[0] <= word <= self.raw_range[1]:
            raise ValueError('Rounded command lies outside the measured raw interval')
        predicted = self.slope * word + self.intercept
        if abs(predicted - target) > self.tolerance + 1e-9:
            raise ValueError('Quantized command exceeds panel tolerance')
        return word

    def summary(self):
        return {'slope': self.slope, 'intercept': self.intercept,
                'equation': 'panel = slope * raw + intercept',
                'raw_range': list(self.raw_range), 'panel_range': list(self.panel_range),
                'max_error': self.max_error, 'rms_error': self.rms_error,
                'tolerance': self.tolerance, 'sample_count': len(self.points)}


@dataclass(frozen=True)
class SetpointCalibration:
    setup_id: str
    mode: str
    current: LinearAxis
    voltage: LinearAxis
    fingerprint: str

    @classmethod
    def from_dict(cls, data):
        if not isinstance(data, dict) or data.get('schema_version') != 1:
            raise ValueError('Unsupported setpoint calibration schema')
        if data.get('kind') != 'panel_setpoint_affine' or data.get('n08') != 'cre' or data.get('n11') != 'on':
            raise ValueError('Calibration requires panel setpoints with N08=Cre and N11=ON')
        setup_id = data.get('setup_id')
        if not isinstance(setup_id, str) or not setup_id.strip():
            raise ValueError('Calibration needs a nonempty machine/recipe setup_id')
        mode = data.get('mode')
        if mode not in MODES:
            raise ValueError('Calibration mode must be dc, pulse or intermittent; JOB is unsupported')
        try:
            axes = [LinearAxis.fit(q, data[q]['points'], data[q]['tolerance']) for q in LIMITS]
        except (KeyError, TypeError, IndexError) as exc:
            raise ValueError('Calibration needs measured raw/panel pairs and tolerances for both channels') from exc
        canonical = json.dumps(data, sort_keys=True, allow_nan=False).encode()
        return cls(setup_id, mode, *axes, hashlib.sha256(canonical).hexdigest())

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text(encoding='utf-8')))

    def require_context(self, setup_id, mode, n08, n11):
        if (setup_id, mode, n08, n11) != (self.setup_id, MODES[self.mode], 'cre', 'on'):
            raise ValueError('Calibration does not match the machine/recipe setup ID, mode or N08/N11 settings')

    def convert(self, command, value):
        if command == 'amps':
            return 'raw2', self.current.encode(value)
        if command == 'volts':
            return 'raw3', self.voltage.encode(value)
        if command == 'set':
            return 'pair', (self.current.encode(value[0]), self.voltage.encode(value[1]))
        raise ValueError('Unknown calibrated setpoint command')

    def summary(self):
        return {'setup_id': self.setup_id, 'mode': self.mode, 'n08': 'cre', 'n11': 'on',
                'sha256': self.fingerprint, 'current_a': self.current.summary(),
                'voltage_v': self.voltage.summary(), 'physical_output_calibration': False}


def fit_panel_log(events, *, setup_id, mode, current_at_raw3, voltage_at_raw2,
                  current_tolerance, voltage_tolerance, min_settle_seconds=1.0):
    """Fit two independent sweeps from v9/v10 operator panel samples, not feedback."""
    if mode not in MODES:
        raise ValueError('Select dc, pulse or intermittent')
    raw_word(current_at_raw3)
    raw_word(voltage_at_raw2)
    settle = number(min_settle_seconds, 'Minimum settling time')
    if settle <= 0:
        raise ValueError('Minimum settling time must be positive')
    current_rows, voltage_rows = [], []
    for event in events:
        if event.get('event') != 'panel_sample':
            continue
        words = event.get('command_words')
        if not isinstance(words, list) or len(words) != 4:
            raise ValueError('Panel sample lacks a complete command-register echo')
        for word in words:
            raw_word(word)
        if (event.get('source') != 'operator_panel_reading' or event.get('E01') != 0 or
                event.get('mode') != MODES[mode] or words[0] != ((MODES[mode] << 2) | 2) or
                event.get('n08') != 'cre' or event.get('n11') != 'on' or
                event.get('left_unit') != 'A' or event.get('right_unit') != 'V'):
            raise ValueError('All samples must match the selected mode, Cre/ON, and Ready-only panel provenance')
        if event.get('setup_id') not in (None, setup_id):
            raise ValueError('Panel sample belongs to another machine/recipe setup')
        if words[3] != current_at_raw3 and words[2] != voltage_at_raw2:
            continue
        elapsed = number(event.get('seconds_since_setpoint_verification'), 'Time after setpoint echo')
        if elapsed < settle:
            raise ValueError('Panel sample was recorded before the selected settling interval')
        left = number(event.get('panel_left'), 'Panel current')
        right = number(event.get('panel_right'), 'Panel voltage')
        if words[3] == current_at_raw3:
            current_rows.append((words[2], left, right))
        if words[2] == voltage_at_raw2:
            voltage_rows.append((words[3], right, left))
    current = LinearAxis.fit('current_a', [(x, y) for x, y, _ in current_rows], current_tolerance)
    voltage = LinearAxis.fit('voltage_v', [(x, y) for x, y, _ in voltage_rows], voltage_tolerance)
    for rows, tolerance in ((current_rows, voltage.tolerance), (voltage_rows, current.tolerance)):
        if max(other for _, _, other in rows) - min(other for _, _, other in rows) > 2 * tolerance + 1e-9:
            raise ValueError('The held channel changed during the other sweep; independent linearization is unsupported')
    profile = {'schema_version': 1, 'kind': 'panel_setpoint_affine', 'setup_id': setup_id,
               'mode': mode, 'n08': 'cre', 'n11': 'on', 'physical_output_calibration': False,
               'measurement': {'current_at_raw3': current_at_raw3, 'voltage_at_raw2': voltage_at_raw2,
                               'min_settle_seconds': settle, 'source': 'operator_panel_reading'}}
    for axis in (current, voltage):
        profile[axis.quantity] = {'points': [list(p) for p in axis.points], 'tolerance': axis.tolerance,
                                  'fit_report': axis.summary()}
    SetpointCalibration.from_dict(profile)
    return profile
