"""Offline diagnostics for one-motor ENCOS bench JSON. No driver or live I/O."""
from itertools import groupby
import math

import numpy as np


def _observations(samples, field, value):
    """Keep one value per PDO timestamp, even when Python sees the same reply twice."""
    rows = []
    for sample in samples:
        motor = sample['telemetry']['motors'][0]
        stamp, reading = motor[field + '_observed_s'], motor[value]
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (stamp, reading)):
            raise ValueError(f'Invalid {field} observation')
        if rows and stamp <= rows[-1][0]:
            if rows[-1] != (stamp, reading):
                raise ValueError(f'Inconsistent {field} timestamp')
            continue
        rows.append((stamp, reading))
    if len(rows) < 30 or rows[-1][0] - rows[0][0] < .65:
        raise ValueError(f'Insufficient distinct {field} observations')
    t, x = np.asarray(rows).T
    return t - t[0], x


def _spectrum(t, values):
    """Estimate a dominant line above 3 Hz, rejecting gaps and nonuniform clocks."""
    step = np.median(np.diff(t))
    if not .001 <= step <= .05:
        raise ValueError('Unsupported sampling interval')
    tick = np.rint(t / step).astype(int)
    # Refit period across the record. Leave occasional missed ticks at zero
    # weight rather than closing up time or interpolating through the gaps.
    step, offset = np.polyfit(tick, t, 1)
    if (np.max(np.abs(t - (offset + tick * step))) > .2 * step
            or np.min(np.diff(tick)) < 1 or np.max(np.diff(tick)) > 2
            or len(t) < .94 * (1 + tick[-1])):
        raise ValueError('Unreliable cadence for frequency analysis')
    grid = np.zeros(tick[-1] + 1)
    grid[tick] = values - np.mean(values)
    hz = 1. / step
    n = max(16384, len(grid))
    bins = np.fft.rfftfreq(n, step)
    power = abs(np.fft.rfft(grid * np.hanning(len(grid)), n)) ** 2
    power[bins < 3.] = 0.
    if np.ptp(values) < 1e-8 or power.sum() == 0.:
        return float(hz), None
    peak = bins[power.argmax()]
    # A sinusoid must explain a meaningful fraction of the variation. Avoid
    # assigning an order to a flat trace or the largest noise bin.
    basis = np.column_stack([np.cos(2*np.pi*peak*t), np.sin(2*np.pi*peak*t)])
    y = values - np.mean(values)
    residual = y - basis @ np.linalg.lstsq(basis, y, rcond=None)[0]
    return float(hz), float(peak) if residual @ residual < .8 * (y @ y) else None


def steady_window(leg):
    """Use the longest constant, nonzero command with 200 ms trimmed at each end."""
    longest = max((list(g) for v, g in groupby(leg, key=lambda s: s['target_rpm']) if v),
                  key=lambda seq: seq[-1]['leg_elapsed_s'] - seq[0]['leg_elapsed_s'], default=[])
    if not longest or longest[-1]['leg_elapsed_s'] - longest[0]['leg_elapsed_s'] < 1.1:
        return None
    window = [s for s in longest if longest[0]['leg_elapsed_s'] + .2 <= s['leg_elapsed_s']
              <= longest[-1]['leg_elapsed_s'] - .2]
    pt, pos = _observations(window, 'position', 'position_deg')
    vt, speed = _observations(window, 'velocity', 'velocity_rpm')
    it, current = _observations(window, 'electrical', 'current_a')
    slope, intercept = np.polyfit(pt, pos, 1)
    rpm = float(slope / 6)
    vhz, vf = _spectrum(vt, speed)
    ihz, cf = _spectrum(it, current)
    folded = abs(math.remainder(cf, vhz)) if cf is not None else None
    return dict(start_s=window[0]['leg_elapsed_s'], end_s=window[-1]['leg_elapsed_s'],
                command_rpm=window[0]['target_rpm'], encoder_fit_rpm=rpm,
                position_residual_std_deg=float(np.std(pos - slope * pt - intercept)),
                velocity_range_rpm=[float(min(speed)), float(max(speed))],
                velocity_updates_hz=vhz, electrical_updates_hz=ihz,
                velocity_peak_hz=vf, current_peak_hz=cf, current_folded_into_velocity_hz=folded,
                current_cycles_per_rev=cf * 60 / abs(rpm) if cf and abs(rpm) > .1 else None)


def analyze(report):
    """Separate what was requested, reported and sustained. Never infer a motion pass."""
    if (report['schema'] != 'forge.encos_bench' or report['simulated']
            or len(report['motor_ids']) != 1 or len(report['motor_slots']) != 1):
        raise ValueError('Expected an isolated physical bench report')
    mid, slot = report['motor_ids'][0], report['motor_slots'][0]
    samples = report['samples']
    if not math.isfinite(report['target_rpm']) or report['target_rpm'] <= 0:
        raise ValueError('Expected a positive speed target')
    for telemetry in [s['telemetry'] for s in samples] + [report['last_telemetry']]:
        if telemetry['simulated'] or [(m['motor_id'], m['slot']) for m in telemetry['motors']] != [(mid, slot)]:
            raise ValueError('Mixed simulation, ID or slot in telemetry')
    legs = {}
    for name in ('positive', 'negative'):
        leg = [s for s in samples if s['stage'] == name]
        if not leg:
            continue
        cuts = []
        previous_time = -1.
        for s in leg:
            if not (math.isfinite(s['target_rpm']) and math.isfinite(s['leg_elapsed_s'])
                    and s['leg_elapsed_s'] > previous_time):
                raise ValueError('Invalid command or non-increasing leg clock')
            previous_time = s['leg_elapsed_s']
            c = s['controller']
            if c['reduced']:
                cuts.append(dict(at_s=s['leg_elapsed_s'], reason=c['warning'], cap_rpm=c['cap_rpm'],
                                 observed_rpm=c['reported_rpm']))
        legs[name] = dict(peak_command_rpm=max(abs(s['target_rpm']) for s in leg),
                          last_command_rpm=leg[-1]['target_rpm'], cuts=cuts, steady=steady_window(leg))
    last = report['last_telemetry']
    return dict(motor_id=mid, slot=slot, requested_rpm=report['target_rpm'],
                trip_rpm=report['speed_trip_rpm'], driver_fault=last['fault'],
                final_feedback_rpm=last['motors'][0]['velocity_rpm'],
                failed_exchanges=last['failed_exchanges'], owner_closed=report['owner_closed'], legs=legs)
