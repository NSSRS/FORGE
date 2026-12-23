"""Resolve ID-bound phase-current ceilings before opening an ENCOS owner.

These are electrical command budgets, not calibrated output-torque limits.
The scalar ceiling must be selected for the installed hardware and duty.
"""

import math


def current_trip_a(cap):
    """Match the ordinary native driver's feedback threshold."""
    return cap + max(0.5, cap * 0.25)


def resolve_current_limits(motor_ids, ceiling, limit_ids=None, limits=None):
    ids = tuple(motor_ids)
    if (not ids or any(type(i) is not int or not 1 <= i < 0x7ff for i in ids)
            or len(set(ids)) != len(ids)):
        raise ValueError("Current limits require unique integer motor IDs")

    def amps(value):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not 0.1 <= value <= 409.5):
            raise ValueError("Current limit must be finite and within the protocol's 0.1-409.5 A range")
        # Mode 2 encodes deciamps. Reject hidden upward rounding.
        if not math.isclose(value * 10, round(value * 10), abs_tol=1e-7, rel_tol=0):
            raise ValueError("Current limits must use 0.1 A increments")
        return float(value)

    ceiling = amps(ceiling)
    if limit_ids is None and limits is None:
        return {i: ceiling for i in ids}
    if limit_ids is None or limits is None:
        raise ValueError("Specify both current_limit_motor_ids and current_limits_a")
    if (len(limit_ids) != len(ids) or len(limits) != len(ids)
            or any(type(i) is not int for i in limit_ids)
            or set(limit_ids) != set(ids)):
        raise ValueError("Current limit IDs must cover every configured motor exactly once")
    result = dict(zip(limit_ids, map(amps, limits)))
    if any(value > ceiling for value in result.values()):
        raise ValueError("Per-motor current exceeds max_current_a")
    return {i: result[i] for i in ids}
