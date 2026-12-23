"""Output-torque budgets for the EC-A4310-P2-36 low-speed wall trial.

The speed-mode wire protocol accepts phase current, not Nm. Interpolate the
manufacturer's 24 V stall measurements and round DOWN to wire resolution.
This is an estimated low-speed envelope, not calibrated shaft-torque feedback.
Source: ENCOS V3.10, printed page 6 (EC-A4310-P2-36 stall table):
https://teika-machine.co.jp/wp-content/uploads/2025/11/ENCOS%E5%85%B3%E8%8A%82%E6%A8%A1%E7%BB%84%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C-V3.10.pdf
"""

from dataclasses import dataclass
import math

from .current_limits import current_trip_a, resolve_current_limits

MOTOR_MODEL = "EC-A4310-P2-36"
CONVERSION_MODEL = "encos_ec_a4310_p2_36_v3_10_24v_stall"
MIN_TORQUE_NM, MAX_TORQUE_NM = 12.0, 20.0
# (output Nm, phase A); only the measured range needed for budgets and trips.
STALL_CURVE = (
    (.8, .84), (2.7, 1.51), (3.1, 2.45), (4.4, 3.04),
    (5.4, 3.48), (6.9, 4.03), (7.8, 4.55), (8.8, 5.32),
    (9.4, 5.72), (10.7, 5.88), (11.6, 6.59), (12., 6.63),
    (13., 7.18), (14.2, 8.23), (15.7, 8.73), (16.2, 9.39),
    (17.3, 9.74), (18.5, 10.43), (19.6, 11.27), (20.8, 12.66),
    (21.9, 13.18), (23.3, 13.4), (24.3, 13.91), (25.6, 14.35),
    (26.3, 15.04),
)


def _interpolate(value, pairs):
    for (x0, y0), (x1, y1) in zip(pairs, pairs[1:]):
        if x0 <= value <= x1:
            return y0 + (value - x0) * (y1 - y0) / (x1 - x0)
    raise ValueError("Torque conversion outside measured range")


def _torque(value):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not MIN_TORQUE_NM <= value <= MAX_TORQUE_NM):
        raise ValueError("Wheel torque limit must be finite and between 12 and 20 Nm")
    return float(value)


def torque_to_current_a(torque_nm):
    amps = _interpolate(_torque(torque_nm), STALL_CURVE)
    return math.floor(amps * 10 + 1e-9) / 10


def estimated_torque_nm(current_a):
    """Signed current-derived estimate; unknown outside the measured curve."""
    if current_a is None or not math.isfinite(current_a):
        return None
    if current_a == 0:
        return 0.
    try:
        value = _interpolate(abs(current_a), tuple((a, t) for t, a in STALL_CURVE))
    except ValueError:
        return None
    return math.copysign(value, current_a)


@dataclass(frozen=True)
class DriveLimits:
    current_a: dict
    torque_nm: dict | None = None

    def estimated_feedback_nm(self, snapshot):
        if self.torque_nm is None or snapshot is None:
            return None
        return {row["motor_id"]: estimated_torque_nm(row.get("current_a"))
                for row in snapshot.get("motors", []) if row["motor_id"] in self.torque_nm}

    def metadata(self, *, electrical=True):
        values = dict(limit_units="current_a" if self.torque_nm is None else "torque_nm")
        if self.torque_nm is not None:
            values.update(
                motor_model=MOTOR_MODEL, torque_conversion=CONVERSION_MODEL,
                torque_limits_nm=dict(self.torque_nm),
                effective_torque_limits_nm={i: estimated_torque_nm(a) for i, a in self.current_a.items()},
                estimated_feedback_trip_nm={i: estimated_torque_nm(current_trip_a(a)) for i, a in self.current_a.items()},
                torque_calibrated=False)
        if electrical:
            values.update(current_limits_a=dict(self.current_a),
                          current_trips_a={i: current_trip_a(a) for i, a in self.current_a.items()})
        return values


def resolve_drive_limits(motor_ids, parameters):
    units = parameters.get("limit_units", "current_a")
    if units == "current_a":
        if any(k in parameters for k in ("max_torque_nm", "torque_limit_motor_ids", "torque_limits_nm")):
            raise ValueError("Nm parameters require limit_units: torque_nm")
        return DriveLimits(resolve_current_limits(
            motor_ids, parameters["max_current_a"],
            parameters.get("current_limit_motor_ids"), parameters.get("current_limits_a")))
    if units != "torque_nm":
        raise ValueError("limit_units must be torque_nm or legacy current_a")
    if any(k in parameters for k in ("max_current_a", "current_limit_motor_ids", "current_limits_a")):
        raise ValueError("Do not mix Nm settings with legacy current settings")
    if parameters.get("motor_model") != MOTOR_MODEL:
        raise ValueError("Torque conversion requires confirmed EC-A4310-P2-36 motors")
    speed = parameters.get("max_velocity_rpm", 5.)
    if not math.isfinite(speed) or not 0 < speed <= 5:
        raise ValueError("The wall torque conversion is limited to at most 5 output RPM")
    maximum = _torque(parameters.get("max_torque_nm", MIN_TORQUE_NM))
    ids = tuple(motor_ids)
    limit_ids = parameters.get("torque_limit_motor_ids")
    values = parameters.get("torque_limits_nm")
    if limit_ids is None and values is None:
        limit_ids, values = ids, [maximum] * len(ids)
    if (limit_ids is None or values is None or len(limit_ids) != len(ids) or len(values) != len(ids)
            or any(type(i) is not int for i in limit_ids) or set(limit_ids) != set(ids)):
        raise ValueError("Torque limit IDs must cover every configured motor exactly once")
    torques = dict(zip(limit_ids, map(_torque, values)))
    if any(t > maximum for t in torques.values()):
        raise ValueError("Per-wheel torque exceeds max_torque_nm")
    currents = resolve_current_limits(ids, torque_to_current_a(maximum), ids,
                                      [torque_to_current_a(torques[i]) for i in ids])
    return DriveLimits(currents, {i: torques[i] for i in ids})
