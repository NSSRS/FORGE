"""Explicit supported retreat from the December 18 A2 resting CW stop.

Raw feedback and the saved map stay unchanged. Only this stop pair may overlap
during a bounded, monotone inward move; normal checks apply at the handoff.
"""
from dataclasses import dataclass

import numpy as np

from .endpoint_recovery import ALLOWANCE_DEG, SPEED_DEG_S, ACCEL_DEG_S2, retreat_path


# Two disabled eight-sample windows at the operator-identified CW stop, repeated
# in the independent A2 retake. The operator confirmed resting contact Dec 18.
CW_RAW_DEG = -143.80772052165088
NORMAL_LOWER_DEG = -141.73134301396698
BACKOFF_RAW_DEG = NORMAL_LOWER_DEG + 2.0
STOP_PAIR = ('collision_411', 'collision_463')
# The recorded resting pose gives 1.274640 mm modeled mesh overlap. This bounded
# model allowance is not a physical penetration or a general collision margin.
MAX_OVERLAP_MM = 1.5


@dataclass(frozen=True)
class A2RestRetreat:
    start: tuple
    mapping_fingerprint: str

    joint = 2
    axis = 1
    inward_sign = 1.0
    stop_pair = STOP_PAIR
    max_overlap_mm = MAX_OVERLAP_MM

    def __post_init__(self):
        q = np.asarray(self.start, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('A2 retreat requires six finite start readings')
        if not CW_RAW_DEG - ALLOWANCE_DEG <= q[1] < BACKOFF_RAW_DEG:
            raise ValueError('A2 start exceeds the recorded resting-stop envelope')
        if not isinstance(self.mapping_fingerprint, str) or not self.mapping_fingerprint:
            raise ValueError('A2 retreat requires a mapping fingerprint')
        object.__setattr__(self, 'start', tuple(float(x) for x in q))

    def progress(self, raw):
        return float(raw[1])

    @property
    def goal(self):
        q = np.array(self.start)
        q[1] = BACKOFF_RAW_DEG
        return q

    def document(self):
        return dict(version=1, joint=2, policy='mounted-a2-rest-20261218',
                    start_raw_deg=list(self.start), mapping_fingerprint=self.mapping_fingerprint)

    @classmethod
    def from_document(cls, document):
        if (document.get('version') != 1 or document.get('joint') != 2
                or document.get('policy') != 'mounted-a2-rest-20261218'):
            raise ValueError('Unsupported A2 resting-stop policy')
        return cls(tuple(document['start_raw_deg']), document['mapping_fingerprint'])

    def check_mapping(self, mapping):
        mapping.require_current_a4()
        row = mapping.joints['2']
        if (mapping.fingerprint != self.mapping_fingerprint or row['model_per_raw'] != -1.
                or abs(row['model_intercept_deg'] + 55.88724205982144) > 1e-9
                or not np.allclose(mapping.raw_limits(2), [NORMAL_LOWER_DEG, -3.1146209030391745], rtol=0, atol=1e-9)
                or list(STOP_PAIR) not in mapping.document.get('adjacent_stop_pairs', [])):
            raise ValueError('A2 retreat belongs to a different or unreviewed calibration')

    def check_raw(self, raw, *, command=False):
        q = np.asarray(raw, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('A2 retreat requires six finite positions')
        tolerance = 1e-8 if command else ALLOWANCE_DEG
        other = [0, 2, 3, 4, 5]
        if np.max(abs(q[other] - np.asarray(self.start)[other])) > tolerance:
            raise ValueError('Other joints must hold their checked positions during A2 retreat')
        low = max(CW_RAW_DEG - ALLOWANCE_DEG, self.start[1] - (0 if command else ALLOWANCE_DEG))
        high = BACKOFF_RAW_DEG + (0 if command else ALLOWANCE_DEG)
        if not low - 1e-9 <= q[1] <= high + 1e-9:
            raise ValueError('A2 exceeds the fixed inward-recovery envelope')
        return q

    def check_path(self, path):
        if (path.interpolation != 'pchip' or np.max(abs(path.positions[0] - self.start)) > 1e-8
                or np.max(abs(path.positions[-1] - self.goal)) > 1e-8
                or np.any(np.diff(path.positions[:, 1]) < -1e-10)):
            raise ValueError('A2 retreat must move inward to the fixed backoff')
        for raw in path.positions:
            self.check_raw(raw, command=True)
        speed, acceleration = path.peaks()
        if np.max(speed) > SPEED_DEG_S + 1e-8 or np.max(acceleration) >= ACCEL_DEG_S2:
            raise ValueError('A2 retreat exceeds 1 deg/s or the 5 deg/s² acceleration budget')


def prepare_shoulder_retreat(geometry, raw, settings, original):
    """Fail closed for any deeper, worsening, or additional stop contact."""
    if geometry.enforce_spatial_clearance:
        raise ValueError('A2 resting retreat requires the supported hardware spatial policy')
    policy = A2RestRetreat(tuple(raw), geometry.mapping.fingerprint)
    policy.check_mapping(geometry.mapping)
    path = retreat_path(policy, speed=settings.max_speed_deg_s, acceleration=settings.max_accel_deg_s2)
    previous = -float('inf')
    samples = []
    for q2 in np.linspace(raw[1], BACKOFF_RAW_DEG,
                          max(2, int(np.ceil((BACKOFF_RAW_DEG - raw[1]) / .02)) + 1)):
        q = np.array(raw, dtype=float)
        q[1] = q2
        clearance = geometry.check_endpoint(q, policy.document())
        if clearance < previous - 1e-6:
            raise ValueError('A2 stop contact deepens on the inward path')
        previous = clearance
        samples.append(dict(a2_raw_deg=float(q2), signed_clearance_mm=clearance))
    geometry.check(policy.goal, clearance_mm=2.0)
    return dict(policy=policy.document(), path=path.document(),
                speed_deg_s=min(SPEED_DEG_S, settings.max_speed_deg_s),
                acceleration_deg_s2=min(ACCEL_DEG_S2, settings.max_accel_deg_s2),
                separation_samples=samples, hardware_qualified=False,
                initial_rejection=str(original))
