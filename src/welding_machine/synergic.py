"""Measured Dec 25 DC/Cre/OFF panel mapping, not physical output calibration."""

from dataclasses import dataclass
import math

SETUP_ID = 'evo500hpr-dc-synergic-setup1'
RAW_PER_AMP = 119.23655237495701
RAW_PER_PERCENT = 1092.25


def bounded(value, name, low, high):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not low <= value <= high):
        raise ValueError(f'{name} must be finite and within {low}..{high}')
    return value


@dataclass(frozen=True)
class SynergicSetpoints:
    amps: float
    trim_percent: float
    setup_id: str = SETUP_ID

    def __post_init__(self):
        if self.setup_id != SETUP_ID:
            raise ValueError('No measured mapping for this setup ID')
        bounded(self.amps, 'Current (A)', 30, 500)
        bounded(self.trim_percent, 'Signed correction (%)', -30, 30)

    @property
    def words(self):
        return (math.floor(self.amps * RAW_PER_AMP + 0.5),
                math.floor((self.trim_percent + 30) * RAW_PER_PERCENT + 0.5))

    def summary(self):
        return {'setup_id': self.setup_id, 'mode': 'dc', 'n08': 'cre', 'n11': 'off',
                'requested_current_a': self.amps, 'requested_trim_percent': self.trim_percent,
                'raw_r2_r3': list(self.words), 'panel_mapping_only': True,
                'physical_output_calibrated': False,
                'source': 'measurements/2026-12-25-panel-coefficients.json'}
