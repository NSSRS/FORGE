"""Compatibility entry point for the original motor 1 bench controller."""
from motors.encos_governor import SingleMotorGovernor


class Motor1Governor(SingleMotorGovernor):
    MAX_RPM = SingleMotorGovernor.BASE_RPM
    SPEED_WARNING_RPM = MAX_RPM * (1. + SingleMotorGovernor.SPEED_MARGIN)

    def __init__(self):
        super().__init__(1)
