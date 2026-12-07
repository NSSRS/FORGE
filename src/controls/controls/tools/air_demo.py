"""Operator-selected APG35F demonstration geometry, separate from APW503."""
from robot_description.tool_profiles import get_demo_settings


def seam_xy():
    """Freeze this session's air-tool target without changing measured calibration."""
    settings = get_demo_settings("apg35f_air")
    if settings is None:
        raise ValueError("APG35F requires its separately defined demonstration seam")
    return settings.seam_xy_m
