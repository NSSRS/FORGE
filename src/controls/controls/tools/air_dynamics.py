"""Allocate the existing coupled acceleration reserve to an APG35F weld path.

The torque envelope and its half-reserve margin are unchanged. Only the shape
of the six-axis acceleration box follows this path instead of motor rated-speed
ratios. These CAD estimates remain unqualified for physical load dynamics.
"""

import numpy as np

from robot_description.tool_profiles import profile_document
from .context import current_tool_id


def allocate_weld_acceleration(dynamics, peak_acceleration_deg_s2, *, enabled=True):
    """Keep legacy/preparation results exact; specialize only air weld timing."""
    if current_tool_id() != "apg35f_air" or not enabled:
        return dynamics
    policy = profile_document("apg35f_air").get("dynamics_policy", {})
    if (policy.get("weld_acceleration_allocation") != "path_proportional"
            or policy.get("minimum_requested_acceleration_deg_s2") != 1.0
            or policy.get("acceleration_torque_reserve_fraction") != 0.5):
        raise ValueError("APG35F requires its documented coupled acceleration allocation")
    if dynamics.get("commissioning_acceleration_deg_s2") is not None:
        raise ValueError("APG35F path allocation applies only to weld acceleration")
    peak = np.asarray(peak_acceleration_deg_s2, dtype=float)
    mass = np.asarray(dynamics["reduced_mass_absolute_envelope"], dtype=float)
    budget = np.asarray(dynamics["torque_budget_nm"], dtype=float)
    bias = np.asarray(dynamics["max_static_torque_nm"], dtype=float)
    old = np.asarray(dynamics["raw_model_acceleration_deg_s2"], dtype=float)
    if (peak.shape != (6,) or mass.shape != (6, 6)
            or budget.shape != (6,) or bias.shape != (6,) or old.shape != (6,)
            or not all(np.isfinite(x).all() for x in (peak, mass, budget, bias, old))
            or np.any(peak < 0) or np.any(mass < 0) or np.any(bias < 0)
            or np.any(budget <= 0) or np.any(old <= 0)):
        raise ValueError("Six finite raw-shaft acceleration and coupled inertia axes required")
    reserve = budget - bias
    # A positive allocation floor leaves zero/tiny-motion axes a finite command
    # shaping bound. Its demand is included in every coupled inequality.
    weights = np.maximum(peak, 1.0)
    weighted_demand = mass @ np.radians(weights)
    if np.any(reserve <= 0) or np.any(weighted_demand <= 0):
        raise ValueError("Positive coupled torque reserve and inertia are required")
    fractions = 0.5 * reserve / weighted_demand
    factor = float(np.min(fractions))
    caps = weights * factor
    demand = mass @ np.radians(caps)
    if (not np.isfinite(caps).all() or np.any(caps <= 0)
            or np.any(demand > 0.5 * reserve + 1e-10)):
        raise ValueError("APG35F acceleration allocation exceeds the coupled torque reserve")
    result = dict(dynamics)
    result["raw_acceleration_deg_s2"] = caps.tolist()
    result["raw_model_acceleration_deg_s2"] = caps.tolist()
    result["air_weld_acceleration_allocation"] = dict(
        schema="forge.air_weld_acceleration_allocation", version=1,
        policy="path_proportional", requested_peak_deg_s2=peak.tolist(),
        minimum_requested_acceleration_deg_s2=1.0,
        allocation_weights_deg_s2=weights.tolist(), common_scale=factor,
        original_speed_weighted_acceleration_deg_s2=old.tolist(),
        acceleration_torque_reserve_fraction=0.5,
        coupled_acceleration_demand_nm=demand.tolist(),
        available_acceleration_torque_nm=(0.5 * reserve).tolist(),
        limiting_torque_axis=int(np.argmin(fractions)) + 1,
        hardware_qualified=False,
    )
    return result
