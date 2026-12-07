"""Air-only allocation retains the existing coupled torque inequalities."""
import source_paths
from copy import deepcopy
import unittest
from unittest.mock import patch

import numpy as np
from controls.tools import air_dynamics

POLICY = {"dynamics_policy": {
    "weld_acceleration_allocation": "path_proportional",
    "minimum_requested_acceleration_deg_s2": 1.0,
    "acceleration_torque_reserve_fraction": 0.5,
}}


def dynamics():
    return dict(
        reduced_mass_absolute_envelope=(np.eye(6) * .1 + np.ones((6, 6)) * .01).tolist(),
        torque_budget_nm=[10, 6, 6, 1.75, 1.75, 1.75],
        max_static_torque_nm=[0, 1, 1, .1, .5, .1],
        raw_model_acceleration_deg_s2=[100] * 6,
        raw_acceleration_deg_s2=[100] * 6,
        commissioning_acceleration_deg_s2=None,
    )


class AirDynamicsTests(unittest.TestCase):
    def apply(self, data, peak):
        with patch.object(air_dynamics, "current_tool_id", return_value="apg35f_air"), \
                patch.object(air_dynamics, "profile_document", return_value=POLICY):
            return air_dynamics.allocate_weld_acceleration(data, peak)

    def test_water_and_nonweld_results_are_exactly_unchanged(self):
        original = dynamics()
        with patch.object(air_dynamics, "current_tool_id", return_value="apw503_water"), \
                patch.object(air_dynamics, "profile_document", side_effect=AssertionError("not read")):
            self.assertIs(air_dynamics.allocate_weld_acceleration(original, None), original)
        with patch.object(air_dynamics, "current_tool_id", return_value="apg35f_air"):
            self.assertIs(air_dynamics.allocate_weld_acceleration(original, None, enabled=False), original)

    def test_coupled_allocation_preserves_every_inequality_and_input(self):
        original = dynamics(); before = deepcopy(original)
        result = self.apply(original, [2500, 190, 400, 115, 218, 488])
        caps = np.asarray(result["raw_acceleration_deg_s2"])
        mass = np.asarray(original["reduced_mass_absolute_envelope"])
        reserve = np.asarray(original["torque_budget_nm"]) - original["max_static_torque_nm"]
        self.assertTrue(np.all(mass @ np.radians(caps) <= .5 * reserve + 1e-12))
        self.assertEqual(original, before)
        self.assertEqual(result["raw_model_acceleration_deg_s2"], caps.tolist())
        self.assertEqual(result["air_weld_acceleration_allocation"]["original_speed_weighted_acceleration_deg_s2"], [100] * 6)
        for field in ("torque_budget_nm", "max_static_torque_nm", "reduced_mass_absolute_envelope"):
            self.assertEqual(result[field], original[field])

    def test_zero_and_tiny_axes_get_a_positive_accounted_floor(self):
        result = self.apply(dynamics(), [1000, 0, 1e-15, .5, 5, 10])
        row = result["air_weld_acceleration_allocation"]
        self.assertEqual(row["allocation_weights_deg_s2"], [1000, 1, 1, 1, 5, 10])
        self.assertTrue(np.all(np.asarray(result["raw_acceleration_deg_s2"]) > 0))
        self.assertTrue(np.all(np.asarray(row["coupled_acceleration_demand_nm"]) <= np.asarray(row["available_acceleration_torque_nm"]) + 1e-12))

    def test_greater_inertia_or_bias_reduces_the_allowed_acceleration(self):
        peak = [2500, 190, 400, 115, 218, 488]
        base = dynamics(); nominal = self.apply(base, peak)
        heavier = deepcopy(base)
        heavier["reduced_mass_absolute_envelope"] = (2 * np.asarray(base["reduced_mass_absolute_envelope"])).tolist()
        doubled = self.apply(heavier, peak)
        np.testing.assert_allclose(doubled["raw_acceleration_deg_s2"], .5 * np.asarray(nominal["raw_acceleration_deg_s2"]))
        loaded = deepcopy(base)
        loaded["max_static_torque_nm"] = (np.asarray(base["torque_budget_nm"]) - .5 * (np.asarray(base["torque_budget_nm"]) - base["max_static_torque_nm"])).tolist()
        np.testing.assert_allclose(self.apply(loaded, peak)["raw_acceleration_deg_s2"], .5 * np.asarray(nominal["raw_acceleration_deg_s2"]))

    def test_invalid_axes_and_policy_do_not_allocate(self):
        for peak in ([1] * 5, [1, 1, 1, 1, 1, float("nan")], [-1] * 6):
            with self.subTest(peak=peak), self.assertRaises(ValueError):
                self.apply(dynamics(), peak)
        wrong = dynamics(); wrong["commissioning_acceleration_deg_s2"] = 30
        with self.assertRaisesRegex(ValueError, "only to weld"):
            self.apply(wrong, [1] * 6)
        with patch.object(air_dynamics, "current_tool_id", return_value="apg35f_air"), \
                patch.object(air_dynamics, "profile_document", return_value={}):
            with self.assertRaisesRegex(ValueError, "documented"):
                air_dynamics.allocate_weld_acceleration(dynamics(), [1] * 6)


if __name__ == "__main__":
    unittest.main()
