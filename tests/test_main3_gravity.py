"""Actual MuJoCo static-load envelope, without motor owners or commands."""
import source_paths
import json
from pathlib import Path
import unittest
import numpy as np
from controls.controller.weld_plan import Settings, WeldGeometry
from controls.controller.limits import reduced_dynamics
from motors.arm_calibration import CalibrationMap


class WallGravityTests(unittest.TestCase):
    def test_envelope_bounds_rotations_and_restores_model(self):
        root = Path(__file__).resolve().parents[1]
        mapping = CalibrationMap(json.loads((root / "src/robot_description/config/arm_calibration_measured.json").read_text()))
        geometry = WeldGeometry(mapping, enforce_spatial_clearance=False)
        raw = list(mapping.simulation_pose().values())
        original = geometry.model.opt.gravity.copy()
        mass, baseline = reduced_dynamics(geometry, raw, pose_check=geometry._set_pose)
        geometry.wall_gravity_envelope = True
        envelope_mass, envelope = reduced_dynamics(geometry, raw, pose_check=geometry._set_pose)
        np.testing.assert_allclose(envelope_mass, mass)
        np.testing.assert_allclose(geometry.model.opt.gravity, original)
        self.assertTrue(np.all(envelope + 1e-8 >= abs(baseline)))
        geometry.wall_gravity_envelope = False
        for direction in ((1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 2, -3), (-2, 3, 1)):
            gravity = np.array(direction, float)
            geometry.model.opt.gravity[:] = gravity / np.linalg.norm(gravity) * np.linalg.norm(original)
            _, bias = reduced_dynamics(geometry, raw, pose_check=geometry._set_pose)
            self.assertTrue(np.all(abs(bias) <= envelope + 1e-8), (bias, envelope))
        geometry.model.opt.gravity[:] = original
        _, restored = reduced_dynamics(geometry, raw, pose_check=geometry._set_pose)
        np.testing.assert_allclose(restored, baseline)

    def test_default_is_unchanged_and_switch_is_typed(self):
        self.assertFalse(Settings().wall_gravity_envelope)
        with self.assertRaises(ValueError):
            Settings(wall_gravity_envelope=1)


if __name__ == "__main__":
    unittest.main()
