"""Measurements, physical units and automatic planning policy; no motor owners."""

import source_paths
import json
import math
from pathlib import Path
import unittest
import tempfile
from unittest.mock import patch
import numpy as np

from controls.controller.calibration import fit_alignment, derive_measured_configuration
from controls.controller.limits import WELD_RIG, arm_torque_trips, motor_constraints, trajectory_feasibility, joint_speed_policy
from controls.controller.weld_plan import JointPath, retime, smooth_level, initial_from_model
from motors.arm_calibration import CalibrationMap

ROOT = Path(__file__).resolve().parents[1]


class MeasuredAlignmentTests(unittest.TestCase):
    def test_two_endpoint_scale_is_reported_not_promoted(self):
        fit = fit_alignment([10, 20], [0, -10.2])
        self.assertEqual(fit["gain"], -1)
        self.assertAlmostEqual(fit["affine_comparison"]["gain"], -1.02)
        with self.assertRaisesRegex(ValueError, "three"):
            fit_alignment([10, 20], [0, -10.2], allow_scale=True)

    def test_single_anchor_only_determines_offset(self):
        fit = fit_alignment([173.183435], [0])
        self.assertEqual(fit["gain"], -1)
        self.assertEqual(fit["offset_deg"], 173.183435)
        self.assertIsNone(fit["affine_comparison"])

    def test_known_external_ratio_not_internal_motor_gearing(self):
        fit = fit_alignment([10, 20], [5, 0], known_ratio=2)
        self.assertEqual(fit["gain"], -0.5)
        self.assertEqual(fit["offset_deg"], 10)

    def test_generated_files_match_preserved_measurement_sources(self):
        def compare(expected, actual, location):
            # LAPACK versions differ at ~1e-14 in the diagnostic affine fit.
            # Keep metadata, hashes, structure and calibration flags exact;
            # tolerate only 1e-11 numerical roundoff.
            if isinstance(expected, dict):
                self.assertEqual(set(expected), set(actual), location)
                for key in expected:compare(expected[key], actual[key], f"{location}.{key}")
            elif isinstance(expected, list):
                self.assertEqual(len(expected), len(actual), location)
                for i, (left, right) in enumerate(zip(expected, actual)):
                    compare(left, right, f"{location}[{i}]")
            elif isinstance(expected, float):
                self.assertAlmostEqual(expected, actual, delta=1e-11, msg=location)
            else:
                self.assertEqual(expected, actual, location)
        mapping, pose, report = derive_measured_configuration(ROOT)
        for name, data in (
            ("arm_calibration_measured", mapping),
            ("arm_initial_measured", pose),
            ("arm_alignment_report", report),
        ):
            compare(json.loads((ROOT / f"src/robot_description/config/{name}.json").read_text()), data, name)
        self.assertFalse(mapping["production_qualified"])
        self.assertEqual([r["model_per_raw"] for r in mapping["joints"].values()], [-1] * 6)
        raw = initial_from_model(pose, CalibrationMap(mapping))
        self.assertAlmostEqual(raw[2], 149.39)
        self.assertFalse(report["initial"][2]["measured_initial"])
        self.assertTrue(report["initial"][2]["adjusted"])
        self.assertLessEqual(max(abs(v) for v in report["fit"]["2"]["residual_deg"]), 0.46)
        self.assertLessEqual(max(abs(v) for v in report["fit"]["3"]["residual_deg"]), 0.11)
        CalibrationMap(mapping).pose(dict(zip("123456", raw)))


class MotorConstraintTests(unittest.TestCase):
    def test_rated_speed_is_output_not_rotor_speed(self):
        limits = motor_constraints(ROOT, 10)
        self.assertEqual(
            [j["rated_output_deg_s"] for j in limits["joints"]], [600, 216, 216, 720, 720, 720]
        )
        self.assertEqual(
            [j["physical_design_deg_s"] for j in limits["joints"]], [300, 108, 108, 360, 360, 360]
        )
        self.assertEqual([j["deployment_deg_s"] for j in limits["joints"]], [10] * 6)
        self.assertEqual(limits["torque_fraction"], 1.25)
        self.assertEqual(limits["torque_trip_fraction"], 0.8)
        self.assertEqual([j["requested_torque_budget_nm"] for j in limits["joints"]],
                         [25, 15, 15, 4.375, 4.375, 4.375])
        self.assertEqual([j["torque_budget_nm"] for j in limits["joints"]],
                         [25, 15, 15, 4.375, 4.375, 4.375])
        self.assertFalse(limits["dynamics_qualified"])

    def test_default_welding_profile_delivers_125_percent_on_every_axis(self):
        rig = json.loads((ROOT / "src/robot_description/config" / WELD_RIG).read_text())
        for profile in ("debug", "weld"):
            limits = motor_constraints(ROOT, profile=profile, torque_trips_nm=arm_torque_trips(rig))
            for motor, row in zip(rig["motors"], limits["joints"]):
                with self.subTest(profile=profile, joint=row["joint"]):
                    self.assertEqual(row["torque_budget_nm"], 1.25 * row["rated_output_torque_nm"])
                    self.assertEqual(row["torque_budget_nm"], .8 * motor["torque_trip_nm"])
                    self.assertLess(motor["torque_trip_nm"], motor["ranges"]["tmax"])

    def test_weld_application_uses_same_default_trips_offline_and_on_hardware(self):
        from controls.hardware import weld_app

        class BeforeOwners(BaseException):
            pass

        for mode in ("--simulate", "--execute", "--audit", "--plan-only"):
            for profile, expected in ((None, (31.25, 18.75, 18.75, 5.46875, 5.46875, 5.46875)),
                                      ("arm_rig_a1_a6.json", (20, 12, 12, 3.5, 3.5, 3.5))):
                argv = [mode, "--arm", "--supported", "--profile", "weld"]
                if profile:
                    argv += ["--arm-profile", str(ROOT / "src/robot_description/config" / profile)]
                with self.subTest(mode=mode, profile=profile), \
                        patch.object(weld_app, "selected_tool_identity", return_value=None), \
                        patch.object(weld_app, "Settings", side_effect=BeforeOwners) as settings:
                    with self.assertRaises(BeforeOwners):
                        weld_app.main(argv)
                    self.assertEqual(settings.call_args.kwargs["torque_trips_nm"], expected)

    def test_selected_trip_margin_and_fraction_both_limit_planning(self):
        standard = json.loads((ROOT / "src/robot_description/config/arm_rig_a1_a6.json").read_text())
        trips = arm_torque_trips(standard)
        limits = motor_constraints(ROOT, profile="weld", torque_trips_nm=trips)
        np.testing.assert_allclose([j["torque_budget_nm"] for j in limits["joints"]],
                                   [16, 9.6, 9.6, 2.8, 2.8, 2.8])
        lower = motor_constraints(ROOT, torque_fraction=0.5)
        self.assertEqual([j["torque_budget_nm"] for j in lower["joints"]],
                         [10, 6, 6, 1.75, 1.75, 1.75])
        for fraction in (1.251, True, 0, math.nan, math.inf):
            with self.assertRaises(ValueError):
                motor_constraints(ROOT, torque_fraction=fraction)
        for invalid in (trips[:-1], [math.nan] * 6, [0] * 6, [True] * 6):
            with self.assertRaises(ValueError):
                motor_constraints(ROOT, torque_trips_nm=invalid)

    def test_no_rated_speed_can_raise_host_debug_ceiling(self):
        with self.assertRaises(ValueError):
            motor_constraints(ROOT, 100.01)
        self.assertEqual(motor_constraints(ROOT, 2)["joints"][0]["deployment_deg_s"], 2)

    def test_hundred_degree_request_removes_ten_degree_cap_but_preserves_motor_guards(self):
        for profile in ("debug", "weld"):
            with self.subTest(profile=profile):
                limits = motor_constraints(ROOT, 100, profile=profile)
                self.assertEqual(limits["host_commissioning_ceiling_deg_s"], 100)
                np.testing.assert_allclose(
                    [r["deployment_deg_s"] for r in limits["joints"]],
                    [math.degrees(1.2)] * 6,
                )
                self.assertEqual([r["reactive_trip_rad_s"] for r in limits["joints"]], [1.5] * 6)

    def test_accepted_weld_profile_uses_native_guards_and_preserves_trips(self):
        limits = motor_constraints(ROOT, 5, profile="weld")
        np.testing.assert_allclose(
            [r["deployment_deg_s"] for r in limits["joints"]], [math.degrees(1.2)] * 6
        )
        self.assertEqual([r["joint_policy_speed_deg_s"] for r in limits["joints"]], [None] * 6)
        self.assertEqual([r["reactive_trip_rad_s"] for r in limits["joints"]], [1.5] * 6)
        experiment = json.loads((ROOT / "src/controls/config/weld_experiment.json").read_text())
        self.assertEqual(experiment["frequency_hz"], 2.0)
        self.assertAlmostEqual(experiment["feed_mm_s"] / experiment["frequency_hz"], 6)

    def test_model_feasibility_preserves_speed_trip_and_separates_debug(self):
        constraints = motor_constraints(ROOT, 5)
        dynamics = dict(raw_model_acceleration_deg_s2=[200] * 6)
        result = trajectory_feasibility(
            [40] * 6, [300] * 6, constraints, dynamics, requested_hz=2, feed_m_s=0.012
        )
        self.assertFalse(result["requested_timing_passes_guarded_model"])
        np.testing.assert_allclose(result["native_guarded_speed_deg_s"], [math.degrees(1.2)] * 6)
        self.assertAlmostEqual(result["guarded_model_hz"], 2 / (math.sqrt(1.5) * 1.02))
        self.assertEqual(result["limiting_speed_joint"], 1)
        self.assertFalse(result["changes_debug_command_limits"])
        self.assertFalse(result["hardware_qualified"])
        self.assertFalse(constraints["secondary_jog_smoothing"])

    def test_joint_policy_rejects_missing_or_invalid_axis_without_fallback(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            target = root / "src/controls/config/arm_motion_policy.json"
            target.parent.mkdir(parents=True)
            for value in (0, -1, float("nan"), float("inf"), True):
                policy = joint_speed_policy(ROOT)
                policy["max_speed_deg_s"]["A1"] = value
                target.write_text(json.dumps(policy))
                with self.assertRaises(ValueError):
                    joint_speed_policy(root)
            del policy["max_speed_deg_s"]["A1"]
            target.write_text(json.dumps(policy))
            with self.assertRaises(ValueError):
                joint_speed_policy(root)

    def test_automatic_retime_preserves_geometry_and_derivatives(self):
        path = JointPath(
            [0, 0.25, 0.5, 0.75, 1], [[v] * 6 for v in (0, 5, 0, -5, 0)], "periodic_cubic"
        )
        timed, factor = retime(path, np.array([3, 4, 5, 6, 7, 8]), np.full(6, 12.0))
        self.assertGreater(factor, 1)
        np.testing.assert_allclose(timed.positions, path.positions)
        self.assertTrue(np.all(timed.peaks()[0] <= np.array([3, 4, 5, 6, 7, 8])))
        self.assertTrue(np.all(timed.peaks()[1] <= 12.0))
        np.testing.assert_allclose(timed.sample(0.3 * factor)[0], path.sample(0.3)[0])
        with self.assertRaisesRegex(ValueError, "infeasible"):
            retime(path, np.ones(6), np.ones(6), automatic=False)

    def test_smooth_shape_preserves_dwell_stroke_and_zero_corner_speed(self):
        np.testing.assert_allclose(
            smooth_level([0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1]),
            [0, 1, 1, 1, 0, 0, -1, -1, -1, 0, 0],
            atol=1e-12,
        )
        for p in (0, 0.1, 0.3, 0.4, 0.5, 0.6, 0.8, 0.9):
            epsilon = 1e-6
            speed = (smooth_level(p + epsilon) - smooth_level(p - epsilon)) / (2 * epsilon)
            self.assertLess(abs(speed), 1e-5)


if __name__ == "__main__":
    unittest.main()
