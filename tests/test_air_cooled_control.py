"""Separate gun routing, spawned planning and APG35F plan-acceptance contracts."""
import source_paths

from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import json
import multiprocessing
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from motors.arm_calibration import digest
from robot_description.tool_profiles import materialize_model, profile_document
from controls.tools import planning

AIR_IDENTITY = {"id": "apg35f_air", "profile_fingerprint": "selected-profile",
                "scene_fingerprint": "selected-scene"}


def _spawned_air_probe():
    """Execute the same routing entry the Qt planner submits to a spawned child."""
    from controls.simulation.weave_xy_z import floor_scene, SEAM_XY
    from controls.tools.planning import build_plan, selected_tool_identity
    from controls.tools.context import current_tool_id
    import mujoco

    model, _ = floor_scene()
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, model.site("wire_tip").quat)
    request = {"current_raw_deg": [1, 2, 3, 4, 5, 6]}
    expected = selected_tool_identity()
    # A short planner stand-in exercises the real spawn/bootstrap/hash contract
    # while separate offline validation covers the full selected demo path.
    with patch("controls.controller.weld_plan.build_plan", return_value={
            "request_fingerprint": digest(request),
            "scene_fingerprint": expected["scene_fingerprint"]}):
        plan = build_plan(request)
    return {"gun": current_tool_id(), "seam_xy_m": list(SEAM_XY), "tip": model.site("wire_tip").pos.tolist(),
            "axis": matrix.reshape(3, 3)[:, 2].tolist(),
            "mass": float(model.body("l6_arm_linkage_d6").mass[0]),
            "plan": plan, "request_fingerprint": digest(request)}


class AirCooledControlTests(unittest.TestCase):
    def test_tracking_defaults_are_separate_and_old_gun_lag_is_rejected(self):
        from controls.controller.tracking import TrackingSettings
        from controls.tools import tracking
        with patch.object(tracking, "current_tool_id", return_value="apw503_water"):
            water = tracking.tracking_settings()
            self.assertIs(type(water), TrackingSettings)
            self.assertEqual(water.document(), TrackingSettings().document())
        with patch.object(tracking, "current_tool_id", return_value="apg35f_air"):
            air = tracking.tracking_settings(weld_a1_shaper_only=True)
            self.assertIsInstance(air, tracking.AirCooledTrackingSettings)
            self.assertEqual(air.lead_time_s, (0.0,) * 6)
            self.assertTrue(air.weld_a1_shaper_only)
            self.assertEqual(air.document()["welding_gun_id"], "apg35f_air")
            self.assertEqual(air.document()["initial_estimate_source"],
                             profile_document("apg35f_air")["tracking"]["initial_estimate_source"])
            self.assertNotEqual(air.document()["initial_estimate_source"], water.document()["initial_estimate_source"])
            self.assertEqual(air.kp, water.kp)
            self.assertEqual(air.max_correction_deg, water.max_correction_deg)
            with self.assertRaisesRegex(ValueError, "cannot inherit"):
                tracking.AirCooledTrackingSettings(lead_time_s=water.lead_time_s)
        with patch.object(planning, "current_tool_id", return_value="apg35f_air"), \
                patch("controls.hardware.weld_control.WeldController.__init__") as legacy_init:
            with self.assertRaisesRegex(ValueError, "own tracking settings"):
                planning.AirCooledWeldController(tracking_settings=water)
            legacy_init.assert_not_called()

    def test_water_routing_returns_the_original_plan_unchanged(self):
        request = {"legacy": "request"}
        original = {"legacy": "plan"}
        with patch.object(planning, "current_tool_id", return_value="apw503_water"), \
                patch("controls.controller.weld_plan.build_plan", return_value=original) as build, \
                patch.object(planning, "selected_tool_identity", side_effect=AssertionError("not used")):
            self.assertIs(planning.build_plan(request), original)
            build.assert_called_once_with(request)
            self.assertIs(planning.controller_class(), planning.WeldController)

    def test_air_plan_keeps_request_hash_and_adds_selected_tool_identity(self):
        request = {"current_raw_deg": [1, 2, 3, 4, 5, 6]}
        expected_hash = digest(request)
        with patch.object(planning, "current_tool_id", return_value="apg35f_air"), \
                patch("controls.tools.air_cooled.AirCooledTool.load"), \
                patch.object(planning, "selected_tool_identity", return_value=AIR_IDENTITY), \
                patch("controls.controller.weld_plan.build_plan", return_value={
                    "request_fingerprint": expected_hash,
                    "scene_fingerprint": AIR_IDENTITY["scene_fingerprint"]}) as build:
            result = planning.build_plan(request)
            build.assert_called_once_with(request)
            self.assertEqual(result["request_fingerprint"], expected_hash)
            self.assertEqual(result["welding_gun"], AIR_IDENTITY)
            self.assertNotIn("welding_gun", request)

    def test_air_rejects_response_compensation_before_planning(self):
        with patch.object(planning, "current_tool_id", return_value="apg35f_air"), \
                patch("controls.controller.weld_plan.build_plan") as build:
            with self.assertRaisesRegex(ValueError, "no measured response profile"):
                planning.build_plan({"weld_response_profile": {"version": 1}})
            build.assert_not_called()
            with self.assertRaisesRegex(ValueError, "water-cooled"):
                planning.AirCooledWeldController(weld_response_profile={"version": 1})

    def _controller(self, stack):
        stack.enter_context(patch.object(planning, "current_tool_id", return_value="apg35f_air"))
        stack.enter_context(patch.object(planning, "selected_tool_identity", return_value=AIR_IDENTITY))
        model_path = Path("/selected-air-model")
        stack.enter_context(patch("controls.tools.air_cooled.AirCooledTool.load",
                                  return_value=SimpleNamespace(model_directory=model_path)))
        stack.enter_context(patch("robot_description.paths.model_directory", return_value=model_path))
        source_state = stack.enter_context(patch("robot_description.tool_profiles.profile_file_state",
                                                return_value=(("source", 10, 20, 30, 40),)))
        model_state = stack.enter_context(patch.object(planning, "_active_model_file_state",
                                                      return_value=(("model", 10, 20, 30, 40),)))
        controller = planning.AirCooledWeldController()
        return controller, source_state, model_state

    def test_air_controller_rejects_other_gun_or_model_before_legacy_acceptance(self):
        with ExitStack() as stack:
            controller, _, _ = self._controller(stack)
            accept = stack.enter_context(patch.object(planning.WeldController, "load_plan"))
            for plan in ({}, {"welding_gun": {"id": "apw503_water"}},
                         {"welding_gun": AIR_IDENTITY, "scene_fingerprint": "other-scene"}):
                with self.subTest(plan=plan):
                    with self.assertRaises(ValueError):
                        controller.load_plan(plan)
            accept.assert_not_called()
            plan = {"welding_gun": AIR_IDENTITY,
                    "scene_fingerprint": AIR_IDENTITY["scene_fingerprint"]}
            controller.load_plan(plan)
            accept.assert_called_once_with(plan)

    def test_air_controller_rejects_changed_source_cache_or_selection_without_hashing(self):
        with ExitStack() as stack:
            controller, source_state, model_state = self._controller(stack)
            accept = stack.enter_context(patch.object(planning.WeldController, "load_plan"))
            stack.enter_context(patch.object(planning, "selected_tool_identity",
                                            side_effect=AssertionError("owner must not hash meshes")))
            plan = {"welding_gun": AIR_IDENTITY,
                    "scene_fingerprint": AIR_IDENTITY["scene_fingerprint"]}
            source_state.return_value = (("source", 10, 20, 31, 40),)
            with self.assertRaisesRegex(ValueError, "data changed"):
                controller.load_plan(plan)
            source_state.return_value = controller._profile_file_state
            model_state.return_value = (("model", 10, 20, 31, 40),)
            with self.assertRaisesRegex(ValueError, "data changed"):
                controller.load_plan(plan)
            model_state.return_value = controller._model_file_state
            with patch.object(planning, "current_tool_id", return_value="apw503_water"):
                with self.assertRaisesRegex(ValueError, "selection changed"):
                    controller.load_plan(plan)
            accept.assert_not_called()

    def test_air_controller_requires_air_geometry_not_only_an_environment_label(self):
        water_model = materialize_model("apw503_water")
        from controls.tools.air_cooled import AirCooledTool
        with self.assertRaises((FileNotFoundError, ValueError)):
            AirCooledTool.load(water_model)

    def test_changed_source_settings_require_a_fresh_materialized_cache(self):
        with tempfile.TemporaryDirectory(prefix="forge-tool-identity-") as scratch:
            directory = Path(scratch)
            manifest = directory / "tool_profile_cache.json"
            manifest.write_text(json.dumps({"tool_id": "apg35f_air",
                                            "profile_fingerprint": "previous-demo-settings"}))
            with patch.object(planning, "profile_identity", return_value=AIR_IDENTITY), \
                    patch("simulation.paths.MODEL_DIR", directory), \
                    patch("simulation.arm_calibration.scene_fingerprint",
                          return_value=AIR_IDENTITY["scene_fingerprint"]) as fingerprint:
                with self.assertRaisesRegex(ValueError, "source settings changed"):
                    planning.selected_tool_identity()
                fingerprint.assert_not_called()
                manifest.write_text(json.dumps({"tool_id": "apg35f_air",
                                                "profile_fingerprint": AIR_IDENTITY["profile_fingerprint"]}))
                self.assertEqual(planning.selected_tool_identity(), AIR_IDENTITY)

    def test_spawned_air_worker_uses_corrected_tcp_inertia_and_request_identity(self):
        with tempfile.TemporaryDirectory(prefix="forge-air-control-test-") as scratch:
            directory = materialize_model("apg35f_air", cache_root=Path(scratch))
            environment = {"FORGE_WELDING_GUN": "apg35f_air", "FORGE_MODEL_DIR": str(directory),
                           "FORGE_TOOL_MANAGED_CONTEXT": "1"}
            with patch.dict(os.environ, environment):
                with ProcessPoolExecutor(max_workers=1,
                        mp_context=multiprocessing.get_context("spawn")) as pool:
                    result = pool.submit(_spawned_air_probe).result(timeout=60)
            profile = profile_document("apg35f_air")
            self.assertEqual(result["gun"], "apg35f_air")
            self.assertEqual(result["seam_xy_m"], profile["demo"]["seam_xy_m"])
            np.testing.assert_allclose(result["tip"], profile["wire_tip_d6_m"], rtol=0, atol=1e-12)
            axis = np.array(profile["wire_axis_d6"])
            np.testing.assert_allclose(result["axis"], axis/np.linalg.norm(axis), rtol=0, atol=1e-10)
            self.assertAlmostEqual(result["mass"], profile["mass_kg"], places=10)
            self.assertEqual(result["plan"]["welding_gun"]["id"], "apg35f_air")
            self.assertEqual(result["plan"]["request_fingerprint"], result["request_fingerprint"])


if __name__ == "__main__":
    unittest.main()
