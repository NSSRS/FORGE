"""Air demo targets follow the selected existing map without editing sources."""
import source_paths
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from motors.arm_calibration import CalibrationMap, DRIVES
from controls.tools import standby
from robot_description.tool_profiles import profile_initial_pose

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAPPING = ROOT / "src/robot_description/config/arm_calibration_measured.json"
V7_MAPPING = ROOT / "docs/measurements/weld/2026-11-24/mapping.json"


class ToolStandbyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.cache = self.folder / "cache"
        self.source = profile_initial_pose("apg35f_air")
        self.pose = json.loads(self.source.read_text())

    def mapping_file(self, document):
        path = self.folder / "mapping.json"
        path.write_text(json.dumps(document))
        return path

    def source_file(self, document):
        path = self.folder / "standby.json"
        path.write_text(json.dumps(document))
        return path

    def test_default_mapping_returns_unchanged_authored_file_without_cache(self):
        before = self.source.read_bytes()
        with patch.object(standby, "profile_fingerprint", side_effect=AssertionError("not needed")):
            result = standby.initial_pose_for_mapping(cache_root=self.cache)
        self.assertEqual(result, self.source.resolve())
        self.assertEqual(before, self.source.read_bytes())
        self.assertFalse(self.cache.exists())

    def test_archived_v7_mapping_preserves_model_pose_and_sources(self):
        before_map, before_pose = V7_MAPPING.read_bytes(), self.source.read_bytes()
        path = standby.initial_pose_for_mapping(V7_MAPPING, cache_root=self.cache)
        result = json.loads(path.read_text())
        mapping = CalibrationMap(json.loads(before_map))
        self.assertEqual(result["joint_angles_rad"], self.pose["joint_angles_rad"])
        self.assertEqual(result["mapping_fingerprint"], mapping.fingerprint)
        self.assertAlmostEqual(result["raw_output_shaft_deg"][4], 23.51405787753104)
        # The zero-turn A1 target stays unchanged; selection happens downstream.
        self.assertEqual(result["raw_output_shaft_deg"][0], self.pose["raw_output_shaft_deg"][0])
        self.assertEqual(result["welding_gun"]["id"], "apg35f_air")
        self.assertFalse(result["derivation"]["calibration_changed"])
        self.assertFalse(result["derivation"]["model_angles_changed"])
        self.assertFalse(result["derivation"]["physical_pose_measured"])
        self.assertTrue(result["derivation"]["requires_fresh_full_path_validation"])
        self.assertFalse(result["hardware_qualified"])
        self.assertEqual(before_map, V7_MAPPING.read_bytes())
        self.assertEqual(before_pose, self.source.read_bytes())
        self.assertTrue(path.is_relative_to(self.cache))
        self.assertEqual(path, standby.initial_pose_for_mapping(V7_MAPPING, cache_root=self.cache))

    def test_matching_fingerprint_with_inconsistent_raw_targets_is_rejected(self):
        bad = deepcopy(self.pose); bad["raw_output_shaft_deg"][4] += 1
        with patch.object(standby, "profile_initial_pose", return_value=self.source_file(bad)):
            with self.assertRaisesRegex(ValueError, "disagree"):
                standby.initial_pose_for_mapping(DEFAULT_MAPPING, cache_root=self.cache)
        self.assertFalse(self.cache.exists())

    def test_selected_mapping_bounds_are_not_wrapped_or_clamped(self):
        bad = json.loads(V7_MAPPING.read_text())
        bad["joints"]["5"]["raw_branch_deg"] = [-10, 10]
        with self.assertRaisesRegex(ValueError, "A5.*saved upper limit"):
            standby.initial_pose_for_mapping(self.mapping_file(bad), cache_root=self.cache)
        self.assertFalse(self.cache.exists())

    def test_invalid_source_angles_or_missing_identity_are_rejected(self):
        variants = []
        missing = deepcopy(self.pose); missing["joint_angles_rad"].pop(DRIVES[0]); variants.append(missing)
        nonfinite = deepcopy(self.pose); nonfinite["joint_angles_rad"][DRIVES[0]] = float("nan"); variants.append(nonfinite)
        no_identity = deepcopy(self.pose); no_identity.pop("mapping_fingerprint"); variants.append(no_identity)
        for bad in variants:
            with self.subTest(bad=bad), patch.object(standby, "profile_initial_pose", return_value=self.source_file(bad)):
                with self.assertRaises(ValueError):
                    standby.initial_pose_for_mapping(V7_MAPPING, cache_root=self.cache)
        self.assertFalse(self.cache.exists())

    def test_changed_mapping_gets_separate_identity_and_pose(self):
        original = json.loads(V7_MAPPING.read_text())
        path1 = standby.initial_pose_for_mapping(self.mapping_file(original), cache_root=self.cache)
        changed = deepcopy(original); changed["joints"]["5"]["model_intercept_deg"] += 1
        path2 = standby.initial_pose_for_mapping(self.mapping_file(changed), cache_root=self.cache)
        first, second = json.loads(path1.read_text()), json.loads(path2.read_text())
        self.assertNotEqual(path1, path2)
        self.assertNotEqual(first["mapping_fingerprint"], second["mapping_fingerprint"])
        self.assertEqual(first["joint_angles_rad"], second["joint_angles_rad"])
        self.assertAlmostEqual(second["raw_output_shaft_deg"][4] - first["raw_output_shaft_deg"][4], 1)

    def test_altered_derived_cache_is_rejected_without_overwrite(self):
        path = standby.initial_pose_for_mapping(V7_MAPPING, cache_root=self.cache)
        path.write_text("{}")
        with self.assertRaisesRegex(ValueError, "cache changed"):
            standby.initial_pose_for_mapping(V7_MAPPING, cache_root=self.cache)
        self.assertEqual(path.read_text(), "{}")


if __name__ == "__main__":
    unittest.main()
