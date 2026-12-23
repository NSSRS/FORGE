"""Tool model isolation, deterministic selection, and cache integrity contracts."""
import json
import hashlib
import math
from dataclasses import FrozenInstanceError
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import source_paths
from robot_description import tool_profiles as profiles


class ToolProfileIsolationTests(unittest.TestCase):
    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.base = self.root / 'mujoco'
        (self.base / 'assets').mkdir(parents=True)
        for name, value in {'robot.xml': '<mujoco/>', 'scene.xml': '<mujoco/>',
                            'initial_pose.json': '{}', 'config.json': 'private'}.items():
            (self.base / name).write_text(value)
        (self.base / 'assets/shared.stl').write_bytes(b'common geometry')
        (self.base / 'assets/old.stl').write_bytes(b'water geometry')
        for name in ('cad_robot.xml', 'robot.xml', 'arm_preview.xml', 'scene_curved.xml', 'scene_bumpy.xml'):
            (self.base / name).write_text(
                '<mujoco><body name="l6_arm_linkage_d6"><inertial mass="0.197009" '
                'fullinertia="1 1 1 0 0 0"/></body></mujoco>')
        self.overlay = self.root / 'tool_profiles/apg35f_air/model'
        (self.overlay / 'assets').mkdir(parents=True)
        (self.overlay / 'robot.xml').write_text('<mujoco model="air"/>')
        (self.overlay / 'assets/new.stl').write_bytes(b'air geometry')
        for tool_id in profiles.TOOL_IDS:
            folder = self.root / 'tool_profiles' / tool_id
            folder.mkdir(parents=True, exist_ok=True)
            doc = {'schema': 'forge.welding_tool_profile', 'version': 1,
                   'id': tool_id, 'label': tool_id, 'description': tool_id,
                   'model_overlay': 'model' if tool_id == 'apg35f_air' else None,
                   'remove_base_assets': ['old.stl']}
            if tool_id == 'apw503_water':
                doc.update(mass_kg=1.96, d6_source_mass_kg=0.197009, remove_base_assets=[])
            (folder / 'profile.json').write_text(json.dumps(doc))
        self.cache = self.root / 'cache'
        self.resolve = patch.object(profiles, '_package_directory', return_value=self.root)
        self.resolve.start()
        self.addCleanup(self.resolve.stop)

    def test_water_selection_ignores_air_environment_and_preserves_source(self):
        before = {p.relative_to(self.base): p.read_bytes() for p in self.base.rglob('*') if p.is_file()}
        air = profiles.materialize_model('apg35f_air', self.cache)
        with patch.dict(os.environ, {'FORGE_MODEL_DIR': str(air)}):
            water = profiles.materialize_model('apw503_water', self.cache)
            self.assertNotIn(water, (air, self.base))
            self.assertIn('mass="1.96"', (water / 'robot.xml').read_text())
            self.assertEqual((water / 'assets/old.stl').read_bytes(), b'water geometry')
        after = {p.relative_to(self.base): p.read_bytes() for p in self.base.rglob('*') if p.is_file()}
        self.assertEqual(before, after)
        self.assertFalse((air / 'config.json').exists())
        self.assertFalse((air / 'assets/old.stl').exists())
        self.assertEqual((air / 'assets/shared.stl').read_bytes(), b'common geometry')
        self.assertEqual((air / 'assets/new.stl').read_bytes(), b'air geometry')
        self.assertEqual((air / 'robot.xml').read_text(), '<mujoco model="air"/>')

    def test_default_uses_air_overlay_not_the_base_mjcf(self):
        self.assertEqual(profiles.get_profile().id, 'apg35f_air')
        model = profiles.materialize_model(cache_root=self.cache)
        self.assertEqual(model, profiles.materialize_model('apg35f_air', self.cache))
        self.assertEqual((model / 'robot.xml').read_text(), '<mujoco model="air"/>')
        self.assertNotEqual(profiles.materialize_model('apw503_water', self.cache), model)

    def test_water_mass_never_falls_back_to_legacy_cad(self):
        profile = self.root / 'tool_profiles/apw503_water/profile.json'
        doc = json.loads(profile.read_text())
        for field in ('d6_source_mass_kg', 'mass_kg'):
            profile.write_text(json.dumps({k: v for k, v in doc.items() if k != field}))
            with self.assertRaisesRegex(ValueError, 'Invalid water tool mass'):
                profiles.materialize_model('apw503_water', self.cache)
        profile.write_text(json.dumps(dict(doc, d6_source_mass_kg=1.96)))
        with self.assertRaisesRegex(ValueError, 'Unexpected APW503 D6 source mass'):
            profiles.materialize_model('apw503_water', self.cache)

    def test_profile_and_common_geometry_changes_get_new_models(self):
        first = profiles.materialize_model('apg35f_air', self.cache)
        self.assertEqual(first, profiles.materialize_model('apg35f_air', self.cache))
        identity = profiles.profile_fingerprint('apg35f_air')
        (self.base / 'assets/shared.stl').write_bytes(b'new common geometry')
        second = profiles.materialize_model('apg35f_air', self.cache)
        self.assertNotEqual(first, second)
        self.assertNotEqual(identity, profiles.profile_fingerprint('apg35f_air'))
        self.assertEqual((first / 'assets/shared.stl').read_bytes(), b'common geometry')
        profile = self.root / 'tool_profiles/apg35f_air/profile.json'
        doc = json.loads(profile.read_text()); doc['mass_source'] = 'Updated material assumption'
        profile.write_text(json.dumps(doc))
        third = profiles.materialize_model('apg35f_air', self.cache)
        self.assertNotEqual(second, third)

    def test_modified_cached_geometry_is_rejected(self):
        model = profiles.materialize_model('apg35f_air', self.cache)
        (model / 'assets/new.stl').write_bytes(b'changed after calculation')
        with self.assertRaisesRegex(RuntimeError, 'cache file changed'):
            profiles.materialize_model('apg35f_air', self.cache)

    def test_file_state_detects_same_size_edits_and_deletion(self):
        before = profiles.profile_file_state('apg35f_air')
        self.assertIsInstance(before, tuple)
        self.assertTrue(all(isinstance(row, tuple) for row in before))
        source = self.base / 'assets/shared.stl'
        previous_stat = source.stat()
        source.write_bytes(b'COMMON GEOMETRY')
        os.utime(source, ns=(previous_stat.st_atime_ns, previous_stat.st_mtime_ns))
        changed = profiles.profile_file_state('apg35f_air')
        self.assertNotEqual(before, changed)
        source.unlink()
        self.assertNotEqual(changed, profiles.profile_file_state('apg35f_air'))

    def test_demo_standby_changes_invalidate_profile_cache_and_file_state(self):
        profile = self.root / 'tool_profiles/apg35f_air/profile.json'
        standby = profile.parent / 'arm_initial_demo.json'
        standby.write_text('{"raw_output_shaft_deg": [1, 2, 3, 4, 5, 6]}')
        doc = json.loads(profile.read_text())
        doc['initial_pose_file'] = standby.name
        doc['demo'] = {'seam_xy_m': [-.46, 0], 'source': 'Operator-approved demo',
                       'calibration_changed': False}
        profile.write_text(json.dumps(doc))
        settings = profiles.get_demo_settings('apg35f_air')
        self.assertEqual(settings.seam_xy_m, (-.46, 0))
        self.assertEqual(profiles.profile_initial_pose('apg35f_air'), standby)
        self.assertIsNone(profiles.profile_initial_pose('apw503_water'))
        self.assertIsNone(profiles.get_demo_settings('apw503_water'))
        with self.assertRaises(FrozenInstanceError):
            settings.source = 'changed'
        model = profiles.materialize_model('apg35f_air', self.cache)
        from simulation.arm_calibration import scene_fingerprint
        scene_identity = scene_fingerprint(model / 'robot.xml')
        identity = profiles.profile_fingerprint('apg35f_air')
        state = profiles.profile_file_state('apg35f_air')
        manifest = json.loads((model / 'tool_profile_cache.json').read_text())
        self.assertIn(standby.name, manifest['profile_files'])
        standby.write_text('{"raw_output_shaft_deg": [1, 7, 3, 4, 5, 6]}')
        self.assertNotEqual(identity, profiles.profile_fingerprint('apg35f_air'))
        self.assertNotEqual(state, profiles.profile_file_state('apg35f_air'))
        changed_model = profiles.materialize_model('apg35f_air', self.cache)
        self.assertNotEqual(model, changed_model)
        self.assertNotEqual(scene_identity, scene_fingerprint(changed_model / 'robot.xml'))

    def test_nonfinite_demo_seam_is_rejected(self):
        profile = self.root / 'tool_profiles/apg35f_air/profile.json'
        doc = json.loads(profile.read_text())
        doc['demo'] = {'seam_xy_m': [float('nan'), 0], 'calibration_changed': False}
        profile.write_text(json.dumps(doc))
        with self.assertRaisesRegex(ValueError, 'two finite coordinates'):
            profiles.get_demo_settings('apg35f_air')

    def test_unknown_profile_and_escaped_overlay_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Unknown welding gun'):
            profiles.materialize_model('../unselected', self.cache)
        profile = self.root / 'tool_profiles/apg35f_air/profile.json'
        doc = json.loads(profile.read_text()); doc['model_overlay'] = '../../mujoco'
        profile.write_text(json.dumps(doc))
        with self.assertRaisesRegex(ValueError, 'within its profile'):
            profiles.materialize_model('apg35f_air', self.cache)


class AirDemoDataTests(unittest.TestCase):
    def test_air_tracking_starts_without_water_load_lag_estimates(self):
        air = profiles.profile_document('apg35f_air')
        self.assertEqual(air['tracking']['initial_lead_time_s'], [0, 0, 0, 0, 0, 0])
        self.assertIn('unmeasured', air['tracking']['initial_estimate_source'])
        self.assertNotIn('tracking', profiles.profile_document('apw503_water'))

    def test_demo_standby_preserves_mapping_and_legacy_baseline(self):
        from motors.arm_calibration import CalibrationMap, DRIVES
        root = Path(__file__).resolve().parents[1]
        legacy_path = root/'src/robot_description/config/arm_initial_measured.json'
        legacy = json.loads(legacy_path.read_text())
        mapping = CalibrationMap(json.loads(
            (root/'src/robot_description/config/arm_calibration_measured.json').read_text()))
        demo = json.loads(profiles.profile_initial_pose('apg35f_air').read_text())
        self.assertEqual(demo['mapping_fingerprint'], legacy['mapping_fingerprint'])
        self.assertEqual(demo['mapping_fingerprint'], mapping.fingerprint)
        self.assertEqual(hashlib.sha256(legacy_path.read_bytes()).hexdigest(),
                         demo['demo_adjustment']['source_pose_sha256'])
        expected = [0, 20, -18, 0, 78, 0]
        for index, (joint, angle) in enumerate(zip(DRIVES, expected), 1):
            self.assertAlmostEqual(math.degrees(demo['joint_angles_rad'][joint]), angle)
            self.assertAlmostEqual(mapping.model(index, demo['raw_output_shaft_deg'][index-1]), angle)
            if index in (1, 4, 6):
                self.assertEqual(demo['raw_output_shaft_deg'][index-1], legacy['raw_output_shaft_deg'][index-1])
        self.assertEqual(demo['derivation']['fit'], legacy['derivation']['fit'])
        old_records = {row['joint']: row for row in legacy['derivation']['initial']}
        for row in demo['derivation']['initial']:
            if row['joint'] in (2, 3, 5):
                self.assertEqual(row['source_record'], old_records[row['joint']])
                self.assertFalse(row['measured_initial'])
                self.assertTrue(row['adjusted'])
        self.assertFalse(demo['demo_adjustment']['calibration_changed'])
        self.assertFalse(demo['hardware_qualified'])
        self.assertEqual(profiles.get_demo_settings('apg35f_air').seam_xy_m, (-.46, 0))


if __name__ == '__main__':
    unittest.main()
