"""Mounted recovery frame, CAD and real MuJoCo torque regressions; no hardware."""
import source_paths
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from simulation.recovery_scenarios import gravity_vector, mounting_scenarios, load_platform, materialize_scene
from controls.controller.mounted_recovery import static_response, response_summary

ROOT=Path(__file__).resolve().parents[1]
PLATFORM=ROOT/'src/robot_description/config/electronics_platform_20261229.json'


class MountingTests(unittest.TestCase):
    def test_requested_angles_and_heading_signs(self):
        scenarios=mounting_scenarios()
        self.assertEqual(len(scenarios),18)
        self.assertEqual({s['tilt_deg'] for s in scenarios},{0.,90.,135.,150.,165.,180.})
        np.testing.assert_allclose(gravity_vector(90,0),[-9.81,0,0],atol=1e-12)
        np.testing.assert_allclose(gravity_vector(90,90),[0,-9.81,0],atol=1e-12)
        np.testing.assert_allclose(gravity_vector(180,0),[0,0,9.81],atol=1e-12)
        for s in scenarios:
            self.assertAlmostEqual(np.linalg.norm(s['gravity_surface_frame_m_s2']),9.81)
        for tilt,heading in ((181,0),(-1,0),(float('nan'),0),(90,float('inf'))):
            with self.assertRaises(ValueError): gravity_vector(tilt,heading)

    def test_signed_response_and_all_direction_bound(self):
        response=np.arange(18,dtype=float).reshape(3,6)-4
        report=response_summary(response,mounting_scenarios(),np.ones(6),np.ones(6)*2)
        ceiling=next(s for s in report['scenarios'] if s['name']=='ceiling')
        np.testing.assert_allclose(ceiling['static_torque_nm'],response[2])
        for row in report['scenarios']:
            self.assertTrue(np.all(abs(np.array(row['static_torque_nm'])) <= np.array(report['all_direction_static_nm'])+1e-10))

    def test_bad_cad_envelope_rejected(self):
        good=load_platform(PLATFORM)
        self.assertEqual(len(good['components']),20)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'bad.json'
            for mutate in ('bounds','nan','duplicate'):
                doc=deepcopy(good)
                if mutate=='bounds': doc['components'][0]['study_bounds_m'][1]=doc['components'][0]['study_bounds_m'][0]
                if mutate=='nan': doc['padding_m']=float('nan')
                if mutate=='duplicate': doc['components'].append(doc['components'][0])
                path.write_text(json.dumps(doc))
                with self.assertRaises(ValueError): load_platform(path)

    def test_cad_overlay_compiles_without_mutating_source_or_mass(self):
        import mujoco
        from robot_description.tool_profiles import materialize_model
        source=materialize_model('apg35f_air')
        original=hashlib.sha256((source/'robot.xml').read_bytes()).hexdigest()
        base=mujoco.MjModel.from_xml_path(str(source/'scene.xml'))
        with tempfile.TemporaryDirectory() as folder:
            path,manifest=materialize_scene('apg35f_air',PLATFORM,folder)
            model=mujoco.MjModel.from_xml_path(str(path/'scene.xml'))
            self.assertEqual(manifest['component_count'],20)
            self.assertEqual(model.ngeom,base.ngeom+20)
            np.testing.assert_allclose(model.body_mass,base.body_mass)
            for row in load_platform(PLATFORM)['components']:
                geom=model.geom(row['name'])
                self.assertEqual(int(geom.bodyid[0]),model.body('body').id)
                self.assertTrue(np.all(geom.size>0))
            self.assertEqual(materialize_scene('apg35f_air',PLATFORM,folder)[0],path)
            with (path/'robot.xml').open('a') as stream: stream.write('<!-- altered -->')
            with self.assertRaisesRegex(ValueError,'changed'):
                materialize_scene('apg35f_air',PLATFORM,folder)
        self.assertEqual(hashlib.sha256((source/'robot.xml').read_bytes()).hexdigest(),original)

    def test_real_mujoco_response_matches_direct_gravity_and_restores(self):
        from motors.arm_calibration import CalibrationMap
        from controls.controller.weld_plan import WeldGeometry
        from controls.controller.limits import reduced_dynamics
        mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
        geometry=WeldGeometry(mapping)
        raw=np.array([mapping.raw(i,a) for i,a in enumerate([0,20,-18,0,78,0],1)])
        original=geometry.model.opt.gravity.copy()
        response=static_response(geometry,raw)
        np.testing.assert_array_equal(geometry.model.opt.gravity,original)
        for tilt,heading in ((90,0),(135,90),(165,270),(180,0)):
            gravity=gravity_vector(tilt,heading)
            geometry.model.opt.gravity[:]=gravity
            _,direct=reduced_dynamics(geometry,raw,pose_check=geometry._set_pose)
            np.testing.assert_allclose(np.asarray(gravity)@response/9.81,direct,atol=1e-8)
        geometry.model.opt.gravity[:]=original


if __name__=='__main__': unittest.main()
