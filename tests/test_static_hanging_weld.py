"""Static start, strict plane support, and original weld-pose readiness checks."""
import source_paths
import json
from pathlib import Path
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


class StaticWeldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from controls.tools.runtime import configure
        configure('apg35f_air')
        from motors.arm_calibration import CalibrationMap
        from controls.controller.mounted_geometry import MountedGeometry
        cls.mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
        cls.g=MountedGeometry(cls.mapping)

    def setUp(self):
        self.g.data.qpos[:]=self.g.seed;self.g.closure.last=self.g.seed.copy()
        self.g.model.opt.gravity[:]=[0,0,-9.81]

    def raw(self,pose):return [self.mapping.raw(i,q) for i,q in enumerate(pose,1)]

    def test_plane_support_matches_all_mesh_vertices(self):
        for pose in ([0,20,-18,0,78,0],[-.452,68.071,-21.662,148.759,131.908,90.817],
                     [.2765,57.6233,34.0408,109.8341,55.0261,-1.3388]):
            self.g._set_pose(self.raw(pose))
            d=self.g.data;normal=d.geom_xmat[self.g.surface].reshape(3,3)[:,2];origin=d.geom_xpos[self.g.surface]
            exact=min(float((v @ (d.geom_xmat[geom].reshape(3,3).T @ normal)+(d.geom_xpos[geom]-origin) @ normal).min())*1000 for geom,v in self.g.surface_meshes)
            self.assertAlmostEqual(self.g.surface_clearance()[0],exact,places=6)

    def test_static_hang_is_gravity_balanced_and_clear(self):
        from simulation.static_hanging import find_static_hang
        from simulation.recovery_scenarios import mounting_scenarios
        case=next(r for r in mounting_scenarios() if r['name']=='tilt_90_head_up')
        start=self.raw([.2765,57.6233,34.0408,109.8341,55.0261,-1.3388])
        result=find_static_hang(self.g,case,[start])
        self.assertEqual(result['status'],'static_hang_checked')
        self.assertLess(result['max_gravity_torque_nm'],.001)
        self.assertGreaterEqual(min(result['energy_hessian_eigenvalues']),-1e-4)
        self.assertEqual(result['initial_velocity_deg_s'],[0.]*6)
        self.assertEqual(result['actuator_effort_nm'],[0.]*6)
        self.g.check(result['raw_deg'],clearance_mm=2.)

    def test_clearance_report_covers_whole_robot_height_and_tcp_separately(self):
        from controls.controller.motion_clearance import path_clearance
        from controls.controller.weld_plan import JointPath
        raw=self.g.solve(self.g.origin+[0,0,.03])
        report=path_clearance(self.g,JointPath([0,1],[raw,raw]),2.)
        self.assertAlmostEqual(report['minimum_tcp_standoff_mm'],32.,places=3)
        self.assertLess(report['minimum_arm_mesh_steel_clearance_mm'],32.)
        self.assertGreater(report['maximum_robot_standoff_mm'],300.)
        self.assertGreaterEqual(report['maximum_robot_standoff_mm'],report['fixed_chassis_electronics_height_mm'])
        d=self.g.data;normal=d.geom_xmat[self.g.surface].reshape(3,3)[:,2];origin=d.geom_xpos[self.g.surface]
        exact=max(float((v @ (d.geom_xmat[geom].reshape(3,3).T @ normal)
                         +(d.geom_xpos[geom]-origin) @ normal).max())*1000
                  for geom,v in self.g.surface_meshes)
        self.assertAlmostEqual(report['maximum_arm_mesh_standoff_mm'],exact,places=6)

    def test_prep_lowers_to_original_welding_geometry(self):
        from controls.controller.weld_plan import Settings,approach_path
        from controls.simulation.weave_xy_z import TARGET_WIRE
        np.testing.assert_allclose(self.g.origin,[-.46,0,.002],atol=1e-12)
        weld=self.g.solve(self.g.origin)
        raised=self.g.solve(self.g.origin+[0,0,.03])
        settings=Settings(max_speed_deg_s=30,max_accel_deg_s2=30,limit_profile='weld',approach_lift_m=.03)
        path,_=approach_path(self.g,raised,weld,settings)
        np.testing.assert_allclose(path.positions[-1],weld,atol=1e-10)
        self.g.check(path.positions[-1],clearance_mm=.5)
        self.assertLess(np.linalg.norm(self.g.data.site('wire_tip').xpos-self.g.origin),.0006)
        wire=self.g.data.site('wire_tip').xmat.reshape(3,3)[:,2]
        self.assertGreater(wire @ TARGET_WIRE,np.cos(np.radians(.2)))
        self.g.check(raised,clearance_mm=2.)
        self.assertLess(np.linalg.norm(self.g.data.site('wire_tip').xpos-(self.g.origin+[0,0,.03])),.0006)

    def test_playback_starts_static_and_has_exact_weld_join(self):
        from controls.controller.weld_plan import JointPath
        from simulation.mounted_weld_viewer import build_sequence,sample_sequence
        start=np.arange(6,dtype=float);prep=start+1;weld=start+2
        route=dict(status='sampled_model_pass',trajectory=JointPath([0,1],[start,prep]).document())
        welding=dict(prep=dict(raw_deg=prep.tolist()),weld_start=dict(raw_deg=weld.tolist()),
                     lowering=dict(trajectory=JointPath([0,1],[prep,weld]).document()),
                     weave=dict(trajectory=JointPath([0,1],[weld,weld]).document()))
        sequence=build_sequence(dict(status='static_hang_checked',raw_deg=start.tolist()),route,welding)
        for t in (0,.5,1.999,2.):
            raw,velocity,stage=sample_sequence(sequence,t)
            np.testing.assert_array_equal(raw,start);np.testing.assert_array_equal(velocity,0)
        raw,_,stage=sample_sequence(sequence,6.1)
        np.testing.assert_array_equal(raw,weld)
        self.assertEqual(stage,'ORIGINAL WELD READY')
        bad=dict(welding,weld_start=dict(raw_deg=(weld+.1).tolist()))
        with self.assertRaises(AssertionError):build_sequence(dict(status='static_hang_checked',raw_deg=start.tolist()),route,bad)

    def test_unresolved_rest_is_not_shown_as_hanging(self):
        from simulation.mounted_weld_viewer import build_sequence
        sequence=build_sequence(dict(status='static_hang_unresolved'),dict(status='blocked'),
                                dict(prep=dict(raw_deg=[0.]*6),weld_start=dict(raw_deg=[0.]*6)))
        self.assertEqual(len(sequence),1)
        self.assertEqual(sequence[0]['name'],'START UNRESOLVED - PREP ONLY')


if __name__=='__main__':unittest.main()
