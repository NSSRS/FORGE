"""Regression coverage for the reported steel collision and torque-off starts."""
import source_paths
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


class PassiveRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from controls.tools.runtime import configure
        configure('apg35f_air')
        from controls.controller.mounted_geometry import MountedGeometry
        from motors.arm_calibration import CalibrationMap
        cls.mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
        cls.geometry=MountedGeometry(cls.mapping)

    def raw(self,angles):
        return np.array([self.mapping.raw(i,q) for i,q in enumerate(angles,1)])

    def setUp(self):
        g=self.geometry
        g.data.qpos[:]=g.seed;g.closure.last=g.seed.copy()

    def test_reported_overhang_is_rejected_even_without_native_contacts(self):
        from controls.controller.weld_plan import WeldGeometry
        bad=self.raw([-.451997776,68.071186794,-21.662355957,148.759077617,131.908166260,90.817229592])
        with patch.object(WeldGeometry,'inspect_contacts',return_value=[]):
            with self.assertRaisesRegex(ValueError,'signed CAD vertex/plane'):
                self.geometry.check(bad,clearance_mm=2.)
        distance,_=self.geometry.surface_clearance()
        self.assertLess(distance,-270.)

    def test_original_release_seed_has_positive_steel_clearance(self):
        self.geometry.check(self.raw([0,20,-18,0,78,0]),clearance_mm=2.)
        distance,_=self.geometry.surface_clearance()
        self.assertGreater(distance,70.)

    def test_old_route_cannot_be_replayed_as_checked(self):
        from controls.controller.weld_plan import move_path,Settings
        start=self.raw([0,20,-18,0,78,0])
        end=self.raw([-.451997776,68.071186794,-21.662355957,148.759077617,131.908166260,90.817229592])
        path=move_path(start,end,Settings())
        with self.assertRaisesRegex(ValueError,'clearance'):
            self.geometry.validate_path(path,clearance_mm=2.)

    def test_passive_model_has_free_arm_fixed_base_and_zero_effort(self):
        from simulation.passive_recovery import build_passive
        from simulation.paths import MODEL_DIR
        from motors.arm_calibration import DRIVES
        g=self.geometry;g.check(self.raw([0,20,-18,0,78,0]),clearance_mm=2.)
        with tempfile.TemporaryDirectory() as folder:
            model,data,_=build_passive(g,MODEL_DIR,Path(folder))
            self.assertEqual(model.nu,0)
            self.assertEqual(model.nv,10)
            self.assertFalse(np.any(model.jnt_type==mj.mjtJoint.mjJNT_FREE))
            for name in DRIVES:
                self.assertEqual(int(model.joint(name).type[0]),int(mj.mjtJoint.mjJNT_HINGE))
                self.assertFalse(model.joint(name).limited[0])
            arm=set(g.arm_bodies)
            # Fixing the chassis must not introduce false shoulder-bearing contacts.
            self.assertFalse(any(c.dist < -1e-5 for c in data.contact))
            root=data.body('body').xpos.copy();initial=data.qpos.copy()
            model.opt.gravity[:]=[-9.81,0,0]
            for _ in range(20):
                mj.mj_step(model,data)
                np.testing.assert_array_equal(data.qfrc_actuator,0)
            np.testing.assert_array_equal(data.body('body').xpos,root)
            self.assertGreater(float(np.linalg.norm(data.qpos-initial)),1e-4)


if __name__=='__main__':unittest.main()
