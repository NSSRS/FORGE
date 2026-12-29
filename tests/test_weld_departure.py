"""Withdrawal is a wire-only exception; loss of a plan retains current pose."""
import source_paths
import json, os, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from controls.controller.weld_departure import check_departure, POLICY
from controls.controller.endpoint_recovery import prepare_retreat
from controls.controller.weld_plan import Settings
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_ports import SimulatedArm
from test_weld_hardware import Clock, simple_plan
from test_weld_preparation import preparation_plan


class DepartureGuardTests(unittest.TestCase):
    def geometry(self):
        geom=SimpleNamespace(surface=0,origin=np.array([0.,0.,.002]),check=Mock())
        geom.tip=np.array([0.,0.,.002])
        geom.data=SimpleNamespace(geom_xmat=np.eye(3)[None,:,:],geom_xpos=np.zeros((1,3)),
            site=lambda name:SimpleNamespace(xpos=geom.tip))
        geom.inspect_contacts=Mock(return_value=[dict(blocked=True,
            geom_names=['preview_floor','collision_d6_gun_wire'])])
        return geom

    def test_only_wire_may_use_near_weld_gap_and_all_other_parts_keep_two_mm(self):
        geom=self.geometry()
        self.assertEqual(check_departure(geom,[0]*6),2)
        geom.check.assert_called_once_with([0]*6,clearance_mm=.5)
        geom.inspect_contacts.assert_called_once_with(2.)
        geom.inspect_contacts.return_value.append(dict(blocked=True,geom_names=['preview_floor','arm_link']))
        with self.assertRaisesRegex(ValueError,'2 mm arm clearance'):
            check_departure(geom,[0]*6)

    def test_corridor_and_existing_geometry_failure_still_block(self):
        geom=self.geometry()
        for tip in ([.026,0,.002],[0,0,.036],[0,0,.0004]):
            geom.tip=np.array(tip)
            with self.assertRaisesRegex(ValueError,'corridor'):
                check_departure(geom,[0]*6)
        geom.check.side_effect=ValueError('Mechanical stop')
        with self.assertRaisesRegex(ValueError,'Mechanical stop'):
            check_departure(geom,[0]*6)

    def test_unrelated_surface_failure_does_not_claim_a3_endpoint_fault(self):
        geom=self.geometry()
        geom.check.side_effect=ValueError('Arm/environment clearance: wire')
        with self.assertRaisesRegex(ValueError,'^Arm/environment clearance: wire$'):
            prepare_retreat(geom,[0,0,100,0,0,0],Settings())

    def test_withdrawal_without_guard_cannot_load_or_enable(self):
        clock=Clock();arm=SimulatedArm([0]*6,clock=clock)
        control=WeldController(arm,clock=clock,pose_check=lambda *a,**kw:None)
        control.select(True,False)
        plan=preparation_plan();plan['chassis_enabled']=False
        plan['recovery']['surface_departure']=dict(POLICY)
        plan.update(offline_only=True,mounted_recovery={'case':'test'})
        with self.assertRaisesRegex(ValueError,'bounded mounted-simulation guard'):
            control.load_plan(plan)
        self.assertFalse(arm.enabled)
        self.assertIsNone(control.plan)


class PreviewFallbackTests(unittest.TestCase):
    def test_invalidated_or_unavailable_checked_path_shows_current_pose(self):
        os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
        from PyQt5 import QtWidgets
        from motors.arm_calibration import CalibrationMap
        from simulation.weld_preview import make_preview
        app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        mapping=CalibrationMap(json.loads((Path(__file__).resolve().parents[1]/
            'src/robot_description/config/arm_calibration_measured.json').read_text()))
        backend=Mock();backend.poll.return_value=None
        preview=make_preview(mapping,[0]*6,simulated=True,backend_factory=lambda mapping:backend)
        try:
            preview.set_pose([1,2,3,4,5,6],0)
            preview.set_plan(simple_plan())
            preview.mode.setCurrentText('Checked path')
            self.assertEqual(preview.mode.currentText(),'Checked path')
            preview.set_plan(None)
            self.assertEqual(preview.mode.currentText(),'Current pose')
            preview.tick()
            request=backend.submit.call_args.args[0]
            self.assertTrue(request['measured_pose'])
            self.assertEqual(request['raw'],[1,2,3,4,5,6])
            preview.mode.setCurrentText('Checked path')
            self.assertEqual(preview.mode.currentText(),'Current pose')
            self.assertFalse(preview.play.isEnabled())
        finally:
            preview.shutdown();preview.close();app.processEvents()
