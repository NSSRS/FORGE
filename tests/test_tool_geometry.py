"""Welding gun geometry, TCP, preview inertia and stale-profile contracts."""
import source_paths
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from robot_description.tool_profiles import materialize_model
from simulation.arm_calibration import scene_fingerprint
from simulation.paths import load_model_spec
from controls.controller.weld_response import WeldResponse
from controls.tools.air_cooled import AirCooledTool

ROOT = Path(__file__).resolve().parents[1]
MODEL = materialize_model("apg35f_air", cache_root=ROOT/"build/simulation/tool-models")
WATER = materialize_model("apw503_water", cache_root=ROOT/"build/simulation/tool-models")
LEGACY = ROOT/"src/robot_description/mujoco"
PARTS = {"bracket", "cap", "gun_body", "gun_wire", "gun_neck", "gun_sleeve", "gun_nozzle"}


class ToolGeometryTests(unittest.TestCase):
    def test_water_mass_and_inertia_change_once_preserving_cad_center(self):
        self.assertNotEqual(WATER, LEGACY)
        for name in ("cad_robot.xml", "robot.xml", "arm_preview.xml", "scene_curved.xml", "scene_bumpy.xml"):
            with self.subTest(model=name):
                old = load_model_spec(LEGACY/name).compile()
                new = load_model_spec(WATER/name).compile()
                before, after = (m.body("l6_arm_linkage_d6") for m in (old, new))
                self.assertAlmostEqual(float(before.mass[0]), 0.197009)
                self.assertAlmostEqual(float(after.mass[0]), 1.96)
                np.testing.assert_array_equal(after.ipos, before.ipos)
                np.testing.assert_allclose(after.inertia, before.inertia * (1.96 / 0.197009), rtol=1e-5)

    def test_source_and_generated_models_share_the_authored_tcp(self):
        expected = np.array([-.00005, -.000530410989, -.223164003944])
        for name in ("cad_robot.xml", "robot.xml", "arm_preview.xml", "scene_curved.xml", "scene_bumpy.xml"):
            with self.subTest(model=name):
                root = ET.parse(MODEL/name).getroot()
                sites = root.findall(".//site[@name='wire_tip']")
                self.assertEqual(len(sites), 1)
                body = root.find(".//body[@name='l6_arm_linkage_d6']")
                self.assertIs(body.find("site[@name='wire_tip']"), sites[0])
                np.testing.assert_allclose(np.fromstring(sites[0].get("pos"), sep=" "), expected, atol=1e-12)
                axis = np.fromstring(sites[0].get("zaxis"), sep=" ")
                np.testing.assert_allclose(axis/np.linalg.norm(axis), [0, -2**-.5, -2**-.5], atol=1e-12)
                joint = body.find("joint[@name='b7_arm_d6']")
                self.assertIsNotNone(joint)
                np.testing.assert_array_equal(np.fromstring(joint.get("axis"), sep=" "), [0, 0, 1])
                names = {g.get("name", "").removeprefix("collision_d6_")
                         for g in body.findall("geom") if g.get("name", "").startswith("collision_d6_")}
                self.assertEqual(names, PARTS)
                self.assertFalse(any("arm_d6_1_" in g.get("mesh", "") or "apw503" in g.get("mesh", "")
                                     for g in root.findall(".//geom")))

    def test_mounting_face_seats_on_motor_with_screw_heads_outward(self):
        metadata = json.loads((MODEL/"tool_geometry.json").read_text())
        transform = np.asarray(metadata["provenance"]["bracket_native_to_d6"])
        # Native CAD datums: the plain 42 mm face seats on the motor, while
        # the countersunk 27 mm face must remain accessible from outside.
        native = np.array([[0, -.127, .042, 1], [0, -.127, .027, 1]])
        datums = (native @ transform.T)[:, :3]
        np.testing.assert_allclose(datums, [[0, 0, 0], [0, 0, -.015]], atol=1e-12)
        np.testing.assert_allclose((datums[0]-datums[1])/.015, [0, 0, 1], atol=1e-12)

        # Check the actual compiled geometry too, so editing metadata alone
        # cannot hide a reversed mesh or a plate translated into the motor.
        m = load_model_spec(MODEL/"robot.xml").compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        body = d.body("l6_arm_linkage_d6")
        g = m.geom("collision_d6_bracket").id
        mesh = m.geom_dataid[g]
        first, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
        world = m.mesh_vert[first:first+count] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        vertices = (world-body.xpos) @ body.xmat.reshape(3, 3)
        mount = vertices[np.linalg.norm(vertices[:, :2], axis=1) < .0188]
        self.assertGreater(len(mount), 100)
        np.testing.assert_allclose([mount[:, 2].min(), mount[:, 2].max()], [-.015, 0], atol=2e-7)

        # The six holes share a 27 mm bolt circle. Their 3.2 mm through bores
        # meet the motor; 6.5 mm countersink mouths belong on the outer face.
        x = .0135*np.sqrt(3)/2
        centers = np.array([[0, .0135], [x, .00675], [x, -.00675],
                            [0, -.0135], [-x, -.00675], [-x, .00675]])
        for z, radius in ((0, .0016), (-.015, .00325)):
            face = vertices[np.abs(vertices[:, 2]-z) < 2e-7]
            for center in centers:
                with self.subTest(face_z=z, hole=center.tolist()):
                    radial = np.linalg.norm(face[:, :2]-center, axis=1)
                    nearby = radial[radial < .0035]
                    self.assertGreaterEqual(len(nearby), 12)
                    # Face triangulation can add nearby vertices outside the
                    # bore. Its innermost ring must have twelve tessellated
                    # boundary points and the correct radius, with no vertex
                    # filling the hole or extending into its open interior.
                    nearest = float(nearby.min())
                    ring = nearby[np.abs(nearby-nearest) < 2e-7]
                    self.assertGreaterEqual(len(ring), 12)
                    self.assertAlmostEqual(nearest, radius, delta=2e-7)

    def test_tcp_is_the_actual_distal_wire_face_and_points_outward(self):
        m = load_model_spec(MODEL/"scene.xml").compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        g = m.geom("collision_d6_gun_wire").id
        mid = m.geom_dataid[g]
        first, count = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        vertices = m.mesh_vert[first:first+count] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        tip = d.site("wire_tip")
        axis = tip.xmat.reshape(3, 3)[:, 2]
        axial = (vertices-tip.xpos) @ axis
        self.assertAlmostEqual(float(axial.max()), 0, delta=2e-7)
        self.assertAlmostEqual(float(axial.min()), -.020, delta=2e-7)
        np.testing.assert_allclose(vertices.mean(axis=0) + .010*axis, tip.xpos, atol=2e-7)
        radial = vertices-tip.xpos-np.outer(axial, axis)
        radius = np.linalg.norm(radial, axis=1)
        # The CAD tessellation also has one center vertex on each end face.
        self.assertEqual(int(np.count_nonzero(radius < 2e-7)), 2)
        np.testing.assert_allclose(radius[radius >= 2e-7], .0006, atol=2e-7)

    def test_measured_total_mass_and_estimated_inertia_are_consistent(self):
        metadata = json.loads((MODEL/"tool_geometry.json").read_text())
        self.assertEqual(metadata["material_assumption"]["density_kg_m3"], 2700)
        self.assertFalse(metadata["material_assumption"]["measured"])
        self.assertTrue(metadata["mass_measurement"]["measured"])
        self.assertEqual(metadata["mass_measurement"]["mass_kg"], 1.75)
        self.assertFalse(metadata["inertia"]["center_measured"])
        self.assertFalse(metadata["inertia"]["tensor_measured"])
        parts = metadata["parts"]
        self.assertEqual({p["part"] for p in parts}, PARTS)
        density = 1.75 / sum(p["volume_m3"] for p in parts)
        for p in parts:
            self.assertAlmostEqual(p["mass_kg"], density*p["volume_m3"], places=10)
        expected = sum(p["mass_kg"] for p in parts)
        self.assertAlmostEqual(expected, 1.75, places=10)
        self.assertEqual(metadata["inertia"]["mass_kg"], 1.75)
        center = sum(p["mass_kg"] * np.array(p["center_d6_m"]) for p in parts) / expected
        np.testing.assert_allclose(center, metadata["inertia"]["center_d6_m"], atol=1e-12)
        xx, yy, zz, xy, xz, yz = metadata["inertia"]["fullinertia_kg_m2"]
        tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        for name in ("cad_robot.xml", "robot.xml", "arm_preview.xml", "scene_curved.xml", "scene_bumpy.xml"):
            with self.subTest(model=name):
                m = load_model_spec(MODEL/name).compile()
                body = m.body("l6_arm_linkage_d6")
                self.assertAlmostEqual(float(body.mass[0]), expected, places=10)
                np.testing.assert_allclose(body.ipos, center, atol=1e-12)
                axes = np.empty(9)
                mujoco.mju_quat2Mat(axes, body.iquat)
                axes = axes.reshape(3, 3)
                # MuJoCo's diagonalization introduces small numerical residuals.
                np.testing.assert_allclose(axes @ np.diag(body.inertia) @ axes.T,
                                           tensor, rtol=1e-6, atol=5e-10)
                self.assertTrue(np.all(body.inertia > 0))
                self.assertLessEqual(float(body.inertia.max()), float(body.inertia.sum()-body.inertia.max()) + 1e-12)

    def test_missing_authored_tcp_is_rejected_without_old_gun_fallback(self):
        spec = mujoco.MjSpec.from_file(str(MODEL/"scene.xml"))
        spec.delete(spec.site("wire_tip"))
        tool = AirCooledTool.load(MODEL)
        with self.assertRaisesRegex(ValueError, "one wire_tip site"):
            tool.validate_site(spec)

    def test_old_response_profile_rejects_the_new_model_identity(self):
        profile = json.loads((ROOT/"src/controls/config/weld_response_gun_20261124.json").read_text())
        self.assertEqual(scene_fingerprint(LEGACY/"robot.xml"), profile["scene_fingerprint"])
        for model in (MODEL, WATER):
            with self.subTest(model=model):
                identity = scene_fingerprint(model/"robot.xml")
                self.assertNotEqual(identity, profile["scene_fingerprint"])
                with self.assertRaisesRegex(ValueError, "scene_fingerprint does not match"):
                    WeldResponse(profile, None, dict(mapping_fingerprint=profile["mapping_fingerprint"], scene_fingerprint=identity))


if __name__ == "__main__":
    unittest.main()
