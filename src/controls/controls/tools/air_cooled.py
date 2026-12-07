"""APG35F geometry adapter; water-cooled constants and routines remain separate."""

from dataclasses import dataclass
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np


@dataclass(frozen=True)
class AirCooledTool:
    """Read the corrected gun's authored TCP and estimated inertia metadata."""

    model_directory: Path
    geometry: dict

    @classmethod
    def load(cls, directory=None):
        from simulation.paths import MODEL_DIR
        from robot_description.tool_profiles import profile_document

        directory = Path(MODEL_DIR if directory is None else directory)
        geometry = json.loads((directory / "tool_geometry.json").read_text())
        if (geometry.get("schema") != "forge.tool_geometry"
                or geometry.get("version") != 2
                or geometry.get("body") != "l6_arm_linkage_d6"):
            raise ValueError("APG35F requires its corrected version-2 tool geometry")
        profile = profile_document("apg35f_air")
        for field in ("wire_tip_d6_m", "wire_axis_d6"):
            if not np.allclose(geometry[field], profile[field], rtol=0, atol=1e-12):
                raise ValueError("APG35F model and selected tool profile disagree: " + field)
        return cls(directory, geometry)

    def validate_site(self, spec):
        body = spec.body(self.geometry["body"])
        sites = [site for site in spec.sites if site.name == "wire_tip"]
        if len(sites) != 1 or sum(site.name == "wire_tip" for site in body.sites) != 1:
            raise ValueError("APG35F model must author one wire_tip site on its D6 body")
        site = sites[0]
        if not np.allclose(site.pos, self.geometry["wire_tip_d6_m"], rtol=0, atol=1e-12):
            raise ValueError("APG35F authored wire_tip differs from its geometry data")
        # Compile-time zaxis is represented by an orientation specification;
        # the compiled site direction is checked after MuJoCo resolves it.


def floor_scene(seam_length=.072):
    """Build the APG35F floor scene with the corrected, authored tool frame."""
    from controls.simulation.weave_xy_z import SEAM_XY, SEAM_WIDTH, check_arm_contacts
    from simulation.arm_closure import ArmClosure
    from simulation.arm_sweep import descendant_bodies
    from simulation.preview_sim import ARM_DRIVES

    tool = AirCooledTool.load()
    spec = mj.MjSpec.from_file(str(tool.model_directory / "scene.xml"))
    if sys.platform == "win32":
        names = {Path(asset.file).name for asset in spec.meshes if asset.file}
        spec.assets.update({name: (tool.model_directory / spec.meshdir / name).read_bytes()
                            for name in names})
    tool.validate_site(spec)
    wall = spec.geom("steel_wall")
    wall_face = wall.pos[1] + wall.size[1]
    spec.delete(wall)
    x, y = SEAM_XY
    spec.worldbody.add_site(name="floor_seam", type=mj.mjtGeom.mjGEOM_BOX,
        pos=[x + seam_length/2, y, 0], size=[seam_length/2, SEAM_WIDTH/2, .00003],
        rgba=[.70, .47, .22, 1])
    rod_constraint = next(eq for eq in spec.equalities
                         if eq.name1 == "closing_b4_2_arm_rod_d3_1")
    spec.option.timestep = .001
    rod_constraint.solref[0] = 2 * spec.option.timestep
    model = spec.compile()
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, model.site("wire_tip").quat)
    expected_axis = np.asarray(tool.geometry["wire_axis_d6"], dtype=float)
    expected_axis /= np.linalg.norm(expected_axis)
    if not np.allclose(rotation.reshape(3, 3)[:, 2], expected_axis, rtol=0, atol=1e-10):
        raise ValueError("APG35F authored wire axis differs from its geometry data")
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("terrain_spawn").id)
    height = data.qpos[1] - wall_face
    data.qpos[:3] = [0, 0, height]
    mj.mju_mulQuat(data.qpos[3:7], np.full(4, .5), data.qpos[3:7].copy())
    closure = ArmClosure(model, data)
    pose = [0, 20, -18, 0, 78, 0]
    for name, angle in zip(ARM_DRIVES, np.deg2rad(pose)):
        data.joint(name).qpos[0] = data.actuator(name + "_target").ctrl[0] = angle
    if not closure.apply(data):
        raise RuntimeError("APG35F approach pose cannot close the D3 linkage")
    mj.mj_forward(model, data)
    bodies = descendant_bodies(model, model.body(ARM_DRIVES[0]).id)
    for _ in range(round(1 / model.opt.timestep)):
        mj.mj_step(model, data)
        check_arm_contacts(model, data, bodies)
    mj.mj_forward(model, data)
    return model, data
