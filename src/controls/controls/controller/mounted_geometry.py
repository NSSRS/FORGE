"""Strict steel clearance for the offline mounted study, including visual CAD."""
import numpy as np
from .weld_plan import WeldGeometry


class MountedGeometry(WeldGeometry):
    def check_weld_departure(self, raw, *, clearance_mm=None):
        from .weld_departure import check_departure
        return check_departure(self, raw, clearance_mm=clearance_mm)

    def __init__(self, mapping, **kwargs):
        super().__init__(mapping, **kwargs)
        self.surface = self.model.geom('preview_floor').id
        self.surface_meshes = []
        by_body = {}
        for geom in np.flatnonzero(self.arm_geoms):
            mesh = int(self.model.geom_dataid[geom])
            if int(self.model.geom_type[geom]) != int(self.mj.mjtGeom.mjGEOM_MESH):
                continue
            start = int(self.model.mesh_vertadr[mesh])
            count = int(self.model.mesh_vertnum[mesh])
            vertices = self.model.mesh_vert[start:start+count].copy()
            self.surface_meshes.append((geom, vertices))
            rotation = np.empty(9)
            self.mj.mju_quat2Mat(rotation, self.model.geom_quat[geom])
            local = vertices @ rotation.reshape(3, 3).T + self.model.geom_pos[geom]
            body = int(self.model.geom_bodyid[geom])
            by_body.setdefault(body, []).append((local, np.full(count, geom)))
        # An affine plane distance attains its minimum on the convex hull.
        # Reduce query cost without changing the exact mesh/plane minimum.
        from scipy.spatial import ConvexHull, QhullError
        self.surface_support = []
        for body, parts in by_body.items():
            points = np.vstack([p for p, _ in parts])
            geoms = np.concatenate([g for _, g in parts])
            try: indices = ConvexHull(points).vertices
            except QhullError: indices = np.arange(len(points))
            self.surface_support.append((body, points[indices], geoms[indices]))

    def surface_clearance(self):
        """Minimum signed CAD vertex distance to the compiled infinite steel plane."""
        normal = self.data.geom_xmat[self.surface].reshape(3, 3)[:, 2]
        origin = self.data.geom_xpos[self.surface]
        best = (float('inf'), '')
        for body, vertices, geoms in self.surface_support:
            rotation = self.data.xmat[body].reshape(3, 3)
            distances = vertices @ (rotation.T @ normal) + (self.data.xpos[body]-origin) @ normal
            index = int(np.argmin(distances))
            distance = float(distances[index]) * 1000
            if distance < best[0]: best = (distance, self.model.geom(int(geoms[index])).name)
        return best

    def inspect_contacts(self, clearance_mm):
        rows = super().inspect_contacts(clearance_mm)
        for row in rows:
            if 'preview_floor' in row['geom_names']:
                row['blocked'] = row['warning'] and self.enforce_spatial_clearance
        distance, name = self.surface_clearance()
        if distance < clearance_mm:
            rows.append(dict(geom_names=['mounted_steel_plane', name], distance_mm=distance,
                             convex_distance_mm=distance, basis='signed CAD vertex/plane',
                             warning=True, blocked=self.enforce_spatial_clearance))
        return rows
