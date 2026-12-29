"""Bounded withdrawal from the mounted weld surface; no general clearance bypass."""
import numpy as np

POLICY = dict(version=1, arm_clearance_mm=2., wire_clearance_mm=.5,
              tcp_radius_mm=25., tcp_max_height_mm=35.)
WIRE = 'collision_d6_gun_wire'
SURFACES = {'preview_floor', 'mounted_steel_plane'}


def check_departure(geometry, raw, *, clearance_mm=None):
    # Normal joint/cable/stop checks still run, and even the wire must have its
    # normal near-weld gap. All other parts retain the full recovery clearance.
    geometry.check(raw, clearance_mm=POLICY['wire_clearance_mm'])
    contacts = geometry.inspect_contacts(POLICY['arm_clearance_mm'])
    for row in contacts:
        if row['blocked'] and not (WIRE in row['geom_names']
                and any(name in SURFACES for name in row['geom_names'])):
            raise ValueError('Weld withdrawal requires 2 mm arm clearance: '
                             + str(row['geom_names']))
    plane = geometry.surface
    normal = geometry.data.geom_xmat[plane].reshape(3, 3)[:, 2]
    tip = geometry.data.site('wire_tip').xpos
    height = float((tip - geometry.data.geom_xpos[plane]) @ normal) * 1000
    offset = tip - geometry.origin
    lateral = np.linalg.norm(offset - (offset @ normal) * normal) * 1000
    if not (.5 <= height <= POLICY['tcp_max_height_mm']
            and lateral <= POLICY['tcp_radius_mm']):
        raise ValueError('Weld withdrawal is outside the bounded weld-to-prep corridor')
    return height


def departure_path(geometry, start, goal, settings):
    """Return a checked outward route only when the wire needs near-weld clearance."""
    from .weld_plan import move_path
    from .path_sampling import geometry_times
    try:
        geometry.check(start, clearance_mm=2.)
        return None
    except ValueError:
        check_departure(geometry, start)
    geometry.check(goal, clearance_mm=2.)
    path = move_path(start, goal, settings)
    geometry.validate_path(path, pose_check=geometry.check_weld_departure)
    heights = [check_departure(geometry, path.sample(float(t))[0]) for t in geometry_times(path)]
    if min(np.diff(heights)) < -1e-3:
        raise ValueError('Weld withdrawal must move the wire outward toward the raised prep')
    return path, dict(version=1, route='checked outward weld withdrawal',
        waypoint_times_s=[path.duration], checked_edges=1, joint_order=None,
        clearance_mm=2., surface_departure=dict(POLICY))
