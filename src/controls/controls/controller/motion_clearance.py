"""Sampled steel-normal standoff evidence for checked mounted robot paths."""
import numpy as np


def fixed_robot_height(geometry):
    """Outward extent of the fixed chassis/electronics, including padded boxes."""
    surface=geometry.model.geom('preview_floor').id
    normal=geometry.data.geom_xmat[surface].reshape(3,3)[:,2]
    origin=geometry.data.geom_xpos[surface]
    best=0.
    for geom in np.flatnonzero(~geometry.arm_geoms):
        kind=int(geometry.model.geom_type[geom])
        if kind==int(geometry.mj.mjtGeom.mjGEOM_PLANE):continue
        rotation=geometry.data.geom_xmat[geom].reshape(3,3)
        direction=rotation.T @ normal
        offset=float((geometry.data.geom_xpos[geom]-origin) @ normal)
        if kind==int(geometry.mj.mjtGeom.mjGEOM_MESH):
            mesh=int(geometry.model.geom_dataid[geom])
            first=int(geometry.model.mesh_vertadr[mesh]);count=int(geometry.model.mesh_vertnum[mesh])
            support=float(np.max(geometry.model.mesh_vert[first:first+count] @ direction))
        elif kind==int(geometry.mj.mjtGeom.mjGEOM_BOX):
            support=float(geometry.model.geom_size[geom] @ np.abs(direction))
        else:raise ValueError(f'Unsupported clearance envelope geometry: {geometry.model.geom(geom).name}')
        best=max(best,(support+offset)*1000)
    return best


def path_clearance(geometry, path, required_clearance_mm):
    from .path_sampling import geometry_times
    times=geometry_times(path)
    surface=geometry.model.geom('preview_floor').id
    best_tcp=(float('inf'),0.)
    best_cad=(float('inf'),0.,'')
    tcp_max=-float('inf')
    arm_max=(-float('inf'),0.)
    geometry._set_pose(path.positions[0])
    fixed_height=fixed_robot_height(geometry)
    for t in times:
        geometry._set_pose(path.sample(float(t))[0])
        normal=geometry.data.geom_xmat[surface].reshape(3,3)[:,2]
        origin=geometry.data.geom_xpos[surface]
        tcp=float((geometry.data.site('wire_tip').xpos-origin) @ normal)*1000
        distance,name=geometry.surface_clearance()
        if tcp<best_tcp[0]:best_tcp=(tcp,float(t))
        if distance<best_cad[0]:best_cad=(distance,float(t),name)
        tcp_max=max(tcp_max,tcp)
        for body,vertices,_ in geometry.surface_support:
            rotation=geometry.data.xmat[body].reshape(3,3)
            height=float(np.max(vertices @ (rotation.T @ normal)
                         +(geometry.data.xpos[body]-origin) @ normal))*1000
            if height>arm_max[0]:arm_max=(height,float(t))
    return dict(frame='signed distance outward along the steel normal, not world vertical',
                required_arm_environment_clearance_mm=float(required_clearance_mm),
                minimum_tcp_standoff_mm=best_tcp[0],maximum_tcp_standoff_mm=tcp_max,
                minimum_tcp_time_s=best_tcp[1],minimum_arm_mesh_steel_clearance_mm=best_cad[0],
                maximum_arm_mesh_standoff_mm=arm_max[0],maximum_arm_mesh_time_s=arm_max[1],
                fixed_chassis_electronics_height_mm=fixed_height,
                maximum_robot_standoff_mm=max(arm_max[0],fixed_height),
                minimum_arm_mesh_time_s=best_cad[1],nearest_arm_geom=best_cad[2],
                geometry_sample_count=len(times),maximum_sample_raw_travel_deg=.1,
                scope='Nominal sampled CAD geometry; not continuous clearance or physical cable/shield qualification')


def motion_clearances(geometry, paths):
    return dict(schema='forge.motion_clearance',version=1,
                steel_surface_m=0.,prep_tcp_target_mm=32.,weld_tcp_target_mm=2.,
                prep_lift_from_weld_mm=30.,electronics_envelope_padding_mm=3.,
                mechanical_stop_minimum_mm=.1,
                stages={name:path_clearance(geometry,path,2. if name=='home' else .5)
                        for name,path in paths.items()})


def study_clearances(geometry, report):
    from .weld_plan import JointPath
    result=motion_clearances(geometry,{
        'approach':JointPath.from_document(report['welding']['lowering']['trajectory']),
        'weld':JointPath.from_document(report['welding']['weave']['trajectory'])})
    result['scene']=report['scene']
    result['recoveries']={row['name']:path_clearance(
        geometry,JointPath.from_document(row['trajectory']),2.)
        for row in report['routes'] if row['status']=='sampled_model_pass'}
    return result
