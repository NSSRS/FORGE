"""Offline fixed-chassis, all-six-drives-unpowered release and recovery study."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[3]


def build_passive(geometry, model_dir, destination):
    """Remove actuators and freeze chassis joints at the settled mounting transform.

    Mapping/cable bounds are monitors, never invented physical joint stops.
    The physical D3 equality remains active. Concave adjacent stops are monitored
    with triangle meshes; do not replace them with overlapping convex hull forces.
    """
    source = mj.MjModel.from_xml_path(str(model_dir/'scene.xml'))
    canonical = destination/'passive_model.xml'
    mj.mj_saveLastXML(str(canonical), source)
    tree = ET.parse(canonical)
    root = tree.getroot()
    root.find('compiler').set('meshdir', str(model_dir/'assets'))
    for name in ('keyframe', 'actuator', 'size', 'custom'):
        node = root.find(name)
        if node is not None: root.remove(node)
    for frame in root.findall('.//frame'):
        frame.set('pos', '0 0 0'); frame.set('quat', '1 0 0 0')
    for parent in root.iter():
        for child in list(parent):
            if child.tag == 'geom' and child.get('name') in ('steel_wall','recovery_surface'):
                parent.remove(child)
    model, data = geometry.model, geometry.data
    mj.mj_kinematics(model, data)
    for body in root.findall('.//body'):
        bid = model.body(body.get('name')).id
        if bid in geometry.arm_bodies: continue
        parent = int(model.body_parentid[bid])
        rotation = data.xmat[parent].reshape(3, 3)
        position = rotation.T @ (data.xpos[bid]-data.xpos[parent])
        quat = np.empty(4)
        inverse = data.xquat[parent].copy(); inverse[1:] *= -1
        mj.mju_mulQuat(quat, inverse, data.xquat[bid])
        body.set('pos', ' '.join(map(str,position)))
        body.set('quat', ' '.join(map(str,quat)))
        for joint in list(body):
            if joint.tag in ('freejoint','joint'): body.remove(joint)
    contact = root.find('contact')
    if contact is None: contact = ET.SubElement(root,'contact')
    # Fixing the chassis welds it to world, which changes MuJoCo's parent filter.
    # Preserve the original parent-body bearing exclusion explicitly.
    ET.SubElement(contact,'exclude',body1='body',body2='b2_arm_d1')
    option = root.find('option')
    option.set('timestep','.001'); option.set('integrator','implicitfast')
    option.set('iterations','100'); option.set('tolerance','1e-10')
    for equality in root.findall('./equality/connect'):
        equality.set('solref','.002 1')
    tree.write(canonical,encoding='utf-8',xml_declaration=True)
    passive = mj.MjModel.from_xml_path(str(canonical))
    state = mj.MjData(passive)
    for i in range(passive.njnt):
        name = passive.joint(i).name
        state.joint(name).qpos[:] = data.joint(name).qpos
    state.qvel[:] = 0
    mj.mj_forward(passive,state)
    if passive.nu or np.any(state.qfrc_actuator):
        raise ValueError('Passive model unexpectedly has actuator effort')
    np.testing.assert_allclose(state.body('body').xpos,data.body('body').xpos,atol=1e-8)
    np.testing.assert_allclose(state.site('wire_tip').xpos,data.site('wire_tip').xpos,atol=1e-7)
    return passive, state, canonical


def simulate_release(model, initial, geometry, scenario, max_seconds=20.):
    from motors.arm_calibration import DRIVES
    data = mj.MjData(model)
    data.qpos[:] = initial
    model.opt.gravity[:] = scenario['gravity_surface_frame_m_s2']
    addresses = [int(model.joint(name).qposadr[0]) for name in DRIVES]
    dofs = [int(model.joint(name).dofadr[0]) for name in DRIVES]
    sites = [model.site('closing_b4_2_arm_rod_d3_'+str(i)).id for i in (1,2)]
    gm,gd = geometry.model,geometry.data
    branch = geometry.closure.last.copy()
    seed = geometry.seed.copy()
    frames, quiet = [], 0.
    max_gap, max_effort = 0., 0.
    reason = 'No settled rest within time limit'
    status = 'not_settled'
    last_raw = None
    for step in range(round(max_seconds/model.opt.timestep)+1):
        mj.mj_forward(model,data)
        max_effort = max(max_effort,float(np.max(abs(data.qfrc_actuator),initial=0)))
        gap = float(np.linalg.norm(data.site_xpos[sites[0]]-data.site_xpos[sites[1]]))
        max_gap = max(max_gap,gap)
        if step % 5 == 0:
            degrees = np.rad2deg(data.qpos[addresses])
            raw = np.array([(angle-geometry.mapping.joints[str(i)]['model_intercept_deg'])/
                            geometry.mapping.joints[str(i)]['model_per_raw'] for i,angle in enumerate(degrees,1)])
            last_raw = raw
            frames.append(dict(time_s=float(data.time),qpos=data.qpos.tolist(),model_deg=degrees.tolist()))
            speed = float(np.max(abs(np.rad2deg(data.qvel[dofs]))))
            if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
                status,reason='invalid_dynamics','Nonfinite state or MuJoCo solver warning'; break
            if gap > .001:
                status,reason='invalid_dynamics',f'D3 closure gap exceeds 1 mm: {gap*1000:.3f} mm'; break
            outside=[]
            for i,value in enumerate(raw,1):
                low,high=geometry.mapping.raw_limits(i)
                if not low <= value <= high: outside.append(f'A{i}')
            if outside:
                status,reason='blocked_bound','Passive release reaches existing mapping/cable boundary: '+', '.join(outside); break
            # Audit the integrated configuration without projecting or resetting it.
            gd.qpos[:] = seed
            for j in range(model.njnt):
                name=model.joint(j).name
                gd.joint(name).qpos[:] = data.joint(name).qpos
            mj.mj_kinematics(gm,gd); mj.mj_collision(gm,gd)
            contacts=geometry.inspect_contacts(0.)
            penetrating=[r for r in contacts if r['distance_mm'] < -.5]
            if penetrating:
                first=min(penetrating,key=lambda r:r['distance_mm'])
                status,reason='blocked_contact',f"Contact penetration >0.5 mm: {first['geom_names']} ({first['distance_mm']:.3f} mm)"; break
            stops=list(geometry.stops.measure())
            near=[r for r in stops if r['distance_mm'] < .1]
            if near:
                status,reason='blocked_mechanical_stop',f"Passive release reaches triangle-mesh stop: {near[0]['geom_names']} ({near[0]['distance_mm']:.3f} mm)"; break
            quiet = quiet+.005 if speed < .5 else 0.
            if quiet >= 1.:
                try:
                    geometry.closure.last=gd.qpos.copy()
                    geometry.check(raw,clearance_mm=2.)
                    status,reason='settled_clear','Below 0.5 deg/s for 1 s and strict 2 mm recovery-start clearance'
                except ValueError as exc:
                    status,reason='settled_blocked',str(exc)
                break
        if step < round(max_seconds/model.opt.timestep): mj.mj_step(model,data)
    geometry.closure.last=branch
    gd.qpos[:]=seed
    row=dict(scenario,status=status,reason=reason,duration_s=float(data.time),
             final_raw_deg=last_raw.tolist(),final_model_deg=np.rad2deg(data.qpos[addresses]).tolist(),
             max_actuator_effort_nm=max_effort,max_d3_gap_mm=max_gap*1000,
             final_max_drive_speed_deg_s=float(np.max(abs(np.rad2deg(data.qvel[dofs])))),frames=frames)
    print(scenario['name']+': '+status+' / '+reason,flush=True)
    return row


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'build/simulation/mounted_recovery_v2')
    parser.add_argument('--samples',type=int,default=256)
    parser.add_argument('--seconds',type=float,default=20.)
    parser.add_argument('--head-up-only',action='store_true')
    args=parser.parse_args(argv)
    output=args.output.resolve(); output.mkdir(parents=True,exist_ok=True)
    from .recovery_scenarios import materialize_scene,mounting_scenarios
    model_dir,scene=materialize_scene('apg35f_air',ROOT/'src/robot_description/config/electronics_platform_20261229.json',output/'models')
    os.environ.update(FORGE_MODEL_DIR=str(model_dir),FORGE_WELDING_GUN='apg35f_air',FORGE_TOOL_MANAGED_CONTEXT='1')
    from motors.arm_calibration import CalibrationMap
    from controls.controller.mounted_geometry import MountedGeometry
    from controls.controller.mounted_recovery import search,checked_routes
    from controls.controller.limits import motor_constraints
    mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
    geometry=MountedGeometry(mapping)
    reference=[0.,20.,-18.,0.,78.,0.]
    raw=np.array([mapping.raw(i,q) for i,q in enumerate(reference,1)])
    geometry.check(raw,clearance_mm=2.)
    passive,data,path=build_passive(geometry,model_dir,output)
    initial=data.qpos.copy()
    scenarios=[s for s in mounting_scenarios() if s['tilt_deg']>=90 and (not args.head_up_only or s['heading_deg']==0)]
    release=[]
    for scenario in scenarios:
        release.append(simulate_release(passive,initial,geometry,scenario,args.seconds))
        (output/'release-progress.json').write_text(json.dumps(release,indent=2)+'\n')
    geometry.data.qpos[:]=geometry.seed;geometry.closure.last=geometry.seed.copy()
    constraints=motor_constraints(ROOT,30.,profile='weld')
    baseline,candidate,vertical,_,search_info=search(geometry,mounting_scenarios(),constraints,args.samples,20261229)
    routes=[]
    for row in release:
        if row['status']=='settled_clear':
            target=vertical if row['tilt_deg']==90 else candidate
            result=checked_routes(geometry,[(row['name'],row['final_raw_deg'])],np.asarray(target['raw_deg']),constraints)[0]
        else:
            result=dict(name=row['name'],status='blocked',reason=row['reason'])
        result['target_family']='vertical' if row['tilt_deg']==90 else 'overhang'
        routes.append(result)
    report=dict(schema='forge.passive_mounted_recovery',version=2,created_utc=datetime.now(timezone.utc).isoformat(),
        status='simulation_review_with_blocked_cases' if any(r['status']!='sampled_model_pass' for r in routes) else 'sampled_simulation_candidate',
        motion_authorized=False,hardware_qualified=False,production_qualified=False,
        scene=scene,mapping_fingerprint=mapping.fingerprint,passive_model=path.name,
        release_initial_model_deg=reference,release_initial_qpos=initial.tolist(),
        release_initial_note='Artificial release seed only; recovery may begin only at a settled, collision-clear endpoint.',
        passive_assumptions=dict(actuator_count=passive.nu,all_six_backdrivable=True,
            drive_damping_nm_s_rad=passive.dof_damping[[int(passive.joint(n).dofadr[0]) for n in ('b2_arm_d1','b3_arm_d2','b4_arm_d3','b5_arm_d4','b6_arm_d5','b7_arm_d6')]].tolist(),
            friction_note='Existing CAD defaults: 0.1 Nm frictionloss; unmeasured. No cable forces, gearbox characterization or brake.',
            bounds_note='Software/cable bounds terminate the release; they are not simulated physical brakes or fabricated stops.'),
        release=release,routes=routes,existing_standby=baseline,candidate=candidate,vertical_candidate=vertical,search=search_info,
        limitations=['One release seed per scenario; friction and inertia remain provisional.',
                     'Blocked release ends at first invalid event; it is not a predicted settled rest.',
                     'D3 equality integrates dynamically; no kinematic closure projection during release.',
                     'Adjacent stop contact terminates the release; no unvalidated convex-hull stop response is simulated.',
                     'Candidate targets are collision-checked geometry, not demonstrated recovery from blocked starts.'])
    (output/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(report=str(output/'report.json'),status=report['status'],release_states={s:sum(r['status']==s for r in release) for s in set(r['status'] for r in release)})),flush=True)


if __name__=='__main__': main()
