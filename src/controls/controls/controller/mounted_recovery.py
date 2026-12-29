"""Deterministic, simulation-only recovery design for vertical and inverted mounts.

Reuses the controller's bounds, D3 closure, stop/clearance checks, recovery route
search and coupled acceleration budget. It never imports a motor owner.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

ROOT = Path(__file__).resolve().parents[4]


def static_response(geometry, raw):
    """Signed shaft torque per orthogonal 9.81 m/s² gravity; preserves gravity."""
    from .limits import reduced_dynamics
    original = geometry.model.opt.gravity.copy()
    try:
        rows = []
        for axis in range(3):
            geometry.model.opt.gravity[:] = 0
            geometry.model.opt.gravity[axis] = 9.81
            _, bias = reduced_dynamics(geometry, raw, pose_check=geometry._set_pose)
            rows.append(bias)
        return np.asarray(rows)
    finally:
        geometry.model.opt.gravity[:] = original
        geometry.mj.mj_forward(geometry.model, geometry.data)


def response_summary(response, scenarios, rated, budget):
    envelope = np.linalg.norm(response, axis=0)
    rows = []
    for scenario in scenarios:
        bias = np.asarray(scenario['gravity_surface_frame_m_s2']) @ response / 9.81
        rows.append(dict(scenario, static_torque_nm=bias.tolist(),
                         max_rated_fraction=float(max(abs(bias)/rated)),
                         max_planning_fraction=float(max(abs(bias)/budget))))
    return dict(all_direction_static_nm=envelope.tolist(),
                all_direction_rated_fraction=(envelope/rated).tolist(),
                all_direction_planning_fraction=(envelope/budget).tolist(), scenarios=rows)


def checked_routes(geometry, starts, target, constraints):
    from .limits import dynamics_constraints
    from .path_sampling import geometry_times
    from .recovery import recovery_path
    from .weld_plan import Settings, retime, speed_report
    settings = Settings(max_speed_deg_s=30., max_accel_deg_s2=30., limit_profile='weld')
    speed_cap = np.minimum(30., [r['native_guarded_speed_deg_s'] for r in constraints['joints']])
    results = []
    for name, start in starts:
        row = dict(name=name, start_raw_deg=np.asarray(start).tolist(), status='blocked')
        try:
            path, routing = recovery_path(geometry, start, target, settings)
            samples = path.curve(geometry_times(path, max_step_deg=2.))
            geometry.wall_gravity_envelope = True
            dynamics = dynamics_constraints(geometry, samples, constraints,
                                            pose_check=geometry._set_pose)
            path, scale = retime(path, speed_cap, np.asarray(dynamics['raw_acceleration_deg_s2']))
            speed = speed_report(path, settings, speed_cap, np.asarray(dynamics['raw_acceleration_deg_s2']))
            if not speed['within_limits']:
                raise ValueError('Retimed route exceeds the coupled model limits')
            geometry.validate_path(path, clearance_mm=2.)
            row.update(status='sampled_model_pass', duration_s=path.duration, route=routing,
                       dynamics=dynamics, retiming_factor=scale, speed=speed,
                       geometry_sample_count=len(geometry_times(path)),
                       trajectory=path.document())
        except ValueError as exc:
            row['reason'] = str(exc)
        finally:
            geometry.wall_gravity_envelope = False
        results.append(row)
        print(f"Route {name}: {row['status']}", flush=True)
    return results


def search(geometry, scenarios, constraints, count, seed):
    from scipy.stats import qmc
    rated = np.array([r['rated_output_torque_nm'] for r in constraints['joints']])
    budget = np.array([r['torque_budget_nm'] for r in constraints['joints']])
    reference = np.array([0.,20.,-18.,0.,78.,0.])
    raw = lambda q: np.array([geometry.mapping.raw(i,float(a)) for i,a in enumerate(q,1)])
    bounds=[]
    for i in range(1,7):
        lo,hi = geometry.mapping.raw_limits(i)
        values = [geometry.mapping.joints[str(i)]['model_per_raw']*v + geometry.mapping.joints[str(i)]['model_intercept_deg'] for v in (lo,hi)]
        bounds.append([min(values)+3., max(values)-3.])
    bounds=np.asarray(bounds)
    # Search moderate wrist/base branches first; no encoder wrapping or bound changes.
    bounds[[0,3,5],0]=np.maximum(bounds[[0,3,5],0],-150.)
    bounds[[0,3,5],1]=np.minimum(bounds[[0,3,5],1],150.)
    saved_q, saved_branch=geometry.data.qpos.copy(),geometry.closure.last.copy()
    failures=Counter()
    feasible=[]
    evaluated=0

    def evaluate(q):
        nonlocal evaluated
        evaluated+=1
        geometry.data.qpos[:]=saved_q
        geometry.closure.last=saved_branch.copy()
        try:
            r=raw(q)
            geometry.check(r,clearance_mm=2.)
            response=static_response(geometry,r)
            tip=geometry.data.site('wire_tip').xpos.copy()
            shoulder=geometry.data.body('b2_arm_d1').xpos.copy()
            reach=float(np.linalg.norm(tip-shoulder))
            worst=float(max(np.linalg.norm(response,axis=0)/rated))
            # Prefer low continuous load, then compactness and small cable excursion.
            score=worst + .12*reach + .015*float(np.mean(abs(q[[0,3,5]])/180.))
            item=dict(model_deg=np.asarray(q).tolist(),raw_deg=r.tolist(),score=score,
                      tip_reach_m=reach,tip_surface_frame_m=tip.tolist(),
                      static=response_summary(response,scenarios,rated,budget))
            feasible.append(item)
            return item
        except ValueError as exc:
            failures[str(exc).split(':',1)[0]]+=1
            return None

    baseline=evaluate(reference)
    if baseline is None:
        raise ValueError('Existing standby is blocked by the updated study scene; inspect CAD/surface before searching')
    points=qmc.Sobol(6,scramble=True,seed=seed).random_base2(int(math.ceil(math.log2(count))))[:count]
    for index, point in enumerate(points):
        evaluate(bounds[:,0]+point*np.diff(bounds,axis=1).ravel())
        if (index+1)%128==0:
            print(f"Search {index+1}/{count}: {len(feasible)} clear poses",flush=True)
    rng=np.random.default_rng(seed)
    for radius in (18.,6.,2.):
        anchors=sorted(feasible,key=lambda r:r['score'])[:3]
        for anchor in anchors:
            for _ in range(32):
                q=np.clip(np.asarray(anchor['model_deg'])+rng.normal(0,radius,6),bounds[:,0],bounds[:,1])
                evaluate(q)
        print(f"Refinement {radius:g} deg: best score {min(r['score'] for r in feasible):.4f}",flush=True)
    best=min(feasible,key=lambda row:row['score'])
    def vertical_score(row):
        loads=[s['max_rated_fraction'] for s in row['static']['scenarios'] if s['tilt_deg']==90]
        return max(loads)+.12*row['tip_reach_m']+.015*np.mean(abs(np.asarray(row['model_deg'])[[0,3,5]])/180.)
    vertical=min(feasible,key=vertical_score)
    # Two additional synthetic starts exercise the same model branch. They are
    # explicitly not recorded feedback or evidence of arbitrary-start coverage.
    starts=[('existing_air_standby',raw(reference))]
    for name,delta in (('synthetic_left',-25.),('synthetic_right',25.)):
        q=reference.copy(); q[0]+=delta; q[1]+=10.; starts.append((name,raw(q)))
    return baseline,best,vertical,starts,dict(evaluated=evaluated,clear_pose_count=len(feasible),
        rejected=dict(failures),seed=seed,search_model_bounds_deg=bounds.tolist(),
        objective='max(all-direction gravity torque / rated torque) + 0.12*TCP reach(m) + 0.015*mean(abs(A1,A4,A6)/180)',
        scope='Bounded sampled search, not a global optimum; 3 degree raw-bound inset.')


def render_comparison(geometry, baseline, candidate, output, vertical=None):
    """Show the physical mount orientations with world gravity down; never step physics."""
    import mujoco as mj
    from PIL import Image, ImageDraw
    from scipy.spatial.transform import Rotation
    data,model=geometry.data,geometry.model
    base_q=data.qpos[:7].copy()
    floor=model.geom('preview_floor').id
    steel=model.geom('preview_floor').id
    plane_pos=model.geom_pos[steel].copy()
    plane_quat=model.geom_quat[steel].copy()
    old_floor_rgba=model.geom_rgba[floor].copy()
    model.geom_sameframe[steel]=0
    # Keep robot-scale clipping for the static candidate preview.
    model.stat.extent=2.
    model.vis.map.znear=.005
    model.vis.map.zfar=50.
    model.vis.global_.offwidth=720
    model.vis.global_.offheight=540
    canvas=Image.new('RGB',(720*3,590*2),'#f0f2f3')
    with mj.Renderer(model,height=540,width=720) as renderer:
        for index,(tilt,pose,label) in enumerate((
            (90,baseline,'Existing / vertical'),(90,vertical or candidate,'Vertical candidate'),
            (135,candidate,'Candidate / 45 past vertical'),(150,candidate,'Candidate / 60 past vertical'),
            (165,candidate,'Candidate / 75 past vertical'),(180,candidate,'Candidate / ceiling'))):
            data.qpos[:7]=base_q
            geometry.closure.last=data.qpos.copy()
            geometry._set_pose(pose['raw_deg'])
            # Surface +X rotates upwards for the head-up mounting.
            rotation=Rotation.from_euler('y',-tilt,degrees=True)
            quat=rotation.as_quat(scalar_first=True)
            data.qpos[:3]=rotation.apply(base_q[:3])
            mj.mju_mulQuat(data.qpos[3:7],quat,base_q[3:7])
            model.geom_pos[steel]=rotation.apply(plane_pos)
            mj.mju_mulQuat(model.geom_quat[steel],quat,plane_quat)
            mj.mj_forward(model,data)
            cam=mj.MjvCamera()
            visible=np.flatnonzero((model.geom_group==2)|(np.array([model.geom(i).name.startswith('electronics_') for i in range(model.ngeom)])))
            points=data.geom_xpos[visible]
            cam.lookat[:]=(points.min(axis=0)+points.max(axis=0))/2
            cam.distance=max(1.6,2.*float(np.max(np.ptp(points,axis=0))))
            view=rotation.apply([0.,-.8,1.]) + np.array([0.,0.,.25])
            cam.azimuth=math.degrees(math.atan2(-view[1],-view[0]))
            cam.elevation=-math.degrees(math.asin(view[2]/np.linalg.norm(view)))
            opt=mj.MjvOption(); opt.geomgroup[3]=0
            renderer.update_scene(data,camera=cam,scene_option=opt)
            tile=Image.fromarray(renderer.render())
            x,y=(index%3)*720,(index//3)*590
            canvas.paste(tile,(x,y+50))
            ImageDraw.Draw(canvas).text((x+16,y+16),label,fill='#17252e',font_size=21)
    canvas.save(output/'mounted_recovery.png')
    data.qpos[:7]=base_q
    model.geom_pos[steel]=plane_pos;model.geom_quat[steel]=plane_quat
    model.geom_rgba[floor]=old_floor_rgba
    geometry.closure.last=data.qpos.copy()
    geometry._set_pose(candidate['raw_deg'])


def main(argv=None):
    """Compatibility entry point for the corrected passive-start study."""
    from .mounted_weld_recovery import main as passive_main
    return passive_main(argv)
