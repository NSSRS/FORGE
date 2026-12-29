"""Stationary hanging start, checked preparation, and the original welding pose."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[3]


def build_sequence(start,route,welding):
    """Playback has no release integration or oscillation frames."""
    from controls.controller.weld_plan import JointPath
    prep=welding['prep']['raw_deg'];weld=welding['weld_start']['raw_deg']
    if start['status']!='static_hang_checked':
        return [dict(name='START UNRESOLVED - PREP ONLY',duration=4.,pose=prep)]
    if route['status']!='sampled_model_pass':
        return [dict(name='STATIC HANG - ROUTE BLOCKED',duration=4.,pose=start['raw_deg'])]
    recovery=JointPath.from_document(route['trajectory'])
    lowering=JointPath.from_document(welding['lowering']['trajectory'])
    weave=JointPath.from_document(welding['weave']['trajectory'])
    np.testing.assert_allclose(recovery.positions[0],start['raw_deg'],atol=1e-8,rtol=0)
    np.testing.assert_allclose(recovery.positions[-1],prep,atol=1e-8,rtol=0)
    np.testing.assert_allclose(lowering.positions[0],prep,atol=1e-8,rtol=0)
    np.testing.assert_allclose(lowering.positions[-1],weld,atol=1e-8,rtol=0)
    np.testing.assert_allclose(weave.positions[0],weld,atol=1e-8,rtol=0)
    return [dict(name='STATIC HANG - zero velocity',duration=2.,pose=start['raw_deg']),
            dict(name='RECOVER TO PREP',duration=recovery.duration,path=recovery),
            dict(name='PREP - 30 mm above weld point',duration=2.,pose=prep),
            dict(name='LOWER TO ORIGINAL WELD POSE',duration=lowering.duration,path=lowering),
            dict(name='ORIGINAL WELD READY',duration=2.,pose=weld),
            dict(name='WELD MOTION PREVIEW - no arc',duration=3*weave.duration,path=weave,repeat=True),
            dict(name='WELD READY HOLD',duration=2.,pose=weld)]


def sample_sequence(sequence,elapsed):
    t=max(0.,float(elapsed))
    for i,phase in enumerate(sequence):
        if t<=phase['duration'] or i==len(sequence)-1:
            if 'pose' in phase:return np.asarray(phase['pose']),np.zeros(6),phase['name']
            path=phase['path']
            raw,velocity=path.sample(t%path.duration if phase.get('repeat') else min(t,path.duration))
            return raw,velocity,phase['name']
        t-=phase['duration']
    raise AssertionError('Empty review sequence')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report',type=Path,default=ROOT/'build/simulation/mounted_recovery_v3/report.json')
    parser.add_argument('--family',choices=('vertical','overhang'),default='overhang')
    parser.add_argument('--seconds',type=float)
    args=parser.parse_args(argv)
    report=json.loads(args.report.read_text())
    if report.get('schema')!='forge.static_hang_weld_recovery' or report.get('version')!=3:
        raise ValueError('Require a static-hang and weld-readiness report')
    model_path=args.report.parent/report['passive_model']
    if hashlib.sha256(model_path.read_bytes()).hexdigest()!=report['passive_model_sha256']:
        raise ValueError('Review model changed')
    import mujoco as mj
    import glfw
    from simulation.arm_closure import ArmClosure
    from simulation.weave_viewer import weave_viewer
    from simulation.passive_recovery_viewer import rotation_for,rotate_scene
    from motors.arm_calibration import DRIVES,CalibrationMap
    mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
    if mapping.fingerprint!=report['mapping_fingerprint']:raise ValueError('Calibration changed')
    model=mj.MjModel.from_xml_path(str(model_path));data=mj.MjData(model)
    data.qpos[:]=report['reference_qpos'];closure=ArmClosure(model,data)
    model.stat.extent=2.;model.vis.map.znear=.005;model.vis.map.zfar=50.
    rows=report['static_starts'];welding=report['welding']
    sequences=[build_sequence(s,r,welding) for s,r in zip(rows,report['routes'])]
    index=next(i for i,r in enumerate(rows) if r['tilt_deg']==(90 if args.family=='vertical' else 135) and r['heading_deg']==0)
    state=dict(index=index,elapsed=0.,playing=True,fit=True,mode='sequence',help=False)
    visible=np.flatnonzero((model.geom_group==2)|np.array([model.geom(i).name.startswith('electronics_') for i in range(model.ngeom)]))
    def pose(raw):
        data.qpos[:]=report['reference_qpos'];closure.last=data.qpos.copy()
        for i,name in enumerate(DRIVES,1):data.joint(name).qpos[0]=math.radians(mapping.model(i,float(raw[i-1])))
        if not closure.apply(data):raise ValueError('Review pose cannot close D3')
        data.qvel[:]=0;mj.mj_forward(model,data)
    def select(tilt,heading):
        found=[i for i,r in enumerate(rows) if r['tilt_deg']==tilt and r['heading_deg']==heading]
        if not found:found=[i for i,r in enumerate(rows) if r['tilt_deg']==tilt]
        if found:state.update(index=found[0],elapsed=0.,fit=True,mode='sequence')
    def key(window,code,scancode,action,mods):
        if action not in (glfw.PRESS,glfw.REPEAT):return
        row=rows[state['index']]
        if code==glfw.KEY_SPACE and action==glfw.PRESS:state['playing']=not state['playing']
        elif code==glfw.KEY_TAB and action==glfw.PRESS:state['help']=not state['help']
        elif code in (glfw.KEY_T,glfw.KEY_W,glfw.KEY_S) and action==glfw.PRESS:
            mode={glfw.KEY_T:'prep',glfw.KEY_W:'weld',glfw.KEY_S:'hang'}[code]
            state['mode']='sequence' if state['mode']==mode else mode
        elif glfw.KEY_1<=code<=glfw.KEY_5:select((90,135,150,165,180)[code-glfw.KEY_1],row['heading_deg'])
        elif code==glfw.KEY_H and action==glfw.PRESS:select(row['tilt_deg'],(row['heading_deg']+90)%360)
        elif code==glfw.KEY_N and action==glfw.PRESS:state.update(index=(state['index']+1)%len(rows),elapsed=0.,fit=True,mode='sequence')
        elif code==glfw.KEY_R:state.update(elapsed=0.,playing=True,mode='sequence')
        elif code==glfw.KEY_F:state['fit']=True
        elif code in (glfw.KEY_LEFT,glfw.KEY_RIGHT):
            state['playing']=False;state['elapsed']=max(0.,state['elapsed']+(-.25 if code==glfw.KEY_LEFT else .25))
    title='FORGE | '+args.family.capitalize()+' | STATIC HANG TO WELD'
    with weave_viewer(model,[0,0,0],1.8,90,-25) as render:
        window=render.window;glfw.set_window_title(window,title)
        x,y,w,h=glfw.get_monitor_workarea(glfw.get_primary_monitor())
        width=max(600,(w-36)//2);height=max(500,h-130)
        glfw.set_window_size(window,width,height);glfw.set_window_pos(window,x+12+(0 if args.family=='vertical' else width+12),y+35)
        glfw.set_key_callback(window,key);render.option.geomgroup[3:]=0
        previous=started=time.monotonic();frames=0
        while args.seconds is None or time.monotonic()-started<args.seconds:
            now=time.monotonic();delta=min(.1,now-previous);previous=now
            row=rows[state['index']];sequence=sequences[state['index']];rotation=rotation_for(row)
            total=sum(p['duration'] for p in sequence)
            if state['playing'] and state['mode']=='sequence':state['elapsed']=(state['elapsed']+delta)%total
            raw,velocity,phase=sample_sequence(sequence,min(state['elapsed'],total))
            if state['mode']=='prep':raw=np.asarray(welding['prep']['raw_deg']);phase='PREP ONLY - weld-aligned'
            elif state['mode']=='weld':raw=np.asarray(welding['weld_start']['raw_deg']);phase='ORIGINAL WELD POSE ONLY'
            elif state['mode']=='hang':
                if row['status']=='static_hang_checked':raw=np.asarray(row['raw_deg']);phase='STATIC HANG ONLY - zero velocity'
                else:raw=np.asarray(welding['prep']['raw_deg']);phase='HANG UNRESOLVED - PREP ONLY'
            if state['fit']:
                fit_poses=[welding['prep']['raw_deg'],welding['weld_start']['raw_deg']]
                if row['status']=='static_hang_checked':fit_poses.append(row['raw_deg'])
                points=[]
                for q in fit_poses:pose(q);points.append(data.geom_xpos[visible] @ rotation.T)
                points=np.vstack(points)
                render.camera.lookat[:]=(points.min(axis=0)+points.max(axis=0))/2
                render.camera.distance=max(1.8,2.25*float(np.max(np.ptp(points,axis=0))))
                view=rotation @ np.array([0,-.8,1.])+[0,0,.25]
                render.camera.azimuth=math.degrees(math.atan2(-view[1],-view[0]));render.camera.elevation=-math.degrees(math.asin(view[2]/np.linalg.norm(view)))
                state['fit']=False
            pose(raw)
            labels='Mount\nStage\nTime\nReview\nKeys'
            status='Complete path checked' if report['routes'][state['index']]['status']=='sampled_model_pass' else 'Unresolved start / route'
            values=(f"{row['tilt_deg']:g} deg / heading {row['heading_deg']:g}\n{phase}\n{state['elapsed']:.2f} / {total:.2f} s\n{status}\nSpace pause | S hang | T prep | W weld")
            if state['help']:
                labels+='\n1 / 2 / 3 / 4 / 5\nH / N\nR / F\nLeft / Right'
                values+='\n90 / 135 / 150 / 165 / 180 deg\nHeading / next case\nRestart / fit\nScrub 0.25 s'
            def draw(scene):
                rotate_scene(scene,rotation)
                def line(a,b,color,width=.003):
                    if scene.ngeom>=scene.maxgeom:return
                    geom=scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_LINE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array(color))
                    mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_LINE,width,rotation @ np.asarray(a),rotation @ np.asarray(b));scene.ngeom+=1
                origin=np.array([*welding['seam_xy_m'],welding['wire_gap_m']])
                line(origin+[0,-.015,0],origin+[0,.015,0],[0.,1.,.9,1.])
                line(origin,origin+[0,0,welding['prep_lift_m']],[1.,.8,.1,1.])
                if scene.ngeom<scene.maxgeom:
                    geom=scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([1.,.7,.2,1.]))
                    arrow=rotation @ (data.body('body').xpos+[0,-.4,.2])
                    mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_ARROW,.008,arrow,arrow+[0,0,-.18]);scene.ngeom+=1
            if not render(data,draw,labels,values):break
            frames+=1
            if frames==1:print(title+' visible; starts stationary; weld pose included',flush=True)
            time.sleep(max(0.,1/30-(time.monotonic()-now)))
        print(f'Review closed after {frames} frames',flush=True)


if __name__=='__main__':main()
