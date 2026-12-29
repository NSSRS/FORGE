"""Review recorded zero-actuator releases and separate collision-checked targets."""
import argparse
import json
import math
from pathlib import Path
import time

import glfw
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[3]


def rotation_for(row):
    return (Rotation.from_euler('y',-row['tilt_deg'],degrees=True)*
            Rotation.from_euler('z',-row['heading_deg'],degrees=True)).as_matrix()


def rotate_scene(scene,rotation):
    for i in range(scene.ngeom):
        geom=scene.geoms[i]
        geom.pos[:]=rotation @ geom.pos
        geom.mat[:]=(rotation @ geom.mat.reshape(3,3)).reshape(geom.mat.shape)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report',type=Path,default=ROOT/'build/simulation/mounted_recovery_v2/report.json')
    parser.add_argument('--family',choices=('vertical','overhang'),default='overhang')
    parser.add_argument('--seconds',type=float)
    args=parser.parse_args(argv)
    report=json.loads(args.report.read_text())
    if report.get('schema')!='forge.passive_mounted_recovery' or report.get('version')!=2:
        raise ValueError('Old powered-start reports are withdrawn; generate the passive v2 study')
    model=mj.MjModel.from_xml_path(str(args.report.parent/report['passive_model']))
    if model.nu: raise ValueError('Release review must have no actuators')
    data=mj.MjData(model)
    from simulation.arm_closure import ArmClosure
    from simulation.weave_viewer import weave_viewer
    from motors.arm_calibration import DRIVES
    from controls.controller.weld_plan import JointPath
    from motors.arm_calibration import CalibrationMap
    mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
    if mapping.fingerprint!=report['mapping_fingerprint']: raise ValueError('Mapping changed; regenerate study')
    data.qpos[:]=report['release_initial_qpos']
    closure=ArmClosure(model,data)
    rows=report['release']
    index=next(i for i,row in enumerate(rows) if row['tilt_deg']==(90 if args.family=='vertical' else 135) and row['heading_deg']==0)
    state=dict(index=index,elapsed=0.,playing=True,fit=True,target=False,help=False)
    visible=np.flatnonzero((model.geom_group==2)|np.array([model.geom(i).name.startswith('electronics_') for i in range(model.ngeom)]))
    model.stat.extent=2.;model.vis.map.znear=.005;model.vis.map.zfar=50.
    floor=model.geom('preview_floor').id
    model.geom_rgba[floor]=[.34,.38,.42,1.]

    def select(tilt,heading):
        matches=[i for i,row in enumerate(rows) if row['tilt_deg']==tilt and row['heading_deg']==heading]
        if not matches: matches=[i for i,row in enumerate(rows) if row['tilt_deg']==tilt]
        if matches: state.update(index=matches[0],elapsed=0.,fit=True,target=False)

    def key(window,keycode,scancode,action,mods):
        if action not in (glfw.PRESS,glfw.REPEAT):return
        row=rows[state['index']]
        if keycode==glfw.KEY_SPACE and action==glfw.PRESS: state['playing']=not state['playing']
        elif keycode==glfw.KEY_T and action==glfw.PRESS: state['target']=not state['target'];state['fit']=True
        elif keycode==glfw.KEY_TAB and action==glfw.PRESS:state['help']=not state['help']
        elif glfw.KEY_1<=keycode<=glfw.KEY_5:select((90,135,150,165,180)[keycode-glfw.KEY_1],row['heading_deg'])
        elif keycode==glfw.KEY_H and action==glfw.PRESS:select(row['tilt_deg'],(row['heading_deg']+90)%360)
        elif keycode==glfw.KEY_N and action==glfw.PRESS:state.update(index=(state['index']+1)%len(rows),elapsed=0.,fit=True,target=False)
        elif keycode==glfw.KEY_R:state.update(elapsed=0.,playing=True,target=False)
        elif keycode==glfw.KEY_F:state['fit']=True
        elif keycode in (glfw.KEY_LEFT,glfw.KEY_RIGHT):
            state['playing']=False
            state['elapsed']=max(0.,state['elapsed']+(-.05 if keycode==glfw.KEY_LEFT else .05))

    def target_pose(row):
        target=report['vertical_candidate' if row['tilt_deg']==90 else 'candidate']
        data.qpos[:]=report['release_initial_qpos'];closure.last=data.qpos.copy()
        for name,angle in zip(DRIVES,target['model_deg']):data.joint(name).qpos[0]=math.radians(angle)
        if not closure.apply(data):raise ValueError('Candidate linkage does not close')

    title='FORGE | '+args.family.capitalize()+' | GRAVITY RELEASE'
    with weave_viewer(model,[0,0,0],1.8,90,-25) as render:
        window=render.window;glfw.set_window_title(window,title)
        x,y,w,h=glfw.get_monitor_workarea(glfw.get_primary_monitor())
        width=max(600,(w-36)//2);height=max(500,h-130)
        glfw.set_window_size(window,width,height)
        glfw.set_window_pos(window,x+12+(0 if args.family=='vertical' else width+12),y+35)
        glfw.set_key_callback(window,key);render.option.geomgroup[3:]=0
        previous=started=time.monotonic();frames=0
        while args.seconds is None or time.monotonic()-started<args.seconds:
            now=time.monotonic();delta=min(.1,now-previous);previous=now
            row=rows[state['index']];rotation=rotation_for(row)
            route=report['routes'][state['index']]
            path=JointPath.from_document(route['trajectory']) if route['status']=='sampled_model_pass' else None
            total=row['duration_s']+(path.duration if path else 0.)
            if state['playing'] and not state['target']:state['elapsed']=(state['elapsed']+delta)%(total+3.)
            elapsed=float(np.clip(state['elapsed']-.8,0,total))
            if state['target']:
                target_pose(row);stage='TARGET ONLY - no transfer implied'
            elif elapsed>row['duration_s'] and path is not None:
                data.qpos[:]=row['frames'][-1]['qpos'];closure.last=data.qpos.copy()
                raw,_=path.sample(elapsed-row['duration_s'])
                for i,name in enumerate(DRIVES,1):data.joint(name).qpos[0]=math.radians(mapping.model(i,float(raw[i-1])))
                if not closure.apply(data):raise ValueError('Recovery linkage does not close')
                stage='CHECKED KINEMATIC RECOVERY'
            else:
                times=np.array([f['time_s'] for f in row['frames']])
                frame=row['frames'][min(len(times)-1,int(np.searchsorted(times,elapsed,side='right')-1))]
                data.qpos[:]=frame['qpos']
                stage='TORQUE OFF / GRAVITY' if elapsed<row['duration_s'] else row['status'].upper()
            data.qvel[:]=0;mj.mj_forward(model,data)
            if state['fit']:
                points=data.geom_xpos[visible] @ rotation.T
                render.camera.lookat[:]=(points.min(axis=0)+points.max(axis=0))/2
                render.camera.distance=max(1.75,2.2*float(np.max(np.ptp(points,axis=0))))
                view=rotation @ np.array([0,-.8,1.])+[0,0,.25]
                render.camera.azimuth=math.degrees(math.atan2(-view[1],-view[0]))
                render.camera.elevation=-math.degrees(math.asin(view[2]/np.linalg.norm(view)))
                state['fit']=False
            labels='Offline review\nMount\nStage\nTime\nDrive effort\nRelease result\nRecovery\nControls'
            effort='Static target / no dynamics' if state['target'] else ('Planned powered path' if elapsed>row['duration_s'] and path else '0 Nm - actuators removed')
            values=(f"All six joints back-drivable\n{row['tilt_deg']:g} deg / heading {row['heading_deg']:g}\n{stage}\n"
                    f"{elapsed:.2f} / {total:.2f} s\n{effort}\n{row['status']}\n{route['status']}\nSpace pause | T target | Tab keys")
            if state['help']:
                labels+='\n1 / 2 / 3 / 4 / 5\nH / N\nLeft / Right\nR / F\nMouse / Wheel'
                values+='\n90 / 135 / 150 / 165 / 180 deg\nHeading / next case\nScrub 0.05 s\nRestart / fit\nOrbit, pan / zoom'
            def draw(scene):
                rotate_scene(scene,rotation)
                if scene.ngeom>=scene.maxgeom:return
                geom=scene.geoms[scene.ngeom]
                mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([1.,.7,.2,1.]))
                origin=rotation @ (data.body('body').xpos+np.array([0,-.4,.2]))
                mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_ARROW,.008,origin,origin+[0,0,-.18]);scene.ngeom+=1
            if not render(data,draw,labels,values):break
            frames+=1
            if frames==1:print(title+' visible; zero-actuator release playback',flush=True)
            time.sleep(max(0.,1/30-(time.monotonic()-now)))
        print(f'Closed after {frames} frames',flush=True)


if __name__=='__main__':main()
