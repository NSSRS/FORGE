"""Offline static hang -> weld-aligned prep -> existing APG35F welding pose."""
import argparse
from datetime import datetime,timezone
import hashlib,json,os
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[4]


def checked_motion(geometry,path,constraints,clearance_mm):
    from .limits import dynamics_constraints
    from .path_sampling import geometry_times
    from .weld_plan import Settings,retime,speed_report
    settings=Settings(max_speed_deg_s=30,max_accel_deg_s2=30,limit_profile='weld')
    geometry.wall_gravity_envelope=True
    try:
        dynamics=dynamics_constraints(geometry,path.curve(geometry_times(path,max_step_deg=2.)),constraints,pose_check=geometry._set_pose)
        speed=np.minimum(30.,[r['native_guarded_speed_deg_s'] for r in constraints['joints']])
        path,factor=retime(path,speed,np.asarray(dynamics['raw_acceleration_deg_s2']))
        geometry.validate_path(path,clearance_mm=clearance_mm)
        report=speed_report(path,settings,speed,np.asarray(dynamics['raw_acceleration_deg_s2']))
        if not report['within_limits']:raise ValueError('Retimed motion exceeds limits')
        return path,dict(dynamics=dynamics,retiming_factor=factor,speed=report,clearance_mm=clearance_mm)
    finally:geometry.wall_gravity_envelope=False


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'build/simulation/mounted_recovery_v3')
    parser.add_argument('--previous',type=Path,default=ROOT/'build/simulation/mounted_recovery_v2/report.json')
    args=parser.parse_args(argv)
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    previous=json.loads(args.previous.read_text())
    model_dir=args.previous.resolve().parent/'models'/previous['scene']['identity']
    for name,expected in previous['scene']['xml_sha256'].items():
        if hashlib.sha256((model_dir/name).read_bytes()).hexdigest()!=expected:raise ValueError('Study scene changed')
    os.environ.update(FORGE_MODEL_DIR=str(model_dir),FORGE_WELDING_GUN='apg35f_air',FORGE_TOOL_MANAGED_CONTEXT='1')
    from motors.arm_calibration import CalibrationMap
    from .mounted_geometry import MountedGeometry
    from .weld_plan import Settings,JointPath,approach_path,solve_weave
    from .limits import motor_constraints
    from .mounted_recovery import checked_routes
    from simulation.static_hanging import find_static_hang
    from simulation.passive_recovery import build_passive
    from simulation.recovery_scenarios import mounting_scenarios
    from controls.simulation.weave_xy_z import TARGET_WIRE,WIRE_TO_FLOOR_DEG,WIRE_GAP,SEAM_XY
    mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
    g=MountedGeometry(mapping)
    constraints=motor_constraints(ROOT,30.,profile='weld')
    # Use the repo's existing full-stroke solver, not the standby coordinates.
    settings=Settings(max_speed_deg_s=30,max_accel_deg_s2=30,cycles=1,limit_profile='weld',
                      wall_gravity_envelope=True,approach_lift_m=.03)
    weave,weave_report=solve_weave(g,settings,ROOT)
    weld_start=weave.positions[0]
    g.wall_gravity_envelope=False
    g.data.qpos[:]=g.seed;g.closure.last=g.seed.copy()
    raised=g.solve(g.origin+[0,0,.03])
    _,approach_description=approach_path(g,raised,weld_start,settings)
    lower=g.lowering_cache[(.03,tuple(float(q) for q in weld_start))]
    lowering,lowering_report=checked_motion(g,JointPath(np.linspace(0,2.,len(lower)),lower),constraints,.5)
    prep=np.asarray(lowering.positions[0]);g.check(prep,clearance_mm=2.)
    def pose_record(raw):
        g.check(raw,clearance_mm=.5)
        return dict(raw_deg=np.asarray(raw).tolist(),model_deg=[mapping.model(i,q) for i,q in enumerate(raw,1)],
                    tcp_surface_frame_m=g.data.site('wire_tip').xpos.tolist(),
                    wire_axis_surface_frame=g.data.site('wire_tip').xmat.reshape(3,3)[:,2].tolist(),
                    minimum_steel_clearance_mm=g.surface_clearance()[0])
    preparation=pose_record(prep);weld=pose_record(weld_start)
    source_files=('src/robot_description/tool_profiles/apg35f_air/profile.json',
                  'src/controls/controls/simulation/weave_xy_z.py','src/controls/controls/controller/weld_plan.py',
                  'src/controls/controls/weave_xy_z.py')
    welding=dict(tool_id='apg35f_air',seam_xy_m=list(SEAM_XY),wire_gap_m=WIRE_GAP,
                 wire_to_surface_deg=WIRE_TO_FLOOR_DEG,wire_axis=TARGET_WIRE.tolist(),
                 prep_lift_m=.03,weld_start=weld,prep=preparation,
                 lowering=dict(trajectory=lowering.document(),description=approach_description,**lowering_report),
                 weave=dict(trajectory=weave.document(),report=weave_report,
                            full_stroke_mm=settings.amplitude_m*2000,requested_hz=settings.hz,
                            effective_hz=1/weave.duration,scope='One fixed-chassis transverse cycle; chassis feed and arc are not simulated'),
                 source_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in source_files})
    g.data.qpos[:]=g.seed;g.closure.last=g.seed.copy()
    g.check(previous['existing_standby']['raw_deg'],clearance_mm=2.)
    passive,initial,model_path=build_passive(g,model_dir,output)
    scenarios=[s for s in mounting_scenarios() if s['tilt_deg']>=90]
    static=[]
    for scenario in scenarios:
        old=next(r for r in previous['release'] if r['name']==scenario['name'])
        seeds=[old['final_raw_deg'],previous['existing_standby']['raw_deg']]
        static.append(find_static_hang(g,scenario,seeds))
    (output/'static-starts.json').write_text(json.dumps(static,indent=2)+'\n')
    routes=[]
    for row in static:
        if row['status']=='static_hang_checked':
            route=checked_routes(g,[(row['name'],row['raw_deg'])],prep,constraints)[0]
            if route['status']=='sampled_model_pass':
                np.testing.assert_allclose(route['trajectory']['positions_raw_deg'][-1] if 'positions_raw_deg' in route['trajectory'] else JointPath.from_document(route['trajectory']).positions[-1],prep,atol=1e-8)
        else:route=dict(name=row['name'],status='blocked',reason=row['reason'])
        routes.append(route)
        (output/'route-progress.json').write_text(json.dumps(routes,indent=2)+'\n')
    report=dict(schema='forge.static_hang_weld_recovery',version=3,created_utc=datetime.now(timezone.utc).isoformat(),
        hardware_qualified=False,production_qualified=False,motion_authorized=False,
        scene=previous['scene'],model_directory=str(model_dir),mapping_fingerprint=mapping.fingerprint,
        passive_model=model_path.name,passive_model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
        reference_qpos=initial.qpos.tolist(),static_starts=static,routes=routes,welding=welding,
        playback=dict(start='stationary hanging boundary condition with exactly zero initial velocity',
                      sequence=['static hang','checked recovery','weld-aligned prep hold','checked lowering','original weld-ready pose','one transverse weave cycle'],
                      release_transient_included=False),
        scope=['Static configurations are model-derived local potential minima, not measured encoder poses.',
               'Unresolved contact-supported rests are not replaced with arbitrary frozen moving states.',
               'Recovery/lowering/weave use kinematic playback of checked paths, not closed-loop control simulation.',
               'Original calibration, cable/stop limits and production defaults remain unchanged.'])
    (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    from .motion_clearance import study_clearances
    clearance=study_clearances(g,report)
    (output/'clearance.json').write_text(json.dumps(clearance,indent=2)+'\n')
    print(json.dumps(dict(report=str(output/'report.json'),static=sum(r['status']=='static_hang_checked' for r in static),routes=sum(r['status']=='sampled_model_pass' for r in routes))),flush=True)


if __name__=='__main__':main()
