"""Opt-in Main simulation integration for the reviewed mounted recovery study.

The study supplies a static simulation seed and prep target, never executable
paths. Main calculates a fresh normal motion plan and retains its existing owner.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

ENVIRONMENT='FORGE_MOUNTED_RECOVERY_SESSION'


def read_selection(path,case):
    path=Path(path).expanduser().resolve()
    payload=path.read_bytes();report=json.loads(payload)
    if report.get('schema')!='forge.static_hang_weld_recovery' or report.get('version')!=3:
        raise ValueError('Mounted recovery requires the static-hang v3 report')
    if report['welding']['tool_id']!='apg35f_air':raise ValueError('Mounted recovery requires APG35F')
    matches=[row for row in report['static_starts'] if row['name']==case]
    if len(matches)!=1 or matches[0]['status']!='static_hang_checked':
        raise ValueError('Selected mounting has no checked static hanging start')
    if not any(row['name']==case and row['status']=='sampled_model_pass' for row in report['routes']):
        raise ValueError('Selected mounting has no checked recovery route')
    start=matches[0]
    context=dict(report=str(path),report_sha256=hashlib.sha256(payload).hexdigest(),case=case,
                 mapping_fingerprint=report['mapping_fingerprint'],scene=report['scene'],
                 model_directory=str(Path(report['model_directory']).resolve()),
                 tilt_deg=start['tilt_deg'],heading_deg=start['heading_deg'],
                 simulation_start_raw_deg=start['raw_deg'],prep_model_deg=report['welding']['prep']['model_deg'],
                 prep_lift_m=.03,lowering_min_s=2.,offline_only=True)
    return context


def configure_runtime(tool_id,argv):
    """Called before importing model-dependent Main/preview/planner modules."""
    parser=argparse.ArgumentParser(add_help=False)
    parser.add_argument('--mounted-recovery-report',type=Path)
    parser.add_argument('--mount-case',default='tilt_135_head_up')
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--initial-pose')
    args,_=parser.parse_known_args(argv)
    if args.mounted_recovery_report is None:
        os.environ.pop(ENVIRONMENT,None)
        if any(v=='--mount-case' or v.startswith('--mount-case=') for v in argv):
            raise ValueError('--mount-case requires --mounted-recovery-report')
        return None
    if args.execute:
        raise ValueError('Mounted study integration is simulation/plan-only; synthetic hanging starts cannot drive hardware')
    if args.initial_pose:
        raise ValueError('Mounted recovery supplies its reviewed prep target; remove --initial-pose')
    if tool_id!='apg35f_air':raise ValueError('Mounted recovery report belongs to APG35F')
    context=read_selection(args.mounted_recovery_report,args.mount_case)
    from robot_description.tool_profiles import profile_fingerprint,materialize_model
    if context['scene']['tool_profile_fingerprint']!=profile_fingerprint(tool_id):
        raise ValueError('Mounted recovery tool changed; regenerate the study')
    root=Path(__file__).resolve().parents[4]
    platform=root/'src/robot_description/config/electronics_platform_20261229.json'
    if hashlib.sha256(platform.read_bytes()).hexdigest()!=context['scene']['platform_sha256']:
        raise ValueError('Mounted recovery electronics CAD changed; regenerate the study')
    directory=Path(context['model_directory'])
    for name,expected in context['scene']['xml_sha256'].items():
        if hashlib.sha256((directory/name).read_bytes()).hexdigest()!=expected:
            raise ValueError('Mounted recovery scene changed; regenerate the study')
    source=materialize_model(tool_id,cache_root=root/'build/simulation/tool-models')
    cache=json.loads((source/'tool_profile_cache.json').read_text())
    for name,expected in cache['files'].items():
        if Path(name).suffix!='.xml' and hashlib.sha256((directory/name).read_bytes()).hexdigest()!=expected:
            raise ValueError('Mounted recovery model asset changed')
    loaded=sys.modules.get('simulation.paths')
    if loaded is not None and loaded.MODEL_DIR.resolve()!=directory:
        raise ValueError('Mounted model selection requires a fresh Main session')
    os.environ['FORGE_MODEL_DIR']=str(directory)
    os.environ[ENVIRONMENT]=json.dumps(context,sort_keys=True)
    return context


def active_context():
    value=os.environ.get(ENVIRONMENT)
    return json.loads(value) if value else None


def validate_request(context,request,settings):
    """Reject stale inputs; do not substitute a saved trajectory or start."""
    if context!=active_context():raise ValueError('Mounted recovery session changed')
    fresh=read_selection(context['report'],context['case'])
    if fresh!=context:raise ValueError('Mounted recovery report changed; reopen Main')
    if request.get('measured_hardware_start'):
        raise ValueError('Mounted study plans are simulation-only')
    if (not settings.wall_gravity_envelope or settings.approach_lift_m!=.03
            or settings.lowering_min_s<2 or settings.optimize_preparation
            or settings.search_solution is not None):
        raise ValueError('Mounted recovery requires fixed 30 mm prep, >=2 s lowering and all-direction gravity')
    from motors.arm_calibration import CalibrationMap
    mapping=CalibrationMap(request['mapping'])
    if mapping.fingerprint!=context['mapping_fingerprint']:
        raise ValueError('Mounted recovery calibration changed')
    expected=[mapping.raw(i,a) for i,a in enumerate(context['prep_model_deg'],1)]
    if max(abs(a-b) for a,b in zip(expected,request['initial_raw_deg']))>1e-8:
        raise ValueError('Mounted prep target changed')
    from simulation.paths import MODEL_DIR
    if MODEL_DIR.resolve()!=Path(context['model_directory']):
        raise ValueError('Mounted recovery model differs from this planner')
    for name,expected_hash in context['scene']['xml_sha256'].items():
        if hashlib.sha256((MODEL_DIR/name).read_bytes()).hexdigest()!=expected_hash:
            raise ValueError('Mounted recovery scene changed')


def apply_main_options(args,mapping,settings,initial):
    from dataclasses import replace
    context=active_context()
    if context is None:
        if getattr(args,'mounted_recovery_report',None) is not None:
            raise ValueError('Mounted model was not configured; launch through the Main Program entry point')
        return initial,settings
    if args.execute or args.audit or args.start_report or args.demo_initial or args.a1_encoder_turns:
        raise ValueError('Mounted recovery uses its static simulation start; incompatible start/hardware mode')
    if not args.arm:raise ValueError('Mounted recovery requires the arm simulation')
    if args.optimize_preparation or args.solution is not None:
        raise ValueError('Mounted recovery keeps the selected weld-aligned prep target')
    if mapping.fingerprint!=context['mapping_fingerprint']:
        raise ValueError('Use the report matching mounted calibration')
    if args.approach_lift_mm not in (0.,30.) or args.lowering_seconds not in (0.,2.):
        raise ValueError('Mounted recovery report specifies 30 mm lift and 2 s minimum lowering')
    args.mounted_recovery_context=context
    args.start_raw_deg=list(context['simulation_start_raw_deg'])
    initial=[mapping.raw(i,a) for i,a in enumerate(context['prep_model_deg'],1)]
    for i,q in enumerate(initial,1):mapping.model(i,q)
    return initial,replace(settings,wall_gravity_envelope=True,approach_lift_m=.03,lowering_min_s=2.)
