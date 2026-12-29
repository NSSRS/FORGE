#!/usr/bin/env python3
"""Recompute sampled robot height/steel clearance for an existing mounted study."""
from pathlib import Path
import argparse
import json
import sys

ROOT=Path(__file__).resolve().parents[1]
source=ROOT/'src'
sys.path[:0]=[str(source),*(str(source/name) for name in
             ('controls','motor_control','simulation','robot_description'))]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report',type=Path,default=ROOT/'build/simulation/mounted_recovery_v3/report.json')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    from controls.tools.runtime import configure
    from controls.tools.mounted_session import configure_runtime
    configure('apg35f_air')
    context=configure_runtime('apg35f_air',['--mounted-recovery-report',str(args.report)])
    from motors.arm_calibration import CalibrationMap
    from controls.controller.mounted_geometry import MountedGeometry
    from controls.controller.motion_clearance import study_clearances
    mapping=CalibrationMap(json.loads((ROOT/'src/robot_description/config/arm_calibration_chassis_20261218.json').read_text()))
    if mapping.fingerprint!=context['mapping_fingerprint']:raise ValueError('Calibration changed')
    result=study_clearances(MountedGeometry(mapping),json.loads(args.report.read_text()))
    result['source_report_sha256']=context['report_sha256']
    output=args.output or args.report.parent/'clearance.json'
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(f'Clearance report: {output}')


if __name__=='__main__':main()
