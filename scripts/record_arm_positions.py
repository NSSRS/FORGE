#!/usr/bin/env python3
"""Separate initial-reference / travel-end recorder. Use --disabled-guide after remounting."""
from pathlib import Path
import sys

source = Path(__file__).resolve().parents[1] / 'src'
sys.path[:0] = [str(source), str(source/'teleop'), str(source/'robot_description')]
if '--disabled-guide' in sys.argv:
    sys.path.insert(0, str(source/'controls'))
    from teleop.arm_reference_guide import main
else:
    from teleop.arm_recording import main

if __name__ == '__main__':
    raise SystemExit(main())
