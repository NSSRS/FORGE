#!/usr/bin/env python3
"""Fit or preview welder panel-setpoint conversion offline."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from welding_machine.calibration_cli import main

if __name__ == '__main__':
    raise SystemExit(main())
