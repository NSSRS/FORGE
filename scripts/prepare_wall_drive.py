#!/usr/bin/env python3
"""Offline wall-drive profile preparation."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'src/motor_control'))
from motor_control.wall_profile import main

if __name__ == '__main__':
    raise SystemExit(main(default_template=ROOT / 'src/bringup/config/chassis_wall_test_125_candidate.yaml'))
