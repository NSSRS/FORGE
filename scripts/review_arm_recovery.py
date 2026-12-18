#!/usr/bin/env python3
"""Offline APW503 recovery review from saved feedback. No live mode."""
from pathlib import Path
import sys

source = Path(__file__).resolve().parents[1] / 'src'
sys.path[:0] = [str(source), str(source / 'controls'), str(source / 'simulation'),
                str(source / 'robot_description')]
from controls.controller.standby_review import main

if __name__ == '__main__':
    raise SystemExit(main())
