#!/usr/bin/env python3
"""Run the experimental FORGE MAIN 3.0 primary unified control panel."""
from pathlib import Path
import sys

source = Path(__file__).resolve().parents[1] / "src"
sys.path[:0] = [
    str(source),
    *(
        str(source / name)
        for name in ("controls", "motor_control", "simulation", "robot_description", "teleop")
    ),
]
from controls.tools.runtime import main3 as main

if __name__ == "__main__":
    raise SystemExit(main())
