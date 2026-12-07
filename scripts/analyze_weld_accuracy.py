#!/usr/bin/env python3
"""Analyze the motion accuracy of a recorded weld pass."""
from pathlib import Path
import sys

source = Path(__file__).resolve().parents[1] / "src"
sys.path[:0] = [
    str(source),
    *(str(source / package) for package in ("controls", "simulation", "robot_description")),
]
from controls.tools.runtime import analysis_main as main

if __name__ == "__main__":
    raise SystemExit(main())
