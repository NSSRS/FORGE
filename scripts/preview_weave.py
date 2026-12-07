#!/usr/bin/env python3
"""Source-checkout launcher for the flat-ground weave experiment."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for package in ("controls", "simulation", "robot_description"):
    sys.path.insert(0, str(ROOT / "src" / package))

from controls.tools.runtime import weave_main as main

if __name__ == "__main__":
    raise SystemExit(main())
