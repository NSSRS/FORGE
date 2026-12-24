#!/usr/bin/env python3
"""Preview or test the supplied welder command map from a FORGE checkout."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from welding_machine.write_cli import main

if __name__ == "__main__":
    raise SystemExit(main())
