#!/usr/bin/env python3
"""Run the operator-controlled Ready console; preview unless --execute."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from welding_machine.ready_console import main

if __name__ == "__main__":
    raise SystemExit(main())
