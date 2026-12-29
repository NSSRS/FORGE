#!/usr/bin/env python3
"""Interactive offline playback of the saved mounted recovery study."""
from pathlib import Path
import sys
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'src'),str(root/'src/controls'),str(root/'src/simulation'),str(root/'src/robot_description')]
from simulation.mounted_weld_viewer import main
if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
