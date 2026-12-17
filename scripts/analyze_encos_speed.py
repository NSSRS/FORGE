#!/usr/bin/env python3
"""Inspect saved individual ENCOS trials without opening a motor owner."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from motors.encos_speed import analyze


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reports', type=Path, nargs='+', help='Paths to roundNN-mN.json files')
    results = {}
    for path in parser.parse_args().reports:
        try:
            results[str(path)] = analyze(json.loads(path.read_text()))
        except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
            parser.error(f'{path}: {exc}')
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
