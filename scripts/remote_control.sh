#!/usr/bin/env bash
# Keyboard remote workspace: four chassis motors plus the existing arm joint UI.
# Hardware requires --supported; --simulate opens only simulated owners.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$script_dir/run_motor_test.sh" --four-motors --arm "$@"
