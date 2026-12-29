#!/usr/bin/env bash
# Compatibility name for the primary Main Program; no automatic hardware/sudo.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$script_dir/main_program.sh" "$@"
