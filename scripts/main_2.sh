#!/usr/bin/env bash
# Compatibility name for the primary Main Program; no automatic hardware/sudo.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
echo "Main 2 is archived; opening primary Main 3. Use main_program.sh for new sessions." >&2
if [[ $# -eq 1 && "$1" == --check-environment ]]; then
  exec bash "$script_dir/main_program.sh" "$@"
fi
exec bash "$script_dir/main_program.sh" "$@" --welder simulated
