#!/usr/bin/env bash
# Compatibility launcher; use main_program.sh for new sessions.
set -euo pipefail
exec bash "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/main_program.sh" "$@"
