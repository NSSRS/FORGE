#!/usr/bin/env bash
# Experimental simulator; isolate software safety events from hardware sessions.
set -eo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID=96
exec bash "$workspace_dir/scripts/main_program.sh" --main-2 --simulate "$@"
