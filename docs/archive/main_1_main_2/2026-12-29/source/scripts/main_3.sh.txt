#!/usr/bin/env bash
# Simulation does not require a deployment ROS overlay. Hardware remains strict.
set -eo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
for argument in "$@"; do
  if [[ "$argument" == --execute ]]; then
    exec bash "$workspace_dir/scripts/main_program.sh" --main-3 "$@"
  fi
done
export ROS_DOMAIN_ID=97
if [[ -f /opt/ros/jazzy/setup.bash && -f "$workspace_dir/install/ros2/setup.bash" ]]; then
  source "$workspace_dir/scripts/ros2_env.sh"
fi
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
exec "$workspace_dir/.venv/bin/python" "$workspace_dir/scripts/main_3.py" "$@"
