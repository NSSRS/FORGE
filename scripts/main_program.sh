#!/usr/bin/env bash
# Primary Main 3 launcher. Hardware and elevation are always explicit.
set -eo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$workspace_dir"
forge_main_python="$workspace_dir/.venv/bin/python"
if [[ ! -x "$forge_main_python" ]]; then
  echo "Missing workspace Python: $forge_main_python" >&2
  exit 2
fi
main_requires_ros=false
for argument in "$@"; do
  case "$argument" in
    --execute|--check-environment) main_requires_ros=true ;;
  esac
done
if [[ "$main_requires_ros" == true ]]; then
  # Source after the operator's explicit sudo, before opening hardware.
  source "$workspace_dir/scripts/ros2_env.sh"
elif [[ -f /opt/ros/jazzy/setup.bash && -f "$workspace_dir/install/ros2/setup.bash" ]]; then
  source "$workspace_dir/scripts/ros2_env.sh"
fi
if [[ "$main_requires_ros" == false ]]; then
  export ROS_DOMAIN_ID=97
fi
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
if [[ $# -eq 1 && "$1" == --check-environment ]]; then
  exec "$forge_main_python" -B -c '
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String
print("ROS imports OK: " + rclpy.__file__)
print("No motor connections opened.")
'
fi
exec "$forge_main_python" "$workspace_dir/scripts/main_program.py" "$@"
