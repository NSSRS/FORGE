#!/usr/bin/env bash
# Source ROS inside the launching shell, including after explicit sudo.
# Arguments and the Python entry point retain all hardware authorization gates.
set -eo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$workspace_dir"
source "$workspace_dir/scripts/ros2_env.sh"
forge_main_python="$workspace_dir/.venv/bin/python"
if [[ ! -x "$forge_main_python" ]]; then
  echo "Missing workspace Python: $forge_main_python" >&2
  exit 2
fi
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
if [[ $# -eq 1 && "$1" == --check-environment ]]; then
  # Import only: no ROS participant, GUI, serial port or EtherCAT owner.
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
