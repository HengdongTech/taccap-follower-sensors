#!/bin/bash
# Host-side USB driver on the SAME DDS graph as Apex's containerized VR reader.
set -e
source /etc/apex/apex_ros_env.sh
source "${TACCAP_WS:-$HOME/taccap_ws}/install/local_setup.bash"
runtime_env="${APEX_TOOL_RUNTIME_ENV:-/etc/apex/tool/generated/current/runtime.env}"
if ! /usr/bin/python3 - "$runtime_env" <<'PY'
import sys
from pathlib import Path
config = dict(line.split("=", 1) for line in Path(sys.argv[1]).read_text().splitlines() if "=" in line)
sys.exit(0 if config.get("APEX_TOOL_TYPE") == "none" else 1)
PY
then
  echo "Select and apply Apex Tool 'none' before starting the TacCap replacement." >&2
  exit 78
fi
export ROS_LOG_DIR="${TACCAP_LOG_DIR:-$HOME/taccap_ws/log/skye-teleop}"
# Do not source config/local-env.bash here: its Fast DDS/SHM is for local camera tests.
exec ros2 launch taccap_follower_sensors skye_teleop.launch.py "$@"
