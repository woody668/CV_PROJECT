#!/usr/bin/env bash
# Update an existing onboard build without transferring private settings or trial recordings.
set -euo pipefail
cd "$(dirname "$0")/.."
project="projects/robot-exploration/CV_Robot_Autonomous_Exploration/source"
files=(
  scripts/record_real.py
  patches/local_planner_self_footprint.patch
  src/robot_control/scripts/manual_control.py
  src/websocket_control/launch/{chassis,real_robot,teleop}.launch
  src/websocket_control/scripts/{chassis_client,websocket_server}.py
  src/websocket_control/src/woosh_chassis/protocol.py
  hardware/scripts/{aligned_scan,trial,trial_gate,trial_heading,trial_proximity,trial_ros}.py
  hardware/scripts/{trial.sh,trial.example.json,mid360_returns.json}
  hardware/scripts/{query_woosh_info.py,inspect_woosh.py,woosh_readonly_suite.sh}
)
if (( $# != 1 )); then
  echo "Usage: bash scripts/deploy_real_trial.sh --list | user@host" >&2
  exit 2
fi
if [[ "$1" == --list ]]; then
  printf '%s\n' "${files[@]}" hardware/scripts/MID360_static.json
  exit 0
fi
remote="$1"
tar -cf - "${files[@]}" | ssh "$remote" "set -e
  cd '$project'
  tar -xf -
  chmod +x src/robot_control/scripts/manual_control.py src/websocket_control/scripts/chassis_client.py src/websocket_control/scripts/websocket_server.py
  adev="\$HOME/projects/robot-exploration/autonomous_exploration_development_environment"
  planner="\$adev/src/local_planner/src/localPlanner.cpp"
  if ! grep -Fq 'Ignore point returns inside the configured vehicle footprint.' "\$planner"; then
    patch -p1 -d "\$adev" < patches/local_planner_self_footprint.patch
  fi
  source /opt/ros/noetic/setup.bash
  (cd "\$adev" && catkin_make --pkg local_planner -j4)
  cd hardware/scripts
  if [ ! -e trial.local.json ]; then cp trial.example.json trial.local.json; fi"
# Keep the site-specific LiDAR network settings when present.
tar -cf - hardware/scripts/MID360_static.json | ssh "$remote" "tar --skip-old-files -xf - -C '$project'"
printf 'Updated onboard files on %s\n' "$remote"
