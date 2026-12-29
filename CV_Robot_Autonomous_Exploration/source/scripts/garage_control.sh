#!/usr/bin/env bash
set -eo pipefail
course="$(cd "$(dirname "$0")/.." && pwd)"
workspace="${ROBOT_WS:-$HOME/projects/robot-exploration}"
source /opt/ros/noetic/setup.bash
source "$HOME/dependencies/rotors_ws/devel/setup.bash" --extend
source "$workspace/autonomous_exploration_development_environment/devel/setup.bash" --extend
source "$workspace/tare_planner/devel/setup.bash" --extend
source "$course/devel/setup.bash" --extend
export GAZEBO_PLUGIN_PATH="$HOME/dependencies/rotors_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="$workspace/autonomous_exploration_development_environment/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models:${GAZEBO_MODEL_PATH:-}"
case "${1:-headless}" in
  headless) exec xvfb-run -a roslaunch websocket_control garage_control.launch ;;
  gui) exec roslaunch websocket_control garage_control.launch gui:=true ;;
  *) echo "Usage: bash scripts/garage_control.sh [headless|gui]" >&2; exit 2 ;;
esac
