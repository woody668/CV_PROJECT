#!/usr/bin/env bash
set -eo pipefail
# Accept legacy cooperative gui / cooperative headless syntax.
if [[ "${1:-}" == cooperative ]]; then shift; fi
display=${1:-headless}
robot_1_y=${2:--1.5}
robot_2_y=${3:-1.5}
max_speed=${4:-2.0}
case "$display" in gui|headless) ;; *) echo "Choose display mode headless or gui" >&2; exit 2;; esac

course=$(cd "$(dirname "$0")/.." && pwd)
adev="${ROBOT_WS:-$HOME/projects/robot-exploration}/autonomous_exploration_development_environment"
rotors="$HOME/dependencies/rotors_ws"
source /opt/ros/noetic/setup.bash
source "$rotors/devel/setup.bash" --extend
source "$adev/devel/setup.bash" --extend
source "$course/devel/setup.bash" --extend
export GAZEBO_MODEL_PATH="$adev/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$rotors/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cpus=$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0)))))')
prefix=(taskset -c "$cpus" nice -n 10)
gui=true
if [[ "$display" == headless ]]; then
  prefix+=(xvfb-run -a)
  gui=false
fi
exec "${prefix[@]}" roslaunch multi_robot explore.launch gui:="$gui" \
  robot_1_y:="$robot_1_y" robot_2_y:="$robot_2_y" max_speed:="$max_speed" team_speed_fraction:=1.0
