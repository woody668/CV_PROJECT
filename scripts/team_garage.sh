#!/usr/bin/env bash
set -eo pipefail
policy=${1:-cooperative}
display=${2:-headless}
robot_1_y=${3:--1.5}
robot_2_y=${4:-1.5}
max_speed=${5:-1.0}
case "$policy" in nearest|cooperative) ;; *) echo "策略可选 nearest 或 cooperative" >&2; exit 2;; esac
case "$display" in gui|headless) ;; *) echo "显示方式可选 headless 或 gui" >&2; exit 2;; esac

course=$(cd "$(dirname "$0")/.." && pwd)
adev="$(dirname "$course")/autonomous_exploration_development_environment"
rotors="$HOME/dependencies/rotors_ws"
source /opt/ros/noetic/setup.bash
source "$rotors/devel/setup.bash" --extend
source "$adev/devel/setup.bash" --extend
source "$course/devel/setup.bash" --extend
export GAZEBO_MODEL_PATH="$adev/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$rotors/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cpus=$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0))[:2])))')
if [[ "$display" == gui ]]; then
  exec taskset -c "$cpus" nice -n 10 roslaunch multi_robot explore.launch policy:="$policy" gui:=true robot_1_y:="$robot_1_y" robot_2_y:="$robot_2_y" max_speed:="$max_speed"
fi
exec taskset -c "$cpus" nice -n 10 xvfb-run -a roslaunch multi_robot explore.launch policy:="$policy" robot_1_y:="$robot_1_y" robot_2_y:="$robot_2_y" max_speed:="$max_speed"
