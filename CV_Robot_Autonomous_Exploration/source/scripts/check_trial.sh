#!/usr/bin/env bash
# Local ROS Noetic regression checks. The default runs offline unit tests and garage uses an isolated simulator.
set -eo pipefail
cd "$(dirname "$0")/.."
ws="${ROBOT_WS:-$HOME/projects/robot-exploration}"
rotors="$HOME/dependencies/rotors_ws"
adev="$ws/autonomous_exploration_development_environment"
source /opt/ros/noetic/setup.bash
source "$rotors/devel/setup.bash" --extend
source "$ws/tare_planner/devel/setup.bash" --extend
source "$adev/devel/setup.bash" --extend
source "$PWD/devel/setup.bash" --extend
# Use the generated services and controllers from this build.
export ROS_PACKAGE_PATH="$PWD/src:$ws/tare_planner/src:$adev/src:$rotors/src:/opt/ros/noetic/share"
export CMAKE_PREFIX_PATH="$PWD/devel:$adev/devel:$ws/tare_planner/devel:$rotors/devel:/opt/ros/noetic"
export PYTHONPATH="$PWD/src/websocket_control/src:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:18839
if [[ "${1:-unit}" == unit ]]; then
  python3 -B hardware/scripts/verify_records.py
  python3 -B src/multi_robot/test/test_frontiers.py -v
  python3 -B src/websocket_control/test/test_chassis_protocol.py -v
  exec python3 -B hardware/tests/test_trial.py --ros -v
fi
profile="${5:-returns}"
if [[ "$1" != garage || ! "$profile" =~ ^(lever|returns|wall|gap)$ ]]; then
  echo 'Usage: check_trial.sh unit | garage [angular_rate] [seconds] [start_y] [lever|returns|wall|gap]' >&2; exit 2
fi
rate="${2:-0.5}"
budget="${3:-30}"
start_y="${4:--1.5}"
out="$HOME/.ros/robot-exploration/trial_garage_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$out"
echo "Simulation output: $out"
export ROS_LOG_DIR="$out/ros"
mkdir -p "$ROS_LOG_DIR"
export GAZEBO_MASTER_URI=http://127.0.0.1:18838 GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$adev/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$PWD/build/garage_lidar/cmake/devel/lib:$rotors/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
if rosnode list >/dev/null 2>&1; then echo 'A regression session is already running.' >&2; exit 1; fi
xvfb-run -a roslaunch -p 18839 --pid="$out/launch.pid" "$PWD/hardware/tests/garage.launch" \
  rate:="$rate" start_y:="$start_y" >"$out/launch.log" 2>&1 &
world=$!
close_world(){
  if [[ -s "$out/launch.pid" ]] && kill -0 "$world" 2>/dev/null; then
    kill -INT "$(cat "$out/launch.pid")" 2>/dev/null || true
  fi
  wait "$world" || true
}
trap close_world EXIT
trap 'exit 130' INT TERM
for _ in {1..60}; do
  if ! kill -0 "$world" 2>/dev/null; then tail -25 "$out/launch.log"; exit 1; fi
  if [[ "$(rosparam get /use_sim_time 2>/dev/null || true)" == true ]]; then break; fi
  sleep 1
done
timeout 60 rostopic echo -n 1 /clock >/dev/null
timeout 240 python3 -u hardware/tests/garage.py "$out/result.json" "$budget" "$profile" 2>&1 | tee "$out/trial.log"
