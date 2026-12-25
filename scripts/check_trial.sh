#!/usr/bin/env bash
# 本机 ROS Noetic 回归。默认只运行离线单元检查；garage 使用隔离仿真环境。
set -eo pipefail
cd "$(dirname "$0")/.."
ws="${ROBOT_WS:-$HOME/projects/robot-exploration}"
rotors="$HOME/dependencies/rotors_ws"
adev="$ws/autonomous_exploration_development_environment"
source /opt/ros/noetic/setup.bash
source "$rotors/devel/setup.bash" --extend
source "$ws/tare_planner/devel/setup.bash" --extend
source "$adev/devel/setup.bash" --extend
source "$ws/CV_PROJECT/devel/setup.bash" --extend
# 可从 Windows 工作树运行：服务消息取自已构建工作区，控制器和 launch 使用当前源码。
export ROS_PACKAGE_PATH="$PWD/src:$ws/tare_planner/src:$adev/src:$rotors/src:/opt/ros/noetic/share"
export CMAKE_PREFIX_PATH="$adev/devel:$ws/tare_planner/devel:$rotors/devel:/opt/ros/noetic"
export PYTHONPATH="$PWD/src/websocket_control/src:$HOME/.cache/robot-exploration/ros-test-deps:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:18839
if [[ "${1:-unit}" == unit ]]; then
  python3 -B 实机记录/scripts/verify_records.py
  python3 -B src/websocket_control/test/test_chassis_protocol.py -v
  exec python3 -B 实机记录/tests/test_trial.py --ros -v
fi
profile="${5:-returns}"
if [[ "$1" != garage || ! "$profile" =~ ^(lever|returns|wall|gap)$ ]]; then
  echo '用法：check_trial.sh unit | garage [角速度] [秒数] [起点y] [lever|returns|wall|gap]' >&2; exit 2
fi
rate="${2:-0.5}"
budget="${3:-30}"
start_y="${4:--1.5}"
out="$HOME/.ros/robot-exploration/trial_garage_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$out"
echo "仿真输出：$out"
export ROS_LOG_DIR="$out/ros"
mkdir -p "$ROS_LOG_DIR"
export GAZEBO_MASTER_URI=http://127.0.0.1:18838 GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$adev/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$ws/CV_PROJECT/build/garage_lidar/cmake/devel/lib:$rotors/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
if rosnode list >/dev/null 2>&1; then echo '已有独立回归在运行' >&2; exit 1; fi
xvfb-run -a roslaunch -p 18839 --pid="$out/launch.pid" "$PWD/实机记录/tests/garage.launch" \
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
timeout 240 python3 -u 实机记录/tests/garage.py "$out/result.json" "$budget" "$profile" 2>&1 | tee "$out/trial.log"
