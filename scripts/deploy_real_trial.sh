#!/usr/bin/env bash
# 对已构建的上层机工作区增量同步。不复制私有配置、实验记录或本机仿真脚本。
set -euo pipefail
cd "$(dirname "$0")/.."
project="projects/robot-exploration/CV_PROJECT"
files=(
  scripts/record_real.py
  scripts/local_planner_self_footprint.patch
  src/robot_control/scripts/manual_control.py
  src/websocket_control/launch/{chassis,real_robot,teleop}.launch
  src/websocket_control/scripts/{chassis_client,websocket_server}.py
  src/websocket_control/src/woosh_chassis/protocol.py
  实机记录/scripts/{aligned_scan,trial,trial_gate,trial_heading,trial_proximity,trial_ros}.py
  实机记录/scripts/{trial.sh,trial.example.json,mid360_returns.json}
  实机记录/scripts/{inspect_woosh,query_woosh_info,move_1m_test,turn_360_test}.py
  实机记录/scripts/woosh_readonly_suite.sh
  实机记录/命令/{02_1米低速测试,05_自主探索}.txt
  实机记录/docs/08_自主探索.md
)
if (( $# != 1 )); then
  echo "用法：bash scripts/deploy_real_trial.sh --list | 用户@上层机IP" >&2
  exit 2
fi
if [[ "$1" == --list ]]; then
  printf '%s\n' "${files[@]}" 实机记录/scripts/MID360_static.json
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
    patch -p1 -d "\$adev" < scripts/local_planner_self_footprint.patch
  fi
  source /opt/ros/noetic/setup.bash
  (cd "\$adev" && catkin_make --pkg local_planner -j4)
  cd 实机记录/scripts
  if [ ! -e trial.local.json ]; then cp trial.example.json trial.local.json; fi"
# 雷达网络地址由现场配置，仅在文件缺失时初始化。
tar -cf - 实机记录/scripts/MID360_static.json | ssh "$remote" "tar --skip-old-files -xf - -C '$project'"
printf '实机流程文件已同步到 %s\n' "$remote"
