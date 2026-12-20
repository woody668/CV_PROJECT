#!/usr/bin/env bash
# 仅供静态隔离预览；不加载厂商工作区、底盘接口或 teleop。
set -eo pipefail
cd "$(dirname "$0")"
here="$PWD"
root="$(cd ../../.. && pwd)"
source /opt/ros/noetic/setup.bash
source "$root/autonomous_exploration_development_environment/devel/setup.bash" --extend
source "$root/tare_planner/devel/setup.bash" --extend
source "$HOME/caktin_livox_ros_driver2/devel/setup.bash" --extend
export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:18438
export PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$root/preview_runs/$2/ros" ROS_LOG_DIR="$root/preview_runs/$2/ros/log"
unset ROS_NAMESPACE
exec /usr/bin/python3 "$here/preview.py" "$1" "$2" "$3"
