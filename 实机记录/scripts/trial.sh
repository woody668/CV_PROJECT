#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
unit=cv-real-trial.service
case "${1:-}" in
  status) exec systemctl --user status "$unit" --no-pager ;;
  stop) exec systemctl --user stop "$unit" ;;
  log) exec journalctl --user -u "$unit" -n 40 --no-pager ;;
  check|start)
    config="$(realpath "${2:?请提供实机配置文件}")"
    /usr/bin/python3 -B "$here/trial.py" check "$config"
    if [[ "$1" == check ]]; then exit 0; fi
    [[ "$3" == --confirm && "$4" == AUTONOMOUS_TRIAL ]] || {
        echo "启动实机须明确确认 --confirm AUTONOMOUS_TRIAL" >&2
        exit 2
    }
    if [[ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null || true)" != yes ]]; then
      echo "SSH 断开后继续运行需要先为 $USER 启用 systemd linger：" >&2
      echo "sudo loginctl enable-linger $USER" >&2
      exit 2
    fi
    # 联通预检也在同一服务内执行，stop 可在预检阶段终止任务。
    exec systemd-run --user --unit="$unit" --collect --property=Type=exec \
      --property=KillMode=mixed --property=TimeoutStopSec=120 \
      /usr/bin/env -i HOME="$HOME" USER="$USER" LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin \
      /bin/bash "$here/trial.sh" worker "$config" "$4" ;;
  worker)
    [[ "$3" == AUTONOMOUS_TRIAL ]] || exit 2
    source /opt/ros/noetic/setup.bash
    source "$root/../autonomous_exploration_development_environment/devel/setup.bash" --extend
    source "$root/../tare_planner/devel/setup.bash" --extend
    source "$HOME/caktin_livox_ros_driver2/devel/setup.bash" --extend
    source "$root/devel/setup.bash" --extend
    export ROS_MASTER_URI=http://127.0.0.1:18439 ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1
    export PYTHONDONTWRITEBYTECODE=1
    exec /usr/bin/python3 -u "$here/trial.py" run "$2" --confirm "$3" ;;
  preflight)
    if ! command -v rostopic >/dev/null && [[ -f /opt/ros/noetic/setup.bash ]]; then
      source /opt/ros/noetic/setup.bash --extend
    fi
    /usr/bin/python3 -B "$here/trial.py" preflight "${2:?请提供底盘播报的 IPv4 地址}" ;;
  *) echo "用法: bash trial.sh preflight 底盘IP | check 配置 | start 配置 --confirm AUTONOMOUS_TRIAL | status | log | stop" >&2; exit 2 ;;
esac
