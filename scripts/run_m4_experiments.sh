#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$HOME/projects/robot-exploration"
COURSE="$WORKSPACE/CV_PROJECT"
OUTPUT_DIR="${1:-$HOME/.ros/exploration_evaluation/m4_$(date +%Y%m%dT%H%M%S)}"
REPETITIONS="${2:-3}"
BUDGET_SEC="${3:-60}"
ADEv_COMMIT="$(git -C "$WORKSPACE/autonomous_exploration_development_environment" rev-parse HEAD)"
TARE_COMMIT="$(git -C "$WORKSPACE/tare_planner" rev-parse HEAD)"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  echo "用法：run_m4_experiments.sh [输出目录] [每组轮数=3] [每轮秒数=60]"
  exit 0
fi
mkdir -p "$OUTPUT_DIR/logs"

source /opt/ros/noetic/setup.bash
source "$HOME/dependencies/rotors_ws/devel/setup.bash"
source "$WORKSPACE/tare_planner/devel/setup.bash"
source "$WORKSPACE/autonomous_exploration_development_environment/devel/setup.bash"
source "$COURSE/devel/setup.bash"
export ROS_PACKAGE_PATH="$COURSE/src:$WORKSPACE/tare_planner/src:$WORKSPACE/autonomous_exploration_development_environment/src:$HOME/dependencies/rotors_ws/src:/opt/ros/noetic/share"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
CPUS="$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0))[:2])))')"
team_pid=""

source_ros() {
  source /opt/ros/noetic/setup.bash
  source "$HOME/dependencies/rotors_ws/devel/setup.bash"
  source "$WORKSPACE/tare_planner/devel/setup.bash"
  source "$WORKSPACE/autonomous_exploration_development_environment/devel/setup.bash"
  source "$COURSE/devel/setup.bash"
  export ROS_PACKAGE_PATH="$COURSE/src:$WORKSPACE/tare_planner/src:$WORKSPACE/autonomous_exploration_development_environment/src:$HOME/dependencies/rotors_ws/src:/opt/ros/noetic/share"
}

wait_for_sim_clock() {
  if [[ "$(rosparam get /use_sim_time 2>/dev/null || true)" != "true" ]]; then
    echo "ROS 参数 /use_sim_time 未启用；本轮不会开始采集。" >&2
    return 1
  fi
  if ! timeout 15 rostopic echo -n 1 /clock >/dev/null 2>&1; then
    echo "没有收到 Gazebo /clock；本轮不会开始采集。" >&2
    return 1
  fi
}

cleanup() {
  "$COURSE/scripts/sim.sh" stop >/dev/null 2>&1 || true
  if [[ -n "$team_pid" ]] && kill -0 "$team_pid" 2>/dev/null; then
    source_ros
    rosnode kill /team_exploration >/dev/null 2>&1 || true
    for _ in {1..30}; do
      kill -0 "$team_pid" 2>/dev/null || break
      sleep 1
    done
    if kill -0 "$team_pid" 2>/dev/null; then
      kill -INT "$team_pid" >/dev/null 2>&1 || true
    fi
    wait "$team_pid" >/dev/null 2>&1 || true
  fi
  team_pid=""
}
trap cleanup EXIT INT TERM

run_one() {
  local method="$1" index="$2" run_id pair_id log collector_pid=""
  run_id="m4_${method}_$(printf '%02d' "$index")"
  pair_id="pair_$(printf '%02d' "$index")"
  log="$OUTPUT_DIR/logs/${run_id}.log"
  echo "开始 ${run_id}，仿真时间预算 ${BUDGET_SEC}s"
  cleanup
  if [[ "$method" == single_tare ]]; then
    taskset -c "$CPUS" nice -n 10 "$COURSE/scripts/sim.sh" start explore headless garage 0 -1.5 >>"$log" 2>&1
    wait_for_sim_clock
    timeout --signal=INT 900 taskset -c "$CPUS" nice -n 10 roslaunch exploration_evaluation single_robot_collector.launch \
      run_id:="$run_id" method:="$method" scenario:=garage random_seed:="$pair_id" \
      adev_commit:="$ADEv_COMMIT" tare_commit:="$TARE_COMMIT" \
      sim_time_budget_sec:="$BUDGET_SEC" output_dir:="$OUTPUT_DIR" >>"$log" 2>&1 &
    collector_pid="$!"
  else
    setsid taskset -c "$CPUS" nice -n 10 "$COURSE/scripts/team_garage.sh" "$method" headless -1.5 1.5 2.0 >>"$log" 2>&1 &
    team_pid="$!"
    source_ros
    ready=false
    for _ in {1..120}; do
      if rosnode list 2>/dev/null | grep -Fxq /team_exploration && rosnode list 2>/dev/null | grep -Fxq /gazebo; then
        ready=true
        break
      fi
      if ! kill -0 "$team_pid" 2>/dev/null; then
        cat "$log" >&2
        echo "双车仿真启动失败：$run_id" >&2
        return 1
      fi
      sleep 1
    done
    [[ "$ready" == true ]] || { echo "双车仿真启动超时：$run_id" >&2; return 1; }
    wait_for_sim_clock
    timeout --signal=INT 900 taskset -c "$CPUS" nice -n 10 roslaunch exploration_evaluation multi_robot_collector.launch \
      run_id:="$run_id" method:="$method" scenario:=garage random_seed:="$pair_id" \
      adev_commit:="$ADEv_COMMIT" tare_commit:="$TARE_COMMIT" \
      sim_time_budget_sec:="$BUDGET_SEC" output_dir:="$OUTPUT_DIR" >>"$log" 2>&1 &
    collector_pid="$!"
  fi
  if ! wait "$collector_pid"; then
    echo "采集器未按仿真预算正常结束：$run_id，详见 $log" >&2
    cleanup
    return 1
  fi
  cleanup
  if [[ ! -s "$OUTPUT_DIR/$run_id/summary.json" ]]; then
    echo "缺少 $run_id/summary.json，详见 $log" >&2
    return 1
  fi
  echo "完成 ${run_id}"
}

[[ "$REPETITIONS" =~ ^[1-9][0-9]*$ ]] || { echo "重复次数必须是正整数" >&2; exit 2; }
[[ "$BUDGET_SEC" =~ ^[1-9][0-9]*$ ]] || { echo "时间预算必须是正整数" >&2; exit 2; }
for index in $(seq 1 "$REPETITIONS"); do
  for method in single_tare nearest cooperative; do
    run_one "$method" "$index"
  done
done

mapfile -t summaries < <(find "$OUTPUT_DIR" -mindepth 2 -maxdepth 2 -name summary.json | sort)
[[ "${#summaries[@]}" -eq $((3 * REPETITIONS)) ]] || { echo "结果数量不足：${#summaries[@]}" >&2; exit 1; }
rosrun exploration_evaluation summarize_m4.py "${summaries[@]}" --output "$OUTPUT_DIR/M4-summary.json"
echo "M4 汇总已保存：$OUTPUT_DIR/M4-summary.json"
