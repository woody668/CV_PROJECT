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
export GAZEBO_MODEL_PATH="$WORKSPACE/autonomous_exploration_development_environment/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$HOME/dependencies/rotors_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
prefix=(taskset -c "$CPUS" nice -n 10)
world=""
pid_file=""
stop_world() {
  if [[ -n "$world" ]]; then
    if [[ -s "$pid_file" ]]; then
      kill -INT "$(cat "$pid_file")" 2>/dev/null || true
    fi
    wait "$world"
    world=""
  fi
}
trap stop_world EXIT
trap 'exit 130' INT TERM

run_one() {
  local method="$1" index="$2" run_id pair_id log collector
  local offsets=(1.5 1.25 1.75)
  local offset="${offsets[$(((index - 1) % 3))]}"
  printf -v run_id 'm4_%s_%02d' "$method" "$index"
  printf -v pair_id 'pair_%02d' "$index"
  log="$OUTPUT_DIR/logs/$run_id.log"
  pid_file="$OUTPUT_DIR/logs/$run_id.pid"
  [[ ! -e "$OUTPUT_DIR/$run_id" && ! -e "$log" ]] || { echo "输出已存在：$run_id" >&2; return 1; }
  if rosnode list >/dev/null 2>&1; then echo "当前 ROS master 已有会话，请使用空闲环境" >&2; return 1; fi
  echo "开始 $run_id，起点 y=±$offset"
  "${prefix[@]}" xvfb-run -a roslaunch --pid="$pid_file" exploration_evaluation m4_world.launch \
    method:="$method" y1:="-$offset" y2:="$offset" >"$log" 2>&1 &
  world=$!
  for _ in {1..120}; do
    kill -0 "$world" || { echo "世界启动失败：$log"; return 1; }
    if [[ "$(rosparam get /use_sim_time 2>/dev/null || true)" == true ]]; then break; fi
    sleep 1
  done
  timeout 90 rostopic echo -n 1 /clock >/dev/null
  collector=multi_robot_collector.launch
  [[ "$method" != single_tare ]] || collector=single_robot_collector.launch
  timeout --signal=INT 900 "${prefix[@]}" roslaunch exploration_evaluation "$collector" \
    run_id:="$run_id" method:="$method" scenario:=garage random_seed:="$pair_id" \
    release_from_standby:=true adev_commit:="$ADEv_COMMIT" tare_commit:="$TARE_COMMIT" \
    sim_time_budget_sec:="$BUDGET_SEC" output_dir:="$OUTPUT_DIR" >>"$log" 2>&1
  stop_world
  python3 - "$OUTPUT_DIR/$run_id/summary.json" "$BUDGET_SEC" <<'CHECK'
import json, sys
with open(sys.argv[1]) as f:
    s = json.load(f)
assert s['finish_reason'] == 'sim_time_budget_reached', s['finish_reason']
assert float(sys.argv[2]) <= s['elapsed_sim_time_sec'] <= float(sys.argv[2]) + 2
assert s['sample_count'] >= float(sys.argv[2]) - 2
for name in s['robot_names']:
    assert s['observed_voxels_by_robot'][name] and s['distance_' + name + '_m'] > 0.1, name
for limits in s['speed_settings'].values():
    assert limits == dict(max_speed_mps=2, chassis_limit_mps=2, speed_fraction=1), limits
CHECK
  if grep -Eiq 'core dumped|segmentation fault|escalating to SIGKILL|Traceback \(most recent call last\)' "$log"; then
    echo "采样文件已保存，关闭或节点日志异常：$log" >&2
    return 1
  fi
  echo "完成 $run_id"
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
