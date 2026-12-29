#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="${ROBOT_WS:-$HOME/projects/robot-exploration}"
COURSE="$(cd "$(dirname "$0")/.." && pwd)"
OUTPUT_DIR="${1:-$HOME/.ros/exploration_evaluation/m4_$(date +%Y%m%dT%H%M%S)}"
REPETITIONS="${2:-1}"
BUDGET_SEC="${3:-600}"
MODE="${4:-cooperative}"
ADEv_COMMIT="$(git -C "$WORKSPACE/autonomous_exploration_development_environment" rev-parse HEAD)"
TARE_COMMIT="$(git -C "$WORKSPACE/tare_planner" rev-parse HEAD)"
if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  echo "Usage: run_m4_experiments.sh [output_dir] [runs=1] [limit_s=600] [cooperative|single_tare]"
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
CPUS="$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0)))))')"
export GAZEBO_MODEL_PATH="$WORKSPACE/autonomous_exploration_development_environment/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$HOME/dependencies/rotors_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
prefix=(taskset -c "$CPUS" nice -n 10)
world=""
pid_file=""
stop_world() {
  if [[ -n "$world" ]]; then
    if [[ -s "$pid_file" ]]; then
      # Pause physics so pending scans reach subscribers before shutting down nodes.
      if timeout 4 rosservice call /gazebo/pause_physics >/dev/null; then
        sleep 0.5
      fi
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
  [[ ! -e "$OUTPUT_DIR/$run_id" && ! -e "$log" ]] || { echo "Output exists: $run_id" >&2; return 1; }
  if rosnode list >/dev/null 2>&1; then echo "ROS master is in use" >&2; return 1; fi
  echo "Starting $run_id, starting  y=±$offset"
  "${prefix[@]}" xvfb-run -a roslaunch --pid="$pid_file" exploration_evaluation m4_world.launch \
    method:="$method" y1:="-$offset" y2:="$offset" >"$log" 2>&1 &
  world=$!
  for _ in {1..120}; do
    kill -0 "$world" || { echo "World startup failed: $log"; return 1; }
    if [[ "$(rosparam get /use_sim_time 2>/dev/null || true)" == true ]]; then break; fi
    sleep 1
  done
  timeout 90 rostopic echo -n 1 /clock >/dev/null
  collector=multi_robot_collector.launch
  [[ "$method" != single_tare ]] || collector=single_robot_collector.launch
  timeout --signal=INT "$((BUDGET_SEC*5+180))" "${prefix[@]}" roslaunch exploration_evaluation "$collector" \
    run_id:="$run_id" method:="$method" scenario:=garage random_seed:="$pair_id" \
    release_from_standby:=true adev_commit:="$ADEv_COMMIT" tare_commit:="$TARE_COMMIT" \
    sim_time_budget_sec:="$BUDGET_SEC" output_dir:="$OUTPUT_DIR" >>"$log" 2>&1
  stop_world
  python3 - "$OUTPUT_DIR/$run_id/summary.json" "$BUDGET_SEC" <<'CHECK'
import json, sys
from pathlib import Path
with open(sys.argv[1]) as f:
    s = json.load(f)
if s['finish_reason'] == 'reachable_frontiers_exhausted':
    assert s['status']['complete'] and s['status']['reachable'] == 0
else:
    assert s['finish_reason'] == 'sim_time_budget_reached', s['finish_reason']
    assert float(sys.argv[2]) <= s['elapsed_sim_time_sec'] <= float(sys.argv[2]) + 2
assert s['sample_count'] >= s['elapsed_sim_time_sec'] - 2
print("Stop reason: ", s['finish_reason'])
for name in s['robot_names']:
    assert s['observed_voxels_by_robot'][name] and s['distance_' + name + '_m'] > 0.1, name
for limits in s['speed_settings'].values():
    assert limits == dict(max_speed_mps=2, chassis_limit_mps=2, speed_fraction=1), limits
if len(s['robot_names']) == 2:
    records = json.loads(Path(sys.argv[1]).with_name('team-status.json').read_text())
    dual = 0
    for row in records:
        ids = [r['task'] for r in row['robots'].values() if r['task'] is not None]
        assert len(set(ids)) == len(ids), ('duplicate assignment', row)
        dual += len(ids) == 2
    assert dual, 'No simultaneous assignments'
    print(f"Distinct jobs {dual}/{len(records)}, observed union  {s['union_volume_m3']:.1f} m³, overlap  {s['overlap_ratio']:.1%}")
CHECK
  if grep -Eiq 'core dumped|segmentation fault|escalating to SIGKILL|Traceback \(most recent call last\)' "$log"; then
    echo "Saved samples. Check shutdown and node logs: $log" >&2
    return 1
  fi
  echo "Finished $run_id"
}
[[ "$REPETITIONS" =~ ^[1-9][0-9]*$ ]] || { echo "Repetitions must be a positive integer" >&2; exit 2; }
[[ "$BUDGET_SEC" =~ ^[1-9][0-9]*$ ]] || { echo "Time budget must be a positive integer" >&2; exit 2; }
case "$MODE" in
  single_tare|cooperative) ;;
  *) echo "Choose cooperative or single_tare" >&2; exit 2 ;;
esac
for index in $(seq 1 "$REPETITIONS"); do
  run_one "$MODE" "$index"
done
echo "Results: $OUTPUT_DIR"
