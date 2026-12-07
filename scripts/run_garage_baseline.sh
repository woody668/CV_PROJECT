#!/usr/bin/env bash
set -eo pipefail

WORKSPACE="$HOME/projects/robot-exploration"
COURSE="$WORKSPACE/CV_PROJECT"
EXPECTED_ADEV="bf0cba71365271ebff09831a05afd78578150300"
EXPECTED_TARE="44500592b86138257273e0cab264e6a847ccefc7"
REPETITIONS="${1:-5}"
WALL_BUDGET_SEC="${2:-600}"
STAMP="$(date +%Y%m%dT%H%M%S)"
OUTPUT="$HOME/.ros/exploration_evaluation/baseline_garage_${STAMP}"
LOG_DIR="$OUTPUT/logs"
mkdir -p "$LOG_DIR"
[[ "$REPETITIONS" =~ ^[1-9][0-9]*$ ]] || { echo "repetitions must be a positive integer" >&2; exit 2; }
[[ "$WALL_BUDGET_SEC" =~ ^[1-9][0-9]*$ ]] || { echo "wall-time budget must be a positive integer" >&2; exit 2; }

actual_adev="$(git -C "$WORKSPACE/autonomous_exploration_development_environment" rev-parse HEAD)"
actual_tare="$(git -C "$WORKSPACE/tare_planner" rev-parse HEAD)"
[[ "$actual_adev" == "$EXPECTED_ADEV" ]] || { echo "ADEV commit mismatch: $actual_adev" >&2; exit 1; }
[[ "$actual_tare" == "$EXPECTED_TARE" ]] || { echo "TARE commit mismatch: $actual_tare" >&2; exit 1; }

source /opt/ros/noetic/setup.bash
source "$HOME/dependencies/rotors_ws/devel/setup.bash"
source "$WORKSPACE/tare_planner/devel/setup.bash"
source "$WORKSPACE/autonomous_exploration_development_environment/devel/setup.bash"
source "$COURSE/devel/setup.bash"

collector_pid=""
cleanup() {
  "$COURSE/scripts/sim.sh" stop >/dev/null 2>&1 || true
  if [[ -n "$collector_pid" ]] && kill -0 "$collector_pid" 2>/dev/null; then
    kill -TERM "$collector_pid" 2>/dev/null || true
    wait "$collector_pid" 2>/dev/null || true
    collector_pid=""
  fi
}
trap cleanup EXIT INT TERM

printf 'baseline output: %s\n' "$OUTPUT"
printf 'scenario=garage method=tare wall_budget_sec=%s repetitions=%s\n' "$WALL_BUDGET_SEC" "$REPETITIONS"

for ((run_index = 1; run_index <= REPETITIONS; run_index++)); do
  run_id="garage_tare_${STAMP}_$(printf '%02d' "$run_index")"
  collector_log="$LOG_DIR/${run_id}_collector.log"
  simulator_log="$LOG_DIR/${run_id}_simulator.log"

  roslaunch exploration_evaluation collector.launch \
    run_id:="$run_id" \
    output_dir:="$OUTPUT" \
    scenario:=garage \
    method:=tare \
    random_seed:="independent_${run_index}" \
    adev_commit:="$EXPECTED_ADEV" \
    tare_commit:="$EXPECTED_TARE" \
    wall_time_budget_sec:="$WALL_BUDGET_SEC" \
    >"$collector_log" 2>&1 &
  collector_pid="$!"

  ready=false
  for _ in {1..30}; do
    if [[ -s "$OUTPUT/$run_id/timeseries.csv" ]]; then
      ready=true
      break
    fi
    if ! kill -0 "$collector_pid" 2>/dev/null; then
      cat "$collector_log" >&2
      echo "collector exited before becoming ready" >&2
      exit 1
    fi
    sleep 1
  done
  if [[ "$ready" != true ]]; then
    cat "$collector_log" >&2
    echo "collector startup timed out" >&2
    exit 1
  fi

  if ! "$COURSE/scripts/sim.sh" start explore headless garage >"$simulator_log" 2>&1; then
    cat "$simulator_log" >&2
    echo "simulation failed to start" >&2
    exit 1
  fi
  cat "$simulator_log"
  printf 'run %s/%s active for %s wall-clock seconds\n' "$run_index" "$REPETITIONS" "$WALL_BUDGET_SEC"
  sleep "$WALL_BUDGET_SEC"

  "$COURSE/scripts/sim.sh" stop
  kill -TERM "$collector_pid" 2>/dev/null || true
  wait "$collector_pid" || true
  collector_pid=""
  summary="$OUTPUT/$run_id/summary.json"
  if [[ ! -s "$summary" ]]; then
    cat "$collector_log" >&2
    echo "missing run summary: $summary" >&2
    exit 1
  fi
  printf 'run %s/%s saved: %s\n' "$run_index" "$REPETITIONS" "$summary"
done

rosrun exploration_evaluation summarize_runs.py "$OUTPUT"/garage_tare_*/summary.json --output "$OUTPUT/aggregate.json"
printf 'all runs saved under: %s\n' "$OUTPUT"
printf 'aggregate summary: %s\n' "$OUTPUT/aggregate.json"