#!/usr/bin/env bash
# Run each case in a new world and save raw JSON data in a new output directory.
set -eo pipefail
course=$(cd "$(dirname "$0")/.." && pwd)
cd "$course"
ws="${ROBOT_WS:-$HOME/projects/robot-exploration}"
out=${1:?Usage: run_garage_acceptance.sh new_output_dir [dynamic_nav|single_nav|dual_nav|single_fault|team_fault ...]}
shift
mkdir -p "$out"
out=$(realpath "$out")
if (( $# == 0 )); then set -- single_nav dual_nav single_fault team_fault; fi
source /opt/ros/noetic/setup.bash
source "$HOME/dependencies/rotors_ws/devel/setup.bash" --extend
source "$ws/tare_planner/devel/setup.bash" --extend
source "$ws/autonomous_exploration_development_environment/devel/setup.bash" --extend
source devel/setup.bash --extend
export GAZEBO_MODEL_PATH="$ws/autonomous_exploration_development_environment/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
export GAZEBO_PLUGIN_PATH="$HOME/dependencies/rotors_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cpus=$(python3 -c 'import os; print(",".join(map(str,sorted(os.sched_getaffinity(0))[:2])))')
low=(taskset -c "$cpus" nice -n 10)
world=""
stop_world() {
  if [[ -n "$world" ]]; then
    if [[ -s "$pid_file" ]]; then kill -INT "$(cat "$pid_file")" 2>/dev/null || true; fi
    wait "$world"
    world=""
  fi
}
trap stop_world EXIT
trap 'exit 130' INT TERM
for stage in "$@"; do
  case "$stage" in
    dynamic_nav) launch=(websocket_control controlled_vehicle.launch max_speed:=0.8); ctrl=/chassis/pose_speed
      probe=(src/multi_robot/test/dynamic_obstacle.py "$out/$stage.json");;
    single_nav) launch=(websocket_control controlled_vehicle.launch); ctrl=/chassis/pose_speed
      probe=(src/multi_robot/test/garage_detour.py "$out/$stage.json" --single);;
    dual_nav) launch=(multi_robot garage.launch); ctrl=/robot_2/chassis/pose_speed
      probe=(src/multi_robot/test/garage_detour.py "$out/$stage.json");;
    single_fault) launch=(websocket_control garage_control.launch chassis_url:=ws://127.0.0.1:8970/)
      ctrl=/state_estimation; probe=(src/websocket_control/test/garage_faults.py single "$out/$stage.json");;
    team_fault) launch=(multi_robot explore.launch start_auto:=false robot_1_chassis_url:=ws://127.0.0.1:8970/)
      ctrl=/robot_2/chassis/pose_speed; probe=(src/websocket_control/test/garage_faults.py team "$out/$stage.json");;
    *) echo "Unknown test $stage" >&2; exit 2;;
  esac
  if rosnode list >/dev/null 2>&1; then echo "Current ROS master is in use" >&2; exit 1; fi
  [[ ! -e "$out/$stage.log" ]] || { echo "Use a new output directory" >&2; exit 1; }
  pid_file="$out/$stage.pid"
  echo "Starting $stage"
  "${low[@]}" xvfb-run -a roslaunch --pid="$pid_file" "${launch[@]}" >"$out/$stage.log" 2>&1 &
  world=$!
  for _ in {1..60}; do
    kill -0 "$world"
    if rostopic type "$ctrl" >/dev/null 2>&1; then break; fi
    sleep 1
  done
  timeout 90 rostopic echo -n 1 "$ctrl" >/dev/null
  "${low[@]}" python3 "${probe[@]}" | tee "$out/$stage.check.log"
  stop_world
  echo "Finished $stage"
done
