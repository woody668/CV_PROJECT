#!/usr/bin/env bash
set -eo pipefail
PROJECT="$HOME/projects/robot-exploration"
DEV="$PROJECT/autonomous_exploration_development_environment"
TARE="$PROJECT/tare_planner"
ROTOR="$HOME/dependencies/rotors_ws"
STATE="$HOME/.cache/robot-exploration"
LOGS="$HOME/.ros/robot-exploration"
mkdir -p "$STATE" "$LOGS"
usage(){ echo "sim.sh start <manual|explore> <gui|headless> <garage|campus|indoor|tunnel|forest> | stop | restart | status"; }
pidfile(){ echo "$STATE/$1.pid"; }
running(){ local p; [[ -f "$(pidfile "$1")" ]] || return 1; read -r p < "$(pidfile "$1")"; kill -0 "$p" 2>/dev/null; }
source_ros(){ source /opt/ros/noetic/setup.bash; source "$ROTOR/devel/setup.bash"; source "$TARE/devel/setup.bash"; source "$DEV/devel/setup.bash"; export ROS_PACKAGE_PATH="$TARE/src:$DEV/src:$ROTOR/src:/opt/ros/noetic/share"; export CMAKE_PREFIX_PATH="$TARE/devel:$DEV/devel:$ROTOR/devel:/opt/ros/noetic"; export LD_LIBRARY_PATH="$TARE/devel/lib:$DEV/devel/lib:$ROTOR/devel/lib:/opt/ros/noetic/lib"; export GAZEBO_MODEL_PATH="$DEV/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"; export GAZEBO_PLUGIN_PATH="$ROTOR/devel/lib"; }
launch_one(){
  local service="$1" mode="$2" display="$3" scene="$4" logfile="$LOGS/$1-$scene-$(date +%Y%m%d-%H%M%S).log" pf
  pf="$(pidfile "$service")"; if running "$service"; then echo "$service already runs, PID $(cat "$pf")"; return 1; fi
  nohup setsid env SIM_SERVICE="$service" SIM_MODE="$mode" SIM_DISPLAY="$display" SIM_SCENE="$scene" bash -c '
    source /opt/ros/noetic/setup.bash
    source "$HOME/dependencies/rotors_ws/devel/setup.bash"
    source "$HOME/projects/robot-exploration/tare_planner/devel/setup.bash"
    source "$HOME/projects/robot-exploration/autonomous_exploration_development_environment/devel/setup.bash"
    export ROS_PACKAGE_PATH="$HOME/projects/robot-exploration/tare_planner/src:$HOME/projects/robot-exploration/autonomous_exploration_development_environment/src:$HOME/dependencies/rotors_ws/src:/opt/ros/noetic/share"
    export CMAKE_PREFIX_PATH="$HOME/projects/robot-exploration/tare_planner/devel:$HOME/projects/robot-exploration/autonomous_exploration_development_environment/devel:$HOME/dependencies/rotors_ws/devel:/opt/ros/noetic"
    export LD_LIBRARY_PATH="$HOME/projects/robot-exploration/tare_planner/devel/lib:$HOME/projects/robot-exploration/autonomous_exploration_development_environment/devel/lib:$HOME/dependencies/rotors_ws/devel/lib:/opt/ros/noetic/lib"
    export GAZEBO_MODEL_PATH="$HOME/projects/robot-exploration/autonomous_exploration_development_environment/src/vehicle_simulator/mesh:/usr/share/gazebo-11/models"
    export GAZEBO_PLUGIN_PATH="$HOME/dependencies/rotors_ws/devel/lib"
    if [[ "$SIM_SERVICE" == vehicle ]]; then
      if [[ "$SIM_DISPLAY" == gui ]]; then exec roslaunch vehicle_simulator "system_$SIM_SCENE.launch" gazebo_gui:=true
      else exec xvfb-run -a roslaunch vehicle_simulator "system_$SIM_SCENE.launch" gazebo_gui:=false; fi
    elif [[ "$SIM_MODE" == explore ]]; then
      if [[ "$SIM_DISPLAY" == gui ]]; then exec roslaunch tare_planner "explore_$SIM_SCENE.launch"
      else exec xvfb-run -a roslaunch tare_planner "explore_$SIM_SCENE.launch"; fi
    else exit 0; fi
  ' > "$logfile" 2>&1 < /dev/null &
  echo "$!" > "$pf"; echo "$service started, PID $(cat "$pf"), log: $logfile"
}
stop_one(){
  local name="$1" pf pid n; pf="$(pidfile "$name")"
  if ! running "$name"; then return 0; fi
  read -r pid < "$pf"; echo "Stopping $name (PID $pid)"
  kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  for n in {1..10}; do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  if kill -0 "$pid" 2>/dev/null; then kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true; fi
  for n in {1..10}; do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
}
wait_node(){ local node="$1" n; for n in {1..60}; do rosnode list 2>/dev/null | grep -Fxq "$node" && return 0; sleep 1; done; echo "Timed out waiting for $node; inspect $LOGS" >&2; return 1; }
start_simulation(){
  local mode="$1" display="$2" scene="$3"
  if running vehicle || running planner; then echo "Stop the managed simulation before starting another." >&2; return 1; fi
  if [[ "$display" == gui ]] && ! printenv DISPLAY >/dev/null; then echo "DISPLAY is unset; use a WSLg terminal or choose headless." >&2; return 1; fi
  launch_one vehicle "$mode" "$display" "$scene"; source_ros; wait_node /gazebo; wait_node /vehicleSimulator
  if [[ "$mode" == explore ]]; then launch_one planner "$mode" "$display" "$scene"; wait_node /sensor_coverage_planner/tare_planner_node; fi
  printf '%s %s %s\n' "$mode" "$display" "$scene" > "$STATE/session"; echo "Ready: mode=$mode display=$display scene=$scene"
}
stop_all(){ stop_one planner; stop_one vehicle; source_ros; if rosnode list >/dev/null 2>&1; then echo "Managed launches stopped; other ROS nodes remain."; else echo "Simulation stopped."; fi; }
status_simulation(){
  source_ros; local active=0 name
  for name in vehicle planner; do if running "$name"; then echo "$name running PID $(cat "$(pidfile "$name")")"; active=1; else echo "$name stopped"; fi; done
  if rosnode list >/dev/null 2>&1; then rosnode list | grep -E '^/(gazebo|vehicleSimulator|localPlanner|pathFollower|sensor_coverage_planner/tare_planner_node)$' || true; fi
  [[ "$active" == 1 ]]
}
if [[ $# -lt 1 ]]; then usage; exit 2; fi
case "$1" in
 start)
   mode=manual; display=gui; scene=garage
   [[ $# -ge 2 ]] && mode="$2"; [[ $# -ge 3 ]] && display="$3"; [[ $# -ge 4 ]] && scene="$4"
   [[ "$mode" == navigate ]] && mode=manual; [[ "$mode" == autonomous ]] && mode=explore
   [[ "$mode" == manual || "$mode" == explore ]] || { usage; exit 2; }
   [[ "$display" == gui || "$display" == headless ]] || { usage; exit 2; }
   case "$scene" in garage|campus|indoor|tunnel|forest) ;; *) usage; exit 2 ;; esac
   start_simulation "$mode" "$display" "$scene" ;;
 stop) stop_all ;;
 status) status_simulation ;;
 restart)
   if [[ $# -ge 2 ]]; then
     mode="$2"; display=gui; scene=garage
     [[ $# -ge 3 ]] && display="$3"; [[ $# -ge 4 ]] && scene="$4"
   elif [[ -f "$STATE/session" ]]; then
     read -r mode display scene < "$STATE/session"
   else
     mode=manual; display=gui; scene=garage
   fi
   [[ "$mode" == navigate ]] && mode=manual; [[ "$mode" == autonomous ]] && mode=explore
   [[ "$mode" == manual || "$mode" == explore ]] || { usage; exit 2; }
   [[ "$display" == gui || "$display" == headless ]] || { usage; exit 2; }
   case "$scene" in garage|campus|indoor|tunnel|forest) ;; *) usage; exit 2 ;; esac
   stop_all; start_simulation "$mode" "$display" "$scene" ;;
 help|-h|--help) usage ;;
 *) usage; exit 2 ;;
esac