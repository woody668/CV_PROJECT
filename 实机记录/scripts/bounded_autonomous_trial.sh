#!/usr/bin/env bash
# Run an approved local launch script for a bounded duration and record the ROS graph.
set -euo pipefail

usage() {
    echo "usage: $0 DURATION OUTPUT_ROOT LAUNCH_SCRIPT --confirm AUTONOMOUS_TRIAL [launch args...]" >&2
    exit 2
}

(( $# >= 5 )) || usage
duration="$1"; shift
output_root="$1"; shift
launch_script="$1"; shift
[[ "$1" == "--confirm" && "${2:-}" == "AUTONOMOUS_TRIAL" ]] || usage
shift 2

case "$duration" in
    ''|*[!0-9]*) usage ;;
esac
(( duration >= 1 )) || usage
[[ -x "$launch_script" ]] || { echo "launch script is not executable: $launch_script" >&2; exit 2; }

root="$(cd "$(dirname "$0")/../.." && pwd)"
run_id="autonomous_$(date +%Y%m%d_%H%M%S)"
run_root="$output_root/$run_id"
mkdir -p "$run_root"
launch_log="$run_root/autonomy.log"
record_log="$run_root/record.log"
launch_pid=""
record_pid=""

stop_all() {
    set +e
    # The approved launch script must implement its own safe zero/standby shutdown.
    if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
        kill -INT "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" 2>/dev/null || true
    fi
    if [[ -n "$record_pid" ]] && kill -0 "$record_pid" 2>/dev/null; then
        kill -INT "$record_pid" 2>/dev/null || true
        wait "$record_pid" 2>/dev/null || true
    fi
}
trap stop_all EXIT INT TERM

python3 "$root/scripts/record_real.py" start --output-root "$run_root" >"$record_log" 2>&1 &
record_pid=$!
bash "$launch_script" "$@" >"$launch_log" 2>&1 &
launch_pid=$!

echo "autonomous trial started: $run_id"
echo "launch log: $launch_log"
echo "record log: $record_log"
echo "running for ${duration}s; physical emergency stop remains required"
sleep "$duration"
echo "time limit reached; stopping launch and recording"
