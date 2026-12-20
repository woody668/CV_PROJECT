#!/usr/bin/env bash
# Record an already-running ROS graph for a bounded time; this script does not start motion.
set -euo pipefail

seconds=60
output_root="$HOME/robot_exploration_records"
if (( $# >= 1 )); then seconds="$1"; shift; fi
if (( $# >= 1 )); then output_root="$1"; shift; fi

case "$seconds" in
    ''|*[!0-9]*) echo "usage: $0 SECONDS OUTPUT_ROOT [record_real.py options]" >&2; exit 2 ;;
esac
if (( seconds < 1 )); then
    echo "SECONDS must be positive" >&2
    exit 2
fi

root="$(cd "$(dirname "$0")/../.." && pwd)"
exec timeout --signal=INT --kill-after=10 "${seconds}s" \
    python3 "$root/scripts/record_real.py" start --output-root "$output_root" "$@"
