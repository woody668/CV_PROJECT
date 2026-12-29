#!/usr/bin/env bash
# Read-only Woosh preflight. It never sends Twist, tasks, or mode changes.
set -euo pipefail

if (( $# < 1 || $# > 2 )); then
    echo "usage: $0 CHASSIS_IP [PORT]" >&2
    exit 2
fi
host="$1"
port="${2:-5480}"
root="$(cd "$(dirname "$0")/../.." && pwd)"
stamp="$(date +%Y%m%d_%H%M%S)"
out="$HOME/woosh_readonly_$stamp"
mkdir -p "$out"
url="ws://${host}:${port}/"

{
    echo "url=$url"
    echo "started=$(date --iso-8601=seconds)"
    echo "### TCP ###"
    nc -zvw3 "$host" "$port"
    echo "### information ###"
    python3 "$root/hardware/scripts/query_woosh_info.py" --url "$url" --output "$out/woosh_info.json"
    echo "### PoseSpeed samples ###"
    python3 "$root/hardware/scripts/inspect_woosh.py" --url "$url" --count 5 --interval 0.5 --output "$out/posespeed.jsonl"
    echo "finished=$(date --iso-8601=seconds)"
} 2>&1 | tee "$out/readonly.log"
echo "OUTPUT_DIR=$out"
