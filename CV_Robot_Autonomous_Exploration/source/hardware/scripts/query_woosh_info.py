#!/usr/bin/env python3
"""Read device information only. Log optional range and head observations for preflight."""

import argparse
import asyncio
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "websocket_control" / "src"))

SCANNER = "woosh.robot.ScannerData"
INFO = (
    "woosh.robot.RobotInfo",
    "woosh.robot.General",
    "woosh.robot.Model",
    "woosh.robot.Mode",
    "woosh.robot.Network",
    "woosh.robot.HardwareState",
    SCANNER,
)


def scan_summary(body):
    scan = body if isinstance(body, dict) else {}
    low = scan.get("rangeMin", scan.get("range_min"))
    high = scan.get("rangeMax", scan.get("range_max"))
    ranges = scan.get("ranges")
    if not isinstance(ranges, list) or not all(type(n) in (int, float) and math.isfinite(n)
                                               for n in (low, high)) or not 0 <= low < high:
        return {"status": "No range samples available"}
    valid = [r for r in ranges if type(r) in (int, float) and low <= r <= high and r > 0]
    return {"count": len(ranges), "valid": len(valid), "nearest_m": min(valid, default=None)}


def head_observation():
    # Read joints from the onboard ROS environment. Synthetic joints on the isolated Master instance of sensor cannot describe the physical neck.
    try:
        import yaml
    except ImportError:
        return {"status": "Missing  PyYAML, skipping joint read"}
    try:
        output = subprocess.run(["rostopic", "echo", "-n", "1", "/joint_states"],
                                text=True, capture_output=True, timeout=2.5, check=True)
        msg = next(yaml.safe_load_all(output.stdout), None)
        if isinstance(msg, dict):
            angles = {name: position for name, position in zip(msg.get("name") or [], msg.get("position") or [])
                      if any(part in name.lower() for part in ("head", "neck", "\u5934", "\u9888"))
                      and type(position) in (int, float) and math.isfinite(position)}
            if angles:
                return {"topic": "/joint_states", "stamp": (msg.get("header") or {}).get("stamp"),
                        "positions_rad": angles}
    except (OSError, subprocess.SubprocessError, yaml.YAMLError, TypeError, AttributeError):
        return {"status": "Current ROS environment has no /joint_states"}
    return {"status": "No named head joint with position found"}


async def query_info(url, timeout=3.0, kinds=INFO):
    from woosh_chassis.protocol import Client

    queries = {}
    for kind in kinds:
        # Some firmware closes unsupported requests. Run subsequent queries independently.
        try:
            async with Client(url, timeout=timeout) as client:
                body = await client.request(kind)
            queries[kind] = {"ok": True, "body": body}
            if kind == SCANNER:
                queries[kind]["summary"] = scan_summary(body)
        except Exception as error:
            queries[kind] = {"ok": False, "error": str(error)}
        print(kind + ":", json.dumps(queries[kind].get("summary", queries[kind]), ensure_ascii=False), flush=True)
    return queries


async def run(url, timeout, output):
    result = {"url": url, "queries": await query_info(url, timeout, INFO + ("woosh.robot.PoseSpeed",))}
    Path(output).write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("saved:", output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="for example ws://192.0.2.10:5480/")
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--output", default="woosh_info.json")
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    try:
        asyncio.run(run(args.url, args.timeout, args.output))
    except Exception as error:
        parser.exit(1, "Woosh information query failed: " + str(error) + "\n")


if __name__ == "__main__":
    main()
