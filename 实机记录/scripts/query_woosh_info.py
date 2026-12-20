#!/usr/bin/env python3
"""Read-only Woosh information query; never sends Twist or task commands."""

import argparse
import asyncio
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "websocket_control" / "src"))

from woosh_chassis.protocol import Client  # noqa: E402


KINDS = (
    "woosh.robot.RobotInfo",
    "woosh.robot.General",
    "woosh.robot.Model",
    "woosh.robot.Mode",
    "woosh.robot.Network",
    "woosh.robot.HardwareState",
    "woosh.robot.PoseSpeed",
)


async def run(url, timeout, output):
    result = {"url": url, "queries": {}}
    async with Client(url, timeout=timeout) as client:
        for kind in KINDS:
            try:
                body = await client.request(kind)
                result["queries"][kind] = {"ok": True, "body": body}
                print(json.dumps({"type": kind, "ok": True, "body": body}, ensure_ascii=False), flush=True)
            except Exception as error:
                result["queries"][kind] = {"ok": False, "error": str(error)}
                print(json.dumps({"type": kind, "ok": False, "error": str(error)}, ensure_ascii=False), flush=True)
    Path(output).write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("saved:", output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="for example ws://192.168.137.80:5480/")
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
