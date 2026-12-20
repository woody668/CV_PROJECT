#!/usr/bin/env python3
"""Read PoseSpeed from a WOOSH endpoint. This script never sends a Twist."""

import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "websocket_control" / "src"))

from woosh_chassis.protocol import Client  # noqa: E402


async def run(url, count, interval, timeout, output):
    rows = []
    async with Client(url, timeout=timeout) as client:
        for index in range(count):
            started = time.monotonic()
            body = await client.feedback()
            row = {
                "sample": index + 1,
                "elapsed_s": round(time.monotonic() - started, 4),
                "pose_speed": body,
            }
            rows.append(row)
            print(json.dumps(row, ensure_ascii=False), flush=True)
            if index + 1 < count:
                await asyncio.sleep(interval)
    if output:
        Path(output).write_text(
            "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows),
            encoding="utf-8",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="for example ws://192.168.137.80:5480/")
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--output")
    args = parser.parse_args()
    if args.count < 1 or args.interval < 0 or args.timeout <= 0:
        parser.error("count must be positive; interval must be non-negative; timeout must be positive")
    try:
        asyncio.run(run(args.url, args.count, args.interval, args.timeout, args.output))
    except Exception as error:
        parser.exit(1, "PoseSpeed read failed: " + str(error) + "\n")


if __name__ == "__main__":
    main()
