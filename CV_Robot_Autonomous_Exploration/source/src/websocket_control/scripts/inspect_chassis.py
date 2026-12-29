#!/usr/bin/env python3
"""Query chassis PoseSpeed without sending motion commands."""
import argparse
import asyncio
import json
import math
import time

import websockets

from woosh_chassis.protocol import Client


async def inspect(url, count, interval, timeout):
    times = []
    async with Client(url, timeout=timeout) as client:
        for index in range(count):
            started = time.monotonic()
            feedback = await client.feedback()
            now = time.monotonic()
            times.append(now)
            print(json.dumps({"sample": index + 1, "round_trip_s": round(now - started, 4),
                              "pose_speed": feedback}, ensure_ascii=False), flush=True)
            if index + 1 < count:
                await asyncio.sleep(interval)
    if len(times) > 1:
        print(json.dumps({"samples": len(times), "observed_poll_hz":
                          round((len(times) - 1) / (times[-1] - times[0]), 3)},
                         ensure_ascii=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("url", help="Robot chassis WebSocket address")
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=2.0)
    args = parser.parse_args()
    if (args.count < 1 or not math.isfinite(args.interval) or args.interval < 0
            or not math.isfinite(args.timeout) or args.timeout <= 0):
        parser.error("count and timeout must be positive, interval must be nonnegative")
    try:
        asyncio.run(inspect(args.url, args.count, args.interval, args.timeout))
    except (OSError, asyncio.TimeoutError, ValueError, TypeError, KeyError,
            websockets.exceptions.WebSocketException) as error:
        parser.exit(1, "Read PoseSpeed failed: %s\n" % error)


if __name__ == "__main__":
    main()