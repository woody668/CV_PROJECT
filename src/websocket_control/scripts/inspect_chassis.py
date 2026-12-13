#!/usr/bin/env python3
"""只查询底盘 PoseSpeed，不发送速度控制请求。"""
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
    parser.add_argument("url", help="机器人底盘 WebSocket 地址")
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=2.0)
    args = parser.parse_args()
    if (args.count < 1 or not math.isfinite(args.interval) or args.interval < 0
            or not math.isfinite(args.timeout) or args.timeout <= 0):
        parser.error("count 和 timeout 必须大于零，interval 必须大于等于零")
    try:
        asyncio.run(inspect(args.url, args.count, args.interval, args.timeout))
    except (OSError, asyncio.TimeoutError, ValueError, TypeError, KeyError,
            websockets.exceptions.WebSocketException) as error:
        parser.exit(1, "读取 PoseSpeed 失败：%s\n" % error)


if __name__ == "__main__":
    main()