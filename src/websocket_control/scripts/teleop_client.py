#!/usr/bin/env python3
import argparse
import asyncio
import json
import math
import time

import websockets


async def request(socket, op, **fields):
    await socket.send(json.dumps(dict(op=op, **fields)))
    reply = json.loads(await asyncio.wait_for(socket.recv(), timeout=2))
    if not reply["ok"]:
        raise RuntimeError(reply["error"])
    return reply


async def run(args):
    async with websockets.connect(args.url) as socket:
        if args.action == "status":
            print(json.dumps(await request(socket, "status"), ensure_ascii=False))
            return
        forward, turn = {
            "forward": (1, 0), "back": (-1, 0), "left": (0, 1), "right": (0, -1)
        }[args.action]
        await request(socket, "acquire")
        end = time.monotonic() + args.seconds
        try:
            while time.monotonic() < end:
                reply = await request(socket, "drive", forward=forward*args.level, turn=turn*args.level)
                print(json.dumps(reply["odom"]), flush=True)
                await asyncio.sleep(min(0.1, max(0, end-time.monotonic())))
        finally:
            await request(socket, "stop")
            await request(socket, "release")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="通过 WebSocket 查看状态或进行限时遥控")
    parser.add_argument("action", choices=["status", "forward", "back", "left", "right"])
    parser.add_argument("--url", default="ws://127.0.0.1:8765")
    parser.add_argument("--seconds", type=float, default=1.0)
    parser.add_argument("--level", type=float, default=0.35)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not 0 < args.level <= 1:
        parser.error("持续时间必须为正且有限，摇杆幅度范围为 (0, 1]")
    try:
        asyncio.run(run(args))
    except (RuntimeError, OSError, asyncio.TimeoutError, websockets.exceptions.ConnectionClosed) as error:
        parser.exit(1, "遥控请求失败：" + str(error) + "\n")
    except KeyboardInterrupt:
        pass
