#!/usr/bin/env python3
"""Move approximately 2 m forward through WOOSH, with an explicit safety arm."""

import argparse
import asyncio
import json
import math
import time
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "websocket_control" / "src"))

from woosh_chassis.protocol import Client  # noqa: E402


def number(value):
    return value if isinstance(value, (int, float)) and math.isfinite(value) else None


def pose(body):
    p = body.get("pose", {})
    return number(p.get("x")), number(p.get("y")), number(p.get("theta"))


def mileage(body):
    value = number(body.get("mileage"))
    return value


def travelled(start, current):
    start_mileage, start_pose = start
    now_mileage, now_pose = current
    if start_mileage is not None and now_mileage is not None:
        delta = now_mileage - start_mileage
        if delta >= 0:
            return delta, "mileage"
    if all(v is not None for v in (*start_pose[:2], *now_pose[:2])):
        return math.hypot(now_pose[0] - start_pose[0], now_pose[1] - start_pose[1]), "pose_displacement"
    return 0.0, "unavailable"


async def run(args):
    if args.confirm != "MOVE_2M":
        raise RuntimeError("pass --confirm MOVE_2M only after the physical area and emergency stop are ready")

    log_path = Path(args.output)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open("w", encoding="utf-8")

    def write(event, **fields):
        row = {"wall_time": time.time(), "event": event, **fields}
        log.write(json.dumps(row, ensure_ascii=False) + "\n")
        log.flush()
        return row

    client = None
    try:
        async with Client(args.url, timeout=args.timeout) as client:
            before = await client.feedback()
            print("initial PoseSpeed:", json.dumps(before, ensure_ascii=False))
            write("preflight", pose_speed=before, url=args.url, speed_mps=args.speed, target_m=args.distance)
            await client.twist(0.0, 0.0)
            start = (mileage(before), pose(before))
            started = time.monotonic()
            last = 0.0
            while True:
                elapsed = time.monotonic() - started
                if elapsed > args.max_seconds:
                    raise RuntimeError("movement timeout; zero command will be sent")
                await client.twist(args.speed, 0.0)
                body = await client.feedback()
                distance, source = travelled(start, (mileage(body), pose(body)))
                write("sample", elapsed_s=elapsed, distance_m=distance, distance_source=source,
                      command_linear_mps=args.speed, command_angular_radps=0.0, pose_speed=body)
                if distance >= args.distance:
                    break
                if elapsed - last >= 1.0:
                    print(f"elapsed={elapsed:.1f}s distance={distance:.3f}m source={source}", flush=True)
                    last = elapsed
                await asyncio.sleep(args.interval)
            await client.twist(0.0, 0.0)
            after = await client.feedback()
            write("stopped", pose_speed=after)
            print("stopped; final PoseSpeed:", json.dumps(after, ensure_ascii=False))
    except (KeyboardInterrupt, asyncio.CancelledError):
        write("interrupted")
        raise
    finally:
        if client is not None and getattr(client, "socket", None) is not None:
            try:
                await client.twist(0.0, 0.0)
                write("finally_zero")
            except Exception as error:
                write("finally_zero_failed", error=str(error))
        log.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="for example ws://192.168.137.80:5480/")
    parser.add_argument("--distance", type=float, default=2.0)
    parser.add_argument("--speed", type=float, default=0.05)
    parser.add_argument("--max-seconds", type=float, default=60.0)
    parser.add_argument("--interval", type=float, default=0.1)
    parser.add_argument("--output", default="move_2m_test.jsonl")
    parser.add_argument("--confirm", default="", help="must be MOVE_2M to arm the motion")
    args = parser.parse_args()
    if not (0 < args.distance <= 2.0 and 0 < args.speed <= 0.1 and args.max_seconds > 0 and args.interval > 0):
        parser.error("distance <= 2 m, speed <= 0.1 m/s, and positive timing values are required")
    try:
        asyncio.run(run(args))
    except Exception as error:
        parser.exit(1, "2 m test failed: " + str(error) + "\n")


if __name__ == "__main__":
    main()
