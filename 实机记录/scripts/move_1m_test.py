#!/usr/bin/env python3
"""单次低速直行，最大目标 1 米。只读检查通过并显式确认后，才允许在同一连接内发速度。"""
import argparse
import asyncio
import json
import math
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/websocket_control/src"))
from woosh_chassis.protocol import Client, number


def velocity(body):
    twist = body.get("twist")
    if not twist:
        raise ValueError("PoseSpeed 缺少速度")
    return number(twist["linear"]), number(twist["angular"])


def still(body):
    v, w = velocity(body)
    return abs(v) <= 0.02 and abs(w) <= 0.02


def displacement(first, current):
    # Use position displacement because mileage is integer-valued.
    if (current.get("mapId"), current.get("robotId")) != (first.get("mapId"), first.get("robotId")):
        raise ValueError("地图或底盘标识改变")
    a, b = first["pose"], current["pose"]
    dx, dy = number(b["x"]) - number(a["x"]), number(b["y"]) - number(a["y"])
    yaw = number(a["theta"])
    c, s = math.cos(yaw), math.sin(yaw)
    delta = number(b["theta"]) - yaw
    return math.hypot(dx, dy), -dx*s + dy*c, math.atan2(math.sin(delta), math.cos(delta))


def check_state(info):
    if info["deviceState"]["hardware"] & (1024 | 256):
        raise RuntimeError("急停触发或伺服释放")
    if info["battery"]["chargeState"] != 1:
        raise RuntimeError("未确认脱离充电")
    hw = info["hardwareState"]
    if any([hw["esb"], hw["crash"], *hw["motor"]]):
        raise RuntimeError("急停、触边或电机状态异常")
    if info["state"] not in (1, 2) or str(info["taskProc"]["robotTaskId"]) != "0":
        raise RuntimeError("底盘任务或状态已变化，请复核")


async def preflight(client, write):
    info = await client.request("woosh.robot.RobotInfo")
    write("status", **{k: info[k] for k in ("robotId", "state", "mode", "hardwareState", "deviceState")})
    check_state(info)
    print("Mode ctrl/work:", info["mode"], "state:", info["state"],
          "hardware:", info["deviceState"], flush=True)
    first = None
    for i in range(5):
        body = await client.feedback()
        write("preflight", pose_speed=body)
        first = first or body
        distance, _, _ = displacement(first, body)
        if not still(body) or distance > 0.025:
            raise RuntimeError("启动前速度或位姿不稳定")
        if i < 4:
            await asyncio.sleep(0.15)
    return body


async def stop(client, write):
    # 先请求零速，再检查连续三次静止反馈；断链时不自动重连。
    await client.twist(0.0, 0.0)
    write("zero_ack")
    count = 0
    for _ in range(8):
        body = await client.feedback()
        write("stop_feedback", pose_speed=body)
        count = count + 1 if still(body) else 0
        if count == 3:
            write("stopped", pose_speed=body)
            return
        await asyncio.sleep(0.1)
    raise RuntimeError("零速后仍未确认停车")


async def drive(client, args, first, write, cancel):
    if cancel.is_set():
        raise RuntimeError("收到停止信号")
    await client.twist(0.0, 0.0)
    started = time.monotonic()
    # 给加速留少量时间；即使位姿冻结也不持续推车。
    limit = min(args.max_seconds, args.distance / args.speed + 2)
    last = 0.0
    while True:
        if cancel.is_set():
            raise RuntimeError("收到停止信号")
        if time.monotonic() - started >= limit:
            raise RuntimeError("直行超时")
        await client.twist(args.speed, 0.0)
        if cancel.is_set():
            raise RuntimeError("收到停止信号")
        body = await client.feedback()
        elapsed = time.monotonic() - started
        distance, side, yaw = displacement(first, body)
        v, w = velocity(body)
        write("sample", elapsed_s=elapsed, distance_m=distance, lateral_m=side, yaw_rad=yaw,
              command_linear_mps=args.speed, command_angular_radps=0.0, pose_speed=body)
        if distance >= args.distance:
            return
        if elapsed - last >= 1:
            print(f"{elapsed:.1f} s，位移 {distance:.3f} m，横向分量 {side:.3f} m，"
                  f"线速度 {v:.3f} m/s，角速度 {w:.3f} rad/s", flush=True)
            last = elapsed
        try:
            await asyncio.wait_for(cancel.wait(), args.interval)
        except asyncio.TimeoutError:
            pass


async def run(args):
    if not args.read_only and args.confirm != "MOVE_1M":
        raise ValueError("运动须确认 MOVE_1M")
    path = Path(args.output).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as log:
        def write(event, **fields):
            log.write(json.dumps(dict(wall_time=time.time(), event=event, **fields), ensure_ascii=False) + "\n")
            log.flush()

        print("日志：", path, flush=True)
        write("config", **vars(args))
        loop = asyncio.get_running_loop()
        cancel = asyncio.Event()
        signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        for sig in signals:
            loop.add_signal_handler(sig, cancel.set)
        try:
            async with Client(args.url, timeout=args.timeout) as client:
                first = await preflight(client, write)
                if cancel.is_set():
                    raise RuntimeError("预检已取消")
                if args.read_only:
                    print("只读检查通过，未发送速度指令")
                    return
                try:
                    await drive(client, args, first, write, cancel)
                finally:
                    try:
                        await stop(client, write)
                    except BaseException as exc:
                        print("停车未确认，请现场立即使用物理急停！", file=sys.stderr, flush=True)
                        write("stop_unconfirmed", reason=str(exc))
                        raise
                print("达到目标，已收到连续三次静止反馈")
        except BaseException as exc:
            write("interrupted", reason=repr(exc))
            raise
        finally:
            for sig in signals:
                loop.remove_signal_handler(sig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--distance", type=float, default=1.0)
    parser.add_argument("--speed", type=float, default=0.05)
    parser.add_argument("--max-seconds", type=float, default=22.0)
    parser.add_argument("--interval", type=float, default=0.1)
    parser.add_argument("--timeout", type=float, default=0.8)
    parser.add_argument("--output", default=str(Path.home() / "robot_exploration_records" /
                        ("move_1m_" + str(time.time_ns()) + ".jsonl")))
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--read-only", action="store_true")
    mode.add_argument("--confirm", choices=["MOVE_1M"])
    args = parser.parse_args()
    if not (0 < args.distance <= 1.0 and 0 < args.speed <= 0.05 and 0 < args.max_seconds <= 22
            and 0 < args.interval <= 0.2 and 0 < args.timeout <= 0.8):
        parser.error("直行参数超出范围")
    try:
        asyncio.run(run(args))
    except (Exception, asyncio.CancelledError) as error:
        parser.exit(1, "直行检查或任务中止：" + repr(error) + "\n")


if __name__ == "__main__":
    main()
