#!/usr/bin/env python3
"""原地低速转一圈。显示的累计转角每次都从实机反馈计算。"""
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


def pose(body):
    p = body["pose"]
    return number(p["x"]), number(p["y"]), number(p["theta"])


def still(body):
    v, w = body["twist"]["linear"], body["twist"]["angular"]
    return abs(v) <= 0.02 and abs(w) <= 0.02


def check(info):
    if info["deviceState"]["hardware"] & (1024 | 256):
        raise RuntimeError("急停触发或伺服释放")
    if info["battery"]["chargeState"] != 1:
        raise RuntimeError("未确认脱离充电")
    hw = info["hardwareState"]
    if any([hw["esb"], hw["crash"], *hw["motor"]]):
        raise RuntimeError("急停、触边或电机状态异常")
    if info["state"] not in (1, 2) or info["taskProc"]["robotTaskId"] != "0":
        raise RuntimeError("底盘任务或状态已变化")


def angle_delta(previous, current):
    return math.atan2(math.sin(current-previous), math.cos(current-previous))


async def run(args):
    output = Path(args.output).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    cancel = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        loop.add_signal_handler(sig, cancel.set)
    with output.open("x", encoding="utf-8") as log:
        def write(event, **fields):
            log.write(json.dumps(dict(wall_time=time.time(), event=event, **fields),
                                 ensure_ascii=False) + "\n")
            log.flush()
        print("日志：", output)
        try:
            async with Client(args.url, timeout=0.8) as client:
                info = await client.request("woosh.robot.RobotInfo")
                check(info)
                samples = [await client.feedback() for _ in range(5)]
                first_x, first_y, first_yaw = pose(samples[0])
                for body in samples:
                    x, y, yaw = pose(body)
                    if not still(body) or math.hypot(x-first_x, y-first_y) > 0.025:
                        raise RuntimeError("启动前底盘仍在移动")
                    if abs(angle_delta(first_yaw, yaw)) > 0.035:
                        raise RuntimeError("启动前底盘姿态仍在变化")
                    write("preflight", pose_speed=body)
                write("status", robot_id=info["robotId"], state=info["state"],
                      mode=info["mode"], device_state=info["deviceState"],
                      hardware_state=info["hardwareState"])
                print("底盘状态正常，5 次反馈均静止。开始转向，角速度:",
                      args.speed, "rad/s", flush=True)
                direction = 1 if args.direction == "left" else -1
                target = direction * math.radians(args.degrees)
                travelled = 0.0
                last_yaw, started = first_yaw, time.monotonic()
                last_print = started
                try:
                    while travelled < abs(target):
                        if cancel.is_set():
                            raise RuntimeError("收到停止信号")
                        if time.monotonic() - started >= args.timeout:
                            raise RuntimeError("转向超时")
                        await client.twist(0, direction * args.speed)
                        body = await client.feedback()
                        x, y, yaw = pose(body)
                        increment = angle_delta(last_yaw, yaw)
                        last_yaw = yaw
                        travelled += increment * direction
                        v, w = body["twist"]["linear"], body["twist"]["angular"]
                        write("sample", elapsed_s=time.monotonic()-started,
                              accumulated_rad=travelled, pose_speed=body,
                              command_angular_radps=direction*args.speed)
                        if travelled - abs(target) > math.radians(12):
                            raise RuntimeError("转角反馈已明显越过目标")
                        if time.monotonic() - last_print >= 1:
                            print(f"转角 {math.degrees(travelled):.1f}° / {args.degrees:.0f}°；"
                                  f"线速度 {v:.3f} m/s；角速度反馈 {w:.3f} rad/s", flush=True)
                            last_print = time.monotonic()
                    write("target_reached", accumulated_rad=travelled)
                finally:
                    await client.twist(0, 0)
                    write("zero_ack")
                    quiet = 0
                    for _ in range(8):
                        body = await client.feedback()
                        write("stop_feedback", pose_speed=body)
                        quiet = quiet + 1 if still(body) else 0
                        if quiet == 3:
                            write("stopped", pose_speed=body)
                            break
                        await asyncio.sleep(0.1)
                    else:
                        raise RuntimeError("停车反馈未确认，请立即使用物理急停")
                print("转角目标完成，已确认连续三次静止反馈")
        except BaseException as exc:
            write("failed", reason=repr(exc))
            raise
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                loop.remove_signal_handler(sig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", required=True)
    parser.add_argument("--degrees", type=float, default=360)
    parser.add_argument("--speed", type=float, default=0.1)
    parser.add_argument("--direction", choices=("left", "right"), default="left")
    parser.add_argument("--timeout", type=float, default=75)
    parser.add_argument("--output", default=str(Path.home() / "robot_exploration_records" /
                        ("turn_360_" + str(time.time_ns()) + ".jsonl")))
    args = parser.parse_args()
    if not 0 < args.degrees <= 360 or not 0.02 <= args.speed <= 0.1 or not 1 <= args.timeout <= 75:
        parser.error("转角、角速度或时限超出首轮范围")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
