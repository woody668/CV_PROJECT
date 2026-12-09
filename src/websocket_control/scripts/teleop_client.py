#!/usr/bin/env python3
import argparse
import asyncio
import json
import math
import time

import websockets


async def request(socket, op, **fields):
    await socket.send(json.dumps(dict(op=op, **fields)))
    reply = json.loads(await asyncio.wait_for(socket.recv(), timeout=7))
    if not reply["ok"]:
        raise RuntimeError(reply["error"])
    return reply


async def keyboard(socket, level):
    import tkinter as tk
    from tkinter import font, ttk

    root = tk.Tk()
    if "Noto Sans CJK SC" in font.families(root):
        font.nametofont("TkDefaultFont").configure(family="Noto Sans CJK SC")
    root.title("Garage 遥控")
    panel = ttk.Frame(root, padding=14)
    panel.pack()
    label = tk.StringVar(value="正在接管")
    ttk.Label(panel, textvariable=label).pack()
    ttk.Label(panel, text="按住 W/S 前进或后退，A/D 左转或右转，松开停车").pack(pady=8)
    held = set()
    active = True
    op = "acquire"
    manual = False

    def select(action):
        nonlocal op
        held.clear()
        op = action

    def press(event):
        key = event.keysym.lower()
        if manual and key in ("w", "a", "s", "d"):
            held.add(key)

    def close():
        nonlocal active
        active = False
        held.clear()

    root.bind("<KeyPress>", press)
    root.bind("<KeyRelease>", lambda e: held.discard(e.keysym.lower()))
    root.bind("<FocusOut>", lambda _: held.clear())
    root.protocol("WM_DELETE_WINDOW", close)
    for title, action in (("手动接管", "acquire"), ("进入待机", "standby"), ("恢复探索", "resume")):
        ttk.Button(panel, text=title, command=lambda a=action: select(a)).pack(side="left", padx=3)

    # Pump Tk throughout ROS transitions so key releases and window close are received.
    async def pump():
        while active:
            root.update()
            await asyncio.sleep(0.015)

    ui = asyncio.create_task(pump())
    try:
        while active:
            if op:
                action, op = op, None
                manual = False
                label.set({"acquire": "等待停车", "standby": "进入待机", "resume": "等待探索目标"}[action])
                fields = {}
            elif manual:
                action = "drive"
                fields = {"forward": level * (("w" in held) - ("s" in held)),
                          "turn": level * (("a" in held) - ("d" in held))}
            else:
                action, fields = "status", {}
            try:
                reply = await request(socket, action, **fields)
            except RuntimeError as error:
                label.set(str(error))
                held.clear()
                manual = False
                await asyncio.sleep(0.25)
                continue
            manual = reply["owner"] and reply["mode"] == "manual"
            names = {"manual": "手动", "standby": "待机", "auto": "自主探索", "navigate": "目标导航"}
            label.set(names[reply["mode"]] + (" · 本窗口控制" if manual else ""))
            await asyncio.sleep(0.06)
    finally:
        active = False
        await ui
        root.destroy()


async def run(args):
    async with websockets.connect(args.url) as socket:
        if args.action == "takeover":
            await keyboard(socket, args.level)
            return
        if args.action in ("status", "standby", "resume"):
            print(json.dumps(await request(socket, args.action), ensure_ascii=False))
            return
        if args.action == "navigate":
            print(json.dumps(
                await request(socket, "navigate", x=args.x, y=args.y),
                ensure_ascii=False,
            ))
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
    parser.add_argument(
        "action",
        choices=[
            "status",
            "takeover",
            "standby",
            "resume",
            "navigate",
            "forward",
            "back",
            "left",
            "right",
        ],
    )
    parser.add_argument("--url", default="ws://127.0.0.1:8765")
    parser.add_argument("--seconds", type=float, default=1.0)
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--level", type=float, default=0.35)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not 0 < args.level <= 1:
        parser.error("持续时间必须为正且有限，摇杆幅度范围为 (0, 1]")
    if args.action == "navigate" and (
        args.x is None or args.y is None
        or not math.isfinite(args.x) or not math.isfinite(args.y)
    ):
        parser.error("navigate 操作需要有限的 --x 和 --y 坐标")
    try:
        asyncio.run(run(args))
    except (RuntimeError, OSError, asyncio.TimeoutError, websockets.exceptions.ConnectionClosed) as error:
        parser.exit(1, "遥控请求失败：" + str(error) + "\n")
    except KeyboardInterrupt:
        pass
