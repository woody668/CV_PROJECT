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
    root.title("Garage Remote control")
    panel = ttk.Frame(root, padding=14)
    panel.pack()
    label = tk.StringVar(value="Taking over")
    ttk.Label(panel, textvariable=label).pack()
    ttk.Label(panel, text="Hold W/S to move forward or backward, A/D to turn. Release to stop").pack(pady=8)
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
    for title, action in (("Take over", "acquire"), ("Standby", "standby"), ("Resume exploration", "resume")):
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
                label.set({"acquire": "Waiting for stop", "standby": "Standby", "resume": "Waiting for a goal"}[action])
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
            names = {"manual": "Manual", "standby": "Standby", "auto": "Exploration", "navigate": "Navigation"}
            label.set(names[reply["mode"]] + (" · Controlling" if manual else ""))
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
    parser = argparse.ArgumentParser(description="Use WebSocket for status or timed teleoperation")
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
        parser.error("Duration must be finite and positive. Joystick range:  (0, 1]")
    if args.action == "navigate" and (
        args.x is None or args.y is None
        or not math.isfinite(args.x) or not math.isfinite(args.y)
    ):
        parser.error("navigate requires finite --x and --y coordinates")
    try:
        asyncio.run(run(args))
    except (RuntimeError, OSError, asyncio.TimeoutError, websockets.exceptions.ConnectionClosed) as error:
        parser.exit(1, "Remote command failed: " + str(error) + "\n")
    except KeyboardInterrupt:
        pass
