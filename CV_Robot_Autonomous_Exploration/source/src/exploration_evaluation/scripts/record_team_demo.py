#!/usr/bin/env python3
"""Replay Garage measured poses and task targets from team snapshots."""
import argparse
import json
import time
from pathlib import Path

import math
import rospy
from PIL import Image, ImageDraw, ImageFont
from std_msgs.msg import String


def record(duration):
    frames = []
    def on_status(msg):
        state = json.loads(msg.data)
        if all(robot["pose"] for robot in state["robots"].values()):
            if not frames or state["stamp"] - frames[-1]["stamp"] >= 1.5:
                frames.append(state)

    rospy.Subscriber("/team/status", String, on_status, queue_size=5)
    deadline = time.monotonic()+240
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if frames and frames[-1]["stamp"] - frames[0]["stamp"] >= duration:
            break
        time.sleep(.2)
    return frames


def render(states, output):
    points = [r[key][:2] for state in states for r in state["robots"].values()
              for key in ("pose", "goal") if r.get(key)]
    xs, ys = zip(*points)
    left = math.floor(min(xs) / 5) * 5 - 2
    right = math.ceil(max(xs) / 5) * 5 + 2
    bottom = math.floor(min(ys) / 5) * 5 - 2
    top = math.ceil(max(ys) / 5) * 5 + 2
    scale = min(520 / (right - left), 380 / (top - bottom))

    def xy(point):
        return 48 + (point[0] - left) * scale, 45 + (top - point[1]) * scale

    size = (max(460, int((right - left) * scale) + 85), int((top - bottom) * scale) + 105)
    images = []
    trails = [[], []]
    font = ImageFont.truetype("DejaVuSans.ttf", 15)
    for state in states:
        image = Image.new("RGB", size, "white")
        draw = ImageDraw.Draw(image)
        draw.text((12, 10), "Garage   |   cooperative   |   %.1f s" %
                  (state["stamp"] - states[0]["stamp"]), font=font, fill="#17283a")
        for x in range(math.ceil(left / 5) * 5, right, 5):
            draw.line([xy((x, top)), xy((x, bottom))], fill="#d4dce0")
            px, py = xy((x, bottom))
            draw.text((px-5, py+2), str(x), fill="#364954")
        for y in range(math.ceil(bottom / 5) * 5, top, 5):
            draw.line([xy((left, y)), xy((right, y))], fill="#d4dce0")
            px, py = xy((left, y))
            draw.text((px-22, py-5), str(y), fill="#364954")
        for index, color in enumerate(("#0072a8", "#bc4423")):
            robot = state["robots"]["robot_%d" % (index + 1)]
            x, y = xy(robot["pose"])
            trail = trails[index]
            trail.append((x,y))
            if len(trail) > 1:
                draw.line(trail, fill=color, width=3)
            draw.ellipse((x-4, y-4, x+4, y+4), fill=color)
            if robot["goal"]:
                gx, gy = xy(robot["goal"])
                draw.rectangle((gx-4, gy-4, gx+4, gy+4), outline=color, width=2)
            draw.text((12 + index * 200, size[1]-28),
                      "Robot %d   Task %s" % (index+1,robot["task"]), font=font, fill=color)
        images.append(image)
    images[0].save(output / "garage-cooperative.gif", save_all=True, append_images=images[1:],
                   duration=240, loop=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--duration", type=float, default=50)
    parser.add_argument("--replay", type=Path, help="Render a trajectory replay from saved team states")
    args = parser.parse_args()
    if args.replay:
        states = json.loads(args.replay.read_text())
    else:
        rospy.init_node("m4_demo_recorder")
        states = record(args.duration)
        (args.output / "demo-status.json").write_text(json.dumps(states, ensure_ascii=False))
    if len(states) < 3:
        raise RuntimeError("Too few team snapshots")
    render(states, args.output)
