#!/usr/bin/env python3
"""Inject a fault into the Garage loopback link and measure braking from odometry."""
import argparse
import asyncio
import json
import math
import os
import signal
import xmlrpc.client
import time
from pathlib import Path

import rosgraph
import rospy
import websockets
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from woosh_chassis.protocol import TWIST


class Relay:
    def __init__(self, port):
        self.url = "ws://127.0.0.1:%d/" % port
        self.first = []
        self.motion = []
        self.nonzero = []
        self.fault = None
        self.trigger = None

    async def forward(self, client, _path):
        try:
            async with websockets.connect(self.url) as plant:
                first = True
                async for raw in client:
                    msg = json.loads(raw)
                    await plant.send(raw)
                    answer = await plant.recv()
                    if msg["type"] == TWIST:
                        v = msg["body"]
                        if first:
                            self.first.append([time.monotonic(), v])
                            first = False
                        if v["linear"] or v["angular"]:
                            self.nonzero.append(time.monotonic())
                        if abs(v["linear"]) > .04 and json.loads(answer)["ok"]:
                            self.motion.append(time.monotonic())
                            fault, self.fault = self.fault, None
                            if fault:
                                self.trigger = time.monotonic()
                                if fault == "disconnect":
                                    return
                                if fault == "timeout":
                                    await asyncio.sleep(1.25)
                                if fault == "malformed":
                                    answer = "[]"
                                if fault in ("wrong_sn", "negative_ack"):
                                    reply = json.loads(answer)
                                    if fault == "wrong_sn":
                                        reply["sn"] += 1
                                    else:
                                        reply["ok"] = False
                                    answer = json.dumps(reply)
                    await client.send(answer)
        except (OSError, websockets.exceptions.ConnectionClosed):
            pass


class Telemetry:
    def __init__(self, prefix):
        self.session = ""
        rospy.Subscriber(prefix + "/chassis/session", String, self.on_session, queue_size=2)
        self.samples = []
        self.team = []
        rospy.Subscriber(prefix + "/state_estimation", Odometry, self.observe, queue_size=10)
        if prefix:
            rospy.Subscriber("/team/status", String, self.decision, queue_size=10)
            self.peer = []
            rospy.Subscriber("/robot_2/state_estimation", Odometry,
                             lambda msg: self.peer.append(self.row(msg)), queue_size=10)

    def on_session(self, msg):
        self.session = msg.data

    @staticmethod
    def row(msg):
        p, v = msg.pose.pose.position, msg.twist.twist
        return time.monotonic(), p.x, p.y, v.linear.x, v.angular.z

    def observe(self, msg):
        self.samples.append(self.row(msg))

    def decision(self, msg):
        self.team.append((time.monotonic(), json.loads(msg.data)))


async def until(predicate, description, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(.04)
    raise RuntimeError("timeout " + description)


async def op(ws, action, **kwargs):
    await ws.send(json.dumps(dict(op=action, **kwargs)))
    result = json.loads(await asyncio.wait_for(ws.recv(), 8))
    if not result["ok"]:
        raise RuntimeError(action + ": " + str(result))
    return result


async def verify(ws, relay, data, kind, mode):
    start = time.monotonic()
    if mode == "manual":
        await op(ws, "acquire")
        for _ in range(50):
            await op(ws, "drive", forward=.25, turn=0)
            await asyncio.sleep(.08)
            if relay.motion and relay.motion[-1] > start and abs(data.samples[-1][3]) > .1:
                break
    else:
        await op(ws, "resume")
    await until(lambda: relay.motion and relay.motion[-1] > start and
                abs(data.samples[-1][3]) > .04, "actual motion")
    if data.team:
        await until(lambda: all(r["mode"] == "auto" and r["task"] is not None
                                for r in data.team[-1][1]["robots"].values()), "two-robot assignment")
    if kind == "input_silence":
        triggered = time.monotonic()
    else:
        relay.trigger = None
        relay.fault = kind
        await until(lambda: relay.trigger, kind)
        triggered = relay.trigger
    def stable():
        window = [s for s in data.samples if s[0] >= max(triggered, time.monotonic()-.65)]
        return (len(window) >= 4 and window[-1][0]-window[0][0] > .5 and
                all(abs(s[3]) < .02 and abs(s[4]) < .02 for s in window))
    await until(stable, "sustained zero odometry speed", 8)
    if kind != "input_silence":
        await until(lambda: any(t > triggered for t, _ in relay.first), "reconnect")
    await asyncio.sleep(.8)
    status = await op(ws, "status")
    assert status["mode"] == "standby", status
    rows = list(data.samples)
    initial = [s for s in rows if s[0] <= triggered][-1]
    after = [s for s in rows if s[0] > triggered]
    moving = [s[0] for s in after if abs(s[3]) >= .02 or abs(s[4]) >= .02]
    stop = next(s for s in after if s[0] > max(moving, default=triggered))
    drift = max(math.dist(stop[1:3], s[1:3]) for s in after if s[0] >= stop[0])
    reconnects = [v for t, v in relay.first if t > triggered]
    assert all(v == dict(linear=0, angular=0) for v in reconnects), reconnects
    if reconnects:
        reconnected = next(t for t, v in relay.first if t > triggered)
        assert not any(t >= reconnected for t in relay.nonzero), "Stale velocity after reconnect"
    delay = stop[0]-triggered
    assert delay < 1.5 and drift < .03, (delay, drift)
    row = dict(fault=kind, mode=mode, pre_speed_mps=initial[3],
               stop_wall_s=delay, braking_distance_m=math.dist(initial[1:3], stop[1:3]),
               hold_drift_m=drift, standby_odom_samples=len(after),
               reconnect_first_twists=reconnects)
    if data.team:
        def reassigned():
            return any(t > triggered and s["robots"]["robot_1"]["mode"] == "standby"
                       and s["robots"]["robot_1"]["task"] is None
                       and s["robots"]["robot_2"]["task"] is not None for t,s in data.team)
        await until(reassigned, "teammate has a task")
        def handoffs():
            released = set()
            transferred = []
            for stamp, state in list(data.team):
                if stamp <= triggered:
                    continue
                released.update(e["task"] for e in state["events"]
                                if e["robot"] == "robot_1" and e["change"] == "release")
                peer = state["robots"]["robot_2"]
                if peer["reason"] == "handoff" and peer["task"] in released:
                    transferred.append(peer["task"])
            return transferred
        await until(handoffs, "handoff of the same task")
        peer_start = next(s for s in data.peer if s[0] > triggered)
        await until(lambda: math.dist(peer_start[1:3], data.peer[-1][1:3]) > .25, "teammate motion")
        row.update(handoff_task=handoffs()[0], peer_displacement_m=math.dist(
            peer_start[1:3], data.peer[-1][1:3]))
    return row


async def command_gap(ws, relay, data):
    # Pause only the path follower. Keep the chassis and odometry active.
    start = time.monotonic()
    await op(ws, "resume")
    await until(lambda: relay.motion[-1] > start and abs(data.samples[-1][3]) > .1,
                "exploration before input loss")
    uri = rosgraph.Master("/garage_faults").lookupNode("/pathFollower")
    code, _, pid = xmlrpc.client.ServerProxy(uri).getPid("/garage_faults")
    assert code == 1
    initial = data.samples[-1]
    triggered = time.monotonic()
    os.kill(pid, signal.SIGSTOP)
    try:
        await until(lambda: data.samples[-1][0] > triggered and
                    max(abs(v) for v in data.samples[-1][3:]) < .02, "stop on stale velocity", 3)
        await asyncio.sleep(.65)
        after = [s for s in data.samples if s[0] > triggered]
        moving = [s[0] for s in after if max(abs(v) for v in s[3:]) >= .02]
        stopped = next(s for s in after if s[0] > max(moving, default=triggered))
        delay = stopped[0] - triggered
        drift = max(math.dist(stopped[1:3], s[1:3]) for s in after if s[0] >= stopped[0])
        assert delay < .85 and drift < .03 and after[-1][0]-stopped[0] >= .45
        return dict(fault="cmd_vel_gap", mode="auto", pre_speed_mps=initial[3],
                    stop_wall_s=delay, braking_distance_m=math.dist(initial[1:3], stopped[1:3]),
                    hold_drift_m=drift, connection_retained=not any(t > triggered for t,_ in relay.first))
    finally:
        try:
            await op(ws, "standby")
        finally:
            os.kill(pid, signal.SIGCONT)


async def run(args):
    dual = args.scene == "team"
    base, control = (8871, 8771) if dual else (8870, 8765)
    relay = Relay(base)
    data = Telemetry("/robot_1" if dual else "")
    cases = [("disconnect", "auto")] if dual else [
        ("input_silence", "manual"), ("disconnect", "manual"),
        ("timeout", "auto"), ("wrong_sn", "manual"), ("negative_ack", "auto"),
        ("malformed", "manual")]
    results = []
    async with websockets.serve(relay.forward, "127.0.0.1", 8970):
        await until(lambda: data.samples and data.session and relay.first and
                    (not dual or data.team and all(r.get("pose") for r in data.team[-1][1]["robots"].values())),
                    "simulator and loopback proxy ready", 100)
        async with websockets.connect("ws://127.0.0.1:%d/" % control) as ws:
            await op(ws, "standby")
            if dual:
                async with websockets.connect("ws://127.0.0.1:8772/") as peer_ws:
                    await op(peer_ws, "resume")
            for fault, mode in cases:
                row = await verify(ws, relay, data, fault, mode)
                results.append(row)
                args.output.write_text(json.dumps(results, indent=2) + "\n")
                print(json.dumps(row), flush=True)
            if not dual:
                gap = await command_gap(ws, relay, data)
                assert gap["connection_retained"], gap
                results.append(gap)
            start = time.monotonic()
            await op(ws, "resume")
            await until(lambda: relay.motion[-1] > start and abs(data.samples[-1][3]) > .04,
                        "motion after explicit resume")
            results[-1]["explicit_resume_mps"] = data.samples[-1][3]
            await op(ws, "standby")
            args.output.write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", choices=["single", "team"])
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output file exists")
    rospy.init_node("garage_faults")
    asyncio.run(run(args))
