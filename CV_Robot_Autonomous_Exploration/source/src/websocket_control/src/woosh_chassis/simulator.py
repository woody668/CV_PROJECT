"""Simulate velocity control and feedback only. The plant handles actuation, stopping and observation."""
import asyncio
import json
import time

import websockets

from .protocol import POSE, SUB, TWIST, ProtocolError, number


class Simulator:
    def __init__(self, plant, linear_limit, angular_limit, ttl=0.4):
        self.plant = plant
        self.limits = (linear_limit, angular_limit)
        self.ttl = ttl
        self.owner = None
        self.deadline = 0

    def stop(self):
        self.deadline = 0
        self.plant.stop()

    async def watchdog(self):
        while True:
            if self.deadline and time.monotonic() >= self.deadline:
                self.stop()
            await asyncio.sleep(0.02)

    async def push(self, ws):
        try:
            while True:
                body = self.plant.feedback()
                if body is not None:
                    await ws.send(json.dumps(dict(type=POSE, body=body), allow_nan=False))
                await asyncio.sleep(0.1)
        except websockets.exceptions.ConnectionClosed:
            pass

    async def handle(self, ws, path):
        subscription = None
        try:
            async for raw in ws:
                msg = json.loads(raw)
                if not isinstance(msg, dict):
                    raise ProtocolError("Expected JSON object")
                kind, sn, body = msg.get("type"), msg.get("sn"), msg.get("body")
                if kind == SUB:
                    if not isinstance(body, dict) or body.get("topics") != [POSE] or type(body.get("sub")) is not bool:
                        raise ProtocolError("Invalid subscription arguments")
                    if subscription:
                        subscription.cancel()
                        await asyncio.gather(subscription, return_exceptions=True)
                    subscription = asyncio.create_task(self.push(ws)) if body["sub"] else None
                    continue
                if type(sn) is not int:
                    raise ProtocolError("Missing integer sequence number")
                reply = dict(type=kind, sn=sn, ok=False)
                try:
                    if kind == POSE:
                        state = self.plant.feedback()
                        if state is None:
                            raise ProtocolError("Waiting for fresh odometry")
                        reply["body"] = state
                    elif kind == TWIST:
                        if self.owner is not None and self.owner is not ws:
                            raise ProtocolError("Velocity connection already active")
                        linear, angular = number(body["linear"]), number(body["angular"])
                        if abs(linear) > self.limits[0] or abs(angular) > self.limits[1]:
                            raise ProtocolError("Simulator speed limit exceeded")
                        if self.owner is None and (linear or angular):
                            raise ProtocolError("Send zero velocity first on a new connection")
                        self.owner = ws
                        self.deadline = time.monotonic() + self.ttl
                        await self.plant.execute(linear, angular)
                        reply["body"] = {}
                    else:
                        raise ProtocolError("Unsupported simulator operation")
                    reply["ok"] = True
                except (KeyError, TypeError, ValueError) as error:
                    if ws is self.owner:
                        self.stop()
                await ws.send(json.dumps(reply, allow_nan=False))
        except (ValueError, TypeError):
            await ws.close(code=1007, reason="invalid JSON message")
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            if ws is self.owner:
                self.stop()
                self.owner = None
            if subscription:
                subscription.cancel()
                await asyncio.gather(subscription, return_exceptions=True)
