"""Project Woosh requests, responses and dedicated subscriptions."""
import asyncio
import itertools
import json
import math

import websockets

TWIST = "woosh.robot.Twist"
POSE = "woosh.robot.PoseSpeed"
SUB = "woosh.Subscription"


class ProtocolError(ValueError):
    pass


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ProtocolError("Invalid speed or pose field")
    return value


def pose_speed(body):
    for key in ("x", "y", "theta"):
        number(body["pose"][key])
    if body.get("twist") is not None:
        for key in ("linear", "angular"):
            number(body["twist"][key])
    return body


class Client:
    def __init__(self, url, timeout=0.8):
        self.url = url
        self.timeout = timeout
        self.serial = itertools.count(1)
        self.lock = asyncio.Lock()
        self.socket = None

    async def __aenter__(self):
        self.socket = await asyncio.wait_for(
            websockets.connect(self.url, close_timeout=0.25), self.timeout)
        return self

    async def __aexit__(self, *_):
        await self.socket.close()

    async def request(self, kind, body=None):
        # Allow one pending request per connection. Close on timeout to isolate late replies.
        async with self.lock:
            sn = next(self.serial)
            frame = dict(type=kind, sn=sn)
            if body is not None:
                frame["body"] = body

            async def exchange():
                await self.socket.send(json.dumps(frame, allow_nan=False))
                reply = json.loads(await self.socket.recv())
                if (not isinstance(reply, dict) or type(reply.get("sn")) is not int
                        or reply["sn"] != sn or reply.get("ok") is not True
                        or reply.get("type", kind) != kind):
                    raise ProtocolError("Mismatched or failed chassis response: " + str(reply)[:180])
                return reply.get("body")

            try:
                return await asyncio.wait_for(exchange(), self.timeout)
            except (Exception, asyncio.CancelledError):
                await self.socket.close()
                raise

    async def twist(self, linear, angular):
        return await self.request(TWIST, dict(linear=number(linear), angular=number(angular)))

    async def feedback(self):
        return pose_speed(await self.request(POSE))

    async def poses(self):
        """Use a dedicated connection per subscription. Closing the generator releases it."""
        ws = await asyncio.wait_for(websockets.connect(self.url, close_timeout=0.25), self.timeout)
        try:
            await ws.send(json.dumps(dict(type=SUB, body=dict(sub=True, topics=[POSE]))))
            while True:
                reply = json.loads(await asyncio.wait_for(ws.recv(), self.timeout))
                if reply.get("type") == POSE:
                    yield pose_speed(reply["body"])
        finally:
            await ws.close()
