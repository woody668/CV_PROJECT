#!/usr/bin/env python3
import asyncio
import json
import unittest

import websockets

from woosh_chassis.protocol import Client, ProtocolError
from woosh_chassis.simulator import Simulator


class Plant:
    def __init__(self):
        self.speed = (0, 0)

    def stop(self):
        self.speed = (0, 0)

    async def execute(self, linear, angular):
        self.speed = (linear, angular)

    def feedback(self):
        return dict(pose=dict(x=0, y=0, theta=0),
                    twist=dict(zip(("linear", "angular"), self.speed)))


class TestProtocol(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        # Match the node event loop. Debug mode reads stack frames from WSL mounts for each
        # operation and can exhaust the 80 ms handshake timeout.
        asyncio.get_running_loop().set_debug(False)
        self.plant = Plant()
        self.sim = Simulator(self.plant, 2, 1.57, ttl=0.1)
        self.watchdog = asyncio.create_task(self.sim.watchdog())
        self.server = await websockets.serve(self.sim.handle, "127.0.0.1", 0)
        self.url = "ws://127.0.0.1:%d/" % self.server.sockets[0].getsockname()[1]

    async def asyncTearDown(self):
        self.server.close()
        await self.server.wait_closed()
        self.watchdog.cancel()
        await asyncio.gather(self.watchdog, return_exceptions=True)

    async def test_motion_feedback_owner_watchdog_disconnect(self):
        async with Client(self.url) as c:
            await c.twist(0, 0)
            await c.twist(0.5, -0.2)
            states = await asyncio.gather(c.feedback(), c.feedback())
            self.assertTrue(all(s["twist"]["linear"] == 0.5 for s in states))
            sub = c.poses()
            self.assertEqual((await sub.__anext__())["twist"]["angular"], -0.2)
            await sub.aclose()
            async with Client(self.url) as peer:
                with self.assertRaises(ProtocolError):
                    await peer.twist(0, 0)
            await asyncio.sleep(0.15)
            self.assertEqual(self.plant.speed, (0, 0))
            await c.twist(0.3, 0)
        await asyncio.sleep(0.03)
        self.assertEqual(self.plant.speed, (0, 0))
        async with Client(self.url) as fresh:
            with self.assertRaises(ProtocolError):
                await fresh.twist(0.3, 0)

    async def test_timeout_malformed_negative_and_wrong_serial(self):
        responses = iter(["late", "invalid", "negative", "wrong", "good"])
        serials = []

        async def fault(ws, path):
            action = next(responses)
            msg = json.loads(await ws.recv())
            serials.append(msg["sn"])
            if action == "late":
                await asyncio.sleep(0.15)
            frame = dict(sn=msg["sn"] + (action == "wrong"), ok=action != "negative", body={})
            try:
                await ws.send("[]" if action == "invalid" else json.dumps(frame))
            except websockets.exceptions.ConnectionClosed:
                pass

        async with websockets.serve(fault, "127.0.0.1", 0) as server:
            client = Client("ws://127.0.0.1:%d" % server.sockets[0].getsockname()[1], 0.08)
            for error in [asyncio.TimeoutError, ProtocolError, ProtocolError, ProtocolError]:
                async with client:
                    with self.assertRaises(error):
                        await client.twist(0, 0)
                    self.assertTrue(client.socket.closed)
            async with client:
                await client.twist(0, 0)
            self.assertEqual(len(set(serials)), 5)


if __name__ == "__main__":
    unittest.main()
