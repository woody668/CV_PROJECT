"""模拟端只实现速度控制及其反馈。plant 提供执行、停车和观测。"""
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
                    raise ProtocolError("需要 JSON 对象")
                kind, sn, body = msg.get("type"), msg.get("sn"), msg.get("body")
                if kind == SUB:
                    if not isinstance(body, dict) or body.get("topics") != [POSE] or type(body.get("sub")) is not bool:
                        raise ProtocolError("订阅参数无效")
                    if subscription:
                        subscription.cancel()
                        await asyncio.gather(subscription, return_exceptions=True)
                    subscription = asyncio.create_task(self.push(ws)) if body["sub"] else None
                    continue
                if type(sn) is not int:
                    raise ProtocolError("缺少整数序号")
                reply = dict(type=kind, sn=sn, ok=False)
                try:
                    if kind == POSE:
                        state = self.plant.feedback()
                        if state is None:
                            raise ProtocolError("等待新鲜里程计")
                        reply["body"] = state
                    elif kind == TWIST:
                        if self.owner is not None and self.owner is not ws:
                            raise ProtocolError("底盘已有速度连接")
                        linear, angular = number(body["linear"]), number(body["angular"])
                        if abs(linear) > self.limits[0] or abs(angular) > self.limits[1]:
                            raise ProtocolError("超过仿真限速")
                        if self.owner is None and (linear or angular):
                            raise ProtocolError("新连接须先发零速")
                        self.owner = ws
                        self.deadline = time.monotonic() + self.ttl
                        await self.plant.execute(linear, angular)
                        reply["body"] = {}
                    else:
                        raise ProtocolError("模拟端未实现此接口")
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
