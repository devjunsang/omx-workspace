"""Local WebSocket control for an isolated ROS 2 Mock session."""
import asyncio
from contextlib import asynccontextmanager
import json
import math
from pathlib import Path
from threading import Thread
import time
from uuid import uuid4

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from starlette.middleware.trustedhost import TrustedHostMiddleware
import uvicorn

from mock_motion import JOINTS, MotionError, MotionUncertain, MockMotion

LEASE_S = 2.5
PLAN_S = 12.0


class ControlManager:
    def __init__(self, motion):
        self.motion = motion
        self.owner = None
        self.deadline = 0
        self.state = "idle"
        self.notice = "Acquire control to plan"
        self.task = None
        self.stop = asyncio.Event()
        self.plan = None
        self.plan_deadline = 0
        self.fault = False

    def snapshot(self, client):
        positions, stable = self.motion.snapshot()
        return {
            "state": self.state, "notice": self.notice, "owns_control": self.owner == client,
            "owner_present": self.owner is not None, "joint_names": JOINTS,
            "positions_rad": positions, "stationary": stable, "fault": self.fault,
        }

    def active(self):
        return self.task is not None and not self.task.done()

    def interrupt(self, reason):
        self.owner = None
        self.plan = None
        self.stop.set()
        self.state = "stopping" if self.active() else "stopped"
        self.notice = reason

    def tick(self):
        if self.owner is not None and time.monotonic() >= self.deadline:
            self.interrupt("Control lease expired")
        elif self.owner is not None and self.motion.snapshot()[0] is None:
            self.interrupt("Joint feedback became stale")
        elif self.plan is not None and time.monotonic() >= self.plan_deadline:
            self.plan = None
            self.state = "idle"
            self.notice = "Plan expired"

    def disconnect(self, client):
        if self.owner == client:
            self.interrupt("The controlling browser disconnected")

    def command(self, client, message):
        self.tick()
        action = message.get("action")
        if action == "reset":
            if self.fault or self.active() or self.owner is not None or not self.motion.snapshot()[1]:
                raise MotionError("Reset requires no owner, no pending operation, and fresh stationary feedback")
            if self.state != "stopped":
                raise MotionError("Reset is only available after a stop")
            self.state, self.notice = "idle", "Reset acknowledged; acquire control to resume"
            return
        if action == "acquire":
            if self.owner is not None or self.state != "idle" or not self.motion.snapshot()[1]:
                raise MotionError("Control is busy, stopped, or waiting for fresh stationary feedback")
            self.owner = client
            self.deadline = time.monotonic() + LEASE_S
            self.notice = "Control acquired"
            return
        if self.owner != client:
            raise MotionError("This connection does not own control")
        if action == "heartbeat":
            self.deadline = time.monotonic() + LEASE_S
        elif action == "stop":
            self.interrupt("Software stop requested")
        elif action == "plan":
            if self.active():
                raise MotionError("An operation is already running")
            target = message.get("positions_rad")
            if (not isinstance(target, list) or len(target) != len(JOINTS) or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in target)):
                raise MotionError("Expected five finite joint positions in radians")
            self.plan = None
            self.start_operation("planning", lambda stop: self.motion.plan(target, stop))
        elif action == "execute":
            if self.active() or self.plan is None:
                raise MotionError("A fresh plan is required")
            plan, self.plan = self.plan, None
            self.start_operation("executing", lambda stop: self.motion.execute(plan, stop))
        else:
            raise MotionError("Unknown command")

    def start_operation(self, state, run):
        self.stop = asyncio.Event()
        self.state, self.notice = state, state.capitalize()
        self.task = asyncio.create_task(self.run(state, run, self.stop))

    async def run(self, state, run, stop):
        try:
            outcome = await run(stop)
            if stop.is_set() or outcome == "stopped":
                self.state = "stopped"
            elif state == "planning":
                self.plan, self.plan_deadline = outcome, time.monotonic() + PLAN_S
                self.state, self.notice = "planned", "Plan is ready"
            else:
                self.state, self.notice = "idle", "Execution completed"
        except MotionUncertain as error:
            self.owner, self.plan, self.fault = None, None, True
            self.state, self.notice = "fault", str(error)
        except (MotionError, TimeoutError) as error:
            if stop.is_set():
                self.state = "stopped"
            else:
                self.state, self.notice = "idle", str(error)
        except Exception:
            self.owner, self.plan, self.fault = None, None, True
            self.state, self.notice = "fault", "Unexpected control error; restart the Mock session"


async def watchdog(manager):
    while True:
        manager.tick()
        await asyncio.sleep(0.05)


def make_app(manager):
    @asynccontextmanager
    async def lifespan(_app):
        task = asyncio.create_task(watchdog(manager))
        try:
            yield
        finally:
            manager.interrupt("Mock server shutting down")
            if manager.active():
                await manager.task
            task.cancel()

    app = FastAPI(openapi_url=None, lifespan=lifespan)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost"])

    @app.get("/")
    def page():
        return FileResponse(Path(__file__).with_name("index.html"))

    @app.websocket("/ws/mock-control")
    async def control(socket: WebSocket):
        if socket.headers.get("origin") != f"http://{socket.headers.get('host')}":
            await socket.close(code=1008)
            return
        client = uuid4().hex
        await socket.accept()
        problem = None
        try:
            while True:
                await socket.send_json({**manager.snapshot(client), "error": problem})
                problem = None
                try:
                    raw = await asyncio.wait_for(socket.receive_text(), timeout=0.15)
                except TimeoutError:
                    continue
                try:
                    message = json.loads(raw)
                    if not isinstance(message, dict):
                        raise MotionError("Expected a command object")
                    manager.command(client, message)
                except (json.JSONDecodeError, MotionError, OverflowError) as error:
                    problem = str(error)
        except WebSocketDisconnect:
            pass
        finally:
            manager.disconnect(client)

    return app


def main():
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("omx_mock_control_manager")
    executor = SingleThreadedExecutor()
    thread = None
    try:
        manager = ControlManager(MockMotion(node))
        executor.add_node(node)
        thread = Thread(target=executor.spin, name="Mock ROS executor")
        thread.start()
        uvicorn.run(make_app(manager), host="127.0.0.1", port=8767, ws="websockets",
                    ws_max_size=2048, timeout_graceful_shutdown=8, access_log=False)
    finally:
        executor.shutdown()
        if thread is not None:
            thread.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
