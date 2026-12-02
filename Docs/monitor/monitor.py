"""Local read-only OMX status, streaming and optional raw CSV recording."""
import argparse
import asyncio
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
from threading import Lock, Thread
import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from starlette.middleware.trustedhost import TrustedHostMiddleware
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import uvicorn


TOPICS = {"leader": "/leader/joint_states", "follower": "/joint_states"}
FIELDS = ("position", "velocity", "effort")
CSV_FIELDS = (
    "schema_version", "source", "joint", "stamp_sec", "stamp_nanosec",
    "received_utc_ns", "clock_type", "position", "velocity", "effort",
    "position_validity", "velocity_validity", "effort_validity",
)


def samples(source, msg, received_ns):
    if not msg.name or any(not name for name in msg.name) or len(set(msg.name)) != len(msg.name):
        return []
    rows = []
    for index, joint in enumerate(msg.name):
        row = {
            "schema_version": 1, "source": source, "joint": joint,
            "stamp_sec": msg.header.stamp.sec, "stamp_nanosec": msg.header.stamp.nanosec,
            "received_utc_ns": received_ns, "clock_type": "ros_header",
        }
        for field in FIELDS:
            values = getattr(msg, field)
            if not values:
                value, status = None, "missing"
            elif len(values) != len(msg.name):
                value, status = None, "invalid_length"
            elif not math.isfinite(values[index]):
                value, status = None, "nonfinite"
            else:
                value, status = values[index], "valid"
            row[field] = value
            row[f"{field}_validity"] = status
        rows.append(row)
    return rows


def open_recording(directory):
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    for sequence in range(1, 10000):
        path = directory / f"telemetry_{stamp}_{sequence:04d}.csv"
        try:
            return path.open("x", encoding="utf-8", newline="")
        except FileExistsError:
            continue
    raise RuntimeError("No available recording sequence")


class Monitor:
    def __init__(self, recording, stale_seconds):
        self.lock = Lock()
        self.stale_seconds = stale_seconds
        self.latest = {}
        self.recording = recording
        self.writer = csv.DictWriter(recording, CSV_FIELDS, lineterminator="\n") if recording else None
        self.recording_error = False
        self.invalid_messages = dict.fromkeys(TOPICS, 0)
        if self.writer:
            self.writer.writeheader()

    def receive(self, source, msg):
        received_at = time.monotonic()
        rows = samples(source, msg, time.time_ns())
        with self.lock:
            if not rows:
                self.invalid_messages[source] += 1
                return
            self.latest[source] = received_at, rows
            if self.writer:
                try:
                    self.writer.writerows(rows)
                except OSError:
                    self.recording_error = True
                    self.writer = None

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            sources = {}
            for source in TOPICS:
                latest = self.latest.get(source)
                age_ms = round((now - latest[0]) * 1000) if latest else None
                state = "waiting"
                if latest:
                    state = "receiving" if now - latest[0] < self.stale_seconds else "stale"
                sources[source] = {
                    "state": state, "age_ms": age_ms, "invalid_messages": self.invalid_messages[source],
                    "samples": latest[1] if latest else [],
                }
            return {
                "schema_version": 1, "sources": sources,
                "recording": self.writer is not None, "recording_error": self.recording_error,
            }


def create_app(monitor):
    app = FastAPI(openapi_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost"])

    @app.get("/")
    def page():
        return FileResponse(Path(__file__).with_name("index.html"))

    @app.get("/api/status")
    def status():
        snapshot = monitor.snapshot()
        for source in snapshot["sources"].values():
            del source["samples"]
        return snapshot

    @app.websocket("/ws/telemetry")
    async def telemetry(socket: WebSocket):
        origin = socket.headers.get("origin")
        host = socket.headers.get("host")
        if origin is not None and origin != f"http://{host}":
            await socket.close(code=1008)
            return
        await socket.accept()
        try:
            while True:
                await socket.send_json(monitor.snapshot())
                try:
                    message = await asyncio.wait_for(socket.receive(), timeout=0.15)
                except TimeoutError:
                    continue
                if message["type"] == "websocket.disconnect":
                    break
                await socket.close(code=1008)
                break
        except WebSocketDisconnect:
            pass

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--stale-seconds", type=float, default=1.0)
    parser.add_argument("--record-dir", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.stale_seconds) or args.stale_seconds <= 0:
        parser.error("--stale-seconds must be positive")
    recording = open_recording(args.record_dir) if args.record_dir else None
    try:
        monitor = Monitor(recording, args.stale_seconds)
        if recording:
            print(f"Recording: {recording.name}", flush=True)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("omx_read_only_monitor")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        for source, topic in TOPICS.items():
            node.create_subscription(JointState, topic, lambda msg, role=source: monitor.receive(role, msg),
                                     qos_profile_sensor_data)
        ros = Thread(target=executor.spin, name="OMX telemetry")
        ros.start()
        try:
            uvicorn.run(create_app(monitor), host="127.0.0.1", port=args.port, ws="websockets")
        finally:
            executor.shutdown()
            ros.join()
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        if recording:
            recording.close()


if __name__ == "__main__":
    main()
