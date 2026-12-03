"""Local read-only OMX status, streaming and optional raw CSV recording."""
import argparse
import asyncio
import csv
from datetime import datetime, timezone
import math
import os
from pathlib import Path
from threading import Lock, Thread
import time

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from starlette.middleware.trustedhost import TrustedHostMiddleware
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from moveit_msgs.srv import QueryPlannerInterfaces
from sensor_msgs.msg import JointState
import uvicorn

from cameras import Cameras, VIEWS
from telemetry_schema import CSV_FIELDS, FIELDS


MOVEIT_SERVICE = "/query_planner_interface"
MOVEIT_TIMEOUT = 2.0
TOPICS = {"leader": "/leader/joint_states", "follower": "/joint_states"}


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
    def __init__(self, recording, stale_seconds, mode):
        self.lock = Lock()
        self.stale_seconds = stale_seconds
        self.latest = {}
        self.mode = mode
        self.moveit_response = None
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

    def receive_moveit(self, response):
        with self.lock:
            self.moveit_response = time.monotonic(), sorted(
                {item.name for item in response.planner_interfaces if item.name}
            )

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
            moveit = {"state": "waiting", "service": MOVEIT_SERVICE, "age_ms": None, "planners": []}
            if self.moveit_response is not None:
                response_time, planners = self.moveit_response
                age = now - response_time
                moveit.update(state="ready" if age <= 2 * MOVEIT_TIMEOUT else "stale",
                              age_ms=round(age * 1000), planners=planners)
            return {
                "schema_version": 1, "sources": sources, "mode": self.mode, "moveit": moveit,
                "recording": self.writer is not None, "recording_error": self.recording_error,
            }


class MoveItHealth:
    """Request the installed planning interface without planning or commanding motion."""

    def __init__(self, node, monitor):
        self.client = node.create_client(QueryPlannerInterfaces, MOVEIT_SERVICE)
        self.monitor = monitor
        self.pending = None
        self.sent_at = 0.0
        self.timer = node.create_timer(1.0, self.poll)

    def poll(self):
        now = time.monotonic()
        if self.pending is not None:
            if self.pending.done():
                if not self.pending.cancelled() and self.pending.exception() is None:
                    self.monitor.receive_moveit(self.pending.result())
            elif now - self.sent_at <= MOVEIT_TIMEOUT:
                return
            else:
                self.client.remove_pending_request(self.pending)
            self.pending = None
        if self.client.service_is_ready():
            self.pending = self.client.call_async(QueryPlannerInterfaces.Request())
            self.sent_at = now


def create_app(monitor, cameras):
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

    @app.get("/api/cameras/{view}")
    def camera(view: str):
        headers = {"Cache-Control": "no-store", "Cross-Origin-Resource-Policy": "same-origin"}
        if view not in VIEWS:
            return Response(status_code=404, headers=headers)
        frame = cameras.frame(view)
        if frame is None:
            return Response(status_code=503, headers=headers)
        return Response(frame, media_type="image/jpeg", headers=headers)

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
    parser.add_argument("--report-dir", type=Path)
    parser.add_argument("--mock-cameras", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.stale_seconds) or args.stale_seconds <= 0:
        parser.error("--stale-seconds must be positive")
    if args.report_dir is not None:
        if args.record_dir is None:
            parser.error("--report-dir requires --record-dir")
        try:
            from report import export_report
        except ImportError:
            parser.error("Install requirements-report.txt to enable Excel reports")
    mock_domain = os.environ.get("OMX_MONITOR_MOCK") == "1" and os.environ.get("ROS_DOMAIN_ID") in {"176", "178"}
    if args.mock_cameras and not mock_domain:
        parser.error("--mock-cameras is available through the isolated Mock launcher")
    try:
        cameras = Cameras(args.mock_cameras, os.environ.get("OMX_CAMERAS", ""))
    except (ValueError, ImportError) as error:
        parser.error(str(error))
    recording = open_recording(args.record_dir) if args.record_dir else None
    try:
        monitor = Monitor(recording, args.stale_seconds, "mock" if mock_domain else "live")
        if recording:
            print(f"Recording: {recording.name}", flush=True)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("omx_read_only_monitor")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        moveit = MoveItHealth(node, monitor)
        for source, topic in TOPICS.items():
            node.create_subscription(JointState, topic, lambda msg, role=source: monitor.receive(role, msg),
                                     qos_profile_sensor_data)
        ros = Thread(target=executor.spin, name="OMX telemetry")
        ros.start()
        try:
            cameras.start()
            uvicorn.run(
                create_app(monitor, cameras), host="127.0.0.1",
                port=args.port, ws="websockets", access_log=False,
            )
        finally:
            cameras.close()
            executor.shutdown()
            ros.join()
            node.destroy_timer(moveit.timer)
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        if recording:
            recording.close()
    if args.report_dir is not None:
        if monitor.recording_error:
            raise SystemExit("CSV writing failed. Inspect the retained CSV before reporting.")
        try:
            report = export_report(Path(recording.name), args.report_dir)
        except (OSError, ValueError) as error:
            raise SystemExit(f"Excel report failed; CSV was kept: {error}") from error
        print(f"Excel report: {report}", flush=True)


if __name__ == "__main__":
    main()
