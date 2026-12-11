"""Local read-only OMX status, streaming and optional raw CSV recording."""
import argparse
import asyncio
import csv
import errno
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import socket
from threading import Lock, Thread
import time

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from starlette.middleware.trustedhost import TrustedHostMiddleware
from control_msgs.msg import DynamicJointState
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from moveit_msgs.srv import QueryPlannerInterfaces
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory
import uvicorn

from cameras import Cameras, VIEWS
from isaac_launcher import IsaacLauncher
from motor_telemetry import decode, load_percent
from session_recording import COMMAND_TOPIC, SessionRecorder
from report_library import DEFAULT_REPORT_LIBRARY, DEFAULT_SESSION_ROOT
from telemetry_schema import CSV_FIELDS, FIELDS


MOVEIT_SERVICE = "/query_planner_interface"
MOVEIT_TIMEOUT = 2.0
TOPICS = {"leader": "/leader/joint_states", "follower": "/joint_states"}
FOLLOWER_LOAD_TOPIC = "/dynamic_joint_states"
def follower_load_percent(msg):
    return load_percent(decode(msg))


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
    def __init__(self, recording, stale_seconds, mode, session_recorder=None, topics=None):
        self.lock = Lock()
        self.stale_seconds = stale_seconds
        self.latest = {}
        self.latest_follower_load = {}
        self.topics = TOPICS if topics is None else topics
        self.mode = mode
        self.single_role = os.environ.get("OMX_SINGLE_ROLE") if mode == "live" else None
        self.moveit_response = None
        self.recording = recording
        self.session_recorder = session_recorder
        self.writer = csv.DictWriter(recording, CSV_FIELDS, lineterminator="\n") if recording else None
        self.recording_error = False
        self.invalid_messages = dict.fromkeys(self.topics, 0)
        if self.writer:
            self.writer.writeheader()

    def receive(self, source, msg):
        received_ns = time.monotonic_ns()
        received_at = received_ns / 1e9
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
        if self.session_recorder is not None:
            self.session_recorder.telemetry(rows, received_ns)

    def receive_moveit(self, response):
        with self.lock:
            self.moveit_response = time.monotonic(), sorted(
                {item.name for item in response.planner_interfaces if item.name}
            )

    def receive_follower_load(self, msg, source="follower"):
        received_ns = time.monotonic_ns()
        received_at = received_ns / 1e9
        motors = list(decode(msg))
        load = load_percent(motors)
        with self.lock:
            self.latest_follower_load[source] = received_at, load, motors
        if self.session_recorder is not None:
            self.session_recorder.load(msg, load, received_ns, motors, source)

    def snapshot(self, *, include_load=False):
        with self.lock:
            now = time.monotonic()
            sources = {}
            for source in self.topics:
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
            snapshot = {
                "schema_version": 1, "sources": sources, "mode": self.mode, "moveit": moveit,
                "recording": self.writer is not None, "recording_error": self.recording_error,
                "single_role": self.single_role,
            }
            if include_load:
                loads = {}
                motors = {}
                for role, (received, load, rows) in self.latest_follower_load.items():
                    fresh = now - received < self.stale_seconds
                    loads[role] = load if fresh else {}
                    motors[role] = rows if fresh else [
                        dict(row, raw_value=None, value=None, validity="stale") for row in rows
                    ]
                snapshot["follower_load_percent"] = loads.get("follower", {})
                snapshot["motor_telemetry"] = motors.get("follower", [])
                snapshot["follower_loads"] = loads
                snapshot["follower_motors"] = motors
            return snapshot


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


def create_app(monitor, cameras, isaac=None, shutdown_file=None, recording_unavailable=None):
    app = FastAPI(openapi_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost"])

    @app.get("/")
    def page():
        return FileResponse(
            Path(__file__).with_name("index.html"),
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/api/status")
    def status():
        snapshot = monitor.snapshot()
        for source in snapshot["sources"].values():
            del source["samples"]
        if isaac is not None:
            snapshot["isaac"] = isaac.snapshot()
        if shutdown_file is not None:
            snapshot["shutdown"] = {"requested": shutdown_file.exists()}
        if monitor.session_recorder is not None:
            snapshot["session_recording"] = monitor.session_recorder.snapshot()
        elif recording_unavailable:
            snapshot["recording_unavailable"] = recording_unavailable
        return snapshot

    if monitor.session_recorder is not None:
        @app.post("/api/recording/{action}")
        def recording_action(action: str, request: Request):
            if request.headers.get("origin") != f"http://{request.headers.get('host')}":
                return Response(status_code=403)
            if action == "arm" and (shutdown_file is None or not shutdown_file.exists()):
                if monitor.mode == "Isaac Sim":
                    sources = monitor.snapshot()["sources"]
                    missing = [side for side in ("follower_left", "follower_right")
                               if sources[side]["state"] != "receiving"]
                    missing += [view for view in VIEWS if cameras.frame(view) is None]
                    if missing:
                        return JSONResponse({"error": "Isaac Sim 관절 또는 카메라 수신 대기: " + ", ".join(missing)},
                                            status_code=409)
                state = monitor.session_recorder.arm(immediate=bool(monitor.single_role) or monitor.mode == "Isaac Sim")
            elif action == "stop":
                state = monitor.session_recorder.stop()
            else:
                return Response(status_code=404)
            return JSONResponse(state, headers={"Cache-Control": "no-store"})

        @app.get("/api/recording/{session}/{kind}")
        def recording_file(session: str, kind: str):
            path = monitor.session_recorder.file(session, kind)
            if path is None:
                return Response(status_code=404)
            if kind in {"report", "archive"}:
                return FileResponse(path, filename=monitor.session_recorder.download_name(session, kind))
            return FileResponse(path, media_type="video/mp4")

    if isaac is not None:
        @app.post("/api/isaac/start")
        def start_isaac(request: Request):
            if request.headers.get("origin") != f"http://{request.headers.get('host')}":
                return Response(status_code=403)
            if shutdown_file is not None and shutdown_file.exists():
                return Response(status_code=503)
            code, state = isaac.start()
            return JSONResponse(state, status_code=code, headers={"Cache-Control": "no-store"})

    if shutdown_file is not None:
        @app.post("/api/shutdown")
        def shutdown(request: Request):
            if request.headers.get("origin") != f"http://{request.headers.get('host')}":
                return Response(status_code=403)
            try:
                shutdown_file.touch(exist_ok=True)
            except OSError:
                return Response(status_code=503)
            return JSONResponse({"requested": True}, status_code=202, headers={"Cache-Control": "no-store"})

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
                await socket.send_json(monitor.snapshot(include_load=True))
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


def run_web(app, port, port_file):
    options = {"host": "127.0.0.1", "port": port, "ws": "websockets", "access_log": False}
    if port_file is None:
        uvicorn.run(app, **options)
        return
    with socket.socket() as listening:
        listening.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            listening.bind(("127.0.0.1", port))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                raise
            listening.bind(("127.0.0.1", 0))
        chosen = listening.getsockname()[1]
        pending = port_file.with_suffix(".tmp")
        pending.write_text(f"{chosen}\n", encoding="utf-8")
        pending.replace(port_file)
        options["port"] = chosen
        server = uvicorn.Server(uvicorn.Config(app, **options))
        try:
            server.run(sockets=[listening])
        except KeyboardInterrupt:
            pass
        if not server.started:
            raise SystemExit(3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--dual", action="store_true", help="Observe the existing /omx/left and /omx/right teleop")
    parser.add_argument("--left-hand-topic", help="Left hand ROS CompressedImage topic")
    parser.add_argument("--right-hand-topic", help="Right hand ROS CompressedImage topic")
    parser.add_argument("--stale-seconds", type=float, default=1.0)
    parser.add_argument("--record-dir", type=Path)
    parser.add_argument("--report-dir", type=Path)
    parser.add_argument("--isaac-recording", action="store_true")
    parser.add_argument("--mock-cameras", action="store_true")
    parser.add_argument("--port-file", type=Path)
    parser.add_argument("--isaac-launcher", type=Path)
    parser.add_argument("--isaac-logs", type=Path)
    parser.add_argument("--shutdown-file", type=Path)
    recording_options = parser.add_mutually_exclusive_group()
    recording_options.add_argument("--session-record-dir", type=Path)
    recording_options.add_argument("--no-session-recording", action="store_true",
                                   help="Open the monitor without Excel/MP4 recording")
    parser.add_argument("--report-library", type=Path)
    args = parser.parse_args()
    default_recording = (args.isaac_recording or args.dual or os.environ.get("OMX_MONITOR_DEFAULT_RECORDING") == "1")
    use_default_recording = default_recording and args.session_record_dir is None and not args.no_session_recording
    if use_default_recording:
        if args.report_library is None:
            args.report_library = Path(os.environ.get("OMX_REPORT_LIBRARY", DEFAULT_REPORT_LIBRARY))
        args.session_record_dir = Path(os.environ.get(
            "OMX_SESSION_RECORD_DIR", args.report_library / DEFAULT_SESSION_ROOT.name,
        ))
    camera_topics = {view: topic for view, topic in (
        ("front", args.left_hand_topic), ("right", args.right_hand_topic)
    ) if topic}
    if args.isaac_recording:
        if args.mock_cameras or os.environ.get("ROS_DOMAIN_ID") != "177":
            parser.error("Isaac recording requires isolated ROS domain 177 and simulated cameras")
        args.dual = True
        camera_topics = {view: f"/omx_sim/camera/{view}" for view in VIEWS}
    if len(set(camera_topics.values())) != len(camera_topics):
        parser.error("Left and right hand cameras require separate ROS topics")
    if args.report_library is not None and args.session_record_dir is None:
        parser.error("--report-library requires --session-record-dir")
    if args.shutdown_file is not None and (
        os.environ.get("OMX_MONITOR_DESKTOP") != "1"
        or not args.shutdown_file.is_absolute()
        or args.port_file is None
        or args.shutdown_file.parent != args.port_file.parent
    ):
        parser.error("--shutdown-file must be in the desktop session directory")
    if bool(args.isaac_launcher) != bool(args.isaac_logs):
        parser.error("--isaac-launcher and --isaac-logs must be specified together")
    isaac = None
    if args.isaac_launcher:
        if not args.isaac_launcher.is_absolute():
            parser.error("--isaac-launcher must be a fixed absolute path")
        isaac = IsaacLauncher(args.isaac_launcher, args.isaac_logs)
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
    mode = "Isaac Sim" if args.isaac_recording else "mock" if mock_domain else "live"
    if args.mock_cameras and not mock_domain:
        parser.error("--mock-cameras is available through the isolated Mock launcher")
    recording_unavailable = None
    try:
        session_recorder = None
        if args.session_record_dir is not None:
            try:
                import cv2
                from session_report import export_session
            except ImportError as error:
                if not use_default_recording:
                    raise
                recording_unavailable = (
                    f"Excel 레코딩을 시작할 수 없습니다 ({error.name or error}). "
                    "requirements-report.txt와 python3-opencv 설치를 확인하세요."
                )
                print(recording_unavailable, flush=True)
            else:
                library = args.report_library.expanduser().resolve() if args.report_library else None
                try:
                    session_recorder = SessionRecorder(
                        args.session_record_dir.expanduser().resolve(), cv2, mode, export_session, library,
                    )
                except OSError as error:
                    recording_unavailable = f"보고서 저장 폴더를 만들 수 없습니다: {error}"
                    print(recording_unavailable, flush=True)
        cameras = Cameras(args.mock_cameras, "" if args.isaac_recording else os.environ.get("OMX_CAMERAS", ""),
                          session_recorder.frame if session_recorder else None,
                          ros_views=camera_topics)
    except (ValueError, ImportError) as error:
        parser.error(str(error))
    recording = open_recording(args.record_dir) if args.record_dir else None
    try:
        topics = ({
            f"{role}_{side}": f"/omx/{side}/{role}/joint_states"
            for side in ("left", "right") for role in ("leader", "follower")
        } if args.dual else TOPICS)
        monitor = Monitor(recording, args.stale_seconds, mode, session_recorder, topics)
        if recording:
            print(f"Recording: {recording.name}", flush=True)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("omx_read_only_monitor")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        moveit = MoveItHealth(node, monitor)
        for source, topic in topics.items():
            node.create_subscription(JointState, topic, lambda msg, role=source: monitor.receive(role, msg),
                                     qos_profile_sensor_data)
        followers = ({f"follower_{side}": f"/omx/{side}" for side in ("left", "right")}
                     if args.dual else {"follower": ""})
        for role, prefix in followers.items():
            load_topic = f"{prefix}/follower/dynamic_joint_states" if prefix else FOLLOWER_LOAD_TOPIC
            node.create_subscription(DynamicJointState, load_topic,
                                     lambda msg, source=role: monitor.receive_follower_load(msg, source),
                                     qos_profile_sensor_data)
            if session_recorder is not None:
                node.create_subscription(JointTrajectory, f"{prefix}{COMMAND_TOPIC}",
                                         lambda msg, source=role: session_recorder.command(msg, source),
                                         qos_profile_sensor_data)
        for view, topic in camera_topics.items():
            node.create_subscription(CompressedImage, topic,
                                     lambda msg, role=view: cameras.receive_compressed(role, msg),
                                     qos_profile_sensor_data)
        ros = Thread(target=executor.spin, name="OMX telemetry")
        ros.start()
        if session_recorder is not None:
            session_recorder.start_retention()
        try:
            cameras.start()
            run_web(create_app(monitor, cameras, isaac, args.shutdown_file, recording_unavailable),
                    args.port, args.port_file)
        finally:
            if session_recorder is not None:
                session_recorder.close()
            isaac_stopped = isaac is None or isaac.close()
            cameras.close()
            executor.shutdown()
            ros.join()
            node.destroy_timer(moveit.timer)
            node.destroy_node()
            rclpy.try_shutdown()
            if (args.shutdown_file is not None and isaac_stopped
                    and not any(worker.is_alive() for worker in cameras.workers)):
                try:
                    args.shutdown_file.with_name("monitor-stopped").touch()
                except OSError:
                    # Fall back to waiting for the exporter process to exit.
                    pass
            if session_recorder is not None:
                session_recorder.close()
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
