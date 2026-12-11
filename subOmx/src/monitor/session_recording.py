"""Record one operator-triggered OMX session using the monitor's existing inputs."""
from datetime import datetime, timezone
import json
import logging
import math
from pathlib import Path
from queue import Full, Queue
from threading import Event, Lock, Thread
import time
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

from cameras import CAMERA_FPS, VIEWS
from report_library import VIDEO_NAMES, initialize_library, reserve_report

from video_retention import mark_video_expiry, prune_videos

COMMAND_TOPIC = "/leader/joint_trajectory"
TRIGGER_RAD = 0.01
MAX_FRAME_QUEUE = 64


def stamp(header):
    return [header.stamp.sec, header.stamp.nanosec]


def command_points(msg):
    return [
        {
            "time_from_start": [point.time_from_start.sec, point.time_from_start.nanosec],
            **{
                name: [value if math.isfinite(value) else None for value in getattr(point, name)]
                for name in ("positions", "velocities", "accelerations", "effort")
            },
        }
        for point in msg.points
    ]


class Recording:
    def __init__(self, directory, zero_ns, cv, mode, started_at, destination, save_error):
        self.directory = directory
        self.zero_ns = zero_ns
        self.cv = cv
        self.destination = destination
        self.save_error = save_error
        self.raw = (directory / "telemetry.jsonl").open("x", encoding="utf-8", buffering=1)
        self.queue = Queue(MAX_FRAME_QUEUE)
        self.dropped = dict.fromkeys(VIEWS, 0)
        self.camera_errors = {}
        self.error = None
        try:
            self.write("start", zero_ns, {"mode": mode, "trigger_rad": TRIGGER_RAD,
                                          "utc": started_at.isoformat()})
            self.worker = Thread(target=self._video, name="OMX recording video")
            self.worker.start()
        except BaseException:
            self.raw.close()
            raise

    def write(self, kind, received_ns, payload):
        self.raw.write(json.dumps({
            "kind": kind, "elapsed_ns": received_ns - self.zero_ns,
            **payload,
        }, separators=(",", ":"), allow_nan=False) + "\n")

    def frame(self, view, received_ns, frame):
        if received_ns < self.zero_ns:
            return
        try:
            self.queue.put_nowait((view, received_ns, frame))
        except Full:
            self.dropped[view] += 1

    def _video(self):
        import numpy as np

        writers = {}
        frames = dict.fromkeys(VIEWS, 0)
        try:
            with (self.directory / "frames.jsonl").open("x", encoding="utf-8", buffering=1) as manifest:
                while (item := self.queue.get()) is not None:
                    view, received_ns, frame = item
                    if view in self.camera_errors:
                        continue
                    try:
                        photo = self.cv.imdecode(np.frombuffer(frame, dtype=np.uint8), self.cv.IMREAD_COLOR)
                        if photo is None:
                            raise ValueError("JPEG decode failed")
                        height, width = photo.shape[:2]
                        if view not in writers:
                            writer = self.cv.VideoWriter(
                                str(self.directory / VIDEO_NAMES[view]),
                                self.cv.VideoWriter_fourcc(*"avc1"), CAMERA_FPS, (width, height),
                            )
                            if not writer.isOpened():
                                writer.release()
                                raise OSError("MP4 encoder unavailable")
                            writers[view] = writer
                        writers[view].write(photo)
                        manifest.write(json.dumps({
                            "view": view, "elapsed_ns": received_ns - self.zero_ns,
                            "frame": frames[view], "video_seconds": frames[view] / CAMERA_FPS,
                        }, separators=(",", ":")) + "\n")
                        frames[view] += 1
                    except (OSError, ValueError, self.cv.error) as error:
                        self.camera_errors[view] = str(error)
        except OSError as error:
            self.camera_errors.update(dict.fromkeys(VIEWS, str(error)))
            # Keep draining so closing can always wake and join the video worker.
            while self.queue.get() is not None:
                pass
        finally:
            for writer in writers.values():
                writer.release()

    def finish(self):
        try:
            self.raw.close()
        finally:
            self.queue.put(None)
            self.worker.join()
        return self.directory


class SessionRecorder:
    def __init__(self, root, cv, mode, export_report, library=None):
        self.root = root
        self.cv = cv
        self.mode = mode
        self.export_report = export_report
        self.library = library
        self.lock = Lock()
        self.state = "idle"
        self.active = None
        self.finalizer = None
        self.retention_stop = Event()
        self.retention_worker = None
        self.last_goal = {}
        self.baseline = {}
        self.directory = None
        self.error = None
        self.saved_report = None
        self.saved_videos = None
        self.root.mkdir(parents=True, exist_ok=True)
        if self.library is not None:
            initialize_library(self.library)

    def _snapshot(self):
        return {
            "state": self.state,
            "session": self.directory.name if self.directory else None,
            "report": f"/api/recording/{self.directory.name}/report" if self.state == "ready" else None,
            "archive": f"/api/recording/{self.directory.name}/archive" if self.state == "ready" else None,
            "files": {
                role: f"/api/recording/{self.directory.name}/{role}"
                for role, name in VIDEO_NAMES.items()
                if self.state == "ready" and (self.directory / name).is_file()
            },
            "saved_report": self.saved_report,
            "saved_videos": self.saved_videos,
            "error": self.error,
        }

    def snapshot(self):
        with self.lock:
            return self._snapshot()

    def arm(self, *, immediate=False):
        with self.lock:
            if self.state in {"armed", "recording", "saving"}:
                return self._snapshot()
            now = time.monotonic_ns()
            self.baseline = {side: goal for side, (stamp_ns, goal) in self.last_goal.items()
                             if now - stamp_ns < 1e9}
            self.state = "armed"
            self.directory = self.error = None
            self.saved_report = self.saved_videos = None
            if immediate:
                try:
                    self._start(now)
                except OSError as error:
                    self.error = str(error)
                    self.state = "error"
            return self._snapshot()

    def command(self, msg, source="follower"):
        received_ns = time.monotonic_ns()
        names = list(msg.joint_names)
        points = command_points(msg)
        with self.lock:
            if names and len(names) == len(set(names)) and points:
                positions = points[0]["positions"]
                if len(positions) == len(names) and all(value is not None for value in positions):
                    goal = dict(zip(names, positions))
                    self.last_goal[source] = received_ns, goal
                    if self.state == "armed":
                        baseline = self.baseline.get(source)
                        if baseline is None or baseline.keys() != goal.keys():
                            self.baseline[source] = goal
                        elif any(abs(value - baseline[name]) >= TRIGGER_RAD for name, value in goal.items()):
                            try:
                                self._start(received_ns)
                            except OSError as error:
                                self.error = str(error)
                                self.state = "error"
            # Preserve raw commands, including incomplete arrays, after activation.
            self._write("command", received_ns, {"ros_stamp": stamp(msg.header), "frame_id": msg.header.frame_id,
                                                 "joint_names": names, "points": points, "source": source})

    def _start(self, received_ns):
        self.root.mkdir(parents=True, exist_ok=True)
        started_at = datetime.now(timezone.utc)
        date = started_at.strftime("%Y%m%dT%H%M%SZ")
        for sequence in range(1, 10000):
            candidate = self.root / f"session_{date}_{sequence:04d}"
            try:
                candidate.mkdir()
            except FileExistsError:
                continue
            self.directory = candidate
            destination = save_error = None
            if self.library is not None:
                try:
                    prefix = "(아이작심)" if self.mode == "Isaac Sim" else "(실물)" if self.mode == "live" else ""
                    destination = reserve_report(self.library, started_at, prefix)
                except OSError:
                    logging.exception("OMX report number could not be reserved")
                    save_error = "로컬 보고서 저장 위치를 만들지 못했습니다"
            try:
                self.active = Recording(candidate, received_ns, self.cv, self.mode, started_at, destination, save_error)
            except BaseException:
                if destination:
                    destination.release()
                raise
            self.state = "recording"
            return
        raise OSError("No recording sequence available")

    def _write(self, kind, received_ns, payload):
        if self.active is not None and received_ns >= self.active.zero_ns:
            try:
                self.active.write(kind, received_ns, payload)
            except OSError as error:
                self.active.error = str(error)
                self._stop()

    def telemetry(self, rows, received_ns):
        with self.lock:
            self._write("joint_state", received_ns, {"samples": rows})

    def load(self, message, values, received_ns, motors=(), source="follower"):
        with self.lock:
            self._write("load", received_ns, {"ros_stamp": stamp(message.header), "signed_percent": values, "source": source})
            if motors:
                self._write("motor_telemetry", received_ns, {
                    "schema_version": 1, "ros_stamp": stamp(message.header), "source": source,
                    "received_monotonic_ns": received_ns, "samples": motors,
                })

    def frame(self, view, received_ns, jpeg):
        with self.lock:
            if self.active is not None:
                self.active.frame(view, received_ns, jpeg)

    def _stop(self):
        if self.state == "armed":
            self.state = "idle"
        if self.active is not None:
            active, self.active = self.active, None
            if active.error is None:
                try:
                    active.write("stop", time.monotonic_ns(), {})
                except OSError as error:
                    active.error = str(error)
            self.state = "saving"
            self.finalizer = Thread(target=self._finalize, args=(active,), name="OMX recording report")
            self.finalizer.start()

    def stop(self):
        with self.lock:
            self._stop()
            return self._snapshot()

    def start_retention(self):
        self.retention_worker = Thread(target=self._retain, name="Sub_OMX video retention", daemon=True)
        self.retention_worker.start()

    def _retain(self):
        while not self.retention_stop.is_set():
            prune_videos(self.root, self.library)
            self.retention_stop.wait(300)

    def close(self):
        self.retention_stop.set()
        if self.retention_worker is not None:
            self.retention_worker.join()
        self.stop()
        if self.finalizer is not None:
            self.finalizer.join()

    def _finalize(self, active):
        saved_report = saved_videos = None
        errors = [active.error, active.save_error]
        state = "ready"
        try:
            directory = active.finish()
            if self.mode == "Isaac Sim":
                for view, name in VIDEO_NAMES.items():
                    if not (directory / name).is_file():
                        active.camera_errors.setdefault(view, "수신된 영상 프레임 없음")
                errors.extend(f"{view}: {error}" for view, error in active.camera_errors.items())
            if active.destination:
                try:
                    saved_videos = active.destination.publish_videos(directory)
                except OSError:
                    logging.exception("OMX videos could not be saved in the local report folder")
                    errors.append("로컬 부하 영상 저장 실패")
            self.export_report(directory, self.cv, active.dropped, active.camera_errors, active.error)
            if active.destination:
                try:
                    saved_report = active.destination.publish_workbook(directory)
                except OSError:
                    logging.exception("OMX workbook could not be saved in the local report folder")
                    errors.append("로컬 보고서 저장 실패")
            if saved_report is not None:
                (directory / "published_report_name.txt").write_text(saved_report.name, encoding="utf-8")
            pending = directory / "recording.tmp.zip"
            try:
                with ZipFile(pending, "w") as archive:
                    for name in ("report.xlsx", "telemetry.jsonl", "frames.jsonl", *VIDEO_NAMES.values()):
                        path = directory / name
                        if path.is_file():
                            archive.write(path, self.download_name(directory.name, "report") if name == "report.xlsx" and self.mode == "Isaac Sim" else name, compress_type=ZIP_DEFLATED if name.endswith(".jsonl") else ZIP_STORED)
                pending.replace(directory / "recording.zip")
                completed_at = time.time()
                for video_directory in (directory, saved_videos):
                    try:
                        mark_video_expiry(video_directory, completed_at)
                    except OSError:
                        logging.exception("Sub_OMX video expiry could not be marked")
                        errors.append("영상 자동 삭제 날짜 저장 실패")
            finally:
                pending.unlink(missing_ok=True)
        except Exception as error:
            logging.exception("OMX recording report could not be generated")
            state = "error"
            errors.append(str(error))
        finally:
            if active.destination:
                try:
                    active.destination.release()
                except OSError:
                    logging.exception("OMX report number reservation could not be removed")
            with self.lock:
                self.saved_report = str(saved_report.relative_to(self.library)) if saved_report else None
                self.saved_videos = str(saved_videos.relative_to(self.library)) if saved_videos else None
                self.state = state
                self.error = " · ".join(filter(None, errors)) or None

    def download_name(self, session_name, kind):
        directory = self.root / session_name
        named = directory / "published_report_name.txt"
        if not named.is_file():
            return "report.xlsx" if kind == "report" else "recording.zip"
        name = named.read_text(encoding="utf-8").strip()
        return name if kind == "report" else Path(name).with_suffix(".zip").name

    def file(self, session_name, kind):
        if Path(session_name).name != session_name or not session_name.startswith("session_"):
            return None
        filenames = {"report": "report.xlsx", "archive": "recording.zip", **VIDEO_NAMES}
        if kind not in filenames:
            return None
        folder = self.root / session_name
        path = folder / filenames[kind]
        return path if (folder / "recording.zip").is_file() and path.is_file() else None
