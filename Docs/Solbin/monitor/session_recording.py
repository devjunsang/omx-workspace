"""Record one operator-triggered OMX session using the monitor's existing inputs."""
from datetime import datetime, timezone
import json
import logging
import math
from pathlib import Path
from queue import Full, Queue
from threading import Lock, Thread
import time
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

from cameras import FRAME_INTERVAL, VIEWS

COMMAND_TOPIC = "/leader/joint_trajectory"
TRIGGER_RAD = 0.01
VIDEO_NAMES = {"front": "hand.mp4", "top": "top.mp4"}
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
    def __init__(self, directory, zero_ns, cv, mode):
        self.directory = directory
        self.zero_ns = zero_ns
        self.cv = cv
        self.raw = (directory / "telemetry.jsonl").open("x", encoding="utf-8", buffering=1)
        self.queue = Queue(MAX_FRAME_QUEUE)
        self.dropped = dict.fromkeys(VIEWS, 0)
        self.camera_errors = {}
        self.error = None
        try:
            self.write("start", zero_ns, {"mode": mode, "trigger_rad": TRIGGER_RAD,
                                          "utc": datetime.now(timezone.utc).isoformat()})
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
                                self.cv.VideoWriter_fourcc(*"mp4v"), 1 / FRAME_INTERVAL, (width, height),
                            )
                            if not writer.isOpened():
                                writer.release()
                                raise OSError("MP4 encoder unavailable")
                            writers[view] = writer
                        writers[view].write(photo)
                        manifest.write(json.dumps({
                            "view": view, "elapsed_ns": received_ns - self.zero_ns,
                            "frame": frames[view], "video_seconds": frames[view] * FRAME_INTERVAL,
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
    def __init__(self, root, cv, mode, export_report):
        self.root = root
        self.cv = cv
        self.mode = mode
        self.export_report = export_report
        self.lock = Lock()
        self.state = "idle"
        self.active = None
        self.finalizer = None
        self.last_goal = None
        self.baseline = None
        self.directory = None
        self.error = None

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
            "error": self.error,
        }

    def snapshot(self):
        with self.lock:
            return self._snapshot()

    def arm(self):
        with self.lock:
            if self.state in {"armed", "recording", "saving"}:
                return self._snapshot()
            now = time.monotonic_ns()
            self.baseline = self.last_goal[1] if self.last_goal and now - self.last_goal[0] < 1e9 else None
            self.state = "armed"
            self.directory = self.error = None
            return self._snapshot()

    def command(self, msg):
        received_ns = time.monotonic_ns()
        names = list(msg.joint_names)
        points = command_points(msg)
        with self.lock:
            if names and len(names) == len(set(names)) and points:
                positions = points[0]["positions"]
                if len(positions) == len(names) and all(value is not None for value in positions):
                    goal = dict(zip(names, positions))
                    self.last_goal = received_ns, goal
                    if self.state == "armed":
                        if self.baseline is None or self.baseline.keys() != goal.keys():
                            self.baseline = goal
                        elif any(abs(value - self.baseline[name]) >= TRIGGER_RAD for name, value in goal.items()):
                            try:
                                self._start(received_ns)
                            except OSError as error:
                                self.error = str(error)
                                self.state = "error"
            # Preserve raw commands, including incomplete arrays, after activation.
            self._write("command", received_ns, {"ros_stamp": stamp(msg.header), "frame_id": msg.header.frame_id,
                                                 "joint_names": names, "points": points})

    def _start(self, received_ns):
        self.root.mkdir(parents=True, exist_ok=True)
        date = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        for sequence in range(1, 10000):
            candidate = self.root / f"session_{date}_{sequence:04d}"
            try:
                candidate.mkdir()
            except FileExistsError:
                continue
            self.directory = candidate
            self.active = Recording(candidate, received_ns, self.cv, self.mode)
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

    def load(self, message, values, received_ns):
        with self.lock:
            self._write("load", received_ns, {"ros_stamp": stamp(message.header), "signed_percent": values})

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

    def close(self):
        self.stop()
        if self.finalizer is not None:
            self.finalizer.join()

    def _finalize(self, active):
        try:
            directory = active.finish()
            self.export_report(directory, self.cv, active.dropped, active.camera_errors, active.error)
            pending = directory / "recording.tmp.zip"
            try:
                with ZipFile(pending, "w") as archive:
                    for name in ("report.xlsx", "telemetry.jsonl", "frames.jsonl", *VIDEO_NAMES.values()):
                        path = directory / name
                        if path.is_file():
                            archive.write(path, name, compress_type=ZIP_DEFLATED if name.endswith(".jsonl") else ZIP_STORED)
                pending.replace(directory / "recording.zip")
            finally:
                pending.unlink(missing_ok=True)
        except Exception as error:
            logging.exception("OMX recording report could not be generated")
            with self.lock:
                self.state = "error"
                self.error = str(error)
        else:
            with self.lock:
                self.state = "ready"
                self.error = active.error

    def file(self, session_name, kind):
        if Path(session_name).name != session_name or not session_name.startswith("session_"):
            return None
        filenames = {"report": "report.xlsx", "archive": "recording.zip", **VIDEO_NAMES}
        if kind not in filenames:
            return None
        folder = self.root / session_name
        path = folder / filenames[kind]
        return path if (folder / "recording.zip").is_file() and path.is_file() else None
