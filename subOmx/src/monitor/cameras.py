"""Latest-frame V4L2 capture with independently recovering hand and top views."""
import math
import os
from pathlib import Path
from threading import Event, Lock, Thread
import time

VIEWS = ("front", "top", "right")
FRAME_AGE_LIMIT = 2.0
CAMERA_FPS = 30
FRAME_INTERVAL = 1 / CAMERA_FPS


def camera_paths(setting):
    paths = {}
    for item in setting.split(";"):
        name, separator, path = item.partition("=")
        role = name.strip().casefold()
        if not separator or role not in VIEWS:
            continue
        device = Path(path.strip())
        if not device.is_absolute() or not device.is_relative_to("/dev") or ".." in device.parts:
            raise ValueError(f"{role} camera needs an absolute device path under /dev")
        if role in paths:
            raise ValueError(f"{role} camera is configured twice")
        paths[role] = device
    if len({path.resolve() for path in paths.values()}) != len(paths):
        raise ValueError("Hand and top must use separate camera devices")
    return paths


class Cameras:
    def __init__(self, mock, mapping, on_frame=None, *, ros_views=()):
        self.mock = mock
        self.paths = {} if mock else camera_paths(mapping)
        self.ros_views = frozenset(ros_views)
        self.stop = Event()
        self.lock = Lock()
        self.frames = {}
        self.workers = []
        self.on_frame = on_frame
        if mock or self.paths:
            import cv2

            self.cv = cv2

    def start(self):
        local = ("front", "top") if self.mock else self.paths
        for role in (view for view in local if view not in self.ros_views):
            worker = Thread(target=self.capture, args=(role,), name=f"camera-{role}", daemon=True)
            worker.start()
            self.workers.append(worker)

    def close(self):
        self.stop.set()
        for worker in self.workers:
            worker.join(timeout=1)

    def frame(self, role):
        with self.lock:
            sample = self.frames.get(role)
            if sample is not None and time.monotonic() - sample[0] <= FRAME_AGE_LIMIT:
                return sample[1]
        return None

    def store(self, role, image):
        received_ns = time.monotonic_ns()
        success, jpeg = self.cv.imencode(".jpg", image, [self.cv.IMWRITE_JPEG_QUALITY, 75])
        if success:
            frame = jpeg.tobytes()
            with self.lock:
                self.frames[role] = received_ns / 1e9, frame
            if self.on_frame is not None:
                self.on_frame(role, received_ns, frame)

    def receive_compressed(self, role, message):
        frame = bytes(message.data)
        if not frame.startswith(b"\xff\xd8"):
            return
        received_ns = time.monotonic_ns()
        with self.lock:
            self.frames[role] = received_ns / 1e9, frame
        if self.on_frame is not None:
            self.on_frame(role, received_ns, frame)

    def capture(self, role):
        if self.mock:
            deadline = time.monotonic()
            while not self.stop.is_set():
                self.store(role, self.mock_image(role))
                deadline = max(deadline + FRAME_INTERVAL, time.monotonic())
                self.stop.wait(max(0, deadline - time.monotonic()))
            return

        cv = self.cv
        path = self.paths[role]
        while not self.stop.is_set():
            if not path.exists():
                self.stop.wait(1)
                continue
            camera = cv.VideoCapture()
            try:
                if camera.open(os.fspath(path), cv.CAP_V4L2):
                    camera.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
                    camera.set(cv.CAP_PROP_FRAME_WIDTH, 640)
                    camera.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
                    camera.set(cv.CAP_PROP_FPS, CAMERA_FPS)
                    camera.set(cv.CAP_PROP_BUFFERSIZE, 1)
                    while not self.stop.is_set():
                        ok, image = camera.read()
                        if not ok:
                            break
                        self.store(role, image)
            except cv.error:
                with self.lock:
                    self.frames.pop(role, None)
            finally:
                camera.release()
            self.stop.wait(1)

    def mock_image(self, role):
        """Synthetic fixtures validate the camera pipeline with no USB devices."""
        import numpy as np

        cv = self.cv
        image = np.full((480, 640, 3), (37, 31, 23), dtype=np.uint8)
        for x in range(0, 640, 32):
            cv.line(image, (x, 0), (x, 480), (53, 44, 33), 1)
        for y in range(0, 480, 32):
            cv.line(image, (0, y), (640, y), (53, 44, 33), 1)
        phase = time.monotonic()
        shift = round(math.sin(phase) * 17)
        if role == "front":
            points = [(190, 380), (190, 300), (248, 196), (352, 157), (424, 210 + shift)]
            cv.line(image, (90, 402), (550, 402), (94, 75, 53), 1, cv.LINE_AA)
        else:
            points = [(190, 291), (248, 291), (335, 244), (375, 193), (435, 185 + shift)]
            cv.circle(image, points[0], 54, (94, 75, 53), 1, cv.LINE_AA)
        for start, end in zip(points, points[1:]):
            cv.line(image, start, end, (85, 76, 61), 32, cv.LINE_AA)
            cv.line(image, start, end, (240, 193, 125), 15, cv.LINE_AA)
        for point in points:
            cv.circle(image, point, 12, (227, 227, 218), -1, cv.LINE_AA)
            cv.circle(image, point, 5, (86, 61, 36), -1, cv.LINE_AA)
        cv.putText(image, f"MOCK_ONLY / {'HAND' if role == 'front' else 'TOP'}", (30, 45),
                   cv.FONT_HERSHEY_SIMPLEX, 0.68, (242, 216, 163), 1, cv.LINE_AA)
        return image
