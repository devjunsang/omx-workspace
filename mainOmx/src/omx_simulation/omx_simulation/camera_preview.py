"""On-demand mosaic of the four calibrated simulation cameras."""
from pathlib import Path
import time

import cv2
import numpy as np


VIEWS = (
    ('wrist_left', '1  Left wrist'),
    ('wrist_right', '2  Right wrist'),
    ('camera3', '3  Fixed'),
    ('camera4', '4  Fixed'),
)


class CameraPreview:
    """Publish a bounded, local snapshot stream for Studio's camera window."""

    def __init__(self, sim, directory):
        self.sim = sim
        self.directory = Path(directory) if directory is not None else None
        self.renderer = None
        self.next_frame = 0.
        self.revision = None

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        if self.renderer is not None:
            self.renderer.close()

    def capture(self, images=None, *, revision=None):
        """Refresh the mosaic when requested, reusing already-rendered RGB inputs."""
        now = time.monotonic()
        if self.directory is None or now < self.next_frame:
            return
        request = self.directory / 'camera-preview.request'
        if not request.is_file() or (revision is not None and self.revision == revision):
            return

        available = {} if images is None else images
        tiles = []
        for camera, label in VIEWS:
            rgb = available.get(camera)
            if rgb is None and camera in self.sim.config['cameras']:
                rgb = self.render(camera)
            if rgb is None:
                tile = np.zeros((240, 320, 3), dtype=np.uint8)
                label += '  (Unavailable)'
            else:
                rgb = cv2.resize(rgb, (320, 240), interpolation=cv2.INTER_AREA)
                tile = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.rectangle(tile, (0, 0), (319, 24), (38, 30, 23), -1)
            cv2.putText(tile, label, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, .5,
                        (245, 245, 245), 1, cv2.LINE_AA)
            tiles.append(tile)
        mosaic = np.vstack((np.hstack(tiles[:2]), np.hstack(tiles[2:])))
        ok, png = cv2.imencode('.png', mosaic, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if ok:
            staged = self.directory / '.camera-preview.png'
            staged.write_bytes(png.tobytes())
            staged.replace(self.directory / 'camera-preview.png')
            self.revision = revision
        self.next_frame = now + .20

    def render(self, camera):
        """Create the fallback renderer only when a missing view is requested."""
        import mujoco
        from .replay import render_camera

        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.sim.model, height=240, width=320)
            self.option = mujoco.MjvOption()
            self.option.geomgroup[3] = 0
        return render_camera(self.renderer, self.sim, camera, self.option)
