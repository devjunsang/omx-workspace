"""Pinhole models of the calibrated fixed cameras, with a small runtime correction."""
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from omx_simulation.scene import read_config

FIXED_CAMERAS = ('camera3', 'camera4')


@dataclass
class Camera:
    """World->image projection; columns of `rotation` are the camera axes in World."""

    name: str
    position: np.ndarray
    rotation: np.ndarray
    intrinsics: np.ndarray
    resolution: tuple
    correction: np.ndarray = field(default_factory=lambda: np.zeros(3))  # rotvec, camera frame

    @property
    def axes(self):
        """Camera axes in World after the runtime correction."""
        return self.rotation @ Rotation.from_rotvec(self.correction).as_matrix()

    def project(self, points_world):
        """Project World points (N, 3) in metres to pixels (N, 2); NaN behind the camera."""
        cam = (np.atleast_2d(points_world) - self.position) @ self.axes
        pix = cam @ self.intrinsics.T
        with np.errstate(divide='ignore', invalid='ignore'):
            out = pix[:, :2] / pix[:, 2:]
        out[cam[:, 2] <= 0] = np.nan
        return out

    def ray(self, pixel):
        """Unit World direction through a pixel."""
        direction = self.axes @ np.linalg.solve(self.intrinsics, [pixel[0], pixel[1], 1.0])
        return direction / np.linalg.norm(direction)

    def pixel_on_plane(self, pixel, z):
        """World point where a pixel's ray meets the horizontal plane z (m)."""
        ray = self.ray(pixel)
        return self.position + ray * ((z - self.position[2]) / ray[2])

    def faces_camera(self, point, normal, min_cos=0.3):
        """True if a face at `point` with outward `normal` is seen at a usable angle."""
        view = self.position - np.asarray(point)
        return float(np.dot(normal, view)) > min_cos * float(np.linalg.norm(view))


def load_cameras(config=None, names=FIXED_CAMERAS):
    """Read the calibrated fixed cameras from the twin scene configuration."""
    config = config or read_config()
    cameras = {}
    for name in names:
        c = config['cameras'][name]
        if 'distortion' in c:
            raise ValueError(f'{name}: lens distortion is not modelled here yet')
        cameras[name] = Camera(name, np.asarray(c['pos'], float),
                               np.asarray(c['optical_rotation'], float),
                               np.asarray(c['intrinsics_px'], float), tuple(c['resolution']))
    return cameras


def triangulate(cam_a, pixel_a, cam_b, pixel_b):
    """Midpoint of the shortest segment between two pixel rays, and that gap (m)."""
    p, u = cam_a.position, cam_a.ray(pixel_a)
    q, v = cam_b.position, cam_b.ray(pixel_b)
    w = p - q
    a, b, c, d, e = u @ u, u @ v, v @ v, u @ w, v @ w
    denom = a * c - b * b
    s, t = (b * e - c * d) / denom, (a * e - b * d) / denom
    x, y = p + s * u, q + t * v
    return (x + y) / 2, float(np.linalg.norm(x - y))
