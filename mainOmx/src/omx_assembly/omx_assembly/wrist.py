"""First-person (wrist camera) look-down views for close-range pose refinement.

The fixed cameras give a coarse block pose. Before grasping, and to settle the socket's
opening, the arm parks its wrist camera straight above the block. At ~0.1 m range a pixel
is ~0.15 mm, so a silhouette fit in this view corrects small position/yaw errors, and the
socket's dark rim is seen squarely when the opening faces up.

The wrist camera pose comes from the measured joints (link5 frame) and the calibrated
mount in configs/scene.json (`cameras.wrist_<side>`: pos, optical_rotation, intrinsics,
distortion). Images are undistorted with OpenCV before use.
"""
import math

import cv2
import numpy as np
from scipy.optimize import minimize

from .cameras import Camera
from .parts import resting_height_m, resting_rotation, SOCKET_HALF_MM

# With the approach pitched ~41 deg the wrist camera's optical axis points straight down.
LOOK_DOWN_PITCH_RAD = math.radians(41.0)
LOOK_HEIGHT_M = 0.11
# A block pixel is brighter than the mat by this much (CIELAB L, 0-255 scale).
BLOCK_MIN_L_ABOVE_MAT = 35
MIN_BLOCK_PX = 1500
RIM_BAND_MM = (SOCKET_HALF_MM - 0.3, SOCKET_HALF_MM + 1.6)
RIM_DARK_L = 90
RIM_UP_MIN_DARK = 0.45


def wrist_camera(config, side, arm, q):
    """Pinhole model (after undistortion) of a wrist camera for sim joints q."""
    mount = config['cameras'][f'wrist_{side}']
    arm.frame(q)
    data = arm.data
    link5 = data.xmat[arm.link5].reshape(3, 3)
    position = data.xpos[arm.link5] + link5 @ np.asarray(mount['pos'], float)
    rotation = link5 @ np.asarray(mount['optical_rotation'], float)
    return Camera(f'wrist_{side}', position, rotation, np.asarray(mount['intrinsics_px'], float),
                  tuple(mount['resolution']))


def undistort(image, config, side):
    """Remove the calibrated lens distortion (same intrinsics afterwards)."""
    mount = config['cameras'][f'wrist_{side}']
    k = np.asarray(mount['intrinsics_px'], float)
    distortion = np.asarray(mount.get('distortion', [0, 0, 0, 0, 0]), float)
    return cv2.undistort(image, k, distortion)


def look_pose(skills, point, height=LOOK_HEIGHT_M):
    """Sim joints putting the wrist camera `height` above a World point, looking down."""
    mount = skills.rig.config['cameras'][f'wrist_{skills.side}']
    offset = np.asarray(mount['pos'], float)
    goal = np.asarray(point, float) + np.array([0, 0, height])
    tool = goal.copy()
    q = None
    for _ in range(12):
        q = skills.solve(tool, LOOK_DOWN_PITCH_RAD, clearance=False, signed=False)
        skills.arm.frame(q)
        link5 = skills.arm.data.xmat[skills.arm.link5].reshape(3, 3)
        camera = skills.arm.data.xpos[skills.arm.link5] + link5 @ offset
        miss = goal - camera
        if np.linalg.norm(miss) < 3e-4:
            break
        tool = tool + miss
    return q


def look(skills, point, height=LOOK_HEIGHT_M):
    """Move above a point and return (undistorted BGR image, camera at measured joints)."""
    skills.go(look_pose(skills, point, height), precise=True)
    skills.rig.step_for(0.2)
    image = undistort(skills.rig.wrist_image(skills.side), skills.rig.config, skills.side)
    return image, wrist_camera(skills.rig.config, skills.side, skills.arm, skills.current())


def block_mask(image, mat_percentile=50):
    """Blocks are much brighter than the mat (white PLA; tinted by the camera's balance).

    The mat level comes from the image border; use a low percentile when blocks may
    cover much of the border (close views).
    """
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    light = lab[..., 0].astype(np.int16)
    h, w = light.shape
    border = np.r_[light[:8].ravel(), light[-8:].ravel(), light[:, -8:].ravel()]
    mat = np.percentile(border, mat_percentile)
    mask = (light > mat + BLOCK_MIN_L_ABOVE_MAT).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    return mask.astype(bool)


def _blob_near(mask, camera, point):
    """Filled outer outline of the block blob nearest a World point (rims leave holes)."""
    contours, _ = cv2.findContours(np.uint8(mask), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    centre = camera.project(np.asarray(point, float))[0]
    best = None
    for contour in contours:
        if cv2.contourArea(contour) < MIN_BLOCK_PX:
            continue
        distance = -cv2.pointPolygonTest(contour, (float(centre[0]), float(centre[1])), True)
        if best is None or distance < best[0]:
            best = (distance, contour)
    if best is None:
        return None
    out = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(out, [best[1]], -1, 1, thickness=cv2.FILLED)
    return out.astype(bool)


def _render(part, rotation, position, camera, shape):
    from .parts import GROUPS
    out = np.zeros(shape, np.uint8)
    for group in GROUPS[part]:
        pix = camera.project(rotation.apply(group) / 1000.0 + position)
        if not np.all(np.isfinite(pix)):
            return out.astype(bool)
        cv2.fillConvexPoly(out, cv2.convexHull(np.rint(pix).astype(np.int32)), 1)
    return out.astype(bool)


def refine(part, state, xy, yaw_rad, image, camera, mat_z):
    """Refine (x, y, yaw) of a block in a known resting state from a look-down view.

    Returns {'xy_m', 'yaw_rad', 'iou'} or None when no block blob is in view.
    """
    mask = _blob_near(block_mask(image), camera, np.r_[xy, mat_z + 0.01])
    if mask is None:
        return None

    def pose(q):
        rotation = resting_rotation(part, state, q[2])
        return rotation, np.r_[q[0], q[1], mat_z + resting_height_m(part, rotation)]

    def loss(q):
        predicted = _render(part, *pose(q), camera, mask.shape)
        return -np.count_nonzero(predicted & mask) / max(1, np.count_nonzero(predicted | mask))

    best = None
    # Box-like footprints repeat every quarter turn; try a few yaw starts.
    for d_yaw in (0.0, math.radians(8), -math.radians(8)):
        start = np.array([xy[0], xy[1], yaw_rad + d_yaw])
        fit = minimize(loss, start, method='Nelder-Mead',
                       options={'initial_simplex': np.vstack([start, start + np.diag(
                           [0.002, 0.002, math.radians(3)])]), 'xatol': 5e-5, 'fatol': 1e-4,
                                'maxiter': 200})
        if best is None or fit.fun < best.fun:
            best = fit
    return {'xy_m': best.x[:2].tolist(), 'yaw_rad': float(best.x[2]), 'iou': -float(best.fun)}


def rim_dark_fraction(image, camera, xy, yaw_rad, mat_z, top_mm=27.0):
    """Dark fraction of the band where an upward socket's rim would be."""
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)[..., 0]
    inner, outer = RIM_BAND_MM
    samples = []
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    for u in np.linspace(-outer, outer, 41):
        for v in np.linspace(-outer, outer, 41):
            if max(abs(u), abs(v)) < inner or max(abs(u), abs(v)) > outer:
                continue
            local = np.array([c * u - s * v, s * u + c * v]) / 1000.0
            samples.append([xy[0] + local[0], xy[1] + local[1], mat_z + top_mm / 1000.0])
    pix = np.rint(camera.project(np.array(samples))).astype(int)
    h, w = lab.shape
    ok = (pix[:, 0] >= 0) & (pix[:, 0] < w) & (pix[:, 1] >= 0) & (pix[:, 1] < h)
    if ok.mean() < 0.8:
        return None
    values = lab[pix[ok, 1], pix[ok, 0]]
    return float(np.mean(values < RIM_DARK_L))


def refine_shift(part, rotation, position, image, camera, max_shift_m=0.012):
    """Horizontal (dx, dy) of a block at a known pose seen from a pre-grasp wrist view.

    The camera and the fingers both ride on link5, so the shift is measured relative to
    the tool even when the arm model is off. Returns {'shift_m', 'iou'} or None.
    """
    position = np.asarray(position, float)
    mask = _blob_near(block_mask(image, mat_percentile=10), camera, position)
    if mask is None:
        return None

    def loss(d):
        if np.hypot(*d) > max_shift_m:
            return 1.0
        predicted = _render(part, rotation, position + np.r_[d, 0.0], camera, mask.shape)
        return -np.count_nonzero(predicted & mask) / max(1, np.count_nonzero(predicted | mask))

    start = np.zeros(2)
    fit = minimize(loss, start, method='Nelder-Mead',
                   options={'initial_simplex': np.vstack([start, np.diag([0.003, 0.003])]),
                            'xatol': 5e-5, 'fatol': 1e-4, 'maxiter': 200})
    return {'shift_m': fit.x.tolist(), 'iou': -float(fit.fun)}

