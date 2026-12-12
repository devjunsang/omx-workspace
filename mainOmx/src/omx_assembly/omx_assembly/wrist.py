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
TOP_OUTLINE_MAX_SHIFT_M = 0.014  # acceptance range for the observed feature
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


def look_at_socket_outline(arm, rotation, origin, grasp_point):
    """Observe the horizontal top and estimate a world XY correction before descent."""
    from . import face_vision

    image, camera = look(arm, grasp_point)
    prior = face_vision.project_socket_top(camera, rotation, origin)
    fit = face_vision.fit_socket_faces(image, prior, strict_outline=True)
    delta_xy = face_vision.top_outline_delta_xy(camera, rotation, origin, fit)
    return image, fit, delta_xy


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


# Grasp-height view: fingers are dark, blocks bright, the mat in between (HSV V, 0-255).
# Real: fingers ~0, mat 120-145, block 170-190. Twin: fingers 60-77, mat ~122, block ~226.
FINGER_MAX_V = 90
BLOCK_MIN_V = 155
FINGER_MIN_PX = 1500


def _fingers(image):
    """Inner-edge pixels (x, y) of the left and right finger, or None if one is missing."""
    v = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[..., 2]
    dark = np.uint8(v < FINGER_MAX_V)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(dark)
    h, w = dark.shape
    left = np.zeros_like(dark, bool)
    right = np.zeros_like(dark, bool)
    for i in range(1, count):
        x, y, bw, bh, area = stats[i]
        if area < FINGER_MIN_PX:
            continue
        if x == 0:
            left |= labels == i
        elif x + bw == w:
            right |= labels == i
    rows = np.where(left.any(1) & right.any(1))[0]
    if len(rows) < 20:
        return None
    lx = np.array([np.where(left[r])[0].max() for r in rows])
    rx = np.array([np.where(right[r])[0].min() for r in rows])
    keep = rx > lx + 20
    if keep.sum() < 20:
        return None
    rows, lx, rx = rows[keep], lx[keep], rx[keep]
    return np.c_[lx, rows], np.c_[rx, rows]


def grasp_view(part, rotation, origin, image, camera, pad_z, max_shift_m=0.02):
    """Block pose relative to the open fingers at grasp height (feedback, no mount trust).

    The block (silhouette fit, shift + yaw) and the finger inner edges (projected on the
    pad plane) are measured through the same camera model, so a wrong camera mount moves
    both alike and mostly cancels. Returns {'shift_m' (block centre - finger midpoint,
    World xy), 'dyaw_rad' (block faces vs closing axis, within +-45 deg), 'iou'} or None.
    """
    fingers = _fingers(image)
    if fingers is None:
        return None
    left, right = ([camera.pixel_on_plane(p, pad_z)[:2] for p in side] for side in fingers)
    left, right = np.array(left), np.array(right)
    middle = np.mean((left + right) / 2, axis=0)
    closing = np.mean(right - left, axis=0)
    closing /= np.linalg.norm(closing)
    fit = _fit_grasp_silhouette(part, rotation, origin, image, camera, max_shift_m)
    if fit is None:
        return None
    turned, centre, iou = fit
    # Block face direction closest to the closing axis, as a signed angle (mod 90 deg).
    axis_x = turned.apply([1.0, 0, 0])[:2]
    angle = math.atan2(closing[0] * axis_x[1] - closing[1] * axis_x[0], closing @ axis_x)
    dyaw = (angle + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return {'shift_m': (centre[:2] - middle).tolist(), 'dyaw_rad': float(dyaw),
            'iou': iou, 'middle_xy': middle.tolist()}


def _fit_grasp_silhouette(part, rotation, origin, image, camera, max_shift_m):
    v = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[..., 2]
    mask = _blob_near(v > BLOCK_MIN_V, camera, np.asarray(origin, float))
    if mask is None:
        return None
    visible = v >= FINGER_MAX_V  # the fingers hide parts of the block: score only the rest
    origin = np.asarray(origin, float)
    from scipy.spatial.transform import Rotation

    def pose(d):
        turn = Rotation.from_rotvec([0, 0, d[2]])
        return turn * rotation, origin + np.r_[d[0], d[1], 0.0]

    def loss(d):
        if np.hypot(d[0], d[1]) > max_shift_m or abs(d[2]) > math.radians(30):
            return 1.0
        predicted = _render(part, *pose(d), camera, mask.shape) & visible
        return -np.count_nonzero(predicted & mask) / max(1, np.count_nonzero(predicted | mask))

    best = None
    for yaw0 in (0.0, math.radians(10), -math.radians(10)):
        start = np.array([0.0, 0.0, yaw0])
        fit = minimize(loss, start, method='Nelder-Mead', options={'initial_simplex': np.vstack(
            [start, start + np.diag([0.003, 0.003, math.radians(4)])]), 'xatol': 5e-5,
            'fatol': 1e-4, 'maxiter': 300})
        if best is None or fit.fun < best.fun:
            best = fit
    turned, centre = pose(best.x)
    return turned, centre, -float(best.fun)


def grasp_midpoint_error(part, rotation, origin, point, closing, image, camera, reference):
    """Measure the correction along the jaws' closing axis using the saved image column."""
    if image.shape[1::-1] != tuple(reference['image_size_px']):
        return None
    x_px = reference['pad_midpoint_px'][0]
    image_centerline = np.cross(camera.ray([x_px, 0]), camera.ray([x_px, image.shape[0] - 1]))
    axis_xy = np.asarray(closing, float)[:2]
    norm = np.linalg.norm(axis_xy)
    if norm < 1e-6:
        return None
    axis_xy = axis_xy / norm
    normal_component = image_centerline[:2] @ axis_xy
    if abs(normal_component) < 1e-6:
        return None
    fit = _fit_grasp_silhouette(part, rotation, origin, image, camera, TOP_OUTLINE_MAX_SHIFT_M)
    if fit is None:
        return None
    fitted_rotation, fitted_origin, iou = fit
    target = fitted_origin + fitted_rotation.apply(rotation.inv().apply(point - origin))
    target[2] = point[2]
    distance = image_centerline @ (target - camera.position) / normal_component
    error = distance * axis_xy
    if not np.isfinite(error).all():
        return None
    return {'error_xy_m': error, 'target_px': camera.project(target)[0],
            'origin_xy_m': fitted_origin[:2], 'iou': iou}


def block_vs_tool(part, rotation, tool, mat_z, image, camera, closing, max_shift_m=0.025):
    """Block centre relative to the tool point, in the gripper's closing/across axes.

    Fits the block silhouette (shift + yaw, finger pixels ignored) through the camera model.
    A wrong camera mount biases this alike for the demonstrations and for our runs, so
    compare it with a reference measured the same way (SERVO_REFERENCE), not with zero.
    `rotation` is the block rotation guess (faces square to `closing`), centred under
    `tool` at its resting height. Returns {'closing_m', 'across_m', 'dyaw_rad', 'iou'}.
    """
    from scipy.spatial.transform import Rotation
    from .parts import resting_height_m
    v = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[..., 2]
    origin = np.r_[np.asarray(tool, float)[:2], mat_z + resting_height_m(part, rotation)]
    mask = _blob_near(v > BLOCK_MIN_V, camera, origin)
    if mask is None:
        return None
    visible = v >= FINGER_MAX_V

    def pose(d):
        turn = Rotation.from_rotvec([0, 0, d[2]])
        return turn * rotation, origin + np.r_[d[0], d[1], 0.0]

    def loss(d):
        if np.hypot(d[0], d[1]) > max_shift_m or abs(d[2]) > math.radians(35):
            return 1.0
        predicted = _render(part, *pose(d), camera, mask.shape) & visible
        return -np.count_nonzero(predicted & mask) / max(1, np.count_nonzero(predicted | mask))

    best = None
    for start in ([0, 0, 0], [0, 0, math.radians(12)], [0, 0, -math.radians(12)],
                  [0.008, 0, 0], [-0.008, 0, 0], [0, 0.008, 0], [0, -0.008, 0]):
        start = np.asarray(start, float)
        fit = minimize(loss, start, method='Nelder-Mead', options={'initial_simplex': np.vstack(
            [start, start + np.diag([0.003, 0.003, math.radians(4)])]), 'xatol': 5e-5,
            'fatol': 1e-4, 'maxiter': 300})
        if best is None or fit.fun < best.fun:
            best = fit
    c = np.asarray(closing, float)[:2]
    c = c / np.linalg.norm(c)
    across = np.array([-c[1], c[0]])
    d = best.x[:2]
    dyaw = (best.x[2] + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return {'closing_m': float(d @ c), 'across_m': float(d @ across), 'dyaw_rad': float(dyaw),
            'iou': -float(best.fun)}


def segment(image):
    """(block, finger, mat) masks of a close wrist view by colour, robust to the gripper's
    shadow: the mat is teal, blocks are pale (white PLA; pink in the twin), fingers dark.
    Real, measured 2026-12-11 under the gripper: mat H~89 S~72 V~112, block S 25-36
    V 130-162, finger V~45.
    """
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    h, s, v = (hsv[..., k].astype(np.int16) for k in range(3))
    finger = v < 70
    # 2026-12-12 real: under brighter light the mat's saturation fell to ~29-46 (V ~115),
    # so S > 45 called most of the mat "block". The block stays far brighter (V ~250) and
    # pinkish (H ~171): the mat is teal hue, S > 20, not bright.
    mat = (h >= 70) & (h <= 110) & (s > 20) & (v < 200) & ~finger
    block = (v >= 100) & ((s < 60) | (v > 200)) & ~mat
    return block, finger, mat


def enclosed_dark_fraction(image, camera, point):
    """Pose-free rim check: dark pixels enclosed by the pale block blob nearest a World
    point, as a fraction of the filled blob. An upward socket's dark rim is enclosed by its
    white walls (real look-down views 0.10-0.11); a closed face shows none (0.0)."""
    block, _, _ = segment(image)
    mask = cv2.morphologyEx(np.uint8(block), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    filled = _blob_near(mask, camera, point)
    if filled is None:
        return None
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)[..., 0]
    dark = (lab < RIM_DARK_L) & filled & ~mask.astype(bool)
    return float(dark.sum() / max(1, filled.sum()))


def block_blob(image):
    """Largest pale blob of an (undistorted) wrist view: (cx, cy, angle_deg, area_px).

    angle_deg is the block's edge direction vs the image x axis, folded into [-45, 45),
    from the outline where it borders the mat (the image border and the fingers cut it).
    Pure image measurement, compared with the demonstrations' grasp views.
    """
    block, _, mat = segment(image)
    mask = cv2.morphologyEx(np.uint8(block), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    count, labels, stats, centres = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        return None
    i = 1 + int(np.argmax(stats[1:, 4]))
    if stats[i, 4] < 5000:
        return None
    blob = np.uint8(labels == i)
    contours, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    edge = max(contours, key=len)[:, 0, :]
    rows, cols = blob.shape
    near_mat = cv2.dilate(np.uint8(mat), np.ones((7, 7), np.uint8)).astype(bool)
    inside = ((edge[:, 0] > 3) & (edge[:, 0] < cols - 4) & (edge[:, 1] > 3)
              & (edge[:, 1] < rows - 4))
    own = edge[inside & near_mat[edge[:, 1], edge[:, 0]]]
    if len(own) < 40:
        return None
    return (float(centres[i][0]), float(centres[i][1]), float(_edge_angle(own)),
            int(stats[i, 4]))


def _edge_angle(points):
    """Dominant edge direction of an outline (deg, folded into [-45, 45)): histogram of
    the local tangent directions, weighted by length, mod 90 deg (box edges)."""
    p = points.astype(float)
    d = np.roll(p, -15, axis=0) - p  # 15 px spans: pixel steps would quantise the angle
    keep = (np.hypot(d[:, 0], d[:, 1]) > 12.0) & (np.hypot(d[:, 0], d[:, 1]) < 16.0)
    theta = np.degrees(np.arctan2(d[keep, 1], d[keep, 0])) % 90.0
    hist, bins = np.histogram(theta, bins=90, range=(0, 90))
    hist = np.convolve(np.r_[hist[-2:], hist, hist[:2]], np.ones(5), 'valid')
    k = int(np.argmax(hist))
    window = (theta - (k + 0.5) + 45) % 90 - 45
    near = np.abs(window) < 6
    angle = (k + 0.5) + (np.mean(window[near]) if near.any() else 0.0)
    return (angle + 45) % 90 - 45


def pixel_jacobian(camera, point, closing, step=0.002):
    """Image motion of a World point under small World moves (2x2, px per m) and the image
    rotation of a closing-axis edge per rad of World yaw (sign and gain)."""
    point = np.asarray(point, float)
    base = camera.project(point[None])[0]
    jac = np.zeros((2, 2))
    for k in range(2):
        d = np.zeros(3); d[k] = step
        jac[:, k] = (camera.project((point + d)[None])[0] - base) / step
    c = np.r_[np.asarray(closing, float)[:2], 0.0]
    c /= np.linalg.norm(c)

    def edge_angle(direction):
        a, b = camera.project(np.vstack([point - 0.01 * direction, point + 0.01 * direction]))
        return math.atan2(b[1] - a[1], b[0] - a[0])

    turn = 0.05
    rotated = np.array([c[0] * math.cos(turn) - c[1] * math.sin(turn),
                        c[0] * math.sin(turn) + c[1] * math.cos(turn), 0.0])
    gain = (edge_angle(rotated) - edge_angle(c)) / turn
    return jac, gain

