"""Find the T (male) and U (female) blocks in the fixed cameras and estimate their poses.

Pipeline (no learned models):
1. White-on-green segmentation inside the projected mat.
2. Pair blobs across camera3/camera4 by triangulation. A block's silhouette centre sits
   10-25 mm above the mat and both rays meet; flat tape and paper sit at ~0 mm or do not
   pair, so they are rejected (reasons are reported).
3. Fit every discrete resting state x (x, y, yaw) of both parts to the two silhouettes.
4. Female: decide the opening face from its dark rim; when the rim is hidden in both
   cameras, keep only faces that neither camera can see (the user's opposite-face rule).
   Male: report head centre, leg tip and leg axis.
5. Report graspable flat faces with World centres, normals and widths.
"""
from dataclasses import asdict, dataclass, field
import json

import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .cameras import triangulate
from .parts import FACES, GROUPS, resting_height_m, resting_rotation, STATES

# Segmentation (HSV, OpenCV ranges). Mat is cyan-green; blocks are low-saturation white.
WHITE_MAX_SATURATION = 108
WHITE_MIN_VALUE = 106
MIN_BLOB_AREA_PX = 450
# Pairing and tape rejection.
# 2026-12-12 real (081724Z): the socket at the docking spot paired at a 9.7 mm ray gap.
MAX_RAY_GAP_M = 0.012
MIN_CENTROID_HEIGHT_M = 0.006
# single_view_fallback (hardware): a pair just under MIN_CENTROID_HEIGHT_M (tape pairs sit
# near 0) is not dropped; the view farther from its image border is tried alone instead.
LOW_PAIR_FALLBACK_M = 0.003
MAX_CENTROID_HEIGHT_M = 0.035
UPSAMPLE = 2
PAD_PX = 12
# Fit acceptance.
MIN_FIT_IOU = 0.6
RIM_DARK_RATIO = 0.6
RIM_MIN_HULL_FRACTION = 0.08
RIM_MAX_FILL = 0.55
RIM_CLEAR_COS = 0.5
RIM_MIN_MARGIN = 0.1
SINGLE_CAMERA_MIN_AREA_PX = 700
SINGLE_CAMERA_MIN_IOU = 0.8


@dataclass
class GraspFace:
    """A flat face pair a parallel gripper can close on."""

    faces: tuple
    center_m: list
    closing_axis: list  # unit World vector between the two faces
    width_m: float
    face_normal_up: bool  # both faces vertical (usable from a top-down approach)


@dataclass
class Block:
    """Estimated pose of one block in the World frame (metres)."""

    kind: str
    state: str
    position_m: list  # part origin (centre of the STL bottom face)
    quat_wxyz: list
    yaw_rad: float
    fit_iou: dict
    cameras: list
    fit_margin: float  # loss gap to the best other part kind
    opening: dict = field(default_factory=dict)
    head_center_m: list = None
    leg_tip_m: list = None
    leg_axis: list = None
    grasp_faces: list = field(default_factory=list)
    alternatives: list = field(default_factory=list)

    def to_json(self):
        """Plain-JSON representation."""
        return json.loads(json.dumps(asdict(self), default=_plain))


def _plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer, np.bool_)):
        return value.item()
    raise TypeError(type(value))


# ----------------------------------------------------------------------------- segmentation
def white_mask(image):
    """Binary mask of low-saturation bright pixels (blocks, tape, paper)."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = np.uint8((hsv[..., 1] <= WHITE_MAX_SATURATION) & (hsv[..., 2] >= WHITE_MIN_VALUE))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def mat_mask(camera, config, inset_m=0.004):
    """Image region covered by the mat top (blocks must stand on it)."""
    width, depth, thickness = config['mat_m']
    table = config['table_m'][0]
    x0 = config.get('mat_left_margin_m', (table - width) / 2) - (table - width) / 2
    corners = np.array([[x0 + sx * (width / 2 - inset_m), sy * (depth / 2 - inset_m), thickness]
                        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    pix = camera.project(corners)
    w, h = camera.resolution
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.rint(pix).astype(np.int32), 1)
    return mask


def blobs(image, camera, config):
    """White connected components on the mat with centroid, bbox and mask."""
    mask = white_mask(image) & mat_mask(camera, config)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    found = []
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if area < MIN_BLOB_AREA_PX:
            continue
        found.append({'area': int(area), 'center_px': centroids[i].tolist(),
                      'bbox': (int(x), int(y), int(w), int(h)),
                      'touches_border': bool(x == 0 or y == 0 or x + w >= image.shape[1]
                                             or y + h >= image.shape[0]),
                      'mask': labels == i})
    return found


def _border_margin(blob, camera):
    x, y = blob['center_px']
    w, h = camera.resolution
    return min(x, y, w - 1 - x, h - 1 - y)


def pair_blobs(found, cameras, mat_z, images=None, single_view_fallback=False):
    """Associate blobs across the two fixed cameras; reject flat or inconsistent ones."""
    names = list(cameras)
    a, b = names
    pairs, rejected, used_b = [], [], set()
    options = []
    for i, p in enumerate(found[a]):
        for j, q in enumerate(found[b]):
            if p['touches_border'] or q['touches_border']:
                continue  # a cut silhouette biases its centroid; use the other view alone
            point, gap = triangulate(cameras[a], p['center_px'], cameras[b], q['center_px'])
            options.append((gap, i, j, point))
    used_a = set()
    for gap, i, j, point in sorted(options):
        if i in used_a or j in used_b:
            continue
        height = point[2] - mat_z
        if gap > MAX_RAY_GAP_M:
            continue
        if single_view_fallback and LOW_PAIR_FALLBACK_M <= height < MIN_CENTROID_HEIGHT_M:
            # Likely a block near a view edge with a biased centroid: keep the better view
            # unused so the one-camera path below (stricter fit) can still accept it.
            keep_a = _border_margin(found[a][i], cameras[a]) >= _border_margin(found[b][j],
                                                                              cameras[b])
            if keep_a:
                used_b.add(j)
            else:
                used_a.add(i)
            rejected.append({'reason': 'low pair; trying the single view',
                             'height_m': float(height), 'xy_m': point[:2].tolist(),
                             'kept_view': a if keep_a else b})
            continue
        if not MIN_CENTROID_HEIGHT_M <= height <= MAX_CENTROID_HEIGHT_M:
            rejected.append({'reason': 'flat or out-of-range height (tape/paper)',
                             'height_m': float(height), 'xy_m': point[:2].tolist()})
            if height < MIN_CENTROID_HEIGHT_M:
                used_a.add(i)  # flat: tape or paper on the mat, both views of it
                used_b.add(j)
            # Too high: two unrelated rays met by chance (real 081724Z: the socket in camera3
            # and the tape in camera4 met 93 mm above the mat at a 0.4 mm gap). Keep both
            # blobs for their true partners later in the gap order.
            continue
        used_a.add(i)
        used_b.add(j)
        pairs.append({a: found[a][i], b: found[b][j], 'xyz_m': point, 'gap_m': gap})
    for name, used in ((a, used_a), (b, used_b)):
        other = cameras[b if name == a else a]
        for k, blob in enumerate(found[name]):
            if k in used:
                continue
            # A tall block seen by one camera only: allowed if the other camera cannot see it.
            guess = cameras[name].pixel_on_plane(blob['center_px'], mat_z + 0.012)
            other_name = b if name == a else a
            reason = _single_camera_conflict(blob, guess, other, images, other_name)
            if reason is None:
                pairs.append({name: blob, 'xyz_m': guess, 'gap_m': None})
            else:
                rejected.append({'reason': f'unpaired blob in {name}: {reason}',
                                 'area_px': blob['area'], 'xy_m': guess[:2].tolist()})
    return pairs, rejected


def _single_camera_conflict(blob, guess, other, images, other_name):
    """Why a one-camera blob cannot be a block, or None if it may be one.

    Allowed when the other camera cannot see the spot (outside its view) or sees white
    there that is merged with something else (robot, other block). Rejected when the
    other camera sees bare mat at the spot, i.e. the blob is flat or a reflection.
    """
    if blob['area'] < SINGLE_CAMERA_MIN_AREA_PX:
        return 'too small'
    if blob['touches_border']:
        return 'cut by the image border'
    pix = other.project(guess)[0]
    w, h = other.resolution
    if not (np.all(np.isfinite(pix)) and 0 <= pix[0] < w and 0 <= pix[1] < h):
        return None
    if images is None:
        return 'other camera unavailable'
    x, y = np.rint(pix).astype(int)
    window = white_mask(images[other_name])[max(0, y - 12):y + 13, max(0, x - 12):x + 13]
    return None if window.mean() >= 0.3 else 'other camera sees bare mat there'


# ------------------------------------------------------------------------------- pose fitting
CENTROID_MM = {part: np.mean(np.vstack(groups), axis=0) for part, groups in GROUPS.items()}


def _crop(mask, bbox, shape):
    x, y, w, h = bbox
    x0, y0 = max(0, x - PAD_PX), max(0, y - PAD_PX)
    x1, y1 = min(shape[1], x + w + PAD_PX), min(shape[0], y + h + PAD_PX)
    roi = (x0, y0, x1 - x0, y1 - y0)
    crop = np.uint8(mask[y0:y1, x0:x1])
    return roi, cv2.resize(crop, None, fx=UPSAMPLE, fy=UPSAMPLE,
                           interpolation=cv2.INTER_NEAREST).astype(bool)


def _pose(part, state, q, mat_z):
    rotation = resting_rotation(part, state, np.radians(q[2]))
    return rotation, np.r_[q[0], q[1], mat_z + resting_height_m(part, rotation)]


def render_silhouette(part, rotation, position, camera, roi, shape):
    """Silhouette of a part (convex groups) inside an image ROI, upsampled."""
    x, y = roi[:2]
    out = np.zeros(shape, np.uint8)
    for group in GROUPS[part]:
        pix = camera.project(rotation.apply(group) / 1000.0 + position)
        if not np.all(np.isfinite(pix)):
            return out.astype(bool)
        pix = (pix - [x, y] + .5) * UPSAMPLE - .5
        cv2.fillConvexPoly(out, cv2.convexHull(np.rint(pix).astype(np.int32)), 1)
    return out.astype(bool)


def _iou(a, b):
    return np.count_nonzero(a & b) / max(1, np.count_nonzero(a | b))


def fit_states(part, measured, cameras, guess_xy, mat_z, states=None):
    """Best (loss, state, q) per state; q = (x m, y m, yaw deg)."""
    def loss(q, state):
        rotation, position = _pose(part, state, q, mat_z)
        return 1 - np.mean([_iou(render_silhouette(part, rotation, position, cameras[c],
                                                   roi, mask.shape), mask)
                            for c, (roi, mask) in measured.items()])

    results = []
    for state, _ in STATES[part]:
        if states is not None and state not in states:
            continue
        # Start with the part's volume centre (not its origin) on the observed centre.
        coarse = []
        for yaw in range(-180, 180, 15):
            rotation = resting_rotation(part, state, np.radians(yaw))
            offset = rotation.apply(CENTROID_MM[part])[:2] / 1000.0
            coarse.append([guess_xy[0] - offset[0], guess_xy[1] - offset[1], yaw])
        ordered = sorted(coarse, key=lambda q: loss(q, state))
        # One start per quarter turn keeps faces that differ only by 90 deg yaw apart.
        starts = []
        for k in range(4):
            starts.append(next(q for q in ordered if (q[2] - k * 90 + 225) % 360 < 90))
        for q in starts:
            simplex = np.asarray(q) + np.array([[0, 0, 0], [.003, 0, 0], [0, .003, 0],
                                                [0, 0, 6]])
            out = minimize(loss, q, args=(state,), method='Nelder-Mead',
                           options={'initial_simplex': simplex, 'maxiter': 160,
                                    'xatol': 5e-5, 'fatol': 2e-4})
            results.append((float(out.fun), state, np.asarray(out.x)))
    return sorted(results, key=lambda r: r[0])


# ------------------------------------------------------------------------------ female rim
def _dark_mask(image, blob_mask):
    """Clearly dark pixels inside the eroded block silhouette (socket rim and walls)."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(float)
    hull = np.zeros(gray.shape, np.uint8)
    contours, _ = cv2.findContours(np.uint8(blob_mask), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    cv2.fillConvexPoly(hull, cv2.convexHull(max(contours, key=cv2.contourArea)), 1)
    inner = cv2.erode(hull, np.ones((5, 5), np.uint8)).astype(bool)
    white = np.median(gray[blob_mask])
    return (gray < RIM_DARK_RATIO * white) & inner


def rim_hull(image, blob_mask):
    """Return the hull of a thin dark rim inside the block, or None."""
    dark = np.uint8(_dark_mask(image, blob_mask))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
    blob_area = float(blob_mask.sum())
    best, largest = None, 0.0
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] < 15:
            continue
        points = np.argwhere(labels == i)[:, ::-1].astype(np.int32)
        hull = cv2.convexHull(points)
        hull_area = cv2.contourArea(hull)
        if hull_area < RIM_MIN_HULL_FRACTION * blob_area:
            continue
        fill = stats[i, cv2.CC_STAT_AREA] / max(hull_area, 1.0)
        if fill > RIM_MAX_FILL:
            continue  # solid shadow or dark face, not a ring
        if hull_area > largest:
            best, largest = hull, hull_area
    return best


def find_rim(image, blob_mask):
    """Return (centroid_px, size_px) of a thin dark rim, or None."""
    hull = rim_hull(image, blob_mask)
    if hull is None:
        return None
    moments = cv2.moments(hull)
    centroid = (moments['m10'] / moments['m00'], moments['m01'] / moments['m00'])
    return centroid, float(np.sqrt(cv2.contourArea(hull)))


def opening_evidence(rims, cameras, rotation, position):
    """Per-camera agreement (0/1) of a female pose with the detected rims."""
    normal = rotation.apply([0, 0, 1])
    center = rotation.apply([0, 0, 27.0]) / 1000.0 + position
    scores, visible, clear = {}, [], []
    any_rim = any(r is not None for r in rims.values())
    for name, rim in rims.items():
        faces = cameras[name].faces_camera(center, normal, min_cos=0.15)
        if faces:
            visible.append(name)
        if cameras[name].faces_camera(center, normal, min_cos=RIM_CLEAR_COS):
            clear.append(name)
        if rim is None:
            # A rim found in the other camera makes this miss weak evidence only.
            scores[name] = (0.5 if any_rim else 0.0) if faces else 1.0
            continue
        pix = cameras[name].project(center)[0]
        if not (faces and np.all(np.isfinite(pix))):
            scores[name] = 0.0
            continue
        closeness = float(np.exp(-(np.linalg.norm(pix - rim[0]) / (0.35 * rim[1])) ** 2))
        scores[name] = closeness * (1.0 if name in clear else 0.6)
    return scores, visible, clear


# ------------------------------------------------------------------------------ descriptors
def grasp_faces(part, rotation, position):
    """Opposite face pairs of the part (head only for the male) as gripper targets."""
    faces = {f.name: f for f in FACES[part]}
    prefix = 'head' if part == 'male' else ''
    out = []
    for axis in ('x', 'y', 'z'):
        a, b = faces[f'{prefix}+{axis}'], faces[f'{prefix}-{axis}']
        ca = rotation.apply(a.center) / 1000.0 + position
        cb = rotation.apply(b.center) / 1000.0 + position
        closing = (ca - cb) / np.linalg.norm(ca - cb)
        out.append(GraspFace((a.name, b.name), ((ca + cb) / 2).tolist(), closing.tolist(),
                             float(np.linalg.norm(ca - cb)), bool(abs(closing[2]) < 0.26)))
    return out


def describe(kind, state, q, loss, cameras, measured, mat_z, margin, images, blob_masks,
             ranked):
    """Build the Block estimate, including the opening analysis for the female."""
    rotation, position = _pose(kind, state, q, mat_z)
    fit = {c: _iou(render_silhouette(kind, rotation, position, cameras[c], roi, mask.shape),
                   mask) for c, (roi, mask) in measured.items()}
    block = Block(kind, state, position.tolist(), np.roll(rotation.as_quat(), 1).tolist(),
                  float(np.radians(q[2])), fit, list(measured), float(margin))
    if kind == 'female':
        block.opening = analyse_opening(images, blob_masks, cameras, ranked, mat_z, loss)
        best = block.opening['best']
        rotation, position = _pose('female', best['state'], best['q'], mat_z)
        block.state = best['state']
        block.position_m = position.tolist()
        block.quat_wxyz = np.roll(rotation.as_quat(), 1).tolist()
        block.yaw_rad = float(np.radians(best['q'][2]))
        block.fit_iou = {c: _iou(render_silhouette('female', rotation, position, cameras[c],
                                                   roi, mask.shape), mask)
                         for c, (roi, mask) in measured.items()}
    else:
        leg_axis = rotation.apply([0, 0, 1])
        block.head_center_m = (rotation.apply([0, 0, 4.5]) / 1000.0 + position).tolist()
        block.leg_tip_m = (rotation.apply([0, 0, 26.0]) / 1000.0 + position).tolist()
        block.leg_axis = leg_axis.tolist()
    block.grasp_faces = [asdict(g) for g in grasp_faces(kind, rotation, position)]
    block.alternatives = [{'state': s, 'loss': round(l_, 4)} for l_, s, _ in ranked[:6]]
    return block


def analyse_opening(images, blob_masks, cameras, ranked, mat_z, best_loss):
    """Choose the female pose whose socket rim explains the image, or list the candidates."""
    near = [r for r in ranked if r[0] <= best_loss + 0.05][:24]
    rims = {name: find_rim(images[name], mask) for name, mask in blob_masks.items()}
    scored = []
    for loss, state, q in near:
        rotation, position = _pose('female', state, q, mat_z)
        scores, visible, clear = opening_evidence(rims, cameras, rotation, position)
        direction = rotation.apply([0, 0, 1])
        scored.append({'state': state, 'q': q.tolist(), 'loss': loss,
                       'rim_score': float(np.mean(list(scores.values()))),
                       'rim_visible_in': visible, 'rim_clear_in': clear,
                       'direction': direction.tolist()})
    scored.sort(key=lambda s: (-s['rim_score'], s['loss']))
    best = scored[0]
    seen = any(r is not None for r in rims.values()) and bool(best['rim_visible_in'])
    if seen:
        rivals = [s for s in scored[1:]
                  if np.dot(s['direction'], best['direction']) < 0.7]
        margin = best['rim_score'] - (rivals[0]['rim_score'] if rivals else 0.0)
        status = 'seen' if margin >= RIM_MIN_MARGIN else 'ambiguous'
        candidates = [best['direction']]
    else:
        # No rim anywhere: the opening is on a face no camera sees squarely (it could
        # still be a face seen at a grazing angle, where the rim is too thin to find).
        hidden = [s for s in scored if not s['rim_clear_in']]
        directions = []
        for s in hidden:
            if not any(np.dot(s['direction'], d) > 0.7 for d in directions):
                directions.append(s['direction'])
        status, candidates = 'hidden', directions
        prefer = next((s for s in hidden if s['state'] == 'opening_down'), None)
        best = prefer or (hidden[0] if hidden else best)
    up = None
    if status == 'seen':
        up = bool(best['direction'][2] > 0.9)
    elif status == 'hidden' and all(d[2] < 0.9 for d in candidates):
        up = False
    return {'status': status, 'up': up, 'direction': best['direction'],
            'rims_px': {n: (None if r is None else [list(r[0]), r[1]]) for n, r in rims.items()},
            'candidates': candidates, 'rim_score': best['rim_score'],
            'best': {'state': best['state'], 'q': best['q']}}


# ---------------------------------------------------------------------------------- entry
def detect_blocks(images, cameras, config, single_view_fallback=False):
    """Return (blocks, diagnostics) from BGR images keyed by fixed camera name."""
    mat_z = config['mat_m'][2]
    found = {name: blobs(images[name], cameras[name], config) for name in cameras}
    pairs, rejected = pair_blobs(found, cameras, mat_z, images, single_view_fallback)
    candidates = []
    for pair in pairs:
        shape = next(iter(images.values())).shape
        measured = {c: _crop(pair[c]['mask'], pair[c]['bbox'], shape)
                    for c in cameras if c in pair}
        guess = pair['xyz_m'][:2]
        fits = {kind: fit_states(kind, measured, cameras, guess, mat_z)
                for kind in ('female', 'male')}
        candidates.append((pair, measured, fits))
    blocks = assign(candidates, images, cameras, mat_z)
    accepted = []
    for block, (pair, _, _) in zip(blocks, candidates):
        threshold = MIN_FIT_IOU if len(block.cameras) > 1 else SINGLE_CAMERA_MIN_IOU
        if (single_view_fallback and len(block.cameras) > 1
                and min(block.fit_iou.values()) < threshold
                and max(block.fit_iou.values()) >= SINGLE_CAMERA_MIN_IOU):
            # One view fits well, the other not (calibration near a view edge): refit with
            # the good view alone and hold it to the one-camera threshold.
            good = max(block.fit_iou, key=block.fit_iou.get)
            single = {good: pair[good], 'xyz_m': pair['xyz_m'], 'gap_m': None}
            shape = next(iter(images.values())).shape
            measured = {good: _crop(pair[good]['mask'], pair[good]['bbox'], shape)}
            fits = {kind: fit_states(kind, measured, cameras, pair['xyz_m'][:2], mat_z)
                    for kind in ('female', 'male')}
            refit = assign([(single, measured, fits)], images, cameras, mat_z)
            if refit and min(refit[0].fit_iou.values()) >= SINGLE_CAMERA_MIN_IOU:
                rejected.append({'reason': 'one view fit poorly; kept the other view',
                                 'kind': block.kind, 'iou': block.fit_iou, 'kept_view': good})
                accepted.append(refit[0])
                continue
        if min(block.fit_iou.values()) < threshold:
            rejected.append({'reason': 'poor silhouette fit', 'kind': block.kind,
                             'xy_m': block.position_m[:2], 'iou': block.fit_iou})
        else:
            accepted.append(block)
    return accepted, {'rejected': rejected,
                      'blobs': {n: len(v) for n, v in found.items()}}


def assign(candidates, images, cameras, mat_z):
    """Give each blob a part kind; with two blobs use the best joint assignment."""
    def best(fits, kind):
        return fits[kind][0]

    labels = []
    if len(candidates) == 2:
        (_, _, f0), (_, _, f1) = candidates
        one = best(f0, 'male')[0] + best(f1, 'female')[0]
        two = best(f0, 'female')[0] + best(f1, 'male')[0]
        labels = ['male', 'female'] if one <= two else ['female', 'male']
    else:
        labels = [min(('male', 'female'), key=lambda k: best(f, k)[0])
                  for _, _, f in candidates]
    out = []
    for (pair, measured, fits), kind in zip(candidates, labels):
        other = 'female' if kind == 'male' else 'male'
        loss, state, q = fits[kind][0]
        margin = fits[other][0][0] - loss
        masks = {c: pair[c]['mask'] for c in cameras if c in pair}
        out.append(describe(kind, state, q, loss, cameras, measured, mat_z, margin, images,
                            masks, fits[kind]))
    return out


# ------------------------------------------------------------------------- verification
# Real Task_5 frames (53 episodes): inserted IoU 0.854-0.899 with gain 0.068-0.110 over the
# socket alone; socket-alone frames gain <= 0.002. Twin: inserted 0.92-0.98.
ASSEMBLED_MIN_IOU = 0.84
ASSEMBLED_MIN_GAIN = 0.04


def _stack_silhouette(q, head_turn, camera, roi, shape, mat_z, with_male=True):
    """Socket opening up at q = (x, y, yaw deg), optionally with the T inserted leg-down."""
    yaw = np.radians(q[2])
    female = Rotation.from_euler('z', yaw)
    out = render_silhouette('female', female, np.r_[q[0], q[1], mat_z], camera, roi, shape)
    if with_male:
        male = Rotation.from_euler('z', yaw + head_turn) * Rotation.from_euler('x', 180,
                                                                               degrees=True)
        out |= render_silhouette('male', male, np.r_[q[0], q[1], mat_z + 0.036], camera, roi,
                                 shape)
    return out


def assembly_check(images, cameras, config, xy, yaw_rad, min_iou=ASSEMBLED_MIN_IOU):
    """Compare 'T inserted in the socket' with 'socket alone' on the blob at xy.

    Returns {'assembled': bool, 'iou_assembled', 'iou_socket', 'xy_m', 'yaw_rad'}.
    """
    mat_z = config['mat_m'][2]
    measured = {}
    for name, camera in cameras.items():
        centre = camera.project(np.r_[xy, mat_z + 0.015])[0]
        found = blobs(images[name], camera, config)
        hit = [b for b in found if np.isfinite(centre).all()
               and b['mask'][int(np.clip(centre[1], 0, b['mask'].shape[0] - 1)),
                             int(np.clip(centre[0], 0, b['mask'].shape[1] - 1))]]
        if hit:
            shape_px = images[name].shape
            measured[name] = _crop(hit[0]['mask'], hit[0]['bbox'], shape_px)
    if not measured:
        return {'assembled': False, 'reason': 'no blob at the socket'}

    def best(with_male):
        result = None
        for turn in ((0.0, np.pi / 2) if with_male else (0.0,)):
            def loss(q):
                return -np.mean([_iou(_stack_silhouette(q, turn, cameras[c], roi, m.shape,
                                                        mat_z, with_male), m)
                                 for c, (roi, m) in measured.items()])
            start = np.r_[xy, np.degrees(yaw_rad)]
            fit = minimize(loss, start, method='Nelder-Mead',
                           options={'initial_simplex': np.vstack(
                                        [start, start + np.diag([0.002, 0.002, 4.0])]),
                                    'xatol': 1e-4, 'fatol': 1e-4, 'maxiter': 150})
            if result is None or fit.fun < result.fun:
                result = fit
        return -float(result.fun), result.x

    iou_assembled, q = best(True)
    iou_socket, _ = best(False)
    return {'assembled': bool(iou_assembled >= min_iou
                              and iou_assembled - iou_socket >= ASSEMBLED_MIN_GAIN),
            'iou_assembled': iou_assembled, 'iou_socket': iou_socket,
            'xy_m': q[:2].tolist(), 'yaw_rad': float(np.radians(q[2])),
            'cameras': list(measured)}


def rebuild_block(block, xy, yaw_rad, mat_z, state=None):
    """Copy of a Block moved to a refined (x, y, yaw), optionally in another state."""
    import copy
    state = state or block.state
    rotation, position = _pose(block.kind, state, (xy[0], xy[1], np.degrees(yaw_rad)), mat_z)
    new = copy.deepcopy(block)
    new.state = state
    new.position_m = position.tolist()
    new.quat_wxyz = np.roll(rotation.as_quat(), 1).tolist()
    new.yaw_rad = float(yaw_rad)
    if block.kind == 'male':
        new.head_center_m = (rotation.apply([0, 0, 4.5]) / 1000.0 + position).tolist()
        new.leg_tip_m = (rotation.apply([0, 0, 26.0]) / 1000.0 + position).tolist()
        new.leg_axis = rotation.apply([0, 0, 1]).tolist()
    else:
        new.opening = dict(new.opening, direction=rotation.apply([0, 0, 1]).tolist())
    new.grasp_faces = [asdict(g) for g in grasp_faces(block.kind, rotation, position)]
    return new
