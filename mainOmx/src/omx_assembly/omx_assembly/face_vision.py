"""Fit the U socket's projected planes and aperture to oriented wrist-image edges."""

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.ndimage import map_coordinates
from scipy.optimize import minimize

from .parts import FACES, OPENING_FACE, SOCKET_HALF_MM
from .perception import rim_hull
from .wrist import segment

DIRECTIONS = 8
EDGE_SAMPLES = np.linspace(0.10, 0.90, 17)
EDGE_TOLERANCE_PX = 4.0
UNMATCHED_COST_PX = 12.0
FRAME_MARGIN_PX = 6
OUTLINE_INLIER_PX = 2.5


@dataclass(frozen=True)
class Projection:
    faces: dict
    aperture: np.ndarray | None


@dataclass(frozen=True)
class FaceFit:
    projection: Projection
    white_outline: np.ndarray | None
    outer_segments: tuple
    frame_cut_sides: tuple
    search_cut: bool
    support: dict
    observed_segments: dict
    shift: np.ndarray
    aperture_status: str
    aperture_center_px: np.ndarray | None

    @property
    def outline_clipped(self):
        return bool(self.frame_cut_sides or self.search_cut)


def _inside_frame(x, y, width, height):
    margin = FRAME_MARGIN_PX
    return (x >= margin) & (x < width - margin) & (y >= margin) & (y < height - margin)


def project_socket_top(camera, rotation, origin):
    """Project the physical top face in the workspace and its rim if it opens up."""
    faces = {}
    aperture = None
    face = max(FACES['female'], key=lambda f: rotation.apply(f.normal)[2])
    normal = np.asarray(face.normal)
    center = np.asarray(face.center)
    world_center = rotation.apply(center / 1000) + origin
    if not camera.faces_camera(world_center, rotation.apply(normal), min_cos=0.08):
        return Projection(faces, aperture)
    axes = np.eye(3)[normal == 0]
    signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    corners = center + (signs * (np.asarray(face.size) / 2)) @ axes
    vertices = camera.project(rotation.apply(corners / 1000) + origin)
    if np.isfinite(vertices).all():
        faces[face.name] = vertices
        if face.name == OPENING_FACE:
            square = center + (signs * SOCKET_HALF_MM) @ axes
            rim = camera.project(rotation.apply(square / 1000) + origin)
            if np.isfinite(rim).all():
                aperture = rim
    return Projection(faces, aperture)


def _flow_projection(old_gray, gray, projection):
    """Warp the previous top face using checked correspondences from its image region."""
    height, width = gray.shape
    polygon = next(iter(projection.faces.values()))
    mask = np.zeros_like(old_gray)
    cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 255)
    points = cv2.goodFeaturesToTrack(old_gray, 80, 0.015, 5, mask=mask)
    if points is None or len(points) < 6:
        return None, 0
    options = dict(winSize=(23, 23), maxLevel=3)
    moved, forward, _ = cv2.calcOpticalFlowPyrLK(old_gray, gray, points, None, **options)
    if moved is None or forward is None:
        return None, 0
    points, moved = points[forward.ravel() == 1], moved[forward.ravel() == 1]
    if len(points) < 6:
        return None, 0
    returned, backward, _ = cv2.calcOpticalFlowPyrLK(gray, old_gray, moved, None, **options)
    if returned is None or backward is None:
        return None, 0
    stable = (backward.ravel() == 1) & (np.linalg.norm((returned - points)[:, 0], axis=1) < 1.5)
    stable &= _inside_frame(*moved[:, 0].T, width, height)
    points, moved = points[stable, 0], moved[stable, 0]
    if len(points) < 6:
        return None, 0
    matrix, inliers = cv2.estimateAffinePartial2D(points, moved, method=cv2.RANSAC,
                                                   ransacReprojThreshold=2.5)
    if matrix is None or inliers is None:
        return None, 0
    points = points[inliers.ravel() == 1]
    if len(points) < 6 or len(points) < len(inliers) * 0.65:
        return None, 0
    spread = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)[-1] / np.sqrt(len(points))
    scale = np.linalg.norm(matrix[:, 0])
    if spread < 5 or not 0.8 <= scale <= 1.25:
        return None, 0
    if abs(np.arctan2(matrix[1, 0], matrix[0, 0])) > 0.25:
        return None, 0

    def warp(vertices):
        return vertices @ matrix[:, :2].T + matrix[:, 2]

    name = next(iter(projection.faces))
    aperture = None if projection.aperture is None else warp(projection.aperture)
    return Projection({name: warp(polygon)}, aperture), len(points)


def top_face_status(fit):
    if fit is None:
        return 'unavailable'
    edges = next(hits for name, hits in fit.support.items() if name != 'aperture')
    if any(a and b for a, b in zip(edges, np.roll(edges, 1))):
        return 'observed'
    return 'partial' if any(edges) else 'inferred'


def top_outline_delta_xy(camera, rotation, origin, fit):
    """Recover a horizontal translation from an observed top face, in world metres."""
    if top_face_status(fit) != 'observed':
        return None
    name, polygon = next(iter(fit.projection.faces.items()))
    face = next(face for face in FACES['female'] if face.name == name)
    center = origin + rotation.apply(np.asarray(face.center) / 1000)
    if camera.position[2] <= center[2] or any(camera.ray(pixel)[2] >= -1e-6 for pixel in polygon):
        return None
    points = [camera.pixel_on_plane(pixel, center[2]) for pixel in polygon]
    delta_xy = np.mean(points, axis=0)[:2] - center[:2]
    return delta_xy if np.isfinite(delta_xy).all() else None


class TopFaceTracker:
    """Recheck the top face in every image and use recent frames to seed the fit."""

    def __init__(self):
        self.gray = None
        self.projection = None
        self.missed = 0

    def update(self, image, prior):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        propagated, count = None, 0
        if (self.projection is not None and self.gray.shape == gray.shape
                and self.missed < 3 and prior.faces.keys() == self.projection.faces.keys()):
            propagated, count = _flow_projection(self.gray, gray, self.projection)
        fit = fit_socket_faces(image, propagated or prior, strict_outline=True,
                               previous=np.zeros(4) if propagated is not None else None)
        if propagated is not None and top_face_status(fit) != 'observed':
            # Reacquire from the independent camera/held prior when flow has drifted.
            delta = (next(iter(propagated.faces.values())) - next(iter(prior.faces.values())))
            if np.mean(np.linalg.norm(delta, axis=1)) > 18:
                fresh = fit_socket_faces(image, prior, strict_outline=True)
                if top_face_status(fresh) == 'observed':
                    fit, count = fresh, 0
        self.missed = 0 if top_face_status(fit) == 'observed' else self.missed + 1
        self.gray = gray
        self.projection = None if fit is None else fit.projection
        return fit, count


def _distance_fields(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(gray, 26, 74) > 0
    dx = cv2.Sobel(gray, cv2.CV_32F, 1, 0)
    dy = cv2.Sobel(gray, cv2.CV_32F, 0, 1)
    tangent = (np.arctan2(dy, dx) + np.pi / 2) % np.pi
    fields = []
    for k in range(DIRECTIONS):
        angle = k * np.pi / DIRECTIONS
        deviation = abs((tangent - angle + np.pi / 2) % np.pi - np.pi / 2)
        samples = edges & (deviation <= np.pi / 8)
        margin = FRAME_MARGIN_PX
        samples[:margin] = samples[-margin:] = False
        samples[:, :margin] = samples[:, -margin:] = False
        fields.append(cv2.distanceTransform((~samples).astype(np.uint8), cv2.DIST_L2, 5))
    return np.stack(fields)


def _points(projection):
    polygons = dict(projection.faces)
    if projection.aperture is not None:
        polygons['aperture'] = projection.aperture
    return polygons


def _transform(projection, pivot, parameters):
    dx, dy, radians, log_scale = parameters
    c, s = np.cos(radians), np.sin(radians)
    linear = np.exp(log_scale) * np.array([[c, -s], [s, c]])

    def warp(vertices):
        return (vertices - pivot) @ linear.T + pivot + [dx, dy]

    faces = {label: warp(vertices) for label, vertices in projection.faces.items()}
    aperture = warp(projection.aperture) if projection.aperture is not None else None
    return Projection(faces, aperture)


def _sample_evidence(projection, fields):
    names, polygons = zip(*_points(projection).items())
    start = np.stack(polygons)
    end = np.roll(start, -1, axis=1)
    delta = end - start
    direction = np.arctan2(delta[:, :, 1], delta[:, :, 0]) % np.pi
    orientation = np.broadcast_to(np.rint(direction * DIRECTIONS / np.pi).astype(int)[:, :, None]
                                  % DIRECTIONS, (len(names), 4, len(EDGE_SAMPLES)))
    samples = start[:, :, None, :] + delta[:, :, None, :] * EDGE_SAMPLES[None, None, :, None]
    x, y = samples[..., 0], samples[..., 1]
    _, height, width = fields.shape
    visible = _inside_frame(x, y, width, height)
    distance = map_coordinates(fields, [orientation, y, x], order=1, mode='constant',
                               cval=UNMATCHED_COST_PX, prefilter=False)
    return names, visible, distance


def _intersect_diagonals(corners):
    a, b, c, d = corners
    try:
        t, _ = np.linalg.solve(np.column_stack((c - a, b - d)), b - a)
        return a + t * (c - a)
    except np.linalg.LinAlgError:
        return corners.mean(axis=0)


def _refine_dark_rim(image, corners):
    """Match the dark stripe along each projected rim edge, excluding solid shadows."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    height, width = gray.shape
    center = corners.mean(axis=0)
    shifted_lines, matched = [], []
    for start, end in zip(corners, np.roll(corners, -1, axis=0)):
        delta = end - start
        length = np.linalg.norm(delta)
        if length < 12:
            return corners, np.zeros((4, len(EDGE_SAMPLES)), dtype=bool)
        normal = np.array([-delta[1], delta[0]]) / length
        normal *= np.sign((center - start) @ normal)
        offsets = np.linspace(-min(48, 0.21 * length), min(48, 0.21 * length), 31)
        points = start + offsets[:, None, None] * normal + EDGE_SAMPLES[None, :, None] * delta
        sample_width = np.clip(length * 0.065, 5.0, 15.0)
        across = points[:, :, None, :] + np.array([-sample_width, 0, sample_width])[None, None, :, None] * normal
        x, y = across[..., 0], across[..., 1]
        valid = _inside_frame(x, y, width, height).all(axis=-1)
        outside, ridge, inside = np.moveaxis(map_coordinates(gray, [y, x], order=1,
                                                             prefilter=False), -1, 0)
        contrast = np.minimum(outside - ridge, inside - ridge)
        hits = valid & (outside - ridge >= 18) & (inside - ridge >= 11)
        quality = np.sum(np.where(hits, np.minimum(contrast, 45), 0), axis=1)
        quality -= np.abs(offsets) * 1.6
        index = int(np.argmax(quality))
        credible = hits[index].sum() >= 5
        shift = offsets[index] * normal if credible else np.zeros(2)
        shifted_lines.append((start + shift, end + shift))
        matched.append(hits[index] if credible else np.zeros(len(EDGE_SAMPLES), dtype=bool))
    adjusted = []
    for (a, b), (c, d) in zip(shifted_lines[-1:] + shifted_lines[:-1], shifted_lines):
        try:
            t, _ = np.linalg.solve(np.column_stack((b - a, c - d)), c - a)
        except np.linalg.LinAlgError:
            return corners, np.zeros((4, len(EDGE_SAMPLES)), dtype=bool)
        adjusted.append(a + t * (b - a))
    points = np.stack(adjusted)
    old_area = cv2.contourArea(corners.astype(np.float32))
    new_area = cv2.contourArea(points.astype(np.float32))
    if (not cv2.isContourConvex(points.astype(np.float32))
            or new_area < 0.45 * old_area or new_area > 1.9 * old_area):
        return corners, np.zeros((4, len(EDGE_SAMPLES)), dtype=bool)
    return points, np.stack(matched)


def _ransac_segments(points):
    """Fit long, contiguous lines to outer contour pixels and refine the inliers."""
    rng = np.random.default_rng(0)
    segments = []
    for _ in range(6):
        if len(points) < 20:
            break
        pairs = rng.integers(len(points), size=(160, 2))
        starts, ends = points[pairs[:, 0]], points[pairs[:, 1]]
        vectors = ends - starts
        lengths = np.linalg.norm(vectors, axis=1)
        valid = lengths >= 24
        if not valid.any():
            break
        directions = vectors[valid] / lengths[valid, None]
        offsets = points[None] - starts[valid, None]
        distances = abs(offsets[..., 0] * directions[:, 1, None]
                        - offsets[..., 1] * directions[:, 0, None])
        inliers = distances <= OUTLINE_INLIER_PX
        best = int(np.argmax(inliers.sum(axis=1)))
        indices = np.flatnonzero(inliers[best])
        along = offsets[best, indices] @ directions[best]
        order = np.argsort(along)
        groups = np.split(indices[order], np.flatnonzero(np.diff(along[order]) > 16) + 1)
        run = max(groups, key=len)
        if len(run) < 20:
            break
        samples = points[run]
        vx, vy, x, y = cv2.fitLine(samples, cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        direction = np.array([vx, vy])
        origin = np.array([x, y])
        extent = (samples - origin) @ direction
        if np.ptp(extent) >= 24:
            segments.append(origin + np.array([extent.min(), extent.max()])[:, None] * direction)
        points = np.delete(points, run, axis=0)
    return tuple(segments)


def _white_outline(image, silhouette):
    """Measure outer lines and report sensor clipping separately from search-window clipping."""
    candidates, _, mat = segment(image)
    # The real teal mat can become desaturated in the wrist view. A small
    # blue-red difference still distinguishes it from white and pink plastic.
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    hue, value = hsv[..., 0], hsv[..., 2]
    blue_minus_red = image[..., 0].astype(np.int16) - image[..., 2]
    shadowed_mat = (hue >= 70) & (hue <= 110) & (value < 180) & (blue_minus_red > 10)
    candidates &= ~shadowed_mat
    expected = np.zeros(candidates.shape, dtype=np.uint8)
    cv2.fillConvexPoly(expected, np.rint(silhouette).astype(np.int32), 1)
    # Reacquire after a large apparent shift during descent. The component
    # still has to overlap the projected socket and border the mat to fit a line.
    radius = np.clip(0.55 * np.sqrt(cv2.contourArea(silhouette)), 50, 190)
    from_model = cv2.distanceTransform(1 - expected, cv2.DIST_L2, 5)
    neighborhood = from_model <= radius
    candidates = (candidates & (neighborhood != 0)).astype(np.uint8)
    candidates = cv2.morphologyEx(candidates, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    candidates = cv2.morphologyEx(candidates, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(candidates)
    if count < 2:
        return None, None, (), (), False
    overlap = np.bincount(labels[expected != 0], minlength=count)
    components = np.flatnonzero((overlap[1:] > 0) & (stats[1:, cv2.CC_STAT_AREA] >= 2000)) + 1
    if not components.size:
        return None, None, (), (), False
    to_mat = cv2.distanceTransform((~(mat | shadowed_mat)).astype(np.uint8), cv2.DIST_L2, 5)
    # The black rim can isolate a bright interior larger than the white shell.
    # Prefer components that actually reach the mat over that interior.
    mat_contact = np.bincount(labels[to_mat <= 8], minlength=count)
    outer = components[mat_contact[components] >= 20]
    if outer.size:
        components = outer
    index = components[np.argmax(overlap[components])]
    mask = labels == index
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    contour = max(contours, key=cv2.contourArea)
    hull = cv2.convexHull(contour)
    polygon = cv2.approxPolyDP(hull, 0.021 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    height, width = mask.shape
    points = contour.reshape(-1, 2)
    x, y = points.T
    cuts = {'left': x < FRAME_MARGIN_PX, 'right': x >= width - FRAME_MARGIN_PX,
            'top': y < FRAME_MARGIN_PX, 'bottom': y >= height - FRAME_MARGIN_PX}
    frame_cut_sides = tuple(side for side, near in cuts.items() if np.count_nonzero(near) >= 6)
    in_frame = _inside_frame(x, y, width, height)
    in_search = from_model[y, x] <= radius - 4
    # A mask can split along a dark rim or finger, exposing interior edges.
    # Only the silhouette against the table mat gives an outer line here.
    exterior = to_mat[y, x] <= 8
    segments = _ransac_segments(points[in_frame & in_search & exterior].astype(np.float32))
    return mask, polygon, segments, frame_cut_sides, bool(np.any(in_frame & ~in_search))


def _observed_rim(image, expected, block_mask):
    """Recover a directly observed quadrilateral when the thin closed rim is visible."""
    if block_mask is None:
        return None
    hull = rim_hull(image, block_mask)
    if hull is None:
        return None
    perimeter = cv2.arcLength(hull, True)
    for fraction in (0.015, 0.025, 0.04):
        quad = cv2.approxPolyDP(hull, fraction * perimeter, True).reshape(-1, 2)
        if len(quad) == 4 and cv2.isContourConvex(quad):
            break
    else:
        return None
    area = cv2.contourArea(quad)
    expected_area = cv2.contourArea(expected.astype(np.float32))
    if expected_area < 40 or not 0.45 <= area / expected_area <= 4.0:
        return None
    scale = np.sqrt(area)
    if np.linalg.norm(_intersect_diagonals(quad) - _intersect_diagonals(expected)) > 0.40 * scale:
        return None
    model = (expected - expected.mean(axis=0)) / np.sqrt(expected_area)
    options = [np.roll(order, i, axis=0) for order in (quad, quad[::-1]) for i in range(4)]
    ordered = min(options, key=lambda q: np.linalg.norm((q - q.mean(axis=0)) / scale - model))
    if np.linalg.norm((ordered - ordered.mean(axis=0)) / scale - model) > 0.55:
        return None
    return ordered.astype(float)


def _silhouette_distance(faces, white_distance):
    points = cv2.convexHull(np.vstack(list(faces.values())).astype(np.float32)).reshape(-1, 2)
    delta = np.roll(points, -1, axis=0) - points
    along = points[:, None, :] + delta[:, None, :] * EDGE_SAMPLES[None, :, None]
    x, y = along[..., 0], along[..., 1]
    height, width = white_distance.shape
    on_screen = _inside_frame(x, y, width, height)
    if not on_screen.any():
        return UNMATCHED_COST_PX
    offsets = map_coordinates(white_distance, [y[on_screen], x[on_screen]],
                              order=1, prefilter=False)
    return np.minimum(offsets, UNMATCHED_COST_PX).mean()


def top_outline_segments(fit):
    """Keep measured lines that align with the fitted top, excluding side faces."""
    corners = next(iter(fit.projection.faces.values()))
    deltas = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(deltas, axis=1)
    directions = deltas / np.maximum(lengths[:, None], 1)
    selected = []
    for segment in fit.outer_segments:
        relative = segment[None] - corners[:, None]
        tangent = np.einsum('ijk,ik->ij', relative, directions)
        cross = relative[..., 0] * directions[:, 1, None] - relative[..., 1] * directions[:, 0, None]
        close = (abs(cross) <= 8).all(axis=1)
        overlaps = (tangent.max(axis=1) >= 0) & (tangent.min(axis=1) <= lengths)
        if np.any(close & overlaps):
            selected.append(segment)
    return tuple(selected)


def _outline_fields(shape, segments):
    """Distance to measured exterior lines with a compatible direction."""
    masks = np.ones((DIRECTIONS, *shape), dtype=np.uint8)
    for first, last in segments:
        dx, dy = last - first
        tangent = np.arctan2(dy, dx) % np.pi
        a, b = (tuple(np.rint(point).astype(int)) for point in (first, last))
        for k, mask in enumerate(masks):
            angle = k * np.pi / DIRECTIONS
            if abs((tangent - angle + np.pi / 2) % np.pi - np.pi / 2) <= np.pi / 8:
                cv2.line(mask, a, b, 0, 1)
    return np.stack([cv2.distanceTransform(mask, cv2.DIST_L2, 5) for mask in masks])


def fit_socket_faces(image, prior, previous=None, *, strict_outline=False):
    """Match oriented edges and label the unmatched geometry as inferred."""
    if not prior.faces:
        return None
    fields = _distance_fields(image)
    silhouette = cv2.convexHull(np.vstack(list(prior.faces.values())).astype(np.float32)).reshape(-1, 2)
    mask, white, segments, frame_cuts, search_cut = _white_outline(image, silhouette)
    pivot = silhouette.mean(axis=0)
    white_distance = None
    if strict_outline:
        outer_fields = _outline_fields(image.shape[:2], segments)
    elif segments:
        outline_image = np.ones(fields.shape[1:], dtype=np.uint8)
        for first, last in segments:
            cv2.line(outline_image, tuple(np.rint(first).astype(int)),
                     tuple(np.rint(last).astype(int)), 0, 1)
        white_distance = cv2.distanceTransform(outline_image, cv2.DIST_L2, 5)
    prior_parameters = np.zeros(4) if previous is None else np.asarray(previous, dtype=float)
    # A dark gripper can have its own nearly square edges. Anchor alignment in the
    # visible planes; the aperture must then agree with the independently aligned model.
    weights = np.array([0.20 if name == 'aperture' else 1.0 for name in _points(prior)])[:, None, None]

    def loss(parameters):
        projected = _transform(prior, pivot, parameters)
        if strict_outline:
            _, visible, distance = _sample_evidence(Projection(projected.faces, None), outer_fields)
            fit_weights = 1
        else:
            _, visible, distance = _sample_evidence(projected, fields)
            fit_weights = weights
        if visible.sum() < 20:
            return 40.0
        error = np.minimum(distance, UNMATCHED_COST_PX)
        # Clipped and unmatched edges give weak evidence, not an invented alignment.
        cost = (error * visible * fit_weights).sum() / (visible * fit_weights).sum()
        if white_distance is not None:
            cost += 0.5 * _silhouette_distance(projected.faces, white_distance)
        regularization = np.linalg.norm((parameters - prior_parameters) * [0.035, 0.035, 4, 5])
        return cost + regularization - min(visible.sum(), 100) * 0.012

    offsets = [(x, y) for x in (-64, -32, 0, 32, 64) for y in (-48, -24, 0, 24, 48)]
    if previous is not None:
        offsets = [(x, y) for x in (-24, 0, 24) for y in (-18, 0, 18)]
    bounds = [(-128, 128), (-110, 110), (-0.35, 0.35), (-0.4, 0.4)]
    low, high = np.array(bounds).T
    starts = [np.clip(prior_parameters + [x, y, 0, 0], low, high) for x, y in offsets]
    if previous is not None:
        starts.append(np.zeros(4))
    if white is not None and not (frame_cuts or search_cut) and len(white) in (4, 5, 6):
        area = cv2.contourArea(silhouette)
        if area > 0 and cv2.contourArea(white) > 0:
            scale = 0.5 * np.log(cv2.contourArea(white) / area)
            starts.append(np.clip(np.r_[white.mean(axis=0) - pivot, 0.0, scale], low, high))
    parameters = prior_parameters
    if not strict_outline or segments:
        best = min(starts, key=loss)
        simplex = np.vstack((best, best + np.diag([8, 8, 0.035, 0.035])))
        fit = minimize(loss, best, method='Nelder-Mead', bounds=bounds,
                       options={'maxiter': 110, 'xatol': 0.06, 'fatol': 0.005,
                                'initial_simplex': simplex})
        parameters = fit.x
    projection = _transform(prior, pivot, parameters)
    names, visible, distance = _sample_evidence(projection, fields)
    matches = visible & (distance <= EDGE_TOLERANCE_PX)
    if strict_outline:
        _, outer_visible, outer_distance = _sample_evidence(Projection(projection.faces, None),
                                                           outer_fields)
        matches[:len(projection.faces)] = outer_visible & (outer_distance <= EDGE_TOLERANCE_PX)
    # A tiny visible fragment is insufficient to mark a complete edge as observed.
    support = {name: tuple(np.count_nonzero(mask) >= 5 and np.count_nonzero(hit) >= max(
        4, 0.55 * np.count_nonzero(mask)) for mask, hit in zip(masks, hits))
        for name, masks, hits in zip(names, visible, matches)}
    rim_with_stripe, rim_clipped = False, False
    if projection.aperture is not None:
        index = names.index('aperture')
        rim = _observed_rim(image, projection.aperture, mask)
        if rim is not None:
            _, usable, distances = _sample_evidence(Projection({}, rim), fields)
            rim_hits = usable[0] & (distances[0] <= EDGE_TOLERANCE_PX)
            height, width = image.shape[:2]
            rim_clipped = not _inside_frame(*rim.T, width, height).all()
            if rim_clipped:
                refined_rim, stripe_hits = _refine_dark_rim(image, rim)
                stripe_edges = stripe_hits.sum(axis=1) >= 5
                if np.any(stripe_edges & np.roll(stripe_edges, 1)):
                    rim, rim_hits = refined_rim, stripe_hits
            projection = Projection(projection.faces, rim)
            support['aperture'] = tuple(row.sum() >= 5 for row in rim_hits)
            matches[index] = rim_hits
            rim_with_stripe = True
        else:
            rim, rim_hits = _refine_dark_rim(image, projection.aperture)
            edges = rim_hits.sum(axis=1) >= 5
            if np.any(edges & np.roll(edges, 1)):
                rim_with_stripe = True
                projection = Projection(projection.faces, rim)
                support['aperture'] = tuple(edges)
                matches[index] = rim_hits
    edge_support = support.get('aperture', ())
    observed = sum(edge_support)
    adjacent = observed and any(a and b for a, b in zip(edge_support, np.roll(edge_support, 1)))
    if projection.aperture is None:
        status = 'hidden'
    elif observed >= 3 and not rim_clipped:
        status = 'observed'
    elif adjacent and (rim_with_stripe or sum(support.get(OPENING_FACE, ())) >= 2):
        status = 'partial'
    else:
        status = 'inferred'
    center = (_intersect_diagonals(projection.aperture)
              if status in ('observed', 'partial') else None)
    return FaceFit(projection, white, segments, frame_cuts, search_cut, support, dict(zip(names, matches)),
                   parameters, status, center)
