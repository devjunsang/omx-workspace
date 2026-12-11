"""Checkerboard observations, sample timing, and provisional camera fits."""
import hashlib
from pathlib import Path

import cv2 as cv
import numpy as np

from .recordings import read_arrow


def board_points(squares, square_m):
    """Construct OpenCV inner corners, with origin at the first inner corner."""
    nx, ny = (n - 1 for n in squares)
    return np.c_[np.mgrid[:nx, :ny].T.reshape(-1, 2) * square_m,
                 np.zeros(nx * ny)].astype(np.float32)


def observe(video, sidecar, board, stride, python, episode):
    """Detect corners in timestamped frames and retain all observations."""
    table = read_arrow('camera', sidecar, 0, python)
    recv = np.asarray(table['recv_ns'], dtype=np.int64)
    headers = np.asarray(table['header_stamp_ns'], dtype=np.int64)
    if (table['frame_index'] != list(range(len(recv))) or len(recv) < 2
            or np.any(np.diff(recv) <= 0)):
        raise ValueError(f'Missing, duplicated or non-monotonic frames: {sidecar.name}')
    cap = cv.VideoCapture(str(video))
    rows = []
    size = None
    motion = []
    previous = None
    index = 0
    shape = tuple(n - 1 for n in board['squares'])
    try:
        while True:
            ok, image = cap.read()
            if not ok:
                break
            if index >= len(recv):
                raise ValueError(f'More decoded frames than timestamps: {video.name}')
            size = (image.shape[1], image.shape[0])
            if index % 4 == 0:
                small = cv.resize(cv.cvtColor(image, cv.COLOR_BGR2GRAY), (96, 72)).astype(float)
                stamp = int(recv[index])
                if previous is not None:
                    prev_stamp, prev_img = previous
                    motion.append(((stamp + prev_stamp - 2 * episode.origin_ns) * 0.5e-9,
                                   np.mean(np.abs(small - prev_img)) * 1e9 / (stamp - prev_stamp)))
                previous = stamp, small
            if index % stride == 0:
                gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
                ok, corners = cv.findChessboardCornersSB(gray, shape)
                if ok:
                    t = (int(recv[index]) - episode.origin_ns) / 1e9
                    q = episode.state.at(t).tolist() if episode.begin <= t <= episode.end else None
                    rows.append({'frame': index, 'recv_ns': int(recv[index]),
                                 'header_ns': int(headers[index]), 'joints_rad': q,
                                 'corners_px': corners.reshape(-1, 2).tolist()})
            index += 1
    finally:
        cap.release()
    if index != len(recv):
        raise ValueError(f'Decoded frame count disagrees with sidecar: {video.name}')
    intervals = np.diff(recv) / 1e9
    lag = (recv[headers > 0] - headers[headers > 0]) / 1e6
    return {'resolution': size, 'frames': index, 'sample_stride': stride,
            'detections': len(rows), 'receive_rate_hz': (index - 1) / intervals.sum(),
            'recv_gap_ms_percentiles_50_95_100': (1000 * np.percentile(
                intervals, [50, 95, 100])).tolist(),
            'recv_minus_header_ms_percentiles_5_50_95': np.percentile(
                lag, [5, 50, 95]).tolist() if len(lag) else None,
            'observations': rows, 'joint_motion_correlation': motion_correlation(motion, episode)}


def motion_correlation(motion, episode):
    """Rank frame motion against each arm's measured five-axis speed."""
    from scipy.ndimage import gaussian_filter1d
    from scipy.stats import spearmanr

    if len(motion) < 3:
        return {}
    t, changes = np.array(motion).T
    signal = gaussian_filter1d(changes, 1.0)
    if np.ptp(signal) == 0:
        return {}
    report = {}
    for side, section in (('left', slice(0, 5)), ('right', slice(6, 11))):
        speeds = np.linalg.norm(episode.state.at(t + 0.12)[:, section]
                                - episode.state.at(t - 0.12)[:, section], axis=1) / 0.24
        report[side] = (float(spearmanr(signal, speeds).statistic)
                        if np.ptp(speeds) > 0 else None)
    return report


def _coverage(corners, resolution):
    # Image-space descriptor immune to a detector reversing corner order.
    return np.asarray([cv.contourArea(cv.convexHull(c)) for c in corners]) / np.prod(resolution)


def fit_intrinsics(result, board):
    """Fit only views with geometric diversity and reserve temporal holdout views."""
    resolution = result['resolution']
    corners = np.array([row['corners_px'] for row in result['observations']], dtype=np.float32)
    obj = board_points(board['squares'], board['square_m'])
    if corners.size == 0:
        return {'status': 'UNVERIFIED', 'reason': 'no detected corners'}
    # A spread in plane normals is essential even when the target translates.
    w, h = resolution
    guess = np.array([[w, 0, w / 2], [0, w, h / 2], [0, 0, 1]], dtype=float)
    normals = []
    for corner in corners:
        ok, r, _ = cv.solvePnP(obj, corner, guess, None)
        n = cv.Rodrigues(r)[0][:, 2] if ok else np.array([0, 0, 1.0])
        normals.append(n if n[2] >= 0 else -n)
    normals = np.asarray(normals)
    angular = np.degrees(np.arccos(np.clip(normals @ normals.T, -1, 1)))
    unique = []
    for i in range(len(normals)):
        if not unique or np.min(angular[i, unique]) >= 4:
            unique.append(i)
    coverage = _coverage(corners, resolution)
    summary = {'approx_normal_spread_deg': float(angular.max()),
               'distinct_normal_bins': len(unique),
               'board_area_fraction': [float(coverage.min()), float(coverage.max())]}
    if len(unique) < 8 or angular.max() < 18:
        return dict(summary, status='UNVERIFIED', reason='insufficient independent plane normals')
    held = unique[::4]
    train = [i for i in unique if i not in held]
    if len(train) < 6 or len(held) < 2:
        return dict(summary, status='UNVERIFIED', reason='insufficient training/holdout views')
    rmse, k, d, _, _, std, _, per = cv.calibrateCameraExtended(
        [obj] * len(train), list(corners[train]), resolution, None, None,
        flags=cv.CALIB_FIX_K3)
    if (not np.isfinite(k).all() or np.any(k.diagonal()[:2] < 0.2 * w)
            or np.any(k.diagonal()[:2] > 5 * w)
            or not (0 < k[0, 2] < w and 0 < k[1, 2] < h)):
        return dict(summary, status='UNVERIFIED', reason='nonphysical intrinsic candidate')
    residual = []
    for index in held:
        ok, r, t = cv.solvePnP(obj, corners[index], k, d)
        if ok:
            projected, _ = cv.projectPoints(obj, r, t, k, d)
            residual.append(float(np.sqrt(np.mean(np.sum(
                (projected.reshape(-1, 2) - corners[index])**2, axis=1)))))
    return dict(summary, status='UNVERIFIED_CANDIDATE', intrinsics_px=k.tolist(),
                distortion=d.ravel().tolist(), train_rmse_px=float(rmse),
                fov_deg=[float(np.degrees(2 * np.arctan(size / (2 * focal))))
                         for size, focal in zip(resolution, k.diagonal()[:2])],
                parameter_std=std.ravel().tolist(), train_rmse_per_frame_px=per.ravel().tolist(),
                held_out_rmse_per_frame_px=residual,
                train_frames=[result['observations'][i]['frame'] for i in train],
                held_out_frames=[result['observations'][i]['frame'] for i in held])


def fixed_extrinsic(result, board, k, d):
    """Estimate board-relative poses for supplied, independently known intrinsics."""
    obj = board_points(board['squares'], board['square_m'])
    estimates = []
    for row in result['observations']:
        # Board +X is chosen toward image-right for this board-relative diagnostic.
        corners = np.asarray(row['corners_px'], dtype=np.float32)
        if corners[-1, 0] < corners[0, 0]:
            corners = corners[::-1].copy()
        ok, r, t = cv.solvePnP(obj, corners, k, d, flags=cv.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        rot = cv.Rodrigues(r)[0].T
        reproj, _ = cv.projectPoints(obj, r, t, k, d)
        estimates.append({'frame': row['frame'], 'board_from_optical_rotation': rot.tolist(),
                          'optical_origin_in_board_m': (-rot @ t).ravel().tolist(),
                          'rmse_px': float(np.sqrt(np.mean(np.sum(
                              (reproj.reshape(-1, 2) - corners)**2, axis=1))))})
    return estimates


def texture_from_photo(source, output, reference=None, roi=None):
    """Crop real surface pixels and reflect the tile to make adjoining edges continuous."""
    source, output = Path(source), Path(output)
    image = cv.imread(str(source), cv.IMREAD_COLOR)
    if image is None:
        raise ValueError('Cannot decode the source texture photo')
    h, w = image.shape[:2]
    bounds = [w // 4, h // 4, 3 * w // 4, 3 * h // 4]
    x0, y0, x1, y1 = bounds
    crop = cv.resize(image[y0:y1, x0:x1], (256, 256), interpolation=cv.INTER_AREA)
    color = {}
    texture = crop
    if reference is not None:
        reference = Path(reference)
        image = cv.imread(str(reference), cv.IMREAD_COLOR)
        if image is None or roi is None:
            raise ValueError('A readable color reference and normalized ROI are required')
        x1, y1, x2, y2 = roi
        if not (0 <= x1 < x2 <= 1 and 0 <= y1 < y2 <= 1):
            raise ValueError('Color reference ROI must be within the image')
        rh, rw = image.shape[:2]
        patch = image[round(y1 * rh):round(y2 * rh), round(x1 * rw):round(x2 * rw)]
        if patch.size == 0:
            raise ValueError('Color reference ROI has no pixels')
        lab = cv.cvtColor(crop, cv.COLOR_BGR2LAB)
        ref_lab = cv.cvtColor(patch, cv.COLOR_BGR2LAB)
        delta = np.median(ref_lab.reshape(-1, 3), axis=0) - np.median(
            lab.reshape(-1, 3), axis=0)
        texture = cv.cvtColor(np.clip(lab.astype(float) + delta, 0, 255).astype(np.uint8),
                              cv.COLOR_LAB2BGR)
        color = {'reference': reference.name, 'reference_sha256': hashlib.sha256(
            reference.read_bytes()).hexdigest(), 'reference_roi_xyxy_normalized': roi,
            'opencv_lab_offset': delta.tolist()}
    upper = np.concatenate([texture, texture[:, ::-1]], axis=1)
    tile = np.concatenate([upper, upper[::-1]], axis=0)
    output.mkdir(parents=True, exist_ok=False)
    for name, pixels in (('crop.png', crop), ('mat.png', tile)):
        if not cv.imwrite(str(output / name), pixels):
            raise OSError(f'Could not write {name}')
    return {'source': source.name,
            'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
            'crop_xyxy_px': bounds, 'tile_px': [512, 512], 'color_correction': color,
            'limitations': 'Unknown physical scale, lens perspective and color response'}


def fit_hand_eye(result, intrinsics, board, sim, side):
    """Estimate wrist pose candidates from solved board poses and URDF-equivalent FK."""
    from scipy.spatial.transform import Rotation

    if 'intrinsics_px' not in intrinsics:
        return {'status': 'UNVERIFIED', 'reason': 'camera intrinsics unavailable'}
    obj = board_points(board['squares'], board['square_m'])
    k, d = (np.asarray(intrinsics[key]) for key in ('intrinsics_px', 'distortion'))
    poses, targets, previous = [], [], None
    indices = set(intrinsics.get('train_frames', []))
    for row in result['observations']:
        if row['joints_rad'] is None or (indices and row['frame'] not in indices):
            continue
        sim.set_state(row['joints_rad'])
        wrist = sim.data.body(f'{side}/link5')
        corners = np.asarray(row['corners_px'], np.float32)
        options = [cv.solvePnP(obj, c, k, d, flags=cv.SOLVEPNP_ITERATIVE)
                   for c in (corners, corners[::-1].copy())]
        if not all(opt[0] for opt in options):
            continue
        candidates = [cv.Rodrigues(opt[1])[0] for opt in options]
        choice = (0 if previous is None else int(np.argmin([
            Rotation.from_matrix(previous.T @ rot).magnitude() for rot in candidates])))
        previous = candidates[choice]
        poses.append((wrist.xmat.reshape(3, 3).copy(), wrist.xpos.copy()))
        targets.append((previous, options[choice][2].ravel()))
    if len(poses) < 6:
        return {'status': 'UNVERIFIED', 'reason': 'insufficient aligned independent poses'}
    rotations, translations = map(np.array, zip(*poses))
    relative = Rotation.from_matrix(rotations[0].T @ rotations).as_rotvec()
    sv = np.linalg.svd(relative, compute_uv=False)
    if sv[1] < 0.1:
        return {'status': 'UNVERIFIED', 'reason': 'too little rotation about independent axes',
                'rotation_singular_values_rad': sv.tolist()}
    r_cb, t_cb = map(np.array, zip(*targets))
    estimates = []
    for method in (cv.CALIB_HAND_EYE_TSAI, cv.CALIB_HAND_EYE_PARK):
        rc, tc = cv.calibrateHandEye(rotations, translations, r_cb, t_cb, method=method)
        tc = tc.ravel()
        if not np.isfinite(rc).all() or not np.isfinite(tc).all():
            continue
        wb = np.einsum('nij,njk->nik', rotations @ rc, r_cb)
        xyz = translations + np.einsum('nij,nj->ni', rotations, (t_cb @ rc.T) + tc)
        p_std = np.sqrt(np.mean(np.sum((xyz - xyz.mean(axis=0))**2, axis=1)))
        r_mean = Rotation.from_matrix(wb).mean()
        r_std = np.sqrt(np.mean((r_mean.inv() * Rotation.from_matrix(wb)).magnitude()**2))
        estimates.append({'method': int(method), 'link5_from_optical_rotation': rc.tolist(),
                          'optical_origin_in_link5_m': tc.tolist(),
                          'board_origin_spread_m': float(p_std),
                          'board_angle_spread_rad': float(r_std)})
    return {'status': 'UNVERIFIED_CANDIDATE', 'side_hypothesis': side,
            'rotation_singular_values_rad': sv.tolist(), 'estimates': estimates,
            'limitations': 'Unverified board motion, corner orientation and transport latency'}
