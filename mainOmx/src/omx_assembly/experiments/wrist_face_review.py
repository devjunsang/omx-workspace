"""Track the socket's top face and aperture on an existing hardware recording."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation

from omx_assembly import face_vision, wrist
from omx_assembly.cameras import load_cameras
from omx_assembly.kinematics import Arm
from omx_assembly.perception import detect_blocks
from omx_simulation.block_layouts import BASE_SCENE
from omx_simulation.replay import joint_mapping
from omx_simulation.scene import Simulation, read_config

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
PHASES = [('접근', -5.0), ('하강', -2.0), ('닫기 직전', -0.3), ('닫는 중', 0.28),
          ('들기 시작', 0.95), ('들어 올린 뒤', 1.8), ('파지 유지 확인', 2.7)]
JOINTS = [f'joint{i}' for i in range(1, 6)] + ['gripper_joint_1']
RIM = (245, 100, 205)
FACE_COLOR = {'+x': (75, 190, 255), '-x': (75, 190, 255),
              '+y': (255, 204, 80), '-y': (255, 204, 80),
              '+z': (110, 235, 132), '-z': (110, 235, 132)}


def nearest(arr, target):
    position = np.searchsorted(arr, target)
    return min({min(position, len(arr) - 1), max(0, position - 1)}, key=lambda i: abs(arr[i] - target))


def frame_at(capture, frame_index):
    if int(capture.get(cv2.CAP_PROP_POS_FRAMES)) != frame_index:
        capture.set(cv2.CAP_PROP_POS_FRAMES, frame_index)
    ok, image = capture.read()
    if not ok:
        raise ValueError(f'Cannot read camera1 frame {frame_index}')
    return image


def annotate(image, fit):
    """Solid strokes correspond to image edge hits, dashed strokes to the model."""
    out = image.copy()
    if fit is None:
        return out
    polygons = dict(fit.projection.faces)
    if fit.projection.aperture is not None:
        polygons['aperture'] = fit.projection.aperture
    height, width = out.shape[:2]
    for name, corners in polygons.items():
        rgb = RIM if name == 'aperture' else FACE_COLOR[name]
        bright = rgb[::-1]
        dim = tuple(int(v * 0.7) for v in bright)
        for start, end, seen in zip(corners, np.roll(corners, -1, axis=0), fit.observed_segments[name]):
            delta = end - start
            for k in range(len(seen)):
                at = face_vision.EDGE_SAMPLES[k]
                band = 0.5 / len(seen)
                lo = (0 if k == 0 else at - band)
                hi = (1 if k == len(seen) - 1 else at + band)
                if not seen[k]:
                    hi = lo + 0.58 * (hi - lo)
                p0, p1 = [tuple(np.rint(start + f * delta).astype(int)) for f in (lo, hi)]
                visible, p0, p1 = cv2.clipLine((0, 0, width, height), p0, p1)
                if visible:
                    cv2.line(out, p0, p1, bright if seen[k] else dim, 3 if seen[k] else 2,
                             cv2.LINE_AA)
        if name != 'aperture':
            x, y = np.rint(corners.mean(axis=0)).astype(int)
            if 10 < x < width - 50 and 15 < y < height - 10:
                cv2.putText(out, name, (x - 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, bright, 2,
                            cv2.LINE_AA)
    for segment in face_vision.top_outline_segments(fit):
        a, b = np.rint(segment).astype(int)
        cv2.line(out, tuple(a), tuple(b), (250, 250, 250), 2, cv2.LINE_AA)
    frame_edges = {'left': ((1, 0), (1, height - 1)),
                   'right': ((width - 2, 0), (width - 2, height - 1)),
                   'top': ((0, 1), (width - 1, 1)),
                   'bottom': ((0, height - 2), (width - 1, height - 2))}
    for side in fit.frame_cut_sides:
        cv2.line(out, *frame_edges[side], (0, 177, 255), 2, cv2.LINE_AA)
    if fit.aperture_center_px is not None:
        center = tuple(np.rint(fit.aperture_center_px).astype(int))
        cv2.drawMarker(out, center, RIM[::-1], cv2.MARKER_CROSS, 22, 3)
    return out


def result_record(fit):
    if fit is None:
        return dict(status='no_prior', top_status='unavailable',
                    aperture_center_px=None, visible_faces=[])
    aperture = fit.projection.aperture
    return dict(status=fit.aperture_status,
                top_status=face_vision.top_face_status(fit),
                top_face=next(iter(fit.projection.faces)),
                white_outline_vertices=len(fit.white_outline) if fit.white_outline is not None else 0,
                white_outline_clipped=fit.outline_clipped,
                outer_segments_px=[segment.tolist() for segment in face_vision.top_outline_segments(fit)],
                frame_cut_sides=fit.frame_cut_sides,
                search_cut=fit.search_cut,
                aperture_center_px=(fit.aperture_center_px.tolist()
                                    if fit.aperture_center_px is not None else None),
                aperture_corners_px=aperture.tolist() if aperture is not None else None,
                visible_faces=[face for face, hits in fit.support.items()
                               if face != 'aperture' and sum(hits) >= 2],
                face_edges={face: [bool(hit) for hit in hits] for face, hits in fit.support.items()},
                observed_segments={face: hits.tolist() for face, hits in fit.observed_segments.items()})


def fixed_pose(episode, attempt, cameras, config):
    images = {name: cv2.imread(str(episode / 'assembly/frames' /
                                   f'{3 * attempt + number:05d}_{name}.jpg'))
              for number, name in enumerate(cameras, start=1)}
    if any(image is None for image in images.values()):
        return None
    blocks, _ = detect_blocks(images, cameras, config)
    return next((block for block in blocks if block.kind == 'female'), None)


def frames_for_attempt(capture, start, time_range, frames, ticks_time, robot_joints,
                       arm, to_sim, config, block, retained):
    origin = np.asarray(block.position_m)
    rotation = Rotation.from_quat(np.roll(block.quat_wxyz, -1))
    held_projection = None
    tracker = face_vision.TopFaceTracker()
    previous_frame = None
    for label, offset in time_range:
        requested = start + offset
        frame_row = nearest(frames['recv_ns'], round(requested * 1e9))
        shutter = frames['recv_ns'][frame_row] / 1e9
        idx = int(frames['frame_index'][frame_row])
        q = np.zeros(12)
        q[:6] = robot_joints[nearest(ticks_time, shutter)]
        camera = wrist.wrist_camera(config, 'left', arm, to_sim(q)[:5])
        image = wrist.undistort(frame_at(capture, idx), config, 'left')
        attached_prior = offset > 0.4 and held_projection is not None
        prior = held_projection if attached_prior else face_vision.project_socket_top(camera, rotation, origin)
        if previous_frame is not None and idx - previous_frame > 4:
            tracker = face_vision.TopFaceTracker()
        fit, inliers = tracker.update(image, prior)
        if face_vision.top_face_status(fit) == 'observed':
            held_projection = fit.projection
        previous_frame = idx
        result = dict(phase=label, offset_s=offset, frame_index=idx, nearest_ms=round(1000 * (shutter - requested), 2),
                      flow_inliers=inliers,
                      prior='previous grip view' if attached_prior else 'fixed camera pose projected from measured joints',
                      **result_record(fit))
        annotated = annotate(image, fit)
        if retained is not None:
            retained.append((image, annotated, result))
        yield result, annotated


def montage(samples, output):
    font = ImageFont.truetype(FONT, 22)
    small = ImageFont.truetype(FONT, 15)
    canvas = Image.new('RGB', (1228, 56 + 236 * len(samples)), '#f5f7f9')
    draw = ImageDraw.Draw(canvas)
    draw.text((16, 10), '실물 손목 영상 · 윗면 추적', fill='#172334', font=font)
    draw.text((16, 37), '흰색은 윗면 외곽 · 주황색은 화면 잘림 · 분홍색은 구멍 · 점선은 추정',
              fill='#405369', font=small)
    for row, (image, overlay, result) in enumerate(samples):
        y = 56 + 236 * row
        for x, tile in ((16, image), (338, overlay)):
            rgb = cv2.cvtColor(tile, cv2.COLOR_BGR2RGB)
            canvas.paste(Image.fromarray(rgb).resize((304, 228)), (x, y))
        draw.text((670, y + 54), result['phase'], fill='#172334', font=font)
        faces = {'observed': '윗면 확인', 'partial': '윗면 일부 확인', 'inferred': '윗면 추정',
                 'unavailable': '윗면 미검출'}[result['top_status']]
        status = {'observed': '구멍 에지 확인', 'partial': '구멍 일부 확인', 'inferred': '구멍 추정만',
                  'hidden': '구멍 가림', 'no_prior': '초기 투영 없음'}[result['status']]
        draw.text((670, y + 93), f'{faces}  |  {status}', fill='#405369', font=small)
        draw.text((670, y + 118), f'카메라 프레임 {result["frame_index"]} · 닫기 기준 {result["offset_s"]:+.2f} s',
                  fill='#405369', font=small)
    canvas.save(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--attempt', type=int, help='Review only this one-based grasp attempt')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    config = read_config(BASE_SCENE)
    cameras = load_cameras(config)
    to_sim, to_robot = joint_mapping(config.get('replay_calibration'))
    arm = Arm(Simulation(config=config), 'left', to_sim, to_robot)
    frames = np.genfromtxt(args.output / 'camera1_frames.csv', delimiter=',', names=True, dtype=np.int64)
    with (args.episode / 'assembly/ros/ticks.csv').open() as stream:
        rows = [row for row in csv.DictReader(stream) if row['side'] == 'left']
    with (args.episode / 'assembly/ros/events.csv').open() as stream:
        looks = {row['text']: float(row['ros_time_s']) for row in csv.DictReader(stream)
                 if row['kind'] == 'frame' and row['text'].endswith('_wrist_left.jpg')}
    ticks_time = np.array([float(row['ros_time_s']) for row in rows])
    robot_joints = np.array([[float(row[f'pos.{joint}']) for joint in JOINTS] for row in rows])
    grasp = np.array([float(row['cmd.gripper_joint_1']) for row in rows])
    crossings = np.where((grasp[:-1] >= .299) & (grasp[1:] < .299))[0] + 1
    if args.attempt is not None and not 1 <= args.attempt <= len(crossings):
        parser.error(f'--attempt must be between 1 and {len(crossings)}')
    capture = cv2.VideoCapture(str(args.episode / 'videos/0_0/camera1.mp4'))
    audits = []
    first = []
    movie = None
    movie_samples = []
    try:
        for attempt, index in enumerate(crossings):
            if args.attempt is not None and attempt + 1 != args.attempt:
                continue
            block = fixed_pose(args.episode, attempt, cameras, config)
            if block is None:
                audits.append({'attempt': attempt + 1, 'error': 'no fixed-camera socket pose'})
                continue
            phases = list(PHASES)
            look = looks.get(f'{3 * attempt + 3:05d}_wrist_left.jpg')
            if look is not None and look - ticks_time[index] < phases[0][1]:
                phases.insert(0, ('사전 손목 확인', look - ticks_time[index]))
            if movie is None:
                movie = (ticks_time[index], block, phases[0][1])
            sequence = frames_for_attempt(capture, ticks_time[index], phases, frames, ticks_time,
                                          robot_joints, arm, to_sim, config, block,
                                          first if not first else None)
            samples = [result for result, _ in sequence]
            audits.append({'attempt': attempt + 1, 'starting_state': block.state, 'samples': samples})
            print(attempt + 1, block.state, [item['status'] for item in samples], flush=True)
        if first:
            montage(first, args.output / 'real-face-aperture-review.png')
            # Fit each recorded frame in order, including the frames between the montage samples.
            start, block, first_start = movie
            video_times = frames['recv_ns'] / 1e9 - start
            first_row = nearest(video_times, first_start)
            last_row = nearest(video_times, 2.75)
            review_times = [('sequence', float(value)) for value in video_times[first_row:last_row + 1]]
            fps = capture.get(cv2.CAP_PROP_FPS)
            writer = cv2.VideoWriter(str(args.output / 'real-face-aperture-review.mp4'),
                                     cv2.VideoWriter_fourcc(*'mp4v'), fps, (640, 480))
            try:
                if not writer.isOpened():
                    raise OSError('Could not open the review video writer')
                for result, canvas in frames_for_attempt(capture, start, review_times, frames, ticks_time,
                                                          robot_joints, arm, to_sim, config, block, None):
                    movie_samples.append(result)
                    caption = f'{result["offset_s"]:+.2f}s   top: {result["top_status"]}   flow: {result["flow_inliers"]}'
                    cv2.rectangle(canvas, (0, 446), (640, 480), (25, 25, 25), -1)
                    cv2.putText(canvas, caption, (12, 470), cv2.FONT_HERSHEY_SIMPLEX, .65,
                                (240, 240, 240), 1, cv2.LINE_AA)
                    writer.write(cv2.resize(canvas, (640, 480)))
            finally:
                writer.release()
    finally:
        capture.release()
    report = {'episode': args.episode.name, 'phase_offsets_s': PHASES,
              'attempts': audits, 'movie_samples': movie_samples}
    (args.output / 'real-face-aperture-review.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
