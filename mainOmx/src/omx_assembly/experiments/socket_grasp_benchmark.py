"""Compare simulated wrist-image references on separate tuning and evaluation seeds."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from statistics import median
from unittest.mock import patch

import cv2
import numpy as np

from omx_assembly import face_vision, skills, wrist
from omx_assembly.controller import Assembly
from omx_assembly.parts import FACES
from omx_assembly.perception import grasp_faces
from omx_assembly.real_rig import write_json
from omx_assembly.skills import frame_matrix
from omx_assembly.twin_layouts import shared_reach_layout
from omx_assembly.twin_rig import TwinRig

from wrist_face_review import annotate, result_record

# Each split includes a socket opening up, down, and sideways.
TUNING_SEEDS = (0, 4, 11, 12, 21)
EVALUATION_SEEDS = (9, 15, 22, 23, 38)
POSITION_ERROR_M = 0.006
ORACLE_DEPTHS_M = (0.0, 0.002)
TUNING_GAINS = (0.5, 0.8)
MIN_LIFT_M = 0.03
MAX_SLIP_M = 0.002
MAX_SLIP_RAD = math.radians(10)
TOP_OUTLINE_MAX_SHIFT_M = 0.014


@dataclass
class GraspBlock:
    """Subset of the block estimate consumed by the socket grasp planner."""

    position_m: np.ndarray
    quat_wxyz: np.ndarray
    opening: dict
    grasp_faces: list
    kind: str = 'female'


def oracle_block(rig):
    """Exact simulator pose, used only to collect demonstrations or score."""
    origin, rotation = rig.part_pose('female')
    direction = rotation.apply([0.0, 0.0, 1.0])
    return GraspBlock(origin, np.roll(rotation.as_quat(), 1),
                      {'status': 'seen', 'direction': direction, 'up': direction[2] > 0.9},
                      [vars(face) for face in grasp_faces('female', rotation, origin)])


def read_view(arm):
    image = wrist.undistort(arm.rig.wrist_image(arm.side), arm.rig.config, arm.side)
    camera = wrist.wrist_camera(arm.rig.config, arm.side, arm.arm, arm.current())
    return image, camera, wrist.block_blob(image)


def model_blob(part, rotation, origin, camera, shape):
    mask = wrist._render(part, rotation, origin, camera, shape)
    y, x = np.nonzero(mask)
    if len(x) == 0:
        raise ValueError('projected block is outside the wrist image')
    return np.array([x.mean(), y.mean(), len(x)])


def reference_values(feature, pitch):
    return {'cx': float(feature[0]), 'cy': float(feature[1]), 'angle': 0,
            'area': float(max(feature[2], 5000)), 'pitch_deg': math.degrees(pitch)}


def hand_relative_pose(arm):
    """Ground truth expressed in the fingers' frame, for scoring only."""
    origin, rotation = arm.rig.part_pose('female')
    tool, frame = frame_matrix(arm.arm, arm.current())
    return frame.T @ (origin - tool), frame.T @ rotation.as_matrix()


def assess_lift(arm, start_z):
    before, before_rotation = hand_relative_pose(arm)
    arm.rig.step_for(2.0)
    after, after_rotation = hand_relative_pose(arm)
    cosine = np.clip((np.trace(before_rotation.T @ after_rotation) - 1) / 2, -1, 1)
    lift = arm.rig.part_pose('female')[0][2] - start_z
    slip = np.linalg.norm(after - before)
    angle = math.acos(cosine)
    return {'rise_mm': float(1000 * lift), 'slip_mm': float(1000 * slip),
            'rotation_deg': math.degrees(angle),
            'stable': bool(arm.holding() and lift >= MIN_LIFT_M and slip <= MAX_SLIP_M
                           and angle <= MAX_SLIP_RAD)}


def refine_top_outline(arm, rotation, origin, point, frame_path):
    """Use the observed top plane to correct XY before descending."""
    image, camera = wrist.look(arm, point)
    prior = face_vision.project_socket_top(camera, rotation, origin)
    fit, _ = face_vision.TopFaceTracker().update(image, prior)
    record = result_record(fit)
    if frame_path is not None:
        preview = np.hstack((image, annotate(image, fit)))
        if not cv2.imwrite(str(frame_path.with_name(frame_path.stem + '_outline.png')), preview):
            raise OSError(f'could not save {frame_path}')
    if record['top_status'] != 'observed':
        return None, record
    face = next(face for face in FACES['female'] if face.name == record['top_face'])
    center = origin + rotation.apply(np.asarray(face.center) / 1000)
    quad = fit.projection.faces[face.name]
    measured = np.mean([camera.pixel_on_plane(pixel, center[2]) for pixel in quad], axis=0)
    delta = measured - center
    delta[2] = 0
    record['correction_xy_mm'] = (1000 * delta[:2]).tolist()
    if not np.all(np.isfinite(delta)) or np.linalg.norm(delta) > TOP_OUTLINE_MAX_SHIFT_M:
        return None, record
    return delta, record


def run_trial(seed, mode, depth_m, references=(), gain=0.5, frame_path=None):
    cfg, states = shared_reach_layout(seed)
    details = {'seed': seed, 'mode': mode, 'state': states['female'],
               'depth_offset_mm': 1000 * depth_m, 'stable': False}
    with TwinRig(cfg) as rig:
        assembly = Assembly(rig, cfg, log=lambda _message: None)
        arm = assembly.left
        if mode == 'oracle':
            block = oracle_block(rig)
        else:
            found, _ = assembly.perceive()
            block = found.get('female')
            if block is None:
                return {**details, 'error': 'fixed-camera perception did not find the socket'}
        part, rotation, origin, point, pitch, closing = assembly._socket_grasp(block)[0]
        point = point - np.array([0, 0, depth_m])
        if mode != 'oracle':
            heading = seed * 2.399963229728653
            offset = POSITION_ERROR_M * np.array([math.cos(heading), math.sin(heading), 0])
            origin, point = origin + offset, point + offset
        start_z = rig.part_pose('female')[0][2]
        initial_xyz = rig.part_pose('female')[0]
        if mode == 'top-outline':
            delta, details['outline'] = refine_top_outline(arm, rotation, origin, point, frame_path)
            if delta is None:
                return {**details, 'error': 'no usable top outline correction'}
            details['correction_mm'] = float(1000 * np.linalg.norm(delta))
            origin, point = origin + delta, point + delta
        elif mode == 'top-baseline':
            wrist.look(arm, point)
        original_servo = skills.Skills.servo_grasp

        def observe_then_correct(worker, part, rotation, origin, point, pitch, closing, q):
            image, camera, blob = read_view(worker)
            if mode == 'oracle':
                if frame_path is not None:
                    if not cv2.imwrite(str(frame_path), image):
                        raise OSError(f'could not save {frame_path}')
                if blob is not None:
                    feature = np.array([blob[0], blob[1], blob[3]])
                    expected = model_blob(part, rotation, origin, camera, image.shape[:2])
                    details['feature'] = feature.tolist()
                    details['model_feature'] = expected.tolist()
                return point, origin, rotation, closing, q
            if mode in ('uncorrected', 'top-baseline', 'top-outline'):
                corrected = point, origin, rotation, closing, q
            else:
                corrected = correct_from_image(worker, part, rotation, origin, point,
                                               pitch, closing, q, image.shape[:2])
            # The exact pose is read only after control has chosen its final command.
            oracle_point = assembly._socket_grasp(oracle_block(rig))[0][3]
            tool, _ = frame_matrix(worker.arm, worker.current())
            details['preclose_xy_error_mm'] = float(1000 * np.linalg.norm(tool[:2] - oracle_point[:2]))
            return corrected

        def correct_from_image(worker, part, rotation, origin, point, pitch, closing, q, shape):
            features = np.array([r['feature'] for r in references])
            if mode == 'fixed':
                target = np.median(features, axis=0)
            elif mode == 'projected':
                nominal_camera = wrist.wrist_camera(cfg, arm.side, arm.arm, q)
                expected = model_blob(part, rotation, origin, nominal_camera, shape)
                model = np.array([r['model_feature'] for r in references])
                # Calibrate the silhouette centroid bias on the demonstration views.
                # Keep the current shape and viewpoint in the target projection.
                scale = np.clip(expected[2] / model[:, 2], 0.25, 4)
                bias = np.median((features[:, :2] - model[:, :2]) * np.sqrt(scale[:, None]), axis=0)
                target = np.r_[expected[:2] + bias,
                               expected[2] * np.median(features[:, 2] / model[:, 2])]
            else:
                raise ValueError(f'unknown mode: {mode}')
            rig.grasp_view_reference[('left', part)] = reference_values(target, pitch)
            with patch.object(skills, 'SERVO_GAIN', gain):
                corrected = original_servo(worker, part, rotation, origin, point, pitch, closing, q)
            details['correction_mm'] = float(1000 * np.linalg.norm(corrected[0][:2] - point[:2]))
            return corrected

        rig.grasp_view_reference = {('left', part): reference_values((0, 0, 5000), pitch)}
        with patch.object(skills.Skills, 'servo_grasp', observe_then_correct):
            held = arm.grasp(part, rotation, origin, point, pitch, closing)
        details['grasp_detected'] = held is not None
        if held is not None:
            details.update(assess_lift(arm, start_z))
            if frame_path is not None:
                image = rig.wrist_image(arm.side)
                lifted = frame_path.with_name(frame_path.stem + '_lifted.png')
                if not cv2.imwrite(str(lifted), image):
                    raise OSError(f'could not save {lifted}')
        details['start_xy_m'] = initial_xyz[:2].tolist()
        return details


def attempt(*args, **kwargs):
    try:
        return run_trial(*args, **kwargs)
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as error:
        return {'seed': args[0], 'mode': args[1], 'depth_offset_mm': 1000 * args[2],
                'stable': False, 'error': str(error)}


def score(rows):
    return (sum(row['stable'] for row in rows),
            -median(row.get('preclose_xy_error_mm', 1000) for row in rows),
            -round(median(row.get('slip_mm', 1000) for row in rows), 2),
            sum(row.get('rise_mm', 0) for row in rows))


def summarize(rows):
    return {'stable': sum(row['stable'] for row in rows), 'count': len(rows),
            'detected': sum(row.get('grasp_detected', False) for row in rows),
            'preclose_xy_error_mm_median': (
                median(row['preclose_xy_error_mm'] for row in rows if 'preclose_xy_error_mm' in row)
                if any('preclose_xy_error_mm' in row for row in rows) else None),
            'slip_mm_median': (median(row['slip_mm'] for row in rows if 'slip_mm' in row)
                               if any('slip_mm' in row for row in rows) else None)}


def insert_with_top_outline(seed, output):
    """Run the unchanged assembly sequence with wrist XY correction on left U grasps."""
    from twin_motion_benchmark import trial

    corrections = []
    grasp = skills.Skills.grasp

    def grasp_from_outline(arm, part, rotation, origin, point, pitch, closing, destination=None):
        if arm.side != 'left' or part != 'female':
            return grasp(arm, part, rotation, origin, point, pitch, closing, destination)
        first = not corrections
        if first:
            heading = seed * 2.399963229728653
            perturbation = POSITION_ERROR_M * np.array([math.cos(heading), math.sin(heading), 0.0])
            point, origin = point + perturbation, origin + perturbation
        frame = output / f'seed_{seed:02d}_socket_grasp_{len(corrections) + 1:02d}.png'
        delta, record = refine_top_outline(arm, rotation, origin, point, frame)
        event = {'injected_xy_error_mm': 1000 * POSITION_ERROR_M if first else 0.0,
                 'outline': record, 'correction_applied': delta is not None}
        corrections.append(event)
        if delta is None:
            raise skills.PlanError('no usable top outline for left socket grasp')
        held = grasp(arm, part, rotation, origin + delta, point + delta, pitch, closing, destination)
        event['held'] = held is not None
        return held

    result = trial(seed, 'guarded', {}, grasp_override=grasp_from_outline)
    applied = [event for event in corrections if event.get('held')]
    return {**result, 'socket_grasps': corrections,
            'outline_guided_insert': bool(result['precise'] and applied)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    experiment = parser.add_mutually_exclusive_group()
    experiment.add_argument('--top-outline-seeds', nargs='+', type=int,
                            help='Run the top-outline and fixed-camera-only grasp on these seeds')
    experiment.add_argument('--insert-seeds', nargs='+', type=int,
                            help='Verify complete insertion after a top-outline-guided socket grasp')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    if args.insert_seeds:
        cv2.setNumThreads(1)
        results = []
        for seed in args.insert_seeds:
            row = insert_with_top_outline(seed, args.output)
            results.append(row)
            write_json(args.output / 'top-outline-insertion.json', {'trials': results})
            print(seed, {key: row[key] for key in ('outline_guided_insert', 'tip_depth_mm',
                                                  'tip_offset_mm', 'socket_peak_shift_mm',
                                                  'sim_time_s', 'error') if key in row}, flush=True)
        return
    if args.top_outline_seeds:
        cv2.setNumThreads(1)
        results = []
        for seed in args.top_outline_seeds:
            for mode in ('top-baseline', 'top-outline'):
                frame = args.output / f'seed_{seed:02d}_{mode}.png'
                row = attempt(seed, mode, 0.0, frame_path=frame)
                results.append(row)
                print(seed, mode, {key: row[key] for key in
                                  ('stable', 'preclose_xy_error_mm', 'correction_mm', 'rise_mm',
                                   'slip_mm', 'error') if key in row}, flush=True)
        write_json(args.output / 'top-outline-grasp.json',
                   {'position_perturbation_mm': 1000 * POSITION_ERROR_M, 'trials': results})
        return
    demonstrations = {}
    for depth in ORACLE_DEPTHS_M:
        rows = []
        for seed in TUNING_SEEDS:
            frame = args.output / f'oracle_seed{seed:02d}_deeper{1000 * depth:.0f}mm.png'
            row = attempt(seed, 'oracle', depth, frame_path=frame)
            rows.append(row)
        demonstrations[depth] = rows
        print(f'oracle at {1000 * depth:.0f} mm deeper: {summarize(rows)}', flush=True)
    depth = max(demonstrations, key=lambda d: score(demonstrations[d]))
    references = [row for row in demonstrations[depth] if row.get('feature') and row['stable']]
    if len(references) < 2:
        write_json(args.output / 'results.json', {'demonstrations': demonstrations})
        raise RuntimeError('too few stable oracle reference images')
    tuned = {}
    for mode, gain in [('fixed', 0.5), *[('projected', item) for item in TUNING_GAINS]]:
        rows = [attempt(seed, mode, depth, [r for r in references if r['seed'] != seed], gain)
                for seed in TUNING_SEEDS]
        tuned[(mode, gain)] = rows
        print(f'tune {mode}/{gain}: {summarize(rows)}', flush=True)
    best_gain = max(TUNING_GAINS, key=lambda g: score(tuned[('projected', g)]))
    evaluation = {}
    for mode, gain in [('uncorrected', 0.5), ('fixed', 0.5), ('projected', best_gain), ('oracle', 0.5)]:
        rows = [attempt(seed, mode, depth, references, gain) for seed in EVALUATION_SEEDS]
        evaluation[mode] = rows
        print(f'held-out {mode}: {summarize(rows)}', flush=True)
    write_json(args.output / 'results.json', {
        'tuning_seeds': TUNING_SEEDS, 'evaluation_seeds': EVALUATION_SEEDS,
        'perturbation_mm': 1000 * POSITION_ERROR_M, 'selected_depth_offset_mm': 1000 * depth,
        'selected_projected_gain': best_gain, 'references': references,
        'demonstrations': demonstrations,
        'tuning': {f'{mode}/{gain}': rows for (mode, gain), rows in tuned.items()},
        'evaluation': evaluation,
    })


if __name__ == '__main__':
    main()
