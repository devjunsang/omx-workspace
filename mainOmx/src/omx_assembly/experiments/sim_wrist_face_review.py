"""Score the wrist face and aperture fit against MuJoCo geometry during a grasp."""

import argparse
import json
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from omx_assembly import face_vision, wrist
from omx_assembly.controller import Assembly
from omx_assembly.skills import Skills
from omx_assembly.twin_layouts import shared_reach_layout
from omx_assembly.twin_rig import TwinRig

from socket_grasp_benchmark import oracle_block, reference_values
from wrist_face_review import annotate, result_record

SEEDS = (11, 22)


def review(seed, output):
    config, states = shared_reach_layout(seed)
    with TwinRig(config) as rig:
        assembly = Assembly(rig, config, log=lambda _message: None)
        found, _ = assembly.perceive()
        block = found.get('female')
        if block is None:
            return {'seed': seed, 'error': 'fixed camera did not find the socket'}
        arm = assembly.left
        predicted_rotation = Rotation.from_quat(np.roll(block.quat_wxyz, -1))
        predicted_origin = np.asarray(block.position_m)
        samples = {}
        hold_prior = None
        closing_at = None

        def review_frame(label):
            nonlocal hold_prior
            image = wrist.undistort(rig.wrist_image(arm.side), config, arm.side)
            camera = wrist.wrist_camera(config, arm.side, arm.arm, arm.current())
            if closing_at is not None and hold_prior is not None:
                prior = hold_prior
            else:
                prior = face_vision.project_socket_top(camera, predicted_rotation, predicted_origin)
            fit = face_vision.fit_socket_faces(image, prior, strict_outline=True)
            if label == 'before_close' and fit is not None:
                hold_prior = fit.projection
            # The exact aperture enters only here, after the camera fit.
            true_origin, true_rotation = rig.part_pose('female')
            truth = face_vision.project_socket_top(camera, true_rotation, true_origin)
            record = result_record(fit)
            if truth.aperture is not None:
                target = camera.project(true_origin + true_rotation.apply([0, 0, 0.027]))[0]
                record['true_center_px'] = target.tolist()
                estimated = record['aperture_center_px']
                if estimated is not None:
                    record['center_error_px'] = float(np.linalg.norm(np.array(estimated) - target))
            samples[label] = record
            canvas = annotate(image, fit)
            cv2.imwrite(str(output / f'sim_{seed:02d}_{label}.png'), np.hstack((image, canvas)))

        # Ground truth selects a repeatable expert trajectory. The detector still
        # receives the same fixed-camera prior it would use without the expert.
        expert = oracle_block(rig)
        wrist.look(arm, assembly._grasp_point(expert))
        review_frame('approach')
        arguments = assembly._socket_grasp(expert)[0]
        rig.grasp_view_reference = {('left', 'female'): reference_values((0, 0, 5000), arguments[4])}
        step = rig.sim.step

        def observe():
            step()
            if closing_at is not None and rig.time() - closing_at >= 0.25 and 'closing' not in samples:
                review_frame('closing')

        rig.sim.step = observe

        def before_close(_arm, *args):
            nonlocal closing_at
            review_frame('before_close')
            closing_at = rig.time()
            return args[3], args[2], args[1], args[5], args[6]

        with patch.object(Skills, 'servo_grasp', before_close):
            held = arm.grasp(*arguments)
        review_frame('lifted')
        return {'seed': seed, 'socket_state': states['female'], 'held': held is not None, 'samples': samples}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    results = []
    for seed in SEEDS:
        record = review(seed, args.output)
        results.append(record)
        print(seed, {phase: (r['status'], r.get('center_error_px'))
                     for phase, r in record.get('samples', {}).items()}, flush=True)
    (args.output / 'sim-face-aperture-review.json').write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
