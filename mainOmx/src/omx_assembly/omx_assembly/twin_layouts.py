"""Random Task 2 layouts within the twin's common top-down reach (SIM_ONLY)."""

from functools import lru_cache

import numpy as np

from omx_simulation.block_layouts import BASE_SCENE
from omx_simulation.scene import Simulation, read_config

from .parts import GROUPS, HEAD_SIZE_MM, STATES, resting_height_m, resting_rotation
from .skills import TOP_DOWN_REACH_M
from .twin_rig import scene_config

MAT_SAMPLE_BOUNDS_M = ((-0.19, -0.13), (0.19, 0.10))
MIN_PART_SEPARATION_M = 0.07
SAMPLES_PER_PART = 512
MAX_SAMPLE_BATCHES = 16


@lru_cache(maxsize=1)
def _base_scene_and_joint1_xy():
    config = read_config(BASE_SCENE)
    sim = Simulation(config=config)
    anchors = np.array([sim.data.xanchor[sim.model.joint(f'{side}/joint1').id, :2]
                        for side in ('left', 'right')])
    return config, anchors


def _reachable_positions(rng, grasp_offset_xy_m, joint1_xy_m):
    lower, upper = MAT_SAMPLE_BOUNDS_M
    xy = rng.uniform(lower, upper, size=(SAMPLES_PER_PART, 2))
    points = np.stack((xy, xy + grasp_offset_xy_m), axis=1)
    displacement = points[:, None, :, :] - joint1_xy_m[None, :, None, :]
    within_radius = (displacement ** 2).sum(axis=-1) <= TOP_DOWN_REACH_M ** 2
    return xy[within_radius.all(axis=(1, 2))]


def shared_reach_layout(seed, female_state=None, male_state=None):
    """Sample two separated parts with origins and grasp centres in both circles."""
    base, joint1_xy_m = _base_scene_and_joint1_xy()
    rng = np.random.default_rng(seed)
    states, rotations = {}, {}
    grasp_offsets = {}
    for part, forced in (('female', female_state), ('male', male_state)):
        names = [state for state, _ in STATES[part] if state != 'leg_down']
        state = forced if forced is not None else names[rng.integers(len(names))]
        rotation = resting_rotation(part, state, rng.uniform(-np.pi, np.pi))
        states[part], rotations[part] = state, rotation
        grasp_local_mm = (np.vstack(GROUPS[part]).mean(axis=0) if part == 'female'
                          else [0.0, 0.0, HEAD_SIZE_MM[2] / 2])
        grasp_offsets[part] = rotation.apply(grasp_local_mm)[:2] / 1000.0

    for _ in range(MAX_SAMPLE_BATCHES):
        left = _reachable_positions(rng, grasp_offsets['female'], joint1_xy_m)
        right = _reachable_positions(rng, grasp_offsets['male'], joint1_xy_m)
        distances = np.linalg.norm(left[:, None, :] - right[None, :, :], axis=-1)
        pairs = np.argwhere(distances > MIN_PART_SEPARATION_M)
        if len(pairs):
            i, j = pairs[rng.integers(len(pairs))]
            positions = {'female': left[i], 'male': right[j]}
            break
    else:
        raise ValueError(f'Seed {seed}: no separated pair in the shared top-down reach')

    placements = {
        part: {'xy_m': xy.tolist(),
               'origin_height_above_mat_m': resting_height_m(part, rotations[part]),
               'quat_wxyz': np.roll(rotations[part].as_quat(), 1).tolist()}
        for part, xy in positions.items()
    }
    return scene_config(base, placements), states
