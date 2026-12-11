"""The seeded Task 2 layouts use the two model joint1 centres without rendering."""

import numpy as np
from scipy.spatial.transform import Rotation

from omx_simulation.block_layouts import BASE_SCENE
from omx_simulation.scene import Simulation, read_config

from omx_assembly.parts import GROUPS, HEAD_SIZE_MM
from omx_assembly.skills import TOP_DOWN_REACH_M
from omx_assembly.twin_layouts import MIN_PART_SEPARATION_M, shared_reach_layout


def test_shared_reach_for_origins_and_grasp_centres():
    sim = Simulation(config=read_config(BASE_SCENE))
    bases = np.array([sim.data.xanchor[sim.model.joint(f'{side}/joint1').id, :2]
                      for side in ('left', 'right')])
    seen = {'female': set(), 'male': set()}
    for seed in range(128):
        config, states = shared_reach_layout(seed)
        parts = config['parts']
        centres = [np.asarray(parts[part]['xy_m']) for part in ('female', 'male')]
        assert np.linalg.norm(centres[0] - centres[1]) > MIN_PART_SEPARATION_M
        for part, xy in zip(('female', 'male'), centres):
            seen[part].add(states[part])
            rotation = Rotation.from_quat(np.roll(parts[part]['quat_wxyz'], -1))
            local_mm = (GROUPS['female'][0].mean(axis=0) if part == 'female'
                        else [0, 0, HEAD_SIZE_MM[2] / 2])
            grasp_xy = xy + rotation.apply(local_mm)[:2] / 1000.0
            for point in (xy, grasp_xy):
                assert all(np.linalg.norm(bases - point, axis=1) <= TOP_DOWN_REACH_M)
    assert len(seen['female']) == 6
    assert len(seen['male']) == 5
    assert 'leg_down' not in seen['male']


def test_seed_is_reproducible_and_can_force_resting_states():
    first = shared_reach_layout(22, 'opening_up', 'lying+y')
    second = shared_reach_layout(22, 'opening_up', 'lying+y')
    assert first == second
    assert first[1] == {'female': 'opening_up', 'male': 'lying+y'}
