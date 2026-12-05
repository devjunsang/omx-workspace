"""MuJoCo 씬 생성과 부품 무작위 배치."""
import math

import mujoco
import numpy as np
from omx_assembly_sim.mj_scene import ARM_JOINTS, build, randomize_parts, reachable
from omx_assembly_sim.tasks import PARTS
import pytest


@pytest.fixture(scope='module')
def scene():
    return build(1)


def test_cameras(scene):
    model, _, _ = scene
    names = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, i) for i in range(model.ncam)}
    assert {'top_camera', 'side_camera', 'left/wrist_camera', 'right/wrist_camera'} <= names


def test_two_arms_with_actuators(scene):
    model, _, info = scene
    for side in ('left', 'right'):
        assert len(info[side]['act']) == len(ARM_JOINTS)
        for j in ARM_JOINTS:
            model.joint(f'{side}/{j}')


@pytest.mark.parametrize('seed', range(5))
def test_random_parts_do_not_overlap_and_are_reachable(scene, seed):
    model, data, info = scene
    randomize_parts(model, data, info, np.random.default_rng(seed))
    pts = []
    for pname, p in info['_parts'].items():
        x, y, z = data.qpos[p['qadr']:p['qadr'] + 3]
        assert z == pytest.approx(0.0005)
        top = max(g[1][2] + (g[2][2] if g[0] == 'box' else g[2][1]) for g in PARTS[pname]['geoms'])
        assert reachable(info, x, y, z_side=0.015, z_top=top + 0.01)
        pts.append((x, y, p['radius']))
    for i, (x1, y1, r1) in enumerate(pts):
        for x2, y2, r2 in pts[i + 1:]:
            assert math.hypot(x1 - x2, y1 - y2) >= r1 + r2
