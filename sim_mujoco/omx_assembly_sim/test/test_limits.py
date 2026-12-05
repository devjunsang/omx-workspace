"""리더 명령 검사·관절 속도 제한 (시뮬 팔로워)."""
import math

from omx_assembly_sim.limits import leader_positions, step_targets

JOINTS = ['joint1', 'joint2', 'gripper_joint_1']
LO, HI = [-1.0, -1.0, 0.0], [1.0, 1.0, 1.5]
VEL = [2.0, 2.0, 5.0]


def test_leader_positions_reorders_by_name():
    q = leader_positions(['gripper_joint_1', 'joint1', 'joint2'], [0.3, 0.1, 0.2], JOINTS)
    assert q == [0.1, 0.2, 0.3]


def test_leader_positions_missing_and_nonfinite_are_none():
    q = leader_positions(['joint1', 'joint2'], [float('nan'), float('inf')], JOINTS)
    assert q == [None, None, None]


def test_step_is_rate_limited():
    out = step_targets([0.0, 0.0, 0.0], [1.0, -1.0, 1.0], LO, HI, VEL, 0.01)
    assert out == [0.02, -0.02, 0.05]


def test_none_holds_joint():
    out = step_targets([0.5, -0.5, 0.2], [None, None, None], LO, HI, VEL, 0.01)
    assert out == [0.5, -0.5, 0.2]


def test_nan_does_not_drift():
    t = [0.0, 0.0, 0.0]
    for _ in range(1000):
        t = step_targets(t, [float('nan')] * 3, LO, HI, VEL, 0.01)
    assert t == [0.0, 0.0, 0.0]


def test_result_stays_within_limits():
    t = [0.0, 0.0, 0.0]
    for _ in range(1000):
        t = step_targets(t, [5.0, -5.0, 9.0], LO, HI, VEL, 0.01)
    assert t == HI[:1] + LO[1:2] + HI[2:]
    t = step_targets([3.0, -3.0, -1.0], [0.0, 0.0, 0.0], LO, HI, VEL, 0.01)
    assert all(lo <= v <= hi for v, lo, hi in zip(t, LO, HI))
    assert all(math.isfinite(v) for v in t)
