"""OMX-F 해석적 IK: fk(ik(p)) == p 왕복 검사 (팔 베이스 좌표계, m / rad)."""
import math

from omx_assembly_sim.mj_scene import joint_ok
from omx_assembly_sim.omx_ik import fk, ik, IKError
import pytest

TARGETS = [  # (x, y, z, pitch)
    (0.20, 0.00, 0.18, 0.0),
    (0.15, 0.08, 0.12, -0.5),
    (0.18, -0.05, 0.03, -math.pi / 2),
    (0.12, 0.00, 0.25, 0.3),
]


@pytest.mark.parametrize('p', TARGETS)
def test_round_trip(p):
    q = ik(*p)
    assert len(q) == 5
    got = fk(q)
    for a, b in zip(got, p):
        assert a == pytest.approx(b, abs=1e-9)


def test_roll_passes_through():
    assert ik(0.2, 0.0, 0.18, 0.0, roll=0.7)[4] == 0.7


def test_unreachable_raises():
    with pytest.raises(IKError):
        ik(0.6, 0.0, 0.1)


def test_level_grasp_in_front_is_within_joint_limits():
    # 두 팔 사이 정면 공중 조립 높이 (README: 수평 그리퍼는 z 약 0.16 m 이상에서 가능)
    assert joint_ok(ik(0.19, 0.0, 0.18, 0.0))
