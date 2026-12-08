"""Offline checks for the smoothed Leader -> Follower path (no ROS, no hardware)."""
import hashlib
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from test_safety import good_report
from verify import SMOOTHER, validate

ORIGINAL = ROOT.parents[4] / 'scripts' / 'motion_smoothing' / 'smoother.py'


@pytest.mark.skipif(not ORIGINAL.exists(), reason='only inside the omx-workspace checkout')
def test_smoother_copy_matches_original():
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    assert digest(ROOT / 'smoother.py') == digest(ORIGINAL)


def smoothed_report():
    report = good_report()
    for side in ('left', 'right'):
        smoother = {'name': SMOOTHER, 'namespace': f'/omx/{side}'}
        report['topics'][f'/omx/{side}/leader/joint_trajectory']['subscribers'] = [smoother]
        report['topics'][f'/omx/{side}/smoother/joint_trajectory'] = {
            'fps': 100, 'publishers': [smoother],
            'subscribers': [{'name': 'gripper_guard', 'namespace': f'/omx/{side}/follower'}]}
    return report


def test_smoothed_graph_valid():
    assert validate(smoothed_report()) == []


def test_smoother_bypassing_gripper_guard_rejected():
    report = smoothed_report()
    report['topics']['/omx/left/smoother/joint_trajectory']['subscribers'] = [
        {'name': 'arm_controller', 'namespace': '/omx/left/follower'}]
    assert validate(report)


def test_follower_on_leader_and_smoother_rejected():
    report = smoothed_report()
    report['topics']['/omx/left/leader/joint_trajectory']['subscribers'].append(
        {'name': 'arm_controller', 'namespace': '/omx/left/follower'})
    assert validate(report)


def test_second_smoothed_command_publisher_rejected():
    report = smoothed_report()
    report['topics']['/omx/left/smoother/joint_trajectory']['publishers'].append(
        {'name': 'cyclo_inference', 'namespace': '/'})
    assert validate(report)


def test_cross_side_smoother_rejected():
    report = smoothed_report()
    report['topics']['/omx/right/smoother/joint_trajectory']['subscribers'] = [
        {'name': 'arm_controller', 'namespace': '/omx/left/follower'}]
    assert validate(report)


def test_slow_stale_smoother_rejected():
    report = smoothed_report()
    report['topics']['/omx/left/smoother/joint_trajectory']['fps'] = 0
    assert validate(report)


OFFICIAL_PROFILE = ''.join(
    '<gpio name="dxl%d"><param name="Profile Velocity">50</param>'
    '<param name="Profile Acceleration">25</param></gpio>' % i for i in range(11, 17))


def test_track_limits_are_80_percent_of_official_profile():
    from track_limits import profile_limits, track_limits
    velocity, acceleration = profile_limits(OFFICIAL_PROFILE)
    assert velocity == pytest.approx(1.1991, abs=1e-4)      # 50 x 0.229 rev/min
    assert acceleration == pytest.approx(9.3627, abs=1e-4)  # 25 x 214.577 rev/min^2
    assert track_limits(OFFICIAL_PROFILE, 0.8) == pytest.approx((0.8 * velocity, 0.8 * acceleration))


def test_slowest_motor_profile_wins():
    from track_limits import profile_limits
    slower = OFFICIAL_PROFILE.replace('<param name="Profile Velocity">50</param>', '<param name="Profile Velocity">40</param>', 1)
    assert profile_limits(slower)[0] == pytest.approx(40 * 0.229 * 2 * 3.141592653589793 / 60)


@pytest.mark.parametrize('urdf', ['', OFFICIAL_PROFILE.replace('>50<', '>0<')])
def test_missing_or_unlimited_profile_rejected(urdf):
    from track_limits import track_limits
    with pytest.raises(ValueError):
        track_limits(urdf, 0.8)


@pytest.mark.parametrize('ratio', [0, -0.1, 1.2])
def test_bad_ratio_rejected(ratio):
    from track_limits import track_limits
    with pytest.raises(ValueError):
        track_limits(OFFICIAL_PROFILE, ratio)
