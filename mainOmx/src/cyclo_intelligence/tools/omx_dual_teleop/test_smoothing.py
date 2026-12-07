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
            'subscribers': [{'name': 'arm_controller', 'namespace': f'/omx/{side}/follower'}]}
    return report


def test_smoothed_graph_valid():
    assert validate(smoothed_report()) == []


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
