"""Offline checks for policy smoothing in follower-only mode (no hardware).

Drives smoother.py's tracker with a synthetic policy stream that has chunk-boundary
jumps and 30 Hz back-and-forth jitter, on a simulated clock. Needs ROS 2 Python
(rclpy); skipped without it.
"""
import importlib
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent
rclpy = pytest.importorskip('rclpy')
from sensor_msgs.msg import JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

VEL, ACC, SYNC, TAU = 0.84, 6.6, 0.3, 0.08   # session.FOLLOWER_SMOOTH at ratio 0.7
START = [0.0, -1.86, 1.6, 1.69, 0.0, 0.0]


@pytest.fixture(scope='module')
def smoother():
    sys.path.insert(0, str(ROOT))
    module = importlib.import_module('smoother')
    rclpy.init()
    yield module
    rclpy.try_shutdown()


def make_node(module, clock, resume):
    values = {'max_vel_rad_s': VEL, 'max_acc_rad_s2': ACC, 'gripper_max_vel_rad_s': VEL,
              'gripper_max_acc_rad_s2': ACC, 'sync_vel_rad_s': SYNC, 'filter_tau_s': TAU,
              'output_tau_s': TAU, 'resume_on_stale': resume}

    class Test(module.Smoother):
        def declare_parameter(self, name, value=None, *args, **kwargs):
            return super().declare_parameter(name, values.get(name, value), *args, **kwargs)

        def log(self, text):
            self.logs.append(text)

    Test.logs = []
    module.time.monotonic = lambda: clock[0]
    return Test()


def policy(t):
    """Jumps every 1/6 s chunk boundary plus +-0.05 rad 15 Hz jitter around a reach."""
    chunk = math.floor(t * 6) / 6
    base = [0.7 * min(chunk, 3) / 3, -1.86 + 1.5 * min(chunk, 3) / 3, 1.6 - 0.8 * min(chunk, 3) / 3,
            1.69 - 1.2 * min(chunk, 3) / 3, 0.0, 0.4]
    wiggle = 0.05 * (1 if int(t * 30) % 2 else -1)
    return [b + wiggle for b in base]


def run(node, clock, until, source=policy, follower=None, feed_until=None):
    follower = follower or list(START)
    out = []
    while clock[0] < until:
        if feed_until is None or clock[0] < feed_until:
            msg = JointTrajectory()
            msg.joint_names = list(JOINTS)
            point = JointTrajectoryPoint()
            point.positions = source(clock[0])
            msg.points = [point]
            node.on_leader(msg)
        state = JointState()
        state.name = list(JOINTS)
        state.position = list(follower)
        node.on_follower(state)
        node.tick()
        if node.state in ('SYNC', 'TRACK') and node.out is not None:
            follower = [f + 0.3 * (o - f) for f, o in zip(follower, node.out)]
            out.append((clock[0], list(node.out), node.state))
        clock[0] += 0.01
    return out, follower


JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']


def test_policy_stream_is_bounded_and_without_reversals(smoother):
    clock = [0.0]
    node = make_node(smoother, clock, resume=True)
    out, _ = run(node, clock, 12.0)
    assert out and out[0][2] == 'SYNC'
    for prev, cur in zip(out, out[1:]):
        dt = cur[0] - prev[0]
        for a, b in zip(prev[1], cur[1]):
            assert abs(b - a) / dt <= VEL + 1e-6
    sync = [o for o in out if o[2] == 'SYNC']
    for prev, cur in zip(sync, sync[1:]):
        for a, b in zip(prev[1], cur[1]):
            assert abs(b - a) / (cur[0] - prev[0]) <= SYNC + 1e-6
    track = [o for o in out if o[2] == 'TRACK' and o[0] > 6]
    assert track, 'never reached TRACK'
    v = [[(b - a) / (c[0] - p[0]) for a, b in zip(p[1], c[1])] for p, c in zip(track, track[1:])]
    reversals = sum(1 for p, c in zip(v, v[1:]) for x, y in zip(p, c)
                    if x * y < 0 and abs(x) > 0.05 and abs(y) > 0.05)
    assert reversals == 0
    node.destroy_node()


def test_stale_input_returns_to_wait_and_resyncs(smoother):
    clock = [0.0]
    node = make_node(smoother, clock, resume=True)
    _, follower = run(node, clock, 3.0, feed_until=2.0)
    assert node.state == 'WAIT'
    out, _ = run(node, clock, 4.0, follower=follower)
    assert out and out[0][2] == 'SYNC'
    node.destroy_node()


def test_resync_ignores_lagging_publisher_count(smoother):
    """Graph discovery may not list our own publisher yet: re-SYNC must not STOP."""
    clock = [0.0]
    node = make_node(smoother, clock, resume=True)
    _, follower = run(node, clock, 3.0, feed_until=2.0)
    assert node.state == 'WAIT' and node.pub is not None
    node.get_publishers_info_by_topic = lambda topic: []
    node.count_publishers = lambda topic: 0
    out, _ = run(node, clock, 4.0, follower=follower)
    assert out and out[0][2] == 'SYNC'
    assert not any('STOPPED' in line for line in node.logs)
    node.destroy_node()


def test_stale_input_latches_without_resume(smoother):
    clock = [0.0]
    node = make_node(smoother, clock, resume=False)
    run(node, clock, 3.0, feed_until=2.0)
    assert node.state == 'STOPPED'
    node.destroy_node()


def test_session_follower_smooth_values():
    sys.path.insert(0, str(ROOT))
    session = importlib.import_module('session')
    assert session.FOLLOWER_SMOOTH['smooth'] == 'true'
    assert 0 < float(session.FOLLOWER_SMOOTH['smooth_track_ratio']) <= 1
    assert float(session.FOLLOWER_SMOOTH['smooth_filter_tau']) > 0
    assert float(session.FOLLOWER_SMOOTH['smooth_sync_vel']) > 0
