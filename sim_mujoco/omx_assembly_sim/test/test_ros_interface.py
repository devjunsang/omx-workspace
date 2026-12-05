"""
ROS 인터페이스 계약 검사: 시뮬 노드의 토픽 이름·타입, 리더 끊김 판정.

이름 규칙은 팀 양팔 구성(omx_dual_teleop)의 /omx/<side>/<role> 를 따른다.
"""
import os
import time

os.environ.setdefault('MUJOCO_GL', 'glfw')

import pytest  # noqa: E402
import rclpy  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

teleop_sim = pytest.importorskip('omx_assembly_sim.teleop_sim')

PUBS = {
    '/omx/left/follower/joint_states': 'sensor_msgs/msg/JointState',
    '/omx/right/follower/joint_states': 'sensor_msgs/msg/JointState',
    '/omx/cameras/top/image_raw': 'sensor_msgs/msg/Image',
    '/omx/cameras/side/image_raw': 'sensor_msgs/msg/Image',
    '/omx/cameras/left_wrist/image_raw': 'sensor_msgs/msg/Image',
    '/omx/cameras/right_wrist/image_raw': 'sensor_msgs/msg/Image',
}
SUBS = {
    '/omx/left/leader/joint_trajectory': 'trajectory_msgs/msg/JointTrajectory',
    '/omx/right/leader/joint_trajectory': 'trajectory_msgs/msg/JointTrajectory',
}


@pytest.fixture(scope='module')
def node():
    rclpy.init()
    n = teleop_sim.RosIO()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _by_name(pairs):
    return {name: types[0] for name, types in pairs}


def test_publishers(node):
    got = _by_name(node.get_publisher_names_and_types_by_node(node.get_name(),
                                                              node.get_namespace()))
    for topic, typ in PUBS.items():
        assert got.get(topic) == typ, topic


def test_subscriptions(node):
    got = _by_name(node.get_subscriber_names_and_types_by_node(node.get_name(),
                                                               node.get_namespace()))
    assert {t: got.get(t) for t in SUBS} == SUBS


def _traj(names, values):
    m = JointTrajectory()
    m.joint_names = names
    m.points = [JointTrajectoryPoint(positions=values)]
    return m


def test_leader_alive_then_stale(node):
    names = list(teleop_sim.ARM_JOINTS)
    node.on_leader('left', _traj(names, [0.1] * len(names)))
    q, alive, _ = node.get_leader('left')
    assert alive and q == [0.1] * len(names)
    node.leader['left']['t'] = time.time() - teleop_sim.LEADER_TIMEOUT - 0.01
    _, alive, _ = node.get_leader('left')
    assert not alive


def test_leader_nan_is_not_used(node):
    names = list(teleop_sim.ARM_JOINTS)
    node.on_leader('right', _traj(names, [float('nan')] * len(names)))
    q, _, _ = node.get_leader('right')
    assert q == [None] * len(names)
