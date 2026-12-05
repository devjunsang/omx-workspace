#!/usr/bin/env python3
"""MOCK_ONLY: publish a synthetic Leader signal on /leader/raw_joint_trajectory.

Pattern (relative to the first Follower pose received on /joint_states):
  0-3 s hold, 3 s joint1 step +0.5 rad, 6-12 s joint2 sine 0.3 rad / 0.5 Hz
  with +-0.01 rad noise on all arm joints, 12 s gripper step +0.4 rad, ends at 15 s.
"""
import math
import random
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
DURATION_S = 15.0


class FakeLeader(Node):
    def __init__(self):
        super().__init__('omx_fake_leader_mock')
        self.base = None
        self.t0 = None
        self.pub = self.create_publisher(JointTrajectory, '/leader/raw_joint_trajectory', 10)
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.create_timer(0.01, self.tick)
        random.seed(0)

    def on_state(self, msg):
        if self.base is None:
            by_name = dict(zip(msg.name, msg.position))
            if all(j in by_name for j in JOINTS):
                self.base = [by_name[j] for j in JOINTS]
                self.t0 = time.monotonic()

    def tick(self):
        if self.base is None:
            return
        t = time.monotonic() - self.t0
        if t > DURATION_S:
            raise SystemExit
        q = list(self.base)
        if t >= 3.0:
            q[0] += 0.5
        if 6.0 <= t < 12.0:
            q[1] += 0.3 * math.sin(2 * math.pi * 0.5 * (t - 6.0))
        if t >= 6.0:
            for i in range(5):
                q[i] += random.uniform(-0.01, 0.01)
        if t >= 12.0:
            q[5] += 0.4
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        msg.points = [JointTrajectoryPoint(positions=q)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeLeader()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
