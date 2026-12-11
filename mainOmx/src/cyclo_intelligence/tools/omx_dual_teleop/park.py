#!/usr/bin/env python3
"""Fold both follower arms to the park pose through the smoother, then exit.

Runs inside the robot container. It publishes the park pose on the policy topic
that only the follower-only smoother reads (smooth:=true), so the move uses the
smoother's slow SYNC and velocity limits; gripper_guard still clamps the gripper.
Never use it without the smoother: the raw controller would jump to the pose.

Exit 0 when every arm joint is within --tol of the park pose, 1 on timeout,
2 if a side has no smoother listening (refuses to publish).
"""
import argparse
import sys
import time

import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
# UNVERIFIED: mean first frame of the 60 omx_dual_sobin3_all60 demos (training
# start pose: arms folded forward, low over the base).
PARK = {
    'left': [-0.04, -1.86, 1.60, 1.69, -0.03, 0.30],
    'right': [-0.01, -1.82, 1.55, 1.60, -0.02, 0.31],
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sides', nargs='+', default=['left', 'right'], choices=sorted(PARK))
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--tol', type=float, default=0.06, help='rad, arm joints only')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('omx_park')
    state = {}

    def on_state(side):
        def callback(msg):
            if all(j in msg.name for j in JOINTS):
                state[side] = [msg.position[msg.name.index(j)] for j in JOINTS]
        return callback

    pubs = {}
    for side in args.sides:
        node.create_subscription(JointState, f'/omx/{side}/follower/joint_states', on_state(side), 10)
        pubs[side] = node.create_publisher(
            JointTrajectory, f'/omx/{side}/follower/arm_controller/joint_trajectory', 10)

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not all(
            any('smoother' in i.node_name for i in node.get_subscriptions_info_by_topic(
                f'/omx/{side}/follower/arm_controller/joint_trajectory')) for side in args.sides):
        rclpy.spin_once(node, timeout_sec=0.1)
    for side in args.sides:
        readers = [i.node_name for i in node.get_subscriptions_info_by_topic(
            f'/omx/{side}/follower/arm_controller/joint_trajectory')]
        if len(readers) != 1 or 'smoother' not in readers[0]:
            print(f'park: refusing, {side} policy topic readers are {readers} (need only the smoother)')
            return 2

    deadline = time.monotonic() + args.timeout
    reached = False
    while time.monotonic() < deadline:
        for side, pub in pubs.items():
            msg = JointTrajectory()
            msg.joint_names = list(JOINTS)
            point = JointTrajectoryPoint()
            point.positions = list(PARK[side])
            msg.points = [point]
            pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        reached = len(state) == len(pubs) and all(
            abs(a - b) <= args.tol for side in pubs for a, b in zip(state[side][:5], PARK[side][:5]))
        if reached:
            break
    print('park: reached' if reached else 'park: timeout', {s: [round(v, 2) for v in state.get(s, [])] for s in pubs})
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if reached else 1


if __name__ == '__main__':
    sys.exit(main())
