#!/usr/bin/env python3
"""가짜 리더: 실제 OMX-L 없이 teleop_leader.py를 시험하기 위한 노드.

스크립트 전문가의 동작을 실제 리더와 같은 토픽·형식으로 30 Hz 발행한다.
  /leader/joint_trajectory  (trajectory_msgs/JointTrajectory, joint1-5 + gripper_joint_1)

  python scripts/mock_leader.py --seed 1000     # teleop_leader.py와 같은 seed → 같은 블럭 배치
"""
import argparse
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.env import BlockSortEnv  # noqa: E402
from omx_block_sort.expert import ScriptedExpert  # noqa: E402

JOINTS = [*S.ARM_JOINTS, S.GRIPPER_JOINT]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--topic', default='/leader/joint_trajectory')
    ap.add_argument('--hold', type=float, default=2.0, help='시작/끝 홈 자세 유지 시간 (s)')
    ap.add_argument('--per-block', action='store_true', help='블럭마다 홈으로 복귀 (블럭 1개 단위 녹화 시험)')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('mock_leader')
    pub = node.create_publisher(JointTrajectory, args.topic, 10)

    env = BlockSortEnv(cameras=())
    env.reset(args.seed)          # 시뮬과 같은 배치에서 전문가 동작 생성 (자체 시뮬로 진행)

    def publish(q):
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        msg.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                           time_from_start=Duration())]
        pub.publish(msg)

    def actions():
        for _ in range(int(args.hold * S.CTRL_HZ)):
            yield S.HOME_Q
        for a in ScriptedExpert(env, home_between=args.per_block).actions():
            env.step(a)
            yield a
        for _ in range(int(args.hold * S.CTRL_HZ)):
            yield S.HOME_Q

    print(f'mock leader → {args.topic} (seed {args.seed})')
    n = 0
    for a in actions():
        t0 = time.time()
        publish(a)
        n += 1
        time.sleep(max(0.0, 1.0 / S.CTRL_HZ - (time.time() - t0)))
    print(f'done: {n} msgs, mock success={env.success_mask().astype(int)}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
