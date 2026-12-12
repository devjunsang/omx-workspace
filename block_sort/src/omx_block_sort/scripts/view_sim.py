#!/usr/bin/env python3
"""MuJoCo 뷰어로 스크립트 전문가 시연을 실시간으로 본다 (에피소드 반복).

  python scripts/view_sim.py [--seed 0]
"""
import argparse
import os
import sys
import time

import mujoco.viewer

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.env import BlockSortEnv  # noqa: E402
from omx_block_sort.expert import ScriptedExpert  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    env = BlockSortEnv(cameras=())
    seed = args.seed
    with mujoco.viewer.launch_passive(env.model, env.data) as v:
        while v.is_running():
            env.reset(seed)
            for a in ScriptedExpert(env).actions():
                t0 = time.time()
                env.step(a)
                v.sync()
                if not v.is_running():
                    break
                time.sleep(max(0.0, 1.0 / S.CTRL_HZ - (time.time() - t0)))
            print(f'seed {seed}: success={env.success_mask().astype(int)}')
            seed += 1
            time.sleep(1.0)


if __name__ == '__main__':
    main()
