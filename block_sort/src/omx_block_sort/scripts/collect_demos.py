#!/usr/bin/env python3
"""스크립트 전문가로 시연 에피소드를 수집해 HDF5(ACT/ALOHA 형식)로 저장.

  python scripts/collect_demos.py --episodes 50 --out ../../datasets/block_sort_sim

episode_XXXX.hdf5
  /observations/qpos           (T, 6)  float32   joint1-5, gripper_joint_1 (rad)
  /observations/qvel           (T, 6)  float32
  /observations/images/<cam>   (T, H, W, 3) uint8  (gzip)
  /observations/images/top_depth (T, H, W) uint16 [mm] (gzip, 0 = 무효)
  /action                      (T, 6)  float32   관절 위치 목표 (리더 팔 관절값과 같은 의미)
  attrs: sim, seed, success, success_mask, colors, fps, cameras
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.dataset import blocks_attr, next_index, save_episode  # noqa: E402
from omx_block_sort.env import BlockSortEnv  # noqa: E402
from omx_block_sort.expert import ScriptedExpert  # noqa: E402


def _new_buf(obs):
    return {'qpos': [], 'qvel': [], 'action': [], 'images': {c: [] for c in obs['images']}}


def run_episode(env, seed, noise, speed_range, per_block=False):
    """반환: [(buf, success_mask, meta)] — per_block이면 블럭마다 하나씩(4개), 아니면 1개."""
    rng = np.random.default_rng(seed)
    obs = env.reset(seed)
    blocks0 = env.block_poses()
    expert = ScriptedExpert(env, noise=noise, speed=rng.uniform(*speed_range), rng=rng,
                            home_between=per_block)
    segs, buf, cur, meta = [], _new_buf(obs), None, None
    for a in expert.actions():
        if per_block and expert.current != cur:          # 다음 블럭 시작 → 이전 구간 저장
            if cur is not None and buf['action']:
                segs.append((buf, env.success_mask(), meta))
            cur = expert.current
            meta = {'mode': 'block', 'target_color': cur, 'block_init': blocks_attr(env.block_poses())}
            buf = _new_buf(obs)
        buf['qpos'].append(obs['qpos'])
        buf['qvel'].append(obs['qvel'])
        for c, img in obs['images'].items():
            buf['images'][c].append(img)
        buf['action'].append(a)
        obs = env.step(a)
    if per_block:
        if buf['action']:
            segs.append((buf, env.success_mask(), meta))
        return segs
    return [(buf, env.success_mask(), {'mode': 'full', 'block_init': blocks_attr(blocks0)})]


def save(path, buf, seed, mask, **extra_attrs):
    save_episode(path, buf, seed, mask, **extra_attrs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=10)
    ap.add_argument('--out', default=os.path.join(WS, 'datasets', 'block_sort_sim'))
    ap.add_argument('--start-seed', type=int, default=0)
    ap.add_argument('--cameras', default='top,wrist')
    ap.add_argument('--depth', default='top', help="깊이 기록 카메라 (빈 문자열=없음)")
    ap.add_argument('--width', type=int, default=320)
    ap.add_argument('--height', type=int, default=240)
    ap.add_argument('--noise', type=float, default=0.002, help='목표 위치 노이즈 (m)')
    ap.add_argument('--speed', type=float, nargs=2, default=(0.85, 1.15), help='속도 배율 범위')
    ap.add_argument('--keep-failed', action='store_true')
    ap.add_argument('--per-block', action='store_true',
                    help='블럭 1개 단위 에피소드 (블럭마다 홈 복귀, 배치 1번 → 에피소드 4개)')
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    env = BlockSortEnv(cameras=args.cameras.split(','), width=args.width, height=args.height,
                       depth_cameras=[c for c in args.depth.split(',') if c])
    saved, seed = 0, args.start_seed
    while saved < args.episodes:
        t0 = time.time()
        try:
            segs = run_episode(env, seed, args.noise, args.speed, args.per_block)
        except RuntimeError as e:      # IK 실패 등
            print(f'seed {seed}: skip ({e})')
            seed += 1
            continue
        for buf, mask, meta in segs:
            tgt = meta.get('target_color')
            ok = bool(mask[S.COLOR_NAMES.index(tgt)]) if tgt else bool(mask.all())
            if (ok or args.keep_failed) and saved < args.episodes:
                path = os.path.join(args.out, f'episode_{next_index(args.out):04d}.hdf5')
                save(path, buf, seed, mask, **meta)
                saved += 1
            print(f'seed {seed}{" " + tgt if tgt else ""}: T={len(buf["action"])} '
                  f'success={mask.astype(int)} {"saved" if ok or args.keep_failed else "dropped"}')
        print(f'  ({time.time() - t0:.1f}s)')
        seed += 1
    env.close()
    print(f'{saved} episodes → {args.out}')


if __name__ == '__main__':
    main()
