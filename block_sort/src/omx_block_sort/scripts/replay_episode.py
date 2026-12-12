#!/usr/bin/env python3
"""HDF5 에피소드를 mp4로 변환해 확인 (카메라 이미지 + 관절값 요약).

  python scripts/replay_episode.py datasets/block_sort_sim/episode_0000.hdf5
"""
import argparse
import os
import sys

import cv2
import h5py
import imageio
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.ui import depth_to_color  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('episode')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()
    with h5py.File(args.episode, 'r') as f:
        cams = list(f['observations/images'])
        tiles = []
        for c in cams:
            a = f[f'observations/images/{c}'][:]
            if a.ndim == 3:   # 깊이(mm) → 컬러맵
                a = np.stack([cv2.cvtColor(depth_to_color(d), cv2.COLOR_BGR2RGB) for d in a])
            tiles.append(a)
        frames = np.concatenate(tiles, axis=2)
        fps = int(f.attrs['fps'])
        print(f'T={len(frames)} cams={cams} success={f.attrs["success_mask"]} seed={f.attrs["seed"]}')
        print('action min', f['action'][:].min(0).round(2), 'max', f['action'][:].max(0).round(2))
    out = args.out or args.episode.replace('.hdf5', '.mp4')
    imageio.mimsave(out, list(frames), fps=fps, macro_block_size=1)
    print('saved', out)


if __name__ == '__main__':
    main()
