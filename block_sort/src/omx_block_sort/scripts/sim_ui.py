#!/usr/bin/env python3
"""블럭 정리 시뮬레이션 + 카메라 상태 UI.

  python scripts/sim_ui.py [--seed 0] [--no-viewer]

창 2개:
  - MuJoCo 3D 뷰어 (마우스로 시점 조작)
  - "Block Sort - Cameras": 상단 RGB / 상단 깊이 / 손목 / 관찰용 + 상태 패널
키 (카메라 창에서): space 일시정지, n 다음 에피소드, s 스냅샷 저장, q/ESC 종료
"""
import argparse
import os
import sys
import time

import cv2
import mujoco
import mujoco.viewer

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.env import BlockSortEnv  # noqa: E402
from omx_block_sort.expert import ScriptedExpert  # noqa: E402
from omx_block_sort.ui import compose, info_panel, window_closed  # noqa: E402

WIN = 'Block Sort - Cameras'
HINTS = 'space 일시정지   n 다음 에피소드   s 스냅샷   q 종료'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--no-viewer', action='store_true')
    args = ap.parse_args()

    env = BlockSortEnv(cameras=())   # UI가 필요한 카메라만 직접 렌더
    viewer = None if args.no_viewer else mujoco.viewer.launch_passive(env.model, env.data)
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    seed, quit_ = args.seed, False
    snap_dir = os.path.join(WS, 'outputs', 'snapshots')

    while not quit_:
        env.reset(seed)
        actions = ScriptedExpert(env).actions()
        a, step, paused, fps, t_last = S.HOME_Q.copy(), 0, False, 0.0, time.time()
        while True:
            t0 = time.time()
            if not paused:
                a = next(actions, None)
                if a is None:
                    break
                if viewer is not None:
                    with viewer.lock():
                        env.step(a)
                else:
                    env.step(a)
                step += 1
            if viewer is not None:
                if not viewer.is_running():
                    quit_ = True
                    break
                viewer.sync()
            fps = 0.9 * fps + 0.1 / max(time.time() - t_last, 1e-6)
            t_last = time.time()
            header = (f'[자동 시연]  seed {seed}   step {step}   t={step / S.CTRL_HZ:5.1f}s   '
                      f'{fps:4.1f} fps   {"일시정지" if paused else "실행 중"}')
            panel = info_panel(['스크립트 전문가(IK)가 자동으로 시연 중', '순서: 빨강 → 노랑 → 파랑 → 초록',
                                '', '직접 조종 / 캘리브레이션:', '  scripts/teleop_leader.py'], '자동 시연')
            frame = compose(env, header, a, HINTS, panel)
            cv2.imshow(WIN, frame)
            wait = max(1, int(1000 * (1.0 / S.CTRL_HZ - (time.time() - t0))))
            k = cv2.waitKey(wait) & 0xFF
            if k in (ord('q'), 27) or window_closed(WIN):
                quit_ = True
                break
            if k == ord(' '):
                paused = not paused
            if k == ord('n'):
                break
            if k == ord('s'):
                os.makedirs(snap_dir, exist_ok=True)
                path = os.path.join(snap_dir, f'seed{seed}_step{step}.png')
                cv2.imwrite(path, frame)
                print('snapshot', path)
        print(f'seed {seed}: success={env.success_mask().astype(int)}')
        seed += 1
    if viewer is not None:
        viewer.close()
    cv2.destroyAllWindows()
    env.close()


if __name__ == '__main__':
    main()
