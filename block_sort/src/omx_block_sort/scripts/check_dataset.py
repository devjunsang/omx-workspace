"""실제 녹화 데이터 검사: 끊김 · 시작/끝 자세 · 대상 색을 잡았는지 · 대상 색 상자에 놓았는지.

  ~/omx_color_sort_ws/.venv/bin/python scripts/check_dataset.py ~/omx_color_sort_ws/datasets/block_sort_real_v4 [더 많은 폴더]

에피소드마다 (HDF5는 읽기만 함):
  - 프레임 간격: 50 ms 넘는 비율, 최대 간격, 빠진 프레임 수 추정 (30 Hz 기준)
  - 시작·끝 자세: 팔 관절 1–5가 접힌 자세(real_view.REST_Q)에서 최대 몇 rad 떨어졌는지 (기준 --rest-tol)
  - 잡기: 리더 그리퍼 명령이 벌림(>0.15) → 닫힘(<0)으로 바뀐 순간 + 10프레임의 손목 영상 가운데에서
    가장 많은 색 (HSV) → 대상 색과 같아야 함. 쥔 상태면 그리퍼 각도 > 0 (블럭에 막혀 덜 닫힘)
  - 놓기: 마지막 벌림 순간의 그리퍼 끝 x, y (MuJoCo 모델 정기구학). 실물 상자 위치는 시뮬과 달라서
    대상 색별 중앙값을 상자 위치로 보고, 가장 가까운 상자가 대상 색이 아니거나 3.5 cm보다 멀면 표시
  - 성공 표시(success_mask[대상 색]), 움직임 0.2 rad 미만(to_lerobot.py가 건너뜀)
배치 모드 녹화(real_view.py --layout-mode)면 배치별 요약도: 4색이 다 있는지 (RYBG, 없는 색은 ·)
  → 4색 다 있는 배치만 학습하려면 to_lerobot.py --full-layouts
"""
import argparse
import glob
import os
import sys

import cv2
import h5py
import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort import layouts as LY  # noqa: E402
from omx_block_sort.real_layout import grasp_events  # noqa: E402

COLORS = ('red', 'yellow', 'blue', 'green')
REST_Q = np.array([0.05, -1.85, 1.56, 1.62, 0.0])   # scripts/real_view.py와 같은 값


def wrist_color(img):
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(img[h // 6:h * 5 // 6, w // 4:w * 3 // 4], cv2.COLOR_RGB2HSV)
    H, sat = hsv[..., 0].astype(int), (hsv[..., 1] > 90) & (hsv[..., 2] > 60)
    masks = {'red': (H < 10) | (H > 165), 'yellow': (H >= 18) & (H < 35),
             'green': (H >= 40) & (H < 85), 'blue': (H >= 90) & (H < 130)}
    cnt = {c: int((m & sat).sum()) for c, m in masks.items()}
    best = max(cnt, key=cnt.get)
    return best, cnt[best] / sat.size


class FK:
    def __init__(self):
        self.m = S.build_model()
        self.d = mujoco.MjData(self.m)
        self.site = self.m.site('grasp').id
        self.adr = [self.m.joint(j).qposadr[0] for j in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')]

    def xy(self, q):
        self.d.qpos[self.adr] = q[:5]
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site][:2].copy()


def check(path, fk):
    with h5py.File(path, 'r') as f:
        A = dict(f.attrs)
        q = f['observations/qpos'][:]
        ag = f['action'][:, 5]
        ts = f['timestamp'][:]
        tgt = A.get('target_color', '')
        mask = np.asarray(A.get('success_mask', []), bool)
        gap = np.diff(ts)
        r = {'ep': os.path.basename(path), 'tgt': tgt, 'T': len(q), 'sec': float(ts[-1] - ts[0]),
             'success': bool(mask[COLORS.index(tgt)]) if tgt in COLORS and mask.size == 4 else bool(A.get('success')),
             'slow%': 100 * float((gap > 0.05).mean()), 'max_gap': float(gap.max()),
             'dropped': int(((gap > 0.06) * (np.round(gap / (1 / 30)) - 1)).sum()),
             'start': float(np.abs(q[0, :5] - REST_Q).max()), 'end': float(np.abs(q[-1, :5] - REST_Q).max()),
             'motion': float(np.ptp(q[:, :5], 0).max()), 'problems': []}
        r['grip_start'] = float(q[0, 5])
        ev = grasp_events(ag)          # 리더마다 그리퍼 범위가 달라도 찾음 (docs/ISSUES.md #4)
        r['grasps'] = ev[2] if ev else 0
        if ev is None:
            r['problems'].append('잡기/놓기 없음')
            return r
        pick, place = ev[0], ev[1]
        hold = min(pick + 10, len(q) - 1)
        r['seen'], r['seen_frac'] = wrist_color(f['observations/images/wrist'][hold])
        r['grip_hold'] = float(q[hold, 5])
        r['place_xy'] = fk.xy(q[place])
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--rest-tol', type=float, default=0.35)
    ap.add_argument('--place-tol', type=float, default=0.035, help='상자 중앙값에서 이 거리(m)보다 멀면 표시')
    args = ap.parse_args()
    fk = FK()
    for d in args.dirs:
        d = os.path.expanduser(d)
        rows = [check(p, fk) for p in sorted(glob.glob(os.path.join(d, 'episode_*.hdf5')))]
        placed = [r for r in rows if 'place_xy' in r]
        box = {c: np.median([r['place_xy'] for r in placed if r['tgt'] == c], 0)
               for c in COLORS if any(r['tgt'] == c for r in placed)}
        for r in rows:
            if not r['success']:
                r['problems'].append('실패로 저장')
            if r['motion'] < 0.2:
                r['problems'].append(f'움직임 없음 {r["motion"]:.2f} rad (변환 때 제외)')
            if r['start'] > args.rest_tol:
                r['problems'].append(f'시작 자세가 접힌 자세에서 {r["start"]:.2f} rad')
            if r['end'] > args.rest_tol:
                r['problems'].append(f'끝 자세가 접힌 자세에서 {r["end"]:.2f} rad')
            if r['grip_start'] > 0.3:
                r['problems'].append(f'그리퍼를 벌린 채 시작 {r["grip_start"]:.2f} (v4 녹화는 닫힌 채 -0.15에서 시작)')
            if r['max_gap'] > 0.25:
                r['problems'].append(f'끊김 {r["max_gap"] * 1000:.0f} ms')
            if 'seen' in r:
                if r['seen'] != r['tgt'] or r['seen_frac'] < 0.15:
                    r['problems'].append(f'잡은 색 {r["seen"]}({r["seen_frac"]:.0%}) ≠ 대상 {r["tgt"]}')
                if r['grip_hold'] < 0:
                    r['problems'].append(f'잡은 뒤 그리퍼가 끝까지 닫힘 {r["grip_hold"]:.2f} (빈손?)')
                dist = {c: float(np.hypot(*(r['place_xy'] - b))) for c, b in box.items()}
                near = min(dist, key=dist.get)
                if near != r['tgt'] or dist[r['tgt']] > args.place_tol:
                    r['problems'].append(f'놓은 곳: {near} 상자 쪽 (대상 상자에서 {dist[r["tgt"]] * 100:.1f} cm)')
            if r['grasps'] > 1:
                r['problems'].append(f'다시 잡기 {r["grasps"]}번 (실패 후 복구, 성공이면 문제 아님)')

        n = len(rows)
        print(f'===== {d}: 에피소드 {n}개')
        print('  대상 색 개수:', {c: sum(r['tgt'] == c for r in rows) for c in COLORS})
        print('  상자 위치(놓은 곳 중앙값, m):', {c: np.round(b, 3).tolist() for c, b in box.items()})
        print(f'  길이 {min(r["sec"] for r in rows):.1f}–{max(r["sec"] for r in rows):.1f} s, '
              f'50 ms 넘는 간격 평균 {np.mean([r["slow%"] for r in rows]):.1f}%, '
              f'빠진 프레임 평균 {np.mean([r["dropped"] for r in rows]):.1f}개/에피소드')
        bad = [r for r in rows if r['problems']]
        for r in bad:
            print(f'  {r["ep"]} {r["tgt"]:6s} ' + ' · '.join(r['problems']))
        print(f'  표시된 에피소드 {len(bad)}/{n}' + ('' if bad else ' — 이상 없음'))
        groups = LY.read(sorted(glob.glob(os.path.join(d, 'episode_*.hdf5'))))
        if any(k is not None for k in groups):
            print('  --- 배치별 (R 빨강 Y 노랑 B 파랑 G 초록, · 없음 / 성공 저장·움직임 있는 것만 셈)')
            for line in LY.summary_lines(groups):
                print(line)


if __name__ == '__main__':
    main()
