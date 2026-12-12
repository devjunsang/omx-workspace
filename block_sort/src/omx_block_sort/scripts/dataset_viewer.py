#!/usr/bin/env python3
"""녹화한 에피소드 확인: 영상(상단 RGB·깊이·손목) + 관절 각도 그래프 재생.

  python scripts/dataset_viewer.py [~/omx_color_sort_ws/datasets/block_sort_teleop]

그래프: 실선 = 팔로워 관절 각도(observations/qpos), 점선 = 리더 명령(action), 세로선 = 현재 프레임
키: space 재생/정지, a/d 또는 ←/→ 한 프레임, [ ] 이전/다음 에피소드, 1/2/4 재생 속도,
    x 두 번 = 휴지통으로 이동(trash/), q 종료.  아래 타임라인을 클릭하면 그 시점으로 이동.
"""
import argparse
import os
import sys
import time

import cv2
import h5py
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort.dataset import list_episodes, move_to_trash  # noqa: E402
from omx_block_sort.ui import H, W, Canvas, depth_to_color, font, window_closed  # noqa: E402,F401

WIN = 'Block Sort - Dataset Viewer'
NAMES = ['j1 베이스', 'j2 어깨', 'j3 팔꿈치', 'j4 손목상하', 'j5 손목회전', '그리퍼']
CURVE = [(230, 120, 40), (40, 120, 220), (40, 160, 60), (170, 60, 190), (200, 60, 60), (90, 90, 90)]
BAR_H = 90


class Episode:
    def __init__(self, path):
        self.path = path
        self.f = h5py.File(path, 'r')
        self.qpos = self.f['observations/qpos'][:]
        self.action = self.f['action'][:]
        self.T = len(self.action)
        self.fps = int(self.f.attrs.get('fps', 30))
        self.cams = list(self.f['observations/images'])
        self.attrs = dict(self.f.attrs)
        self.plot = self._plot()

    def frame(self, t):
        out = {}
        for c in self.cams:
            out[c] = self.f[f'observations/images/{c}'][t]
        return out

    def _plot(self):
        """관절 6개 그래프 (2열 × 3행) — 에피소드마다 한 번만 그림."""
        img = np.full((H, W, 3), 252, np.uint8)
        self.cells = []
        for i in range(6):
            r, k = divmod(i, 2)
            x0, y0, w, h = k * 200 + 34, r * 100 + 18, 160, 70
            self.cells.append((x0, y0, w, h))
            q, a = self.qpos[:, i], self.action[:, i]
            lo, hi = min(q.min(), a.min()), max(q.max(), a.max())
            pad = max(0.05, 0.1 * (hi - lo))
            lo, hi = lo - pad, hi + pad
            xs = x0 + np.arange(self.T) * (w - 1) / max(1, self.T - 1)

            def ys(v):
                return y0 + h - (v - lo) / (hi - lo) * h  # noqa: B023
            cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (225, 225, 225), 1)
            pa = np.stack([xs, ys(a)], 1).astype(np.int32)
            for j in range(0, len(pa) - 1, 2):            # 점선: 리더 명령
                cv2.line(img, tuple(pa[j]), tuple(pa[j + 1]), (180, 180, 180), 1, cv2.LINE_AA)
            cv2.polylines(img, [np.stack([xs, ys(q)], 1).astype(np.int32)], False, CURVE[i], 1,
                          cv2.LINE_AA)
            self.cells[-1] = (x0, y0, w, h, lo, hi)
        c = Canvas(img)
        c.rect(0, 0, W, 16, fill=(30, 30, 30))
        c.text('관절 각도 (rad)  — 실선 팔로워 · 점선 리더 명령', 6, 8, 11, (255, 255, 255), anchor='lm')
        for i, (x0, y0, w, h, lo, hi) in enumerate(self.cells):
            c.text(NAMES[i], x0, y0 + 1, 11, CURVE[i])
            c.text(f'{hi:+.1f}', x0 - 3, y0, 9, (140, 140, 140), anchor='ra')
            c.text(f'{lo:+.1f}', x0 - 3, y0 + h - 10, 9, (140, 140, 140), anchor='ra')
        return c.array()

    def close(self):
        self.f.close()


def tile(img, title):
    c = Canvas(cv2.resize(img, (W, H), interpolation=cv2.INTER_NEAREST) if img.shape[:2] != (H, W) else img)
    c.rect(0, 0, W, 20, fill=(30, 30, 30))
    c.text(title, 6, 10, 12, (255, 255, 255), anchor='lm')
    return c.array()


def render(ep, t, idx, n_eps, playing, speed, confirm_del):
    fr = ep.frame(t)
    top = tile(fr['top'], '상단 RGB') if 'top' in fr else np.zeros((H, W, 3), np.uint8)
    dep = tile(depth_to_color(fr['top_depth']), '상단 깊이') if 'top_depth' in fr else np.zeros((H, W, 3), np.uint8)
    wr = tile(fr['wrist'], '손목 카메라') if 'wrist' in fr else np.zeros((H, W, 3), np.uint8)
    plot = ep.plot.copy()
    for i, (x0, y0, w, h, lo, hi) in enumerate(ep.cells):
        x = int(x0 + t * (w - 1) / max(1, ep.T - 1))
        cv2.line(plot, (x, y0), (x, y0 + h), (220, 40, 40), 1)
        y = int(y0 + h - (ep.qpos[t, i] - lo) / (hi - lo) * h)
        cv2.circle(plot, (x, y), 3, CURVE[i], -1, cv2.LINE_AA)
    c = Canvas(plot)
    for i, (x0, y0, w, h, lo, hi) in enumerate(ep.cells):
        c.text(f'{ep.qpos[t, i]:+.2f}', x0 + w, y0 + 1, 11, (40, 40, 40), anchor='ra')
    plot = c.array()

    bar = Canvas(np.full((BAR_H, 2 * W, 3), 245, np.uint8))
    a = ep.attrs
    mask = np.asarray(a.get('success_mask', []))
    name = os.path.basename(ep.path)
    tgt = str(a.get('target_color', '')) if str(a.get('mode', 'full')) == 'block' else ''
    unit = f'블럭 1개({tgt})' if tgt else '블럭 4개'
    ok = (f'{int(mask[["red", "yellow", "blue", "green"].index(tgt)])}/1' if tgt and len(mask)
          else f'{int(mask.sum())}/{len(mask)}')
    bar.text(f'{name}   ({idx + 1}/{n_eps})   {ep.T} 프레임 · {ep.T / ep.fps:.1f}초 · seed {a.get("seed", "?")} · '
             f'{a.get("source", "?")} · {unit} · 성공 {ok}', 10, 6, 13, bold=True)
    bar.text(f'{"▶ 재생" if playing else "❚❚ 정지"}  x{speed}   {t / ep.fps:5.1f}s / {ep.T / ep.fps:.1f}s   '
             f'frame {t}', 10, 28, 12, (90, 90, 90))
    tl_x0, tl_x1, tl_y = 10, 2 * W - 10, 54
    bar.rect(tl_x0, tl_y, tl_x1, tl_y + 10, fill=(215, 215, 215), radius=3)
    px = tl_x0 + int((tl_x1 - tl_x0) * t / max(1, ep.T - 1))
    bar.rect(tl_x0, tl_y, px, tl_y + 10, fill=(230, 120, 40), radius=3)
    hint = ('x를 한 번 더 누르면 이 에피소드를 trash/로 이동' if confirm_del else
            'space 재생   a/d ←/→ 프레임   [ ] 에피소드   1/2/4 속도   x 휴지통   q 종료   타임라인 클릭=이동')
    bar.text(hint, 10, 70, 11, (200, 60, 30) if confirm_del else (130, 130, 130))
    grid = np.vstack([np.hstack([top, dep]), np.hstack([wr, plot]), bar.array()])
    return cv2.cvtColor(grid, cv2.COLOR_RGB2BGR), (tl_x0, tl_x1, 2 * H + tl_y - 4, 2 * H + tl_y + 14)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir', nargs='?', default=os.path.join(WS, 'datasets', 'block_sort_teleop'))
    ap.add_argument('--episode', type=int, default=-1, help='처음 열 에피소드 번호 (기본: 마지막)')
    args = ap.parse_args()

    eps = list_episodes(args.dir)
    if not eps:
        print(f'에피소드 없음: {args.dir}')
        return
    idx = args.episode if args.episode >= 0 else len(eps) - 1
    idx = min(idx, len(eps) - 1)
    ep = Episode(eps[idx]['path'])
    t, playing, speed, confirm_del = 0, True, 1, False
    seek = {'t': None, 'tl': (0, 1, 0, 0)}

    def on_mouse(event, x, y, flags, _):
        x0, x1, y0, y1 = seek['tl']
        if event in (cv2.EVENT_LBUTTONDOWN,) or (event == cv2.EVENT_MOUSEMOVE and flags & cv2.EVENT_FLAG_LBUTTON):
            if y0 <= y <= y1:
                seek['t'] = int(np.clip((x - x0) / (x1 - x0), 0, 1) * (ep.T - 1))

    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WIN, on_mouse)
    while True:
        t0 = time.time()
        if seek['t'] is not None:
            t, seek['t'] = seek['t'], None
        img, seek['tl'] = render(ep, t, idx, len(eps), playing, speed, confirm_del)
        cv2.imshow(WIN, img)
        wait = max(1, int(1000 / ep.fps - (time.time() - t0) * 1000))
        k = cv2.waitKeyEx(wait)
        if window_closed(WIN):
            break
        kc = k & 0xFF if k != -1 else -1
        if kc != ord('x') and k != -1:
            confirm_del = False
        if kc in (ord('q'), 27):
            break
        elif kc == ord(' '):
            playing = not playing
            if playing and t >= ep.T - 1:
                t = 0
        elif kc == ord('d') or k in (65363, 2555904):
            playing, t = False, min(ep.T - 1, t + 1)
        elif kc == ord('a') or k in (65361, 2424832):
            playing, t = False, max(0, t - 1)
        elif kc in (ord('['), ord(']'), ord(','), ord('.')):
            idx = (idx + (1 if kc in (ord(']'), ord('.')) else -1)) % len(eps)
            ep.close()
            ep, t, playing = Episode(eps[idx]['path']), 0, True
        elif kc in (ord('1'), ord('2'), ord('4')):
            speed = int(chr(kc))
        elif kc == ord('x'):
            if confirm_del:
                ep.close()
                dst = move_to_trash(eps[idx]['path'])
                print('휴지통으로 이동:', dst)
                eps = list_episodes(args.dir)
                if not eps:
                    print('남은 에피소드 없음')
                    break
                idx = min(idx, len(eps) - 1)
                ep, t, playing, confirm_del = Episode(eps[idx]['path']), 0, True, False
            else:
                confirm_del, playing = True, False
        elif playing:
            t += speed
            if t >= ep.T - 1:
                t, playing = ep.T - 1, False
    ep.close()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
