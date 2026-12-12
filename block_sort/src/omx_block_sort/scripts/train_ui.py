#!/usr/bin/env python3
"""모방학습 UI: 녹화한 영상 + 관절 데이터로 경량 ACT를 학습하고, 예측을 영상과 함께 확인한다.

실행:
  ~/omx_color_sort_ws/.venv/bin/python scripts/train_ui.py

왼쪽:  데이터셋 선택(~/omx_color_sort_ws/datasets/*) · 학습 설정 · 학습 시작/중지 · 학습된 모델 목록
오른쪽 위:   손실 곡선 (학습 L1 · 검증 L1, 정규화된 값)
오른쪽 아래: 검증 에피소드 재생 — 상단·손목 영상 + 관절 6개: 녹화된 명령(회색) vs 모델 예측(파랑),
             현재 프레임에서 예측한 앞으로 1초 덩어리(주황)
키: space 재생/정지, a/d 한 프레임, [ ] 이전/다음 에피소드, q 종료
모델 저장: ~/omx_color_sort_ws/models/<이름>/{best.pt, last.pt, meta.json, history.json}
"""
import glob
import json
import multiprocessing as mp
import os
import queue
import sys
import threading
import time

import cv2
import h5py
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import act_lite as A  # noqa: E402
from omx_block_sort.dataset import list_episodes  # noqa: E402
from omx_block_sort.ui import Screen as _Screen, window_closed  # noqa: E402

WIN = 'Block Sort - Imitation Learning'
SW, SH = 1280, 800
LEFT_W = 400
DATA_ROOT = os.path.join(WS, 'datasets')
MODEL_ROOT = os.path.join(WS, 'models')
JOINT_NAMES = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper')
SEC_PER_STEP_32 = 0.6        # 이 노트북에서 batch 32 한 스텝 (다른 프로그램이 CPU를 쓰면 더 느림)

OPTIONS = {
    'steps': [1000, 2000, 3000, 5000, 8000, 12000],
    'batch': [16, 32, 64],
    'chunk': [15, 30, 45, 60],
    'img': ['72x96', '96x128'],
}

BG = (245, 245, 245)
DARK = (40, 40, 40)
GRAY = (120, 120, 120)
BLUE = (40, 110, 220)
ORANGE = (235, 130, 20)
GREEN = (30, 140, 60)
RED = (210, 50, 50)


def dataset_dirs():
    out = []
    for d in sorted(glob.glob(os.path.join(DATA_ROOT, '*'))):
        if os.path.isdir(d):
            eps = list_episodes(d)
            out.append({'path': d, 'name': os.path.basename(d), 'n': len(eps),
                        'min': sum(e['sec'] for e in eps) / 60})
    return out


def model_dirs():
    out = []
    for d in sorted(glob.glob(os.path.join(MODEL_ROOT, '*')), reverse=True):
        if os.path.exists(os.path.join(d, 'best.pt')):
            out.append({'path': d, 'name': os.path.basename(d), 'mtime': os.path.getmtime(os.path.join(d, 'best.pt'))})
    return out


class Preview:
    """선택한 모델로 검증 에피소드의 모든 프레임을 예측 (백그라운드 스레드)."""

    def __init__(self):
        self.policy, self.model_path = None, None
        self.episodes, self.ep_i = [], 0
        self.ep = None             # {'top', 'wrist' (T, h, w, 3) 표시용, 'action', 'qpos', 'pred' (T, K, 6) or None}
        self.progress = 0
        self.t, self.playing = 0, False
        self.msg = ''
        self._job = 0
        self._thread = None
        self.history = {}

    def load_model(self, model_dir):
        ck = os.path.join(model_dir, 'best.pt')
        try:
            self.policy = A.Policy(ck, threads=2)
        except Exception as e:  # noqa: BLE001
            self.msg = f'모델 불러오기 실패: {e}'
            return
        self.model_path = model_dir
        # best.pt의 기록은 최저 검증 시점까지라, 학습이 끝났으면 전체 기록(history.json)을 씀
        hp = os.path.join(model_dir, 'history.json')
        self.history = self.policy.history
        if os.path.exists(hp):
            with open(hp) as f:
                self.history = json.load(f)
        meta = self.policy.meta
        self.episodes = [p for p in meta.get('val_episodes', []) if os.path.exists(p)] or \
                        [p for p in meta.get('train_episodes', []) if os.path.exists(p)][:5]
        self.ep_i = 0
        self.msg = f'모델: {os.path.basename(model_dir)} (step {self.policy.step})'
        self.load_episode()

    def load_episode(self):
        if not self.episodes:
            self.ep = None
            return
        path = self.episodes[self.ep_i % len(self.episodes)]
        with h5py.File(path, 'r') as f:
            ep = {'path': path, 'action': f['action'][:], 'qpos': f['observations/qpos'][:], 'pred': None,
                  'target': str(f.attrs.get('target_color', '')), 'sim': bool(f.attrs.get('sim', True))}
            for c in A.CAMERAS:
                ep[c] = f[f'observations/images/{c}'][:]
        self.ep, self.t, self.progress = ep, 0, 0
        self._job += 1
        self._thread = threading.Thread(target=self._predict, args=(self._job, ep), daemon=True)
        self._thread.start()

    def _predict(self, job, ep):
        T = len(ep['action'])
        pred = np.zeros((T, self.policy.cfg['chunk'], 6), np.float32)
        for s in range(0, T, 32):
            if job != self._job:
                return
            idx = range(s, min(T, s + 32))
            imgs = np.stack([self.policy.prep({c: ep[c][i] for c in A.CAMERAS}) for i in idx])
            pred[s:s + len(idx)] = self.policy.predict_batch(imgs, ep['qpos'][s:s + len(idx)])
            self.progress = min(T, s + 32) / T
        ep['pred'] = pred

    def close(self):
        """종료 전 예측 스레드를 멈춤 (torch 연산 중에 프로세스가 끝나면 abort)."""
        self._job += 1
        if self._thread is not None:
            self._thread.join(timeout=5)

    def step_episode(self, d):
        if self.episodes:
            self.ep_i = (self.ep_i + d) % len(self.episodes)
            self.load_episode()


class App:
    def __init__(self):
        self.datasets = dataset_dirs()
        self.selected = {d['path'] for d in self.datasets if d['name'] == 'block_sort_sim' and d['n']}
        if not self.selected:
            self.selected = {d['path'] for d in self.datasets if d['n']}
        self.opt = {'steps': 3000, 'batch': 32, 'chunk': 30, 'img': '96x128'}
        self.models = model_dirs()
        self.preview = Preview()
        self.proc = None
        self.q = None
        self.stop_ev = None
        self.run = None            # 학습 중 상태 dict
        self.status = '데이터셋을 고르고 "학습 시작"을 누르세요'
        self.last_refresh = time.time()
        if self.models:
            self.preview.load_model(self.models[0]['path'])

    # ── 학습 제어 ──
    def start(self):
        if self.proc is not None or not self.selected:
            return
        h, w = (int(v) for v in self.opt['img'].split('x'))
        cfg = {'steps': self.opt['steps'], 'batch': self.opt['batch'], 'chunk': self.opt['chunk'],
               'img_h': h, 'img_w': w}
        short = '+'.join(os.path.basename(p).replace('block_sort_', '') for p in sorted(self.selected))
        out = os.path.join(MODEL_ROOT, f'act_{time.strftime("%m%d_%H%M")}_{short}')
        ctx = mp.get_context('spawn')
        self.q, self.stop_ev = ctx.Queue(), ctx.Event()
        self.proc = ctx.Process(target=A.train_process, args=(cfg, sorted(self.selected), out, self.q, self.stop_ev),
                                daemon=True)
        self.proc.start()
        self.run = {'out': out, 'name': os.path.basename(out), 'steps': cfg['steps'], 'step': 0, 'phase': 'loading',
                    'hist': {'step': [], 'loss': [], 'val_step': [], 'val_loss': []}, 't0': time.time()}
        self.status = f'학습 준비: {self.run["name"]}'

    def stop(self):
        if self.stop_ev is not None:
            self.stop_ev.set()
            self.status = '중지 요청 — 현재 모델 저장 후 멈춤'

    def poll(self):
        if self.q is None:
            return
        while True:
            try:
                m = self.q.get_nowait()
            except queue.Empty:
                break
            r, k = self.run, m['kind']
            if k == 'loading':
                r['phase'] = 'loading'
                self.status = f'데이터 불러오는 중 {m["i"]}/{m["n"]}'
            elif k == 'start':
                r.update(phase='train', **{x: m[x] for x in ('n_train', 'n_val', 'n_frames', 'n_params')})
                self.status = (f'학습 시작: 에피소드 {m["n_train"]}(학습)/{m["n_val"]}(검증), '
                               f'프레임 {m["n_frames"]}, 파라미터 {m["n_params"] / 1e6:.2f}M')
            elif k == 'train':
                r.update(step=m['step'], sps=m['sps'], eta=m['eta'])
                r['hist']['step'].append(m['step'])
                r['hist']['loss'].append(m['loss'])
            elif k == 'val':
                r['hist']['val_step'].append(m['step'])
                r['hist']['val_loss'].append(m['val_loss'])
                r['best'] = m['best']
                self.models = model_dirs()
            elif k in ('done', 'stopped'):
                r['phase'] = k
                self.status = (f'학습 완료' if k == 'done' else '학습 중지') + \
                              f': {r["name"]} ({m.get("sec", 0) / 60:.1f}분, 최저 검증 {m.get("best", float("nan")):.3f})'
                self._finish()
                self.models = model_dirs()
                if any(md['path'] == r['out'] for md in self.models):
                    self.preview.load_model(r['out'])
                return
            elif k == 'error':
                r['phase'] = 'error'
                self.status = f'오류: {m["msg"]}'
                print(m.get('trace', m['msg']))
                self._finish()
                return
        if self.proc is not None and not self.proc.is_alive() and self.run['phase'] in ('loading', 'train'):
            self.run['phase'] = 'error'
            self.status = f'학습 프로세스가 비정상 종료됨 (exit {self.proc.exitcode}) — 메모리 부족일 수 있음'
            self._finish()

    def _finish(self):
        if self.proc is not None:
            self.proc.join(timeout=2)
        self.proc, self.q, self.stop_ev = None, None, None

    @property
    def training(self):
        return self.proc is not None

    # ── 그리기 ──
    def draw(self):
        s = _Screen(SW, SH, BG)
        s.rect(0, 0, SW, 40, (35, 35, 35))
        s.text('모방학습 — 경량 ACT (CPU)', 14, 20, 16, (255, 255, 255), bold=True, anchor='lm')
        s.text(self.status, SW - 14, 20, 13, (200, 230, 255), anchor='rm')
        self.draw_left(s)
        self.draw_loss(s, LEFT_W + 10, 50, SW - LEFT_W - 20, 250)
        self.draw_preview(s, LEFT_W + 10, 310)
        self.buttons = s.buttons
        return s.finish()

    def draw_left(self, s):
        x0, y = 14, 54
        s.rect(LEFT_W, 40, LEFT_W + 1, SH, (210, 210, 210))
        s.text('데이터셋', x0, y, 14, DARK, bold=True)
        y += 26
        if not self.datasets:
            s.text(f'{DATA_ROOT} 에 데이터 없음', x0, y, 12, RED)
            y += 24
        for d in self.datasets:
            on = d['path'] in self.selected

            def toggle(p=d['path']):
                if not self.training:
                    self.selected ^= {p}
            s.button(x0, y, x0 + 22, y + 22, '✓' if on else '', toggle, color=(200, 225, 255) if on else (255, 255, 255),
                     enabled=not self.training and d['n'] > 0)
            s.text(d['name'], x0 + 32, y + 11, 13, DARK if d['n'] else GRAY, anchor='lm')
            s.text(f'{d["n"]}개 · {d["min"]:.1f}분', LEFT_W - 14, y + 11, 12, GRAY, anchor='rm')
            y += 28
        s.button(LEFT_W - 90, 50, LEFT_W - 14, 72, '새로고침', self.refresh, size=12)

        y += 10
        s.text('학습 설정', x0, y, 14, DARK, bold=True)
        y += 26
        labels = {'steps': '학습 스텝', 'batch': '배치 크기', 'chunk': '액션 덩어리', 'img': '이미지 크기'}
        for k, lab in labels.items():
            v = self.opt[k]
            txt = f'{v}프레임 ({v / 30:.1f}초)' if k == 'chunk' else str(v)

            def cyc(key=k, d=1):
                if not self.training:
                    o = OPTIONS[key]
                    self.opt[key] = o[(o.index(self.opt[key]) + d) % len(o)]
            s.text(lab, x0, y + 12, 13, DARK, anchor='lm')
            s.button(170, y, 196, y + 24, '◀', lambda key=k: cyc(key, -1), enabled=not self.training)
            s.text(txt, 283, y + 12, 13, DARK, anchor='mm')
            s.button(370, y, 396 - 10, y + 24, '▶', lambda key=k: cyc(key, 1), enabled=not self.training)
            y += 30
        n_sel = sum(d['n'] for d in self.datasets if d['path'] in self.selected)
        est = self.opt['steps'] * SEC_PER_STEP_32 * self.opt['batch'] / 32 / 60
        s.text(f'선택한 에피소드 {n_sel}개 · 예상 학습 시간 약 {est:.0f}분', x0, y + 6, 12, GRAY)
        y += 30
        s.button(x0, y, 196, y + 36, '학습 시작', self.start, color=(60, 150, 80), fg=(255, 255, 255),
                 enabled=not self.training and n_sel > 0, size=14)
        s.button(206, y, LEFT_W - 14, y + 36, '중지', self.stop, color=(210, 70, 60), fg=(255, 255, 255),
                 enabled=self.training, size=14)
        y += 46
        if self.training and self.run:
            r = self.run
            frac = r['step'] / r['steps'] if r['phase'] == 'train' else 0
            s.rect(x0, y, LEFT_W - 14, y + 14, (225, 225, 225))
            s.rect(x0, y, x0 + int((LEFT_W - 14 - x0) * frac), y + 14, BLUE)
            info = (f'{r["step"]}/{r["steps"]} 스텝 · {r.get("sps", 0):.2f} 스텝/s · 남은 시간 {r.get("eta", 0) / 60:.0f}분'
                    if r['phase'] == 'train' else '데이터 불러오는 중…')
            s.text(info, x0, y + 30, 12, DARK, anchor='lm')
            y += 44
        else:
            y += 10

        s.text('학습된 모델', x0, y, 14, DARK, bold=True)
        s.text('클릭하면 아래 오른쪽에서 예측 확인', LEFT_W - 14, y + 2, 11, GRAY, anchor='ra')
        y += 24
        for md in self.models[:max(0, (SH - y - 10) // 28)]:
            cur = self.preview.model_path == md['path']
            s.button(x0, y, LEFT_W - 14, y + 24, '', lambda p=md['path']: self.preview.load_model(p),
                     color=(200, 225, 255) if cur else (255, 255, 255))
            s.text(md['name'], x0 + 8, y + 12, 12, DARK, bold=cur, anchor='lm')
            s.text(time.strftime('%m-%d %H:%M', time.localtime(md['mtime'])), LEFT_W - 22, y + 12, 11, GRAY,
                   anchor='rm')
            y += 28

    def draw_loss(self, s, x, y, w, h):
        s.rect(x, y, x + w, y + h, (255, 255, 255))
        s.rect(x, y, x + w, y + h, (210, 210, 210), fill=False)
        if self.run is not None and (self.training or self.run['phase'] in ('done', 'stopped')) \
                and self.preview.model_path in (None, self.run['out']):
            hist, title, total = self.run['hist'], f'손실 — {self.run["name"]} (학습 중)' if self.training \
                else f'손실 — {self.run["name"]}', self.run['steps']
        elif self.preview.policy is not None:
            hist = self.preview.history
            title, total = f'손실 — {os.path.basename(self.preview.model_path)}', self.preview.policy.cfg['steps']
        else:
            s.text('손실 곡선 (학습을 시작하면 표시)', x + w / 2, y + h / 2, 13, GRAY, anchor='mm')
            return
        s.text(title, x + 10, y + 8, 13, DARK, bold=True)
        s.text('— 학습 L1', x + w - 200, y + 8, 12, BLUE)
        s.text('— 검증 L1', x + w - 110, y + 8, 12, ORANGE)
        px0, py0, px1, py1 = x + 50, y + 32, x + w - 14, y + h - 26
        vals = [v for v in hist.get('loss', []) + hist.get('val_loss', []) if v > 0]
        if not vals:
            s.text('첫 기록 대기 중…', x + w / 2, y + h / 2, 13, GRAY, anchor='mm')
            return
        lo, hi = np.log10(min(vals)) - 0.05, np.log10(max(vals)) + 0.05
        if hi - lo < 0.3:
            lo, hi = (lo + hi) / 2 - 0.15, (lo + hi) / 2 + 0.15

        def pt(st, v):
            return (int(px0 + (px1 - px0) * st / max(total, 1)),
                    int(py1 - (py1 - py0) * (np.log10(max(v, 1e-6)) - lo) / (hi - lo)))
        for e in range(int(np.floor(lo)), int(np.ceil(hi)) + 1):
            for m in (1, 2, 5):
                v = m * 10.0 ** e
                if lo <= np.log10(v) <= hi:
                    yy = pt(0, v)[1]
                    cv2.line(s.img, (px0, yy), (px1, yy), (235, 235, 235), 1)
                    s.text(f'{v:g}', px0 - 6, yy, 11, GRAY, anchor='rm')
        for frac in (0, 0.25, 0.5, 0.75, 1):
            xx = int(px0 + (px1 - px0) * frac)
            s.text(f'{int(total * frac)}', xx, py1 + 6, 11, GRAY, anchor='ma')
        for key_s, key_v, col, th in (('step', 'loss', BLUE, 1), ('val_step', 'val_loss', ORANGE, 2)):
            pts = [pt(a, b) for a, b in zip(hist.get(key_s, []), hist.get(key_v, []))]
            if len(pts) > 1:
                cv2.polylines(s.img, [np.array(pts, np.int32)], False, col, th, cv2.LINE_AA)
            for p in pts if key_v == 'val_loss' else []:
                cv2.circle(s.img, p, 3, col, -1, cv2.LINE_AA)
        if hist.get('val_loss'):
            s.text(f'검증 최저 {min(hist["val_loss"]):.3f} · 최근 {hist["val_loss"][-1]:.3f}', px0 + 8, py0 + 4, 12, DARK)

    def draw_preview(self, s, x, y):
        pv = self.preview
        w = SW - x - 10
        s.text('예측 확인 (검증 에피소드)', x, y, 14, DARK, bold=True)
        if pv.policy is None or pv.ep is None:
            s.text(pv.msg or '학습된 모델이 없음 — 학습을 먼저 하세요', x, y + 40, 13, GRAY)
            return
        ep = pv.ep
        T = len(ep['action'])
        if pv.playing and ep['pred'] is not None:
            pv.t = (pv.t + 1) % T
        t = min(pv.t, T - 1)
        name = os.path.basename(ep['path'])[:-5].replace('episode_', '')
        src = os.path.basename(os.path.dirname(ep['path'])).replace('block_sort_', '')
        tgt = f' · {ep["target"]}' if ep['target'] else ''
        s.text(f'{src}/{name}{tgt} · {pv.ep_i % len(pv.episodes) + 1}/{len(pv.episodes)} · '
               f'{t / 30:.1f}/{(T - 1) / 30:.1f}s', x + 190, y + 2, 12, GRAY)
        bx = x + w - 300
        s.button(bx, y - 4, bx + 70, y + 20, '◀ 이전', lambda: pv.step_episode(-1), size=12)
        s.button(bx + 76, y - 4, bx + 146, y + 20, '❚❚ 정지' if pv.playing else '▶ 재생', self.toggle_play, size=12)
        s.button(bx + 152, y - 4, bx + 222, y + 20, '다음 ▶', lambda: pv.step_episode(1), size=12)
        s.button(bx + 228, y - 4, bx + 300, y + 20, '다시 불러오기',
                 lambda: pv.load_model(pv.model_path), size=11)

        # 영상
        iy = y + 28
        iw, ih = 288, 216
        for k, c in enumerate(A.CAMERAS):
            img = cv2.resize(ep[c][t], (iw, ih), interpolation=cv2.INTER_LINEAR)
            s.paste(img, x + k * (iw + 8), iy)
            s.rect(x + k * (iw + 8), iy, x + k * (iw + 8) + 60, iy + 18, (30, 30, 30))
            s.text('상단' if c == 'top' else '손목', x + k * (iw + 8) + 30, iy + 9, 12, (255, 255, 255), anchor='mm')

        # 오차 요약
        ix = x + 2 * (iw + 8) + 6
        if ep['pred'] is None:
            s.text(f'예측 계산 중… {pv.progress * 100:.0f}%', ix, iy + 10, 13, BLUE)
        else:
            err = np.abs(ep['pred'][:, 0] - ep['action']).mean(0)
            s.text('평균 오차 (예측 첫 스텝 vs 녹화 명령)', ix, iy + 4, 12, DARK, bold=True)
            for j, nm in enumerate(JOINT_NAMES):
                col = GREEN if err[j] < 0.03 else ORANGE if err[j] < 0.1 else RED
                s.text(nm, ix, iy + 28 + j * 20, 12, GRAY)
                s.text(f'{err[j]:.3f} rad ({np.degrees(err[j]):.1f}°)', ix + 80, iy + 28 + j * 20, 12, col)
            s.text('초록 < 0.03 · 주황 < 0.1 · 빨강 ≥ 0.1', ix, iy + 28 + 6 * 20 + 4, 11, GRAY)
        s.text('회색: 녹화된 명령  파랑: 예측  주황: 지금 프레임의 1초 예측', ix, iy + ih - 14, 11, GRAY)

        # 관절 그래프 6개
        gy = iy + ih + 12
        gw = (w - 5 * 8) // 6
        gh = SH - gy - 10
        for j in range(6):
            gx = x + j * (gw + 8)
            self.draw_joint(s, gx, gy, gw, gh, j, ep, t, T)

    def draw_joint(self, s, gx, gy, gw, gh, j, ep, t, T):
        s.rect(gx, gy, gx + gw, gy + gh, (255, 255, 255))
        s.rect(gx, gy, gx + gw, gy + gh, (210, 210, 210), fill=False)
        s.text(JOINT_NAMES[j], gx + 6, gy + 4, 12, DARK, bold=True)
        a = ep['action'][:, j]
        series = [a]
        if ep['pred'] is not None:
            series.append(ep['pred'][:, 0, j])
        lo = min(v.min() for v in series)
        hi = max(v.max() for v in series)
        pad = max(0.05, (hi - lo) * 0.1)
        lo, hi = lo - pad, hi + pad
        px0, px1, py0, py1 = gx + 4, gx + gw - 4, gy + 22, gy + gh - 4

        def P(ti, v):
            return (int(px0 + (px1 - px0) * ti / max(T - 1, 1)), int(py1 - (py1 - py0) * (v - lo) / (hi - lo)))
        ts = np.arange(T)
        cv2.polylines(s.img, [np.array([P(i, v) for i, v in zip(ts, a)], np.int32)], False, (170, 170, 170), 2,
                      cv2.LINE_AA)
        if ep['pred'] is not None:
            cv2.polylines(s.img, [np.array([P(i, v) for i, v in zip(ts, ep['pred'][:, 0, j])], np.int32)], False,
                          BLUE, 1, cv2.LINE_AA)
            K = ep['pred'].shape[1]
            ch = [P(t + k, ep['pred'][t, k, j]) for k in range(K) if t + k < T]
            if len(ch) > 1:
                cv2.polylines(s.img, [np.array(ch, np.int32)], False, ORANGE, 2, cv2.LINE_AA)
        cx = P(t, 0)[0]
        cv2.line(s.img, (cx, py0), (cx, py1), (90, 90, 90), 1)

        def seek(mx, x0=px0, x1=px1):
            self.preview.t = int(np.clip((mx - x0) / max(x1 - x0, 1), 0, 1) * (T - 1))
        s.buttons.append((gx, gy, gx + gw, gy + gh, ('seek', seek)))

    # ── 입력 ──
    def toggle_play(self):
        self.preview.playing = not self.preview.playing

    def refresh(self):
        self.datasets = dataset_dirs()
        self.models = model_dirs()
        self.status = '데이터셋·모델 목록 새로고침'

    def on_mouse(self, ev, mx, my, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN or (ev == cv2.EVENT_MOUSEMOVE and flags & cv2.EVENT_FLAG_LBUTTON):
            for x0, y0, x1, y1, cb in reversed(getattr(self, 'buttons', [])):
                if x0 <= mx <= x1 and y0 <= my <= y1:
                    if isinstance(cb, tuple):           # 그래프 클릭/드래그 → 프레임 이동
                        self.preview.playing = False
                        cb[1](mx)
                    elif ev == cv2.EVENT_LBUTTONDOWN:
                        cb()
                    break

    def on_key(self, key):
        pv = self.preview
        if key == ord(' '):
            self.toggle_play()
        elif key == ord('a') and pv.ep is not None:
            pv.playing, pv.t = False, max(0, pv.t - 1)
        elif key == ord('d') and pv.ep is not None:
            pv.playing, pv.t = False, min(len(pv.ep['action']) - 1, pv.t + 1)
        elif key == ord('['):
            pv.step_episode(-1)
        elif key == ord(']'):
            pv.step_episode(1)


def main():
    app = App()
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WIN, app.on_mouse)
    try:
        while True:
            app.poll()
            frame = app.draw()
            cv2.imshow(WIN, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            key = cv2.waitKey(33) & 0xFF
            if key == ord('q') or window_closed(WIN):
                break
            if key != 255:
                app.on_key(key)
            if time.time() - app.last_refresh > 5 and not app.training:
                app.models, app.last_refresh = model_dirs(), time.time()
    finally:
        if app.training:
            print('학습 중에 종료 — 현재까지 모델 저장 후 멈춤')
            app.stop()
            app.proc.join(timeout=30)
        app.preview.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
