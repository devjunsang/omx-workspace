"""실제 녹화(real_view.py HDF5)를 MuJoCo 시뮬에서 그대로 재생.

  ~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4            # 화면, 0번부터
  ~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4 --ep 12 30
  ~/omx_color_sort_ws/.venv/bin/python scripts/replay_real_in_sim.py ~/omx_color_sort_ws/datasets/block_sort_real_v4 --batch    # 화면 없이 전체 → 성공률
  ... --save-mp4 ~/omx_color_sort_ws/rollouts/replay   # 실제·시뮬 나란히 mp4

장면 복원 (real_layout.py, HDF5는 읽기만 함):
  - 상자: 실물 배치 = 대상 색별 놓은 위치(정기구학) 중앙값
  - 대상 블럭: 잡은 순간 그리퍼 끝 위치·손가락 방향 (정기구학)
  - 나머지 블럭: 첫 프레임 상단 영상에서 색 검출 → 영상→작업대 호모그래피 (보정: 잡은 위치 ↔ 영상 위치 쌍, 중앙값 약 5 mm)
  - 바닥에 안 보이는 색은 이미 상자 안 → 그 상자에 넣고 시작
재생: --source action(기본) = 녹화된 리더 명령을 시뮬 팔에 30 Hz로 / qpos = 실제 팔로워 측정 관절값을 명령으로.
관절 보정: 그리퍼는 실물 0점(-0.15)을 시뮬 0점에 맞춤(+0.15). 관절2는 실물 값을 그대로 넣으면 잡는 순간 그리퍼가
블럭보다 5–9 cm 위라, 잡는 높이가 블럭 중심이 되도록 데이터에서 맞춘 값을 더함 (v4: +0.25 rad, real_layout.py).
판정: 끝났을 때 대상 블럭이 대상 색 상자 안인지 (시뮬 BlockSortEnv.block_in_bin).

키: space 일시정지 · a/d 프레임(일시정지 중) · n/p 다음/이전 에피소드 · r 처음부터 · 1/2/4 속도 · q 종료
"""
import argparse
import glob
import os
import sys
import time

import cv2
import h5py
import imageio
import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort import real_layout as RL  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.ui import Canvas, window_closed  # noqa: E402

WIN = 'Block Sort - Real → Sim Replay'
W, H = 320, 240
COLOR_KR = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}


def make_env(layout):
    S.BIN_XY_OVERRIDE = {c: tuple(v) for c, v in layout['bins'].items()}
    from omx_block_sort.env import BlockSortEnv
    return BlockSortEnv(cameras=('top', 'wrist'), width=W, height=H, depth_cameras=())


def setup(env, scene, q0, j2=0.0):
    """시뮬을 에피소드 첫 장면으로: 팔 = 실제 첫 관절값, 블럭 = 복원 위치."""
    m, d = env.model, env.data
    mujoco.mj_resetData(m, d)
    q0 = RL.to_sim_q(q0, j2)
    d.qpos[env.state_qadr] = q0
    d.qpos[env.grip2_qadr] = -q0[5]
    d.ctrl[:] = q0
    for i, (c, v) in enumerate(scene.items()):
        a = env.block_qadr[c]
        if v == 'bin':
            bx, by = env.bin_xy[c]
            x, y, yaw, z = bx, by, 0.0, 0.01 + S.BLOCK_BODY_H / 2
        else:
            x, y, yaw = v
            z = S.BLOCK_BODY_H / 2 + 0.001
        d.qpos[a:a + 3] = [x, y, z]
        mujoco.mju_axisAngle2Quat(d.qpos[a + 3:a + 7], [0, 0, 1], yaw)
    for _ in range(200):       # 안착 (팔은 ctrl = 첫 자세로 유지)
        mujoco.mj_step(m, d)
    env.t = 0


class Episode:
    def __init__(self, path, env, layout, fk, source):
        self.path = path
        with h5py.File(path, 'r') as f:
            self.target = str(f.attrs.get('target_color', ''))
            self.qpos = f['observations/qpos'][:]
            self.act = f['action'][:] if source == 'action' else self.qpos.copy()
            self.top = f['observations/images/top'][:]
            self.wrist = f['observations/images/wrist'][:]
            self.scene, self.info = RL.episode_scene(f, layout, fk)
        self.T = len(self.act)
        self.j2 = layout.get('j2_offset', 0.0)
        self.env = env
        self.reset()

    def reset(self):
        setup(self.env, self.scene, self.qpos[0], self.j2)
        self.t = 0
        self.sim = [self._obs()]
        self.err = []

    def _obs(self):
        return {c: self.env.render(c) for c in ('top', 'wrist')}

    def step(self):
        if self.t >= self.T:
            return False
        self.env.step(RL.to_sim_q(self.act[self.t], self.j2))
        q = self.env.data.qpos[self.env.state_qadr]
        ref = RL.to_sim_q(self.qpos[min(self.t + 1, self.T - 1), :5], self.j2)
        self.err.append(float(np.abs(q[:5] - ref).max()))
        self.t += 1
        self.sim.append(self._obs())
        return True

    def run_to_end(self, render=False):
        while self.t < self.T:
            if render:
                self.step()
            else:
                self.env.step(RL.to_sim_q(self.act[self.t], self.j2))
                self.t += 1
        for _ in range(30):      # 놓은 블럭이 가라앉을 시간 1초
            self.env.step(RL.to_sim_q(self.act[-1], self.j2))

    def success(self):
        return self.env.block_in_bin(self.target) if self.target in COLOR_KR else False


def tile(img, title, sub=''):
    c = Canvas(np.ascontiguousarray(img))
    c.rect(0, 0, W, 20, fill=(30, 30, 30))
    c.text(title, 6, 10, 12, (255, 255, 255), anchor='lm')
    if sub:
        c.text(sub, W - 6, 10, 11, (180, 220, 255), anchor='rm')
    return c.array()


def frame(ep, i, status, speed, paused):
    i = min(i, ep.T - 1)
    s = ep.sim[min(i, len(ep.sim) - 1)]
    grid = np.vstack([np.hstack([tile(ep.top[i], '실제 상단'), tile(ep.wrist[i], '실제 손목')]),
                      np.hstack([tile(s['top'], '시뮬 상단', '상자·블럭 = 복원 위치'), tile(s['wrist'], '시뮬 손목')])])
    bar = Canvas(np.full((76, 2 * W, 3), 245, np.uint8))
    name = os.path.basename(ep.path)
    col = {'red': (215, 45, 45), 'yellow': (200, 160, 0), 'blue': (40, 90, 220), 'green': (35, 150, 65)}.get(ep.target, (90, 90, 90))
    bar.text(f'{name}  대상 {COLOR_KR.get(ep.target, "?")}', 8, 13, 14, col, bold=True, anchor='lm')
    err = f'관절 차이(시뮬−실제) {ep.err[min(i, len(ep.err)) - 1]:.2f} rad' if ep.err and i > 0 else ''
    bar.text(f'{i + 1}/{ep.T}  ×{speed:g}' + ('  일시정지' if paused else '') + (f'   {err}' if err else ''),
             2 * W - 8, 13, 12, (60, 60, 60), anchor='rm')
    bar.text(status, 8, 37, 12, (20, 120, 40) if '성공' in status else (60, 60, 60), anchor='lm')
    bar.text('space 정지 · a/d 프레임 · n/p 에피소드 · r 처음 · 1/2/4 속도 · q 종료', 8, 60, 11, (130, 130, 130), anchor='lm')
    return np.vstack([grid, bar.array()])


def status_text(ep, done):
    miss = [COLOR_KR[c] for c, v in ep.scene.items() if v == 'bin']
    s = f'상자 안에서 시작: {", ".join(miss)}' if miss else ''
    if done:
        s = ('시뮬 결과: 성공 (대상 블럭이 상자 안)' if ep.success() else '시뮬 결과: 실패') + ('   ' + s if s else '')
    return s


def save_mp4(ep, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.basename(ep.path).replace('.hdf5', '_sim.mp4'))
    frames = [frame(ep, i, status_text(ep, i == ep.T - 1), 1, False) for i in range(ep.T)]   # RGB
    imageio.mimsave(out, frames, fps=30, macro_block_size=1)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset', help='실제 녹화 폴더 (episode_*.hdf5)')
    ap.add_argument('--ep', type=int, nargs='*', help='에피소드 번호 (기본: 전부)')
    ap.add_argument('--source', choices=('action', 'qpos'), default='action')
    ap.add_argument('--batch', action='store_true', help='화면 없이 전부 재생 → 성공률')
    ap.add_argument('--save-mp4', metavar='DIR', help='실제·시뮬 나란히 mp4 저장 (--ep와 함께 권장)')
    ap.add_argument('--recalibrate', action='store_true', help='보정(호모그래피·상자 위치) 다시 계산')
    args = ap.parse_args()

    ds = os.path.expanduser(args.dataset)
    paths = sorted(glob.glob(os.path.join(ds, 'episode_*.hdf5')))
    if args.ep:
        paths = [p for p in paths if int(os.path.basename(p)[8:12]) in args.ep]
    if not paths:
        sys.exit(f'에피소드 없음: {ds}')
    fk = RL.FK()
    layout = RL.load_layout(ds, args.recalibrate, fk)
    print(f'[재생] 상자 위치(m): ' + ', '.join(f'{COLOR_KR[c]} ({v[0]:.3f}, {v[1]:.3f})' for c, v in layout['bins'].items())
          + f' · 영상 보정 오차 중앙값 {layout["err_mm_median"]:.1f} mm')
    env = make_env(layout)

    if args.batch or args.save_mp4:
        res = []
        for p in paths:
            ep = Episode(p, env, layout, fk, args.source)
            if ep.info['events'] is None:
                print(f'  {os.path.basename(p)} 건너뜀 (잡기/놓기 없음)')
                continue
            ep.run_to_end(render=bool(args.save_mp4))
            ok = ep.success()
            res.append((ep.target, ok))
            extra = f' → {save_mp4(ep, os.path.expanduser(args.save_mp4))}' if args.save_mp4 else ''
            err = ep.info.get('target_img_err_mm')
            print(f'  {os.path.basename(p)} {ep.target:6s} {"성공" if ok else "실패"}'
                  + (f'  (영상 검출과 잡은 위치 차이 {err:.0f} mm)' if err is not None else '') + extra, flush=True)
        n = len(res)
        print(f'[재생] 시뮬 성공 {sum(o for _, o in res)}/{n}  ' +
              '  '.join(f'{COLOR_KR[c]} {sum(o for cc, o in res if cc == c)}/{sum(cc == c for cc, _ in res)}' for c in COLOR_KR))
        return

    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    k, speed, paused = 0, 1.0, False
    ep = Episode(paths[k], env, layout, fk, args.source)
    view, last = 0, time.time()
    while True:
        done = ep.t >= ep.T
        if not paused and not done:
            n = max(1, int(round(speed)))
            for _ in range(n):
                ep.step()
            view = ep.t
        if done and view >= ep.T - 1 and not getattr(ep, 'settled', False):
            for _ in range(30):
                ep.env.step(RL.to_sim_q(ep.act[-1], ep.j2))
            ep.sim[-1] = ep._obs()
            ep.settled = True
            print(f'  {os.path.basename(ep.path)} {ep.target} → {"성공" if ep.success() else "실패"}', flush=True)
        img = frame(ep, view, status_text(ep, getattr(ep, 'settled', False)), speed, paused)
        cv2.imshow(WIN, img[..., ::-1])
        wait = max(1, int(1000 / 30 - (time.time() - last) * 1000))
        key = cv2.waitKey(wait) & 0xFF
        last = time.time()
        if key == ord('q') or window_closed(WIN):
            break
        elif key == ord(' '):
            paused = not paused
        elif key == ord('d') and paused:
            if view < ep.t:
                view += 1
            elif ep.step():
                view = ep.t
        elif key == ord('a') and paused:
            view = max(0, view - 1)
        elif key in (ord('1'), ord('2'), ord('4')):
            speed = float(chr(key))
        elif key == ord('r'):
            ep.reset()
            ep.settled, view = False, 0
        elif key in (ord('n'), ord('p')):
            k = (k + (1 if key == ord('n') else -1)) % len(paths)
            ep = Episode(paths[k], env, layout, fk, args.source)
            view = 0
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
