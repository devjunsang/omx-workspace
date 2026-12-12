"""에피소드 HDF5 저장/목록 (ACT/ALOHA 형식) + 녹화기.

episode_XXXX.hdf5
  /observations/qpos             (T, 6) float32  팔로워 관절 각도 joint1-5, gripper_joint_1 (rad)
  /observations/qvel             (T, 6) float32
  /observations/images/top       (T, H, W, 3) uint8
  /observations/images/top_depth (T, H, W) uint16 mm
  /observations/images/wrist     (T, H, W, 3) uint8
  /action                        (T, 6) float32  관절 목표 (리더 명령)
  /timestamp                     (T,) float64    프레임 시각 (s, 첫 프레임 0) — 실제 로봇 녹화에만
  attrs: sim(실제 로봇이면 False), seed, success, success_mask, colors, fps, cameras, source,
         mode(full|block), target_color(block 모드), block_init (4, 4: x, y, z=0, yaw, COLOR_NAMES 순)
"""
import glob
import os
import shutil
import time

import h5py
import numpy as np

from . import scene as S


def save_episode(path, buf, seed, mask, **extra_attrs):
    cameras = list(buf['images'])
    with h5py.File(path, 'w') as f:
        f.attrs.update(sim=True, seed=seed, success=bool(mask.all()),
                       success_mask=mask, colors=S.COLOR_NAMES, fps=S.CTRL_HZ,
                       cameras=cameras, source='scripted_expert',
                       created=time.strftime('%Y-%m-%d %H:%M:%S'))
        f.attrs.update(extra_attrs)
        o = f.create_group('observations')
        o['qpos'] = np.asarray(buf['qpos'], np.float32)
        o['qvel'] = np.asarray(buf['qvel'], np.float32)
        im = o.create_group('images')
        for c in cameras:
            arr = np.asarray(buf['images'][c])
            im.create_dataset(c, data=arr, chunks=(1, *arr.shape[1:]),
                              compression='gzip', compression_opts=4)
        f['action'] = np.asarray(buf['action'], np.float32)
        if buf.get('t'):
            f['timestamp'] = np.asarray(buf['t'], np.float64) - buf['t'][0]


def episode_paths(out):
    return sorted(glob.glob(os.path.join(out, 'episode_*.hdf5')))


def next_index(out):
    idx = [int(os.path.basename(p)[8:12]) for p in episode_paths(out)]
    return 1 + max(idx, default=-1)


def blocks_attr(blocks):
    """[(color, x, y, yaw)] → (4, 4) 배열 [x, y, 0, yaw] (COLOR_NAMES 순)."""
    d = {c: (x, y, yaw) for c, x, y, yaw in blocks}
    return np.array([[d[c][0], d[c][1], 0.0, d[c][2]] for c in S.COLOR_NAMES], np.float32)


def episode_info(path):
    try:
        with h5py.File(path, 'r') as f:
            a = f.attrs
            T = f['action'].shape[0]
            fps = int(a.get('fps', S.CTRL_HZ))
            mask = np.asarray(a.get('success_mask', []))
            mode = str(a.get('mode', 'full'))
            target = a.get('target_color')
            target = str(target) if target is not None and str(target) else None
            blocks = None
            if 'block_init' in a:
                b = np.asarray(a['block_init'])
                blocks = [(c, float(b[k, 0]), float(b[k, 1]), float(b[k, 3]))
                          for k, c in enumerate(S.COLOR_NAMES)]
            if mode == 'block' and target in S.COLOR_NAMES:
                ok = int(mask[S.COLOR_NAMES.index(target)]) if len(mask) else 0
                n = 1
            else:
                ok, n = int(mask.sum()), len(mask)
            return {'name': os.path.basename(path)[:-5], 'path': path, 'T': T, 'sec': T / fps,
                    'ok': ok, 'n': n, 'source': str(a.get('source', '?')), 'mode': mode,
                    'target': target, 'blocks': blocks, 'seed': int(a.get('seed', -1))}
    except (OSError, KeyError):
        return None


def list_episodes(out):
    return [i for i in (episode_info(p) for p in episode_paths(out)) if i]


def move_to_trash(path):
    trash = os.path.join(os.path.dirname(path), 'trash')
    os.makedirs(trash, exist_ok=True)
    dst = os.path.join(trash, f'{time.strftime("%Y%m%d_%H%M%S")}_{os.path.basename(path)}')
    shutil.move(path, dst)
    return dst


class Recorder:
    """녹화 상태: idle → (countdown) → recording → 저장/버림.

    mode 'full'  : 에피소드 = 블럭 4개 전부
    mode 'block' : 에피소드 = 블럭 1개 (아직 안 넣은 블럭 중 순서상 첫 번째가 대상)
    auto_save    : 대상 블럭(들)이 상자에 들어가고 팔이 홈 자세로 돌아오면 자동 저장
    begin_hook() : 녹화 시작 순간 호출 → 에피소드 attrs(dict) (블럭 위치·대상 색 등)
    """

    def __init__(self, out, source='leader_teleop'):
        self.out = out
        self.source = source
        self.state = 'idle'
        self.countdown_sec = 3
        self.use_countdown = True
        self.auto_new_layout = True
        self.mode = 'full'
        self.auto_save = True
        self.auto_save_hold = 0.5     # 완료 조건 유지 시간 (s)
        self.begin_hook = None
        self.meta = {}
        self.want_save = False
        self._done_ticks = 0
        self.min_sec = 2.0           # 이보다 짧은 녹화는 저장하지 않음
        self.confirm_sec = 3.0       # 실패 에피소드 수동 저장 확인 대기 시간
        self._confirm_until = 0.0
        self.last_saved = None
        self.buf = None
        self.cd_ticks = 0
        self.episodes = list_episodes(out)
        self.msg = ''

    @property
    def recording(self):
        return self.state == 'recording'

    @property
    def n_frames(self):
        return len(self.buf['action']) if self.buf else 0

    def start(self):
        if self.state != 'idle':
            return
        if self.use_countdown:
            self.state, self.cd_ticks = 'countdown', self.countdown_sec * S.CTRL_HZ
        else:
            self._begin()

    def _begin(self):
        self.state = 'recording'
        self.buf = {'qpos': [], 'qvel': [], 'action': [], 'images': {}}
        self.meta = dict(self.begin_hook()) if self.begin_hook else {}
        self.meta['mode'] = self.mode
        self._done_ticks = 0
        self.want_save = False
        tgt = self.meta.get('target_color')
        self.msg = f'녹화 중 — 대상: {tgt}' if (self.mode == 'block' and tgt) else '녹화 중'

    def countdown_left(self):
        return int(np.ceil(self.cd_ticks / S.CTRL_HZ)) if self.state == 'countdown' else 0

    def tick(self, obs, cmd, done=False):
        """매 제어 주기: env.step 전에 관측(obs)과 이번 명령(cmd)을 기록.
        done: 완료 조건(대상 블럭이 상자 안 + 팔 홈 자세). auto_save면 유지 시간 후 want_save."""
        if self.state == 'recording' and self.auto_save:
            self._done_ticks = self._done_ticks + 1 if done else 0
            if self._done_ticks >= self.auto_save_hold * S.CTRL_HZ:
                self.want_save = True
        if self.state == 'countdown':
            self.cd_ticks -= 1
            if self.cd_ticks <= 0:
                self._begin()
        elif self.state == 'recording':
            b = self.buf
            b['qpos'].append(obs['qpos'])
            b['qvel'].append(obs['qvel'])
            for c, img in obs['images'].items():
                b['images'].setdefault(c, []).append(img)
            b['action'].append(np.array(cmd, dtype=np.float32))
            if 'stamp' in obs:
                b.setdefault('t', []).append(obs['stamp'])

    @property
    def confirm_pending(self):
        return self.state == 'recording' and time.time() < self._confirm_until

    def target_ok(self, mask):
        """대상 달성 여부: 블럭 1개 모드는 대상 블럭, 4개 모드는 전부."""
        tgt = self.meta.get('target_color')
        if self.mode == 'block' and tgt in S.COLOR_NAMES:
            return bool(mask[S.COLOR_NAMES.index(tgt)])
        return bool(np.all(mask))

    def manual_save(self, seed, mask):
        """사람이 누른 저장. 반환: saved | short | confirm | cancel | none
        - 2초 미만 → 버림 (실수로 누른 녹화)
        - 대상 블럭이 상자에 없으면 → 3초 안에 한 번 더 눌러야 저장"""
        if self.state == 'countdown':
            self.discard()
            return 'cancel'
        if self.state != 'recording':
            return 'none'
        if self.n_frames < self.min_sec * S.CTRL_HZ:
            self.discard()
            self.msg = f'{self.min_sec:g}초 미만 녹화는 저장하지 않음 (버림)'
            return 'short'
        if not self.target_ok(mask) and not self.confirm_pending:
            self._confirm_until = time.time() + self.confirm_sec
            self.msg = f'대상 블럭이 상자에 없음 — {self.confirm_sec:g}초 안에 한 번 더 누르면 저장'
            return 'confirm'
        self._confirm_until = 0.0
        return 'saved' if self.save(seed, mask) else 'none'

    def save(self, seed, mask):
        """저장하면 True. 카운트다운 중이면 취소."""
        if self.state == 'countdown':
            self.state, self.msg = 'idle', '카운트다운 취소'
            return False
        if self.state != 'recording' or not self.buf['action']:
            self.state = 'idle'
            return False
        os.makedirs(self.out, exist_ok=True)
        path = os.path.join(self.out, f'episode_{next_index(self.out):04d}.hdf5')
        attrs = {k: v for k, v in self.meta.items() if v is not None}
        save_episode(path, self.buf, seed, mask, source=self.source, **attrs)
        info = episode_info(path)
        self.episodes.append(info)
        self.state, self.buf, self.want_save = 'idle', None, False
        self._confirm_until = 0.0
        self.last_saved = info
        tgt = f' {info["target"]}' if info['mode'] == 'block' else ''
        self.msg = f'저장: {info["name"]}{tgt} ({info["sec"]:.1f}s, 성공 {info["ok"]}/{info["n"]})'
        print(self.msg, path)
        return True

    def discard(self):
        if self.state != 'idle':
            self.msg = '녹화 버림' if self.state == 'recording' else '카운트다운 취소'
        self.state, self.buf, self.want_save = 'idle', None, False

    def total_sec(self):
        return sum(e['sec'] for e in self.episodes)
