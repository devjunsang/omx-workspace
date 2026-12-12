"""학습한 정책을 로봇(실제·시뮬)에서 실행하는 제어기 — ROS·UI와 무관한 공통 부분.

매 제어 주기(30 Hz) tick(obs) → 보낼 관절 명령(6) 또는 None(아무것도 보내지 않음 = 마지막 명령 유지).

안전장치 (실제 로봇 기준):
  - 속도 제한: 명령이 한 주기에 max_vel/30 rad 이상 바뀌지 않음 (정책 출력이 튀어도 천천히 따라감)
  - 범위 제한: 학습 데이터에 나온 명령 범위(+여유 0.05 rad) 밖으로는 보내지 않음
  - 추종 오차: 팔 관절(그리퍼 제외)이 명령과 0.4 rad 넘게 1초 이상 벌어지면 멈춤 (충돌·걸림)
  - 시작 조건: 팔이 시작 자세(시연 첫 프레임 평균) 근처일 때만 실행 — 학습 분포 밖에서 시작하지 않게
"""
import csv
import json
import os
import threading
import time
from collections import deque

import h5py
import numpy as np

from . import act_lite as A
from . import lerobot_policy as L
from . import scene as S

RANGE_MARGIN = 0.05
TRACK_ERR = 0.4
TRACK_ERR_SEC = 1.0
START_TOL = 0.25
HOME_VEL = 0.5           # 시작 자세로 갈 때 속도 (rad/s)
MAX_ACC = 6.0            # 팔 관절 가속도 제한 rad/s² (0이면 끔). 출발·정지를 부드럽게 — 1.0 rad/s까지 약 0.17초 (ISSUES #17)
HISTORY = 6 * S.CTRL_HZ  # 그래프용 기록 (6초)


def _weights(d):
    return os.path.join(d, 'model.safetensors') if L.is_lerobot_dir(d) else os.path.join(d, 'best.pt')


def model_dirs(root):
    """act_lite 모델 폴더(best.pt) + LeRobot 체크포인트(…/checkpoints/<스텝>/pretrained_model)."""
    out = []
    if not os.path.isdir(root):
        return out
    for name in os.listdir(root):
        d = os.path.join(root, name)
        if os.path.exists(os.path.join(d, 'best.pt')):
            out.append(d)
    out += L.lerobot_dirs(root)
    return sorted(out, key=lambda d: os.path.getmtime(_weights(d)), reverse=True)   # 최근 모델 먼저


def load_policy(model_dir):
    if L.is_lerobot_dir(model_dir):
        return L.LeRobotPolicy(model_dir)
    return A.Policy(os.path.join(model_dir, 'best.pt'), threads=2)


def _train_actions(meta):
    """옛 체크포인트(범위·시작 자세 없음)용: 학습 에피소드에서 action·첫 qpos만 읽음."""
    acts, starts = [], []
    for p in meta.get('train_episodes', []):
        try:
            with h5py.File(p, 'r') as f:
                acts.append(f['action'][:])
                starts.append(f['observations/qpos'][0])
        except OSError:
            continue
    return acts, starts


def train_mode(meta):
    """학습 데이터의 녹화 단위 (block | full) — runtime_meta.json 값, 없으면 첫 학습 에피소드 attrs."""
    if 'mode' in meta:
        return meta['mode']
    for p in meta.get('train_episodes', [])[:1]:
        try:
            with h5py.File(p, 'r') as f:
                return str(f.attrs.get('mode', 'full'))
        except OSError:
            pass
    return 'full'


def trained_on_real(meta):
    """학습 데이터에 실제 로봇 에피소드가 있는지 (runtime_meta.json → sim attrs → 폴더 이름)."""
    if 'real' in meta:
        return bool(meta['real'])
    for p in meta.get('train_episodes', [])[:50]:
        try:
            with h5py.File(p, 'r') as f:
                if not bool(f.attrs.get('sim', True)):
                    return True
        except OSError:
            if 'real' in p:
                return True
    return False


GRIP_OPEN = 0.45          # 미리 벌림 값 (모델이 블럭 앞에서 벌리는 값 0.4–0.5의 가운데)
GRIP_MODEL_OPEN = 0.25    # 모델 명령이 이보다 크면 "벌림"
GRIP_MODEL_CLOSE = 0.1    # 벌림 뒤 이보다 작아지면 "잡기"
# 확실히 놓기: 쥔 채로 대상 색 상자에 놓던 자세(관절1–4) 근처에 오면 그리퍼를 벌림 (ISSUES #16)
RELEASE_POSES = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))),
                             'config', 'release_poses_lab.json')
RELEASE_TOL = np.array([0.15, 0.30, 0.35, 0.30])   # 관절1–4 허용 차이 rad (관절1이 상자 4개를 가름)
RELEASE_RISE = 0.08       # 잡은 뒤 최저값보다 모델 그리퍼 명령이 이만큼 오르면 "놓으려 함"
RELEASE_DWELL = 15        # 또는 상자 자세 근처에 0.5초 머물면 놓음


def load_release_poses(path=RELEASE_POSES):
    try:
        with open(path) as f:
            d = json.load(f)
        return {c: np.asarray(v[:4], np.float64) for c, v in d.items() if not c.startswith('_')}
    except (OSError, ValueError):
        return {}


class Runner:
    """state: idle(아무것도 안 보냄) | homing(시작 자세로) | running(정책 실행)."""

    def __init__(self, model_dir, max_vel=1.0, exec_mode='ensemble', exec_steps=10, grip_open=False):
        self.model_dir = model_dir
        # 그리퍼 미리 벌림: 시작 자세에서 벌린 채로 가서, 모델이 (벌렸다가) 닫으라고 할 때 처음 닫음.
        # 블럭 앞에서 늦게 벌리다 블럭을 치는 것을 막음 (12-12 강의장, ISSUES #14)
        self.grip_open = grip_open
        self.grasped = False
        self._model_opened = False
        self.released = False
        self.release_poses = load_release_poses()
        self._g_min, self._near_ticks = 1.0, 0
        self.name = L.display_name(model_dir)
        self.policy = load_policy(model_dir)
        st = self.policy.stats
        if 'action_min' not in st:
            acts, starts = _train_actions(self.policy.meta)
            if acts:
                a = np.concatenate(acts)
                st['action_min'], st['action_max'] = a.min(0), a.max(0)
                st['start_qpos'] = np.mean(starts, 0)
        self.lo = st['action_min'] - RANGE_MARGIN if 'action_min' in st else None
        self.hi = st['action_max'] + RANGE_MARGIN if 'action_max' in st else None
        self.start_pose = np.asarray(st.get('start_qpos', S.HOME_Q), np.float64)
        self._data_start_grip = float(self.start_pose[5])
        self.mode = train_mode(self.policy.meta)
        self.real_data = trained_on_real(self.policy.meta)
        self.chunk = self.policy.cfg['chunk']
        self.max_vel, self.exec_mode, self.exec_steps = max_vel, exec_mode, exec_steps
        self.ensemble = A.TemporalEnsemble(self.chunk)
        self.lock = threading.RLock()
        self.state = 'idle'
        self.cmd = None
        self.queue = []
        self.last_chunk = None       # (chunk, 6) — 지금 프레임에서 본 앞으로의 예측
        self.t = 0                   # 실행 프레임 수
        self.clipped = np.zeros(6, bool)
        self.track_ticks = 0
        self.infer_ms = 0.0
        self._next = None            # 덩어리 방식: 다음 덩어리를 미리 추론하는 스레드 {'th','t0','chunk'}
        self.msg = ''
        self.stop_reason = ''
        self.hist = deque(maxlen=HISTORY)   # (qpos, cmd or None, running)

    # ── 상태 전환 (UI·키에서 호출) ──
    def set_grip_open(self, on):
        """그리퍼 미리 벌림 켜기/끄기 — 시작 자세의 그리퍼 값도 같이 바꿈."""
        with self.lock:
            self.grip_open = bool(on)
            self.start_pose[5] = GRIP_OPEN if self.grip_open else self._data_start_grip

    def near_start(self, qpos):
        return float(np.abs(np.asarray(qpos)[:5] - self.start_pose[:5]).max()) < START_TOL

    @property
    def needs_target(self):
        return bool(getattr(self.policy, 'needs_target', False))

    def start(self, qpos):
        with self.lock:
            if self.needs_target and getattr(self.policy, 'target', None) is None:
                self.msg = '대상 색을 먼저 고르세요 (1 빨강 · 2 노랑 · 3 파랑 · 4 초록)'
                return False
            if not self.near_start(qpos):
                self.msg = '시작 자세에서 멀음 — 먼저 "시작 자세로" (h)'
                return False
            self.ensemble.reset()
            self._wait_next()
            self.queue, self.t, self.track_ticks = [], 0, 0
            self.grasped, self._model_opened, self.released = False, False, False
            self._g_min, self._near_ticks = 1.0, 0
            self.cmd = np.asarray(qpos, np.float64).copy()
            self.vel = np.zeros(6)
            self.stop_reason = ''
            self.state, self.msg = 'running', '정책 실행 중'
            return True

    def go_start_pose(self, qpos):
        with self.lock:
            self.cmd = np.asarray(qpos, np.float64).copy()
            self.vel = np.zeros(6)
            self.state, self.msg = 'homing', '시작 자세로 이동 중'

    def stop(self, reason='정지'):
        with self.lock:
            was = self.state
            self.state = 'idle'
            self.vel = np.zeros(6)
            if was == 'running':
                self.stop_reason = reason
            self.msg = reason
            return was

    # ── 매 주기 ──
    def tick(self, obs):
        """obs: {'qpos': (6,), 'images': {'top','wrist': (H,W,3) RGB}} → 명령 (6,) 또는 None."""
        with self.lock:
            qpos = np.asarray(obs['qpos'], np.float64)
            if self.state == 'idle':
                self.hist.append((qpos, None, False))
                return None
            if self.state == 'homing':
                target, vel = self.start_pose, HOME_VEL
            else:
                target, vel = self._policy_target(obs, qpos), self.max_vel
                self.t += 1
                if self.grip_open:
                    target = self._hold_open(target) if not self.grasped else self._release_assist(target, qpos)
            if self.lo is not None:
                clipped = np.clip(target, self.lo, self.hi)
                self.clipped = np.abs(clipped - target) > 1e-6
                target = clipped
            self.cmd = self._smooth_step(target, vel)

            if self.state == 'homing' and np.abs(self.cmd - self.start_pose).max() < 1e-3 \
                    and np.abs(qpos[:5] - self.start_pose[:5]).max() < 0.05:
                self.state, self.msg = 'idle', '시작 자세 도착'
            # 추종 오차 감시 (팔만, 그리퍼는 블럭을 쥐면 원래 오차가 남)
            err = np.abs(self.cmd[:5] - qpos[:5]).max()
            self.track_ticks = self.track_ticks + 1 if err > TRACK_ERR else 0
            if self.track_ticks > TRACK_ERR_SEC * S.CTRL_HZ:
                self.stop(f'추종 오차 {err:.2f} rad가 {TRACK_ERR_SEC:g}초 넘게 계속됨 — 멈춤 (걸림·충돌 확인)')
                self.hist.append((qpos, None, False))
                return None
            self.hist.append((qpos, self.cmd.copy(), self.state == 'running'))
            return self.cmd.copy()

    def _smooth_step(self, target, vel):
        """속도 제한 + (팔 관절 1–5만) 가속도 제한. 목표에 닿을 때 멈출 수 있게 남은 거리로 속도를 줄임 (√(2·a·거리)).
        그리퍼는 잡기 타이밍이 늦어지지 않게 속도 제한만."""
        dt = 1.0 / S.CTRL_HZ
        err = target - self.cmd
        v_des = np.clip(err / dt, -vel, vel)
        acc = getattr(self, 'max_acc', MAX_ACC)
        if acc > 0:
            v = getattr(self, 'vel', None)
            v = np.zeros(6) if v is None else v
            arm = slice(0, 5)
            v_brake = np.sqrt(2 * acc * np.abs(err[arm]))
            v_des[arm] = np.clip(v_des[arm], -v_brake, v_brake)
            v_des[arm] = v[arm] + np.clip(v_des[arm] - v[arm], -acc * dt, acc * dt)
        self.vel = v_des
        return self.cmd + v_des * dt

    def _hold_open(self, target):
        """잡기 전까지 그리퍼를 벌려 둠. 모델 명령이 벌림(>0.25)을 한 번 지난 뒤 닫힘(<0.1)으로 오면 잡기로 보고 그때부터 모델 그대로."""
        g = float(target[5])
        if g > GRIP_MODEL_OPEN:
            self._model_opened = True
        if self._model_opened and g < GRIP_MODEL_CLOSE:
            self.grasped = True
            self.msg = '잡기 — 그리퍼 닫음'
            return target
        target = np.array(target, np.float64)
        target[5] = max(g, GRIP_OPEN)
        return target

    def _release_assist(self, target, qpos):
        """잡은 뒤: 대상 색 상자에 놓던 자세 근처에서 모델이 놓으려 하거나(명령이 오름) 0.5초 머물면 그리퍼를 벌리고 끝까지 벌려 둠.
        모델 놓기 신호가 약해(+0.01–0.02) 블럭을 쥔 채 돌아오던 문제 (#14·#15)."""
        g = float(target[5])
        if not self.released:
            self._g_min = min(self._g_min, g)
            pose = self.release_poses.get(getattr(self.policy, 'target', None))
            near = pose is not None and bool(np.all(np.abs(np.asarray(qpos)[:4] - pose) <= RELEASE_TOL))
            self._near_ticks = self._near_ticks + 1 if near else 0
            if near and (g > self._g_min + RELEASE_RISE or self._near_ticks >= RELEASE_DWELL):
                self.released = True
                self.msg = '상자 위 — 그리퍼 벌림 (확실히 놓기)'
        if self.released:
            target = np.array(target, np.float64)
            target[5] = max(g, GRIP_OPEN)
        return target

    def _predict(self, obs, qpos):
        t0 = time.perf_counter()
        chunk = self.policy.predict(obs['images'], qpos.astype(np.float32))
        ms = (time.perf_counter() - t0) * 1000
        self.infer_ms = 0.9 * self.infer_ms + 0.1 * ms if self.infer_ms else ms
        return chunk

    def _wait_next(self):
        if self._next is not None:
            self._next['th'].join()
            self._next = None

    def _policy_target(self, obs, qpos):
        if self.exec_mode == 'ensemble':
            chunk = self._predict(obs, qpos)
            self.last_chunk = chunk
            return self.ensemble(chunk)
        # 덩어리 방식: 지금 덩어리가 끝나기 전에 다음 덩어리를 다른 스레드에서 미리 추론
        #  → 추론이 오래 걸리는 모델(SmolVLA 약 0.5초)도 팔이 멈칫하지 않음.
        #  다음 덩어리는 추론을 시작한 프레임(t0) 기준 예측이므로, 받은 시점까지 지난 프레임만큼 건너뛰고 씀.
        nx = self._next
        if nx is not None and (not nx['th'].is_alive() or not self.queue):
            nx['th'].join()
            self._next = None
            if nx.get('chunk') is not None:
                skip = min(self.t - nx['t0'], len(nx['chunk']) - 1)
                self.last_chunk = nx['chunk'][skip:]
                self.queue = list(self.last_chunk[:self.exec_steps])
        if not self.queue:                                       # 처음 (또는 미리 받지 못함): 그 자리에서 추론
            self.last_chunk = self._predict(obs, qpos)
            self.queue = list(self.last_chunk[:self.exec_steps])
        elif self.last_chunk is not None:
            self.last_chunk = self.last_chunk[1:]
        lead = int(np.ceil(self.infer_ms / 1000 * S.CTRL_HZ)) + 2   # 추론 시간만큼 앞서 시작
        if self._next is None and len(self.queue) <= lead:
            nx = {'t0': self.t, 'chunk': None}
            o, q = {'images': dict(obs['images'])}, qpos.copy()

            def work(nx=nx, o=o, q=q):
                try:
                    nx['chunk'] = self._predict(o, q)
                except Exception:  # noqa: BLE001 — 다음 프레임에서 그 자리 추론으로 대신함
                    nx['chunk'] = None
            nx['th'] = threading.Thread(target=work, daemon=True)
            self._next = nx
            nx['th'].start()
        return self.queue.pop(0)


class EvalLog:
    """모델 폴더의 eval.csv: 실행마다 한 줄 (실제·시뮬 구분)."""
    FIELDS = ['time', 'backend', 'success', 'sec', 'exec', 'max_vel', 'seed', 'target', 'note']

    def __init__(self, model_dir):
        self.path = os.path.join(model_dir, 'eval.csv')
        self.rows = []
        if os.path.exists(self.path):
            with open(self.path) as f:
                self.rows = list(csv.DictReader(f))

    def add(self, **row):
        row = {k: row.get(k, '') for k in self.FIELDS}
        row['time'] = row['time'] or time.strftime('%Y-%m-%d %H:%M:%S')
        new = not os.path.exists(self.path)
        with open(self.path, 'a', newline='') as f:
            w = csv.DictWriter(f, self.FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.rows.append(row)

    def tally(self, backend):
        rs = [r for r in self.rows if r['backend'] == backend]
        return sum(r['success'] in ('1', 1, True, 'True') for r in rs), len(rs)

    def recent(self, n=6):
        return self.rows[-n:][::-1]
