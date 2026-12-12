"""LeRobot ACT·SmolVLA 체크포인트를 act_lite.Policy와 같은 모양으로 쓰는 어댑터 (policy_runner.Runner용).

추론은 .venv_lerobot 파이썬의 scripts/lerobot_infer_server.py 자식 프로세스에서 한다
(ROS 쪽 시스템 파이썬과 torch/numpy 2.x 환경을 섞지 않음).

모델 폴더: models/lerobot_act_*/checkpoints/<스텝>/pretrained_model
안전장치용 통계(명령 범위·시작 자세)는 학습 데이터 HDF5(train_config.json의 데이터셋 이름 →
datasets/<이름>/episode_*.hdf5)에서 한 번 계산해 models/lerobot_act_*/runtime_meta.json에 저장한다.
그 뒤로는 json만 읽으므로 모델 폴더만 다른 PC에 복사해도 된다. 원본은 읽기만 한다.
"""
import glob
import json
import os
import subprocess

import cv2
import h5py
import numpy as np

from . import highlight as HL
from .paths import WS

COLORS = ('red', 'yellow', 'blue', 'green')   # to_lerobot.py --color-cond 원-핫 순서
VENV_PY = os.path.join(WS, '.venv_lerobot', 'bin', 'python')
SERVER = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'scripts',
                      'lerobot_infer_server.py')


def is_lerobot_dir(d):
    return os.path.exists(os.path.join(d, 'config.json')) and os.path.exists(os.path.join(d, 'model.safetensors'))


def lerobot_dirs(root):
    """models/lerobot_act_*/checkpoints/<숫자 스텝>/pretrained_model (last 링크는 중복이라 뺌)."""
    out = []
    for d in glob.glob(os.path.join(root, 'lerobot_*', 'checkpoints', '[0-9]*', 'pretrained_model')):
        if is_lerobot_dir(d):
            out.append(d)
    return out


def display_name(d):
    """…/lerobot_act_1207_1904_block_sort_real_v3/checkpoints/020000/pretrained_model → lerobot_act_1207_1904_block_sort_real_v3@20000."""
    if is_lerobot_dir(d) and os.path.basename(d) == 'pretrained_model':
        step_dir = os.path.dirname(d)
        run = os.path.basename(os.path.dirname(os.path.dirname(step_dir)))
        return f'{run}@{int(os.path.basename(step_dir))}'
    return os.path.basename(d)


class LeRobotPolicy:
    def __init__(self, model_dir, device=None):
        self.model_dir = model_dir
        with open(os.path.join(model_dir, 'train_config.json')) as f:
            tc = json.load(f)
        ds_name = os.path.basename(os.path.normpath(tc['dataset']['root'] or tc['dataset']['repo_id']))
        # 변환 이름 꼬리 (to_lerobot.py): _color = 색 원-핫 입력, _hl = 대상 색만 컬러로 남긴 영상
        self.highlight = ds_name.endswith('_hl')
        conv = os.path.join(WS, 'datasets', 'lerobot', ds_name)
        for suffix in ('_hl', '_color'):                             # 변환본 → 같은 HDF5 원본
            if ds_name.endswith(suffix):
                ds_name = ds_name[:-len(suffix)]
        srcs = [os.path.join(WS, 'datasets', ds_name)]               # 변환 전 HDF5 원본
        start_src = srcs[0]
        chosen = None
        try:                                                         # 여러 폴더를 합친 변환 (to_lerobot.py --src A B)
            with open(os.path.join(conv, 'sources.json')) as f:
                sj = json.load(f)
            srcs, start_src = sj['sources'], sj['start_source']
            chosen = sj.get('episodes')                              # --episodes/--exclude로 고른 녹화
        except (OSError, ValueError, KeyError):
            pass
        if chosen:
            episodes = sorted(p for p in chosen if os.path.exists(p))
            start_eps = [p for p in episodes if os.path.dirname(p) == start_src]
        else:
            episodes = sorted(p for s in srcs for p in glob.glob(os.path.join(s, 'episode_*.hdf5')))
            start_eps = sorted(glob.glob(os.path.join(start_src, 'episode_*.hdf5')))
        src = srcs[0]
        try:
            self.step = int(os.path.basename(os.path.dirname(model_dir)))
        except ValueError:
            self.step = 0
        self.meta = {'datasets': srcs, 'train_episodes': episodes, 'backend': 'lerobot',
                     'highlight': self.highlight}
        self.history = {'val_loss': []}
        self.stats, info = self._runtime_meta(model_dir, episodes, start_eps)
        self.meta.update(info)

        cmd = [VENV_PY, SERVER, model_dir] + (['--device', device] if device else [])
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError(f'LeRobot 추론 서버 시작 실패: {" ".join(cmd)}')
        info = json.loads(line)
        self.h, self.w, self.cams = info['h'], info['w'], info['cams']
        self.device = info['device']
        self.state_dim = int(info.get('state_dim', 6))
        self.policy_type = info.get('type', 'act')
        self.language = bool(info.get('language', False))           # 문장으로 지시받는 모델 (SmolVLA)
        # 대상 색을 입력으로 받는 모델: 색 원-핫(ACT _color) 또는 문장(SmolVLA)
        self.needs_target = self.state_dim == 6 + len(COLORS) or self.language
        self.instruction = None                                      # 직접 넣은 문장 (없으면 대상 색으로 만듦)
        self.target = None
        self.cfg = {'chunk': info['chunk'], 'img_h': self.h, 'img_w': self.w}

    @classmethod
    def _runtime_meta(cls, model_dir, episodes, start_eps=None):
        """안전장치 통계 + 학습 데이터 정보. 실행 폴더의 runtime_meta.json에 저장해 두고 다음부터 그것을 씀
        → 모델 폴더(models/lerobot_act_*)만 다른 PC에 복사해도 HDF5 원본 없이 같은 안전장치로 실행."""
        run_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(model_dir))))
        path = os.path.join(run_dir, 'runtime_meta.json')
        if os.path.exists(path):
            with open(path) as f:
                m = json.load(f)
            stats = {k: np.asarray(m[k], np.float32) for k in ('action_min', 'action_max', 'start_qpos') if k in m}
            return stats, {'mode': m.get('mode', 'full'), 'real': bool(m.get('real', False))}
        stats = cls._stats(episodes, start_eps)
        info = {'mode': 'full', 'real': False}
        if episodes:
            with h5py.File(episodes[0], 'r') as f:
                info = {'mode': str(f.attrs.get('mode', 'full')), 'real': not bool(f.attrs.get('sim', True))}
        if stats:
            try:
                with open(path, 'w') as f:
                    json.dump({**{k: np.asarray(v).tolist() for k, v in stats.items()}, **info,
                               'episodes': len(episodes)}, f, indent=1)
            except OSError:
                pass
        return stats, info

    @staticmethod
    def _stats(episodes, start_eps=None):
        """행동 범위는 학습한 녹화 전체, 시작 자세는 start_eps(기본: 전체)의 첫 프레임 평균."""
        acts, starts = [], []
        start_set = set(start_eps) if start_eps else None
        for p in episodes:
            with h5py.File(p, 'r') as f:
                acts.append(f['action'][:])
                if start_set is None or p in start_set:
                    starts.append(f['observations/qpos'][0])
        if not acts:
            return {}
        a = np.concatenate(acts)
        return {'action_min': a.min(0), 'action_max': a.max(0), 'start_qpos': np.mean(starts, 0)}

    def set_target(self, color):
        self.target = color if color in COLORS else None

    def task_text(self):
        """SmolVLA에 줄 문장: 직접 넣은 문장, 없으면 학습 데이터와 같은 형식 (to_lerobot.py)."""
        if self.instruction:
            return self.instruction
        return f'Put the {self.target} block in the {self.target} box' if self.target else ''

    def predict(self, images, qpos):
        """images: {'top','wrist': (H,W,3) RGB uint8}, qpos (6,) → (chunk, 6) rad."""
        state = np.asarray(qpos, np.float32)[:6]
        if self.language and self.target is None and not self.instruction:
            raise RuntimeError('지시 문장(대상 색)이 없음')
        if self.state_dim == 6 + len(COLORS):
            if self.target is None:
                raise RuntimeError('대상 색이 정해지지 않음')
            onehot = np.zeros(len(COLORS), np.float32)
            onehot[COLORS.index(self.target)] = 1
            state = np.concatenate([state, onehot])
        task = self.task_text().encode('utf-8')[:1000] if self.language else b''
        parts = [state.tobytes(), np.uint16(len(task)).tobytes(), task]
        for c in self.cams:
            img = images[c]
            if img.shape[:2] != (self.h, self.w):
                img = cv2.resize(img, (self.w, self.h), interpolation=cv2.INTER_AREA)
            if self.highlight:                                       # 학습 때와 같은 변환 (대상 색만 컬러)
                img = HL.apply(np.ascontiguousarray(img, np.uint8).copy(), self.target)
            parts.append(np.ascontiguousarray(img, np.uint8).tobytes())
        self.proc.stdin.write(b''.join(parts))
        self.proc.stdin.flush()
        n = self.cfg['chunk'] * 6 * 4
        raw = self.proc.stdout.read(n)
        if raw is None or len(raw) != n:
            raise RuntimeError('LeRobot 추론 서버 응답 없음 (프로세스 종료?)')
        return np.frombuffer(raw, np.float32).reshape(-1, 6).copy()

    def close(self):
        if self.proc and self.proc.poll() is None:
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
