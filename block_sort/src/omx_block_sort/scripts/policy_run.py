#!/usr/bin/env python3
"""학습한 정책(경량 ACT) 실행 UI — 실제 OMX 또는 MuJoCo 시뮬.

실제 로봇:
  터미널 1 (팔로워, 명령 토픽 /follower/joint_trajectory — 리더를 켜 둬도 충돌 없음):
    ros2 launch ~/omx_color_sort_ws/src/omx_block_sort/launch/follower.launch.py port_name:=/dev/ttyACM1
    (ROBOTIS 원본 omx_f_follower_ai.launch.py로 띄웠다면 리더 launch는 꺼야 함 — 같은 토픽)
  터미널 2:
    source /opt/ros/jazzy/setup.bash
    ~/omx_color_sort_ws/.venv/bin/python scripts/policy_run.py
시뮬 (실제 로봇 전에 같은 화면·같은 제어기로 확인):
    ~/omx_color_sort_ws/.venv/bin/python scripts/policy_run.py --sim

명령 토픽은 자동 선택: 팔로워가 /follower/joint_trajectory를 받으면 그쪽, 아니면 /leader/joint_trajectory.
키: r 실행 · space 정지 · h 시작 자세로 · y 성공 · f 실패 · x 판정 안 함 · [ ] 모델 · v 말하기 · q 종료
말로 실행 (다시 학습 없음, omx_block_sort/command.py):
  v(또는 화면 "말하기" 버튼) → 마이크에 "빨강 옮겨줘" → 조용해지면 자동으로 끝 → 글자로 바꿔 아래와 같게 처리
  (omx_block_sort/voice.py, faster-whisper small CPU, 약 1초). --no-voice로 끔, --mic로 녹음 장치 (arecord -L)
  이 터미널에 "빨간 블럭 넣어줘" 입력 + Enter → 대상 색 빨강, 시작 자세가 아니면 먼저 이동한 뒤 자동 실행.
  "멈춰" 정지 · "처음 자세" · "성공"/"실패" 기록. 다른 터미널·음성 인식에서는 ROS 토픽으로:
    ros2 topic pub --once /block_sort/command std_msgs/msg/String "{data: '파란 블럭 옮겨'}"
  SmolVLA 모델은 같은 색으로 학습 문장("Put the blue block in the blue box")을 만들어 모델에 줌.
결과는 models/<모델>/eval.csv에 쌓이고, "실행 녹화"를 켜면 rollouts/<모델>/<real|sim>/episode_*.hdf5로 저장.
"""
import argparse
import os
import sys
import threading
import time

import cv2
import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import command as CMD  # noqa: E402
from omx_block_sort import highlight as HL  # noqa: E402
from omx_block_sort import policy_runner as P  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.dataset import next_index, save_episode  # noqa: E402
from omx_block_sort.ui import Screen, window_closed  # noqa: E402

WIN = 'Block Sort - Policy Run'
SW, SH = 1280, 800
REC_W, REC_H = 320, 240          # 녹화 데이터와 같은 크기로 줄인 뒤 정책 입력 크기로 (학습과 같은 경로)
MODEL_ROOT = os.path.join(WS, 'models')
ROLLOUT_ROOT = os.path.join(WS, 'rollouts')
JOINT_LABELS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper')
COLOR_KR = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}
COLOR_RGB = {'red': (220, 50, 50), 'yellow': (220, 180, 0), 'blue': (40, 90, 220), 'green': (40, 160, 70)}
VEL_OPTIONS = [0.3, 0.5, 0.8, 1.0, 1.5, 2.0]
EXEC_OPTIONS = [('ensemble', 0), ('chunk', 5), ('chunk', 10), ('chunk', 20), ('chunk', 30)]
LIMIT_OPTIONS = [10, 15, 20, 30, 45, 60, 90]
EXEC_NAMES = ['ensemble', 'chunk5', 'chunk10', 'chunk20', 'chunk30']   # --exec 이름 (EXEC_OPTIONS 순서)
GRIP_OPTIONS = [True, False]      # 그리퍼 미리 벌림 / 모델대로
STALE_SEC = 0.3

DARK, GRAY = (40, 40, 40), (120, 120, 120)
BLUE, ORANGE, GREEN, RED = (40, 110, 220), (235, 130, 20), (30, 140, 60), (210, 50, 50)


# ───────────────────────── 입출력: 실제 로봇 ─────────────────────────

class RealIO:
    name = 'real'

    def __init__(self, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from real_view import JOINTS, Camera, find_cam
        self._Traj, self._Point, self.joints = JointTrajectory, JointTrajectoryPoint, JOINTS
        self.topic = args.cmd_topic
        self.cams = {'top': Camera(find_cam(args.top)), 'wrist': Camera(find_cam(args.wrist))}
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node('block_sort_policy_run')
        self.lock = threading.Lock()
        self.q, self.qv, self.qt = None, None, 0.0

        def on_js(msg):
            m = dict(zip(msg.name, msg.position))
            if all(j in m for j in JOINTS):
                v = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
                with self.lock:
                    self.q = np.array([m[j] for j in JOINTS])
                    self.qv = np.array([v.get(j, 0.0) for j in JOINTS])
                    self.qt = time.time()
        self.node.create_subscription(JointState, args.follower_topic, on_js, qos_profile_sensor_data)
        self.on_command = None                      # Session.say (말로 실행)
        from std_msgs.msg import String
        self.node.create_subscription(String, '/block_sort/command',
                                      lambda m: self.on_command and self.on_command(m.data), 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        if self.topic == 'auto':       # launch/follower.launch.py면 /follower/..., ROBOTIS 원본이면 /leader/...
            time.sleep(1.0)
            self.topic = '/follower/joint_trajectory' \
                if self.node.count_subscribers('/follower/joint_trajectory') else '/leader/joint_trajectory'
        print(f'[policy_run] 명령 토픽: {self.topic}', flush=True)
        self.pub = self.node.create_publisher(JointTrajectory, self.topic, 10)

    def read(self):
        """→ (obs 또는 None, 문제 설명)."""
        now = time.time()
        with self.lock:
            q, qv, qt = self.q, self.qv, self.qt
        if q is None or now - qt > STALE_SEC:
            return None, '팔로워 /joint_states 신호 없음'
        imgs = {}
        for k, cam in self.cams.items():
            f, st = cam.latest()
            if f is None or now - st > STALE_SEC:
                return None, f'{"상단" if k == "top" else "손목"} 카메라 신호 없음'
            imgs[k] = cv2.resize(f, (REC_W, REC_H), interpolation=cv2.INTER_AREA)
        return {'qpos': q.copy(), 'qvel': qv.copy(), 'images': imgs, 'stamp': now}, ''

    def send(self, cmd):
        msg = self._Traj()
        msg.joint_names = list(self.joints)
        pt = self._Point()
        pt.positions = [float(v) for v in cmd]
        msg.points = [pt]                 # time_from_start 0 = 바로 (리더 broadcaster와 같음)
        self.pub.publish(msg)

    def other_publishers(self):
        return max(0, self.node.count_publishers(self.topic) - 1)

    def status(self):
        now = time.time()
        with self.lock:
            f_ok = self.q is not None and now - self.qt < STALE_SEC
        out = [('팔로워', f_ok, '연결됨' if f_ok else '신호 없음')]
        for k, cam in self.cams.items():
            f, st = cam.latest()
            ok = f is not None and now - st < STALE_SEC
            out.append(('상단' if k == 'top' else '손목', ok, f'{cam.fps:.0f} fps' if ok else '신호 없음'))
        return out

    def view(self):
        """화면용 원본 프레임."""
        return {k: cam.latest()[0] for k, cam in self.cams.items()}

    def close(self):
        for cam in self.cams.values():
            cam.close()
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# ───────────────────────── 입출력: 시뮬 ─────────────────────────

class SimIO:
    name = 'sim'

    def __init__(self, args):
        from omx_block_sort.env import BlockSortEnv
        self.env = BlockSortEnv(cameras=('top', 'wrist'), width=REC_W, height=REC_H, depth_cameras=())
        self.seed = args.seed
        self.reset()

    def reset(self):
        self.env.reset(seed=self.seed)
        self.ctrl = S.HOME_Q.copy()
        self.obs = self.env.observe()
        self.seed += 1

    def read(self):
        return {**self.obs, 'stamp': time.time()}, ''

    def send(self, cmd):
        self.ctrl = np.asarray(cmd, np.float64)

    def step(self):
        d = self.env.data
        d.ctrl[:] = self.ctrl
        for _ in range(S.SUBSTEPS):
            mujoco.mj_step(self.env.model, d)
        self.obs = self.env.observe()

    def other_publishers(self):
        return 0

    def status(self):
        return [('시뮬', True, f'seed {self.seed - 1}')]

    def view(self):
        return self.obs['images']

    def mask(self):
        return self.env.success_mask()

    def close(self):
        self.env.close()


# ───────────────────────── 실행 세션 (판정·기록·자동 반복) ─────────────────────────

def locked(fn):
    """제어 스레드(tick)와 화면 스레드(버튼·키)가 같은 상태를 바꾸므로 한 번에 하나만."""
    def wrap(self, *a, **kw):
        with self.lock:
            return fn(self, *a, **kw)
    return wrap


class Session:
    def __init__(self, io, args):
        self.io, self.args = io, args
        self.models = P.model_dirs(MODEL_ROOT)
        self.runner, self.log = None, None
        self.vel_i = VEL_OPTIONS.index(args.max_vel) if args.max_vel in VEL_OPTIONS else 3
        self.exec_i, self.limit_i = EXEC_NAMES.index(args.exec), None
        self.grip_i = 1 if args.no_grip_open else 0      # 0: 미리 벌림 + 확실히 놓기 (기본, ISSUES #16), 1: 모델대로
        self.record = args.record
        self.auto = False
        self.auto_left = 0
        self.judge = False            # 실행이 끝났고 성공/실패 판정을 기다림
        self.run_t0, self.run_sec = 0.0, 0.0
        self.buf = None
        self.target = None            # 대상 색: 실제는 사람이 고름(1–4), 시뮬 block 모드는 남은 첫 색
        self.done_ticks = 0
        self.next_auto_t = 0.0
        self.status = ''
        self.obs, self.why = None, ''
        self.mask0 = np.zeros(len(S.COLOR_NAMES), bool)
        self.pending_run = False      # 말로 "옮겨": 시작 자세로 간 뒤 자동 실행
        self.last_say = ''
        self.lock = threading.RLock()
        if hasattr(io, 'on_command'):
            io.on_command = self.say
        if args.model:
            pick = [m for m in self.models if args.model in P.L.display_name(m)]
            if not pick:      # 이름이 안 맞으면 목록 첫 모델이 조용히 뜨던 문제 (12-12)
                print(f'[policy_run] --model "{args.model}"과 맞는 모델 없음 → 목록 첫 모델로 시작', flush=True)
            self.models = pick + [m for m in self.models if m not in pick]
        if self.models:
            self.load(self.models[0])

    # ── 모델 ──
    @locked
    def load(self, d):
        old = self.runner
        if old is not None and hasattr(old.policy, 'close'):
            old.policy.close()          # LeRobot 추론 프로세스 정리
            self.runner = None
        try:
            self.runner = P.Runner(d, max_vel=VEL_OPTIONS[self.vel_i])
        except Exception as e:  # noqa: BLE001
            self.status = f'모델 불러오기 실패: {e}'
            return
        if self.args.start == 'home':
            # 시작 자세 = 홈 (팔 관절). 그리퍼는 시연 시작 값 유지 (학습 분포와 맞춤)
            sp = np.array(S.HOME_Q, np.float64)
            sp[5] = self.runner.start_pose[5]
            self.runner.start_pose = sp
        self.log = P.EvalLog(d)
        if self.limit_i is None or self.args.limit is None:
            lim = self.args.limit or (20 if self.runner.mode == 'block' else 60)
            self.limit_i = min(range(len(LIMIT_OPTIONS)), key=lambda i: abs(LIMIT_OPTIONS[i] - lim))
        self.apply_settings()
        self.set_target(self.target)
        self.status = f'모델: {self.runner.name}'

    @locked
    def set_target(self, color):
        """대상 색 고르기 (실행 중에는 못 바꿈). 색 입력 모델이면 모델에도 전달."""
        if self.runner is not None and self.runner.state == 'running':
            return
        self.target = color if color in S.COLOR_NAMES else None
        if self.runner is not None and hasattr(self.runner.policy, 'set_target'):
            self.runner.policy.set_target(self.target)
        if self.target:
            self.status = f'대상 색: {COLOR_KR[self.target]}'

    @locked
    def say(self, text):
        """말·글 지시 처리 (터미널 입력 또는 /block_sort/command 토픽)."""
        c = CMD.parse(text)
        self.last_say = c['text']
        act, color = c['action'], c['color']
        if act == 'stop':
            self.pending_run = False
            self.stop('정지 (말)')
            return
        if act in ('success', 'fail'):
            self.verdict(act == 'success')
            return
        if color:
            if self.runner is not None and self.runner.state == 'running':
                self.status = f'"{c["text"]}" — 실행 중에는 색을 못 바꿈 ("멈춰" 먼저)'
                return
            self.set_target(color)
        if act == 'home':
            self.go_start_pose()
        elif act == 'run':
            r = self.runner
            if r is None or self.busy:
                self.status = f'"{c["text"]}" — 지금은 실행할 수 없음 (판정 y/f 또는 정지 먼저)'
                return
            if self.obs is not None and r.near_start(self.obs['qpos']):
                self.start()
            else:
                self.pending_run = True               # 시작 자세 도착하면 tick에서 실행
                self.go_start_pose()
                if r.state == 'homing':
                    self.status = f'"{c["text"]}" → {COLOR_KR.get(color, "")} — 시작 자세로 이동 후 실행'
        elif not color and not act:
            self.status = f'"{c["text"]}" — 알아듣지 못함 (예: 빨간 블럭 넣어줘 / 멈춰)'
        print(f'[말] {c["text"]} → 색 {color or "-"}, 동작 {act or "-"}', flush=True)

    @locked
    def cycle_model(self, d):
        if self.busy or not self.models:
            return
        names = [m for m in self.models]
        i = names.index(self.runner.model_dir) if self.runner and self.runner.model_dir in names else 0
        self.load(names[(i + d) % len(names)])

    def apply_settings(self):
        if self.runner:
            mode, n = EXEC_OPTIONS[self.exec_i]
            self.runner.max_vel, self.runner.exec_mode, self.runner.exec_steps = VEL_OPTIONS[self.vel_i], mode, n
            self.runner.set_grip_open(GRIP_OPTIONS[self.grip_i] and self.io.name == 'real')
            self.runner.max_acc = self.args.max_acc

    @property
    def busy(self):
        return self.runner is not None and (self.runner.state != 'idle' or self.judge)

    @property
    def limit(self):
        return LIMIT_OPTIONS[self.limit_i or 0]

    # ── 동작 ──
    def can_command(self):
        n = self.io.other_publishers()
        if n:
            self.status = f'다른 노드 {n}개가 같은 명령 토픽에 발행 중 (리더 launch 또는 real_view) — 끄고 다시'
            return False
        if self.obs is None:
            self.status = f'시작 불가: {self.why}'
            return False
        return True

    @locked
    def start(self):
        r = self.runner
        if r is None or r.state != 'idle' or self.judge or not self.can_command():
            return
        if not r.start(self.obs['qpos']):
            self.status = r.msg
            return
        self.run_t0, self.done_ticks = time.time(), 0
        if self.io.name == 'sim':
            m = self.io.mask()
            self.mask0 = m.copy()
            left = [c for c, ok in zip(S.COLOR_NAMES, m) if not ok]
            self.set_target(left[0] if (r.mode == 'block' and left) else None)
        self.buf = {'qpos': [], 'qvel': [], 'action': [], 'images': {}, 't': []} if self.record else None
        self.status = '정책 실행 중 — 위험하면 space'

    @locked
    def stop(self, reason='정지 (space)'):
        r = self.runner
        if r is None:
            return
        self.auto_left = 0 if reason.startswith('정지') else self.auto_left
        if r.stop(reason) == 'running':
            self.run_sec = time.time() - self.run_t0
            self.judge = True
        self.status = reason + (' — 결과: y 성공 / f 실패 / x 판정 안 함' if self.judge else '')

    @locked
    def go_start_pose(self):
        r = self.runner
        if r is None or r.state == 'running' or self.judge or not self.can_command():
            return
        r.go_start_pose(self.obs['qpos'])

    @locked
    def verdict(self, success, note=''):
        """success: True/False, None이면 기록 안 함."""
        r = self.runner
        if r is None:
            return
        if r.state == 'running':
            self.stop('판정' if success is None else ('성공' if success else '실패'))
        if not self.judge:
            return
        self.judge = False
        if success is None:
            self.status, self.buf = '이번 실행은 기록하지 않음', None
            return
        mode, n = EXEC_OPTIONS[self.exec_i]
        self.log.add(backend=self.io.name, success=int(success), sec=f'{self.run_sec:.1f}',
                     exec='ensemble' if mode == 'ensemble' else f'chunk{n}', max_vel=VEL_OPTIONS[self.vel_i],
                     seed=self.io.seed - 1 if self.io.name == 'sim' else '', target=self.target or '',
                     note=note or r.stop_reason)
        saved = self._save_rollout(success)
        ok, tot = self.log.tally(self.io.name)
        self.status = f'{"성공" if success else "실패"} 기록 ({ok}/{tot})' + (f' · 저장 {saved}' if saved else '')
        if self.io.name == 'sim':
            self._sim_next(success)

    def _save_rollout(self, success):
        b, self.buf = self.buf, None
        if not b or not b['action']:
            return ''
        out = os.path.join(ROLLOUT_ROOT, self.runner.name, self.io.name)
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, f'episode_{next_index(out):04d}.hdf5')
        if self.io.name == 'sim':
            mask = self.io.mask()
        else:
            mask = np.full(len(S.COLOR_NAMES), bool(success))
        save_episode(path, b, -1, mask, sim=self.io.name == 'sim', source='policy', model=self.runner.name,
                     mode=self.runner.mode, target_color=self.target or '', policy_success=bool(success))
        return os.path.basename(path)

    def _sim_next(self, success):
        """block 모드 성공이면 같은 배치에서 다음 블럭, 아니면 새 배치."""
        if not (success and self.runner.mode == 'block' and not self.io.mask().all()):
            self.io.reset()
        if self.auto and self.auto_left > 0:
            self.auto_left -= 1
            self.next_auto_t = time.time() + 1.0

    @locked
    def toggle_auto(self):
        if self.io.name != 'sim':
            return
        self.auto = not self.auto
        self.auto_left = self.args.auto_n if self.auto else 0
        if self.auto and not self.busy:
            self.next_auto_t = time.time() + 0.5

    # ── 매 주기 (제어 스레드 또는 시뮬 루프) ──
    @locked
    def tick(self):
        obs, why = self.io.read()
        self.obs, self.why = obs, why
        r = self.runner
        if r is None:
            return
        if obs is None:
            if r.state != 'idle':
                self.stop(f'신호 끊김: {why}')
            return
        was = r.state
        cmd = r.tick(obs)
        if self.pending_run and was == 'homing' and r.state == 'idle':   # 말로 "옮겨" → 시작 자세 도착 → 실행
            self.pending_run = False
            self.start()
        if was == 'running' and r.state == 'idle' and not self.judge:     # 제어기가 스스로 멈춤 (추종 오차)
            self.run_sec, self.judge = time.time() - self.run_t0, True
            self.status = r.stop_reason + ' — 결과: y 성공 / f 실패 / x 판정 안 함'
        if cmd is not None:
            self.io.send(cmd)
        if r.state == 'running':
            if self.buf is not None:
                b = self.buf
                b['qpos'].append(obs['qpos'])
                b['qvel'].append(obs['qvel'])
                b['action'].append(cmd)
                b['t'].append(obs['stamp'])
                for c, im in obs['images'].items():
                    b['images'].setdefault(c, []).append(im)
            if time.time() - self.run_t0 > self.limit:
                self.stop(f'제한 시간 {self.limit}초')
            elif self.io.name == 'sim':
                self._sim_check()
        # 시뮬은 자동 판정 (사람이 space로 멈춘 경우만 사람이 판정)
        if self.judge and self.io.name == 'sim' and r.state == 'idle' and not r.stop_reason.startswith('정지'):
            self.verdict(r.stop_reason == '성공 (자동 판정)', note=r.stop_reason)
        if self.io.name == 'sim' and self.auto and self.auto_left > 0 and not self.busy \
                and self.next_auto_t and time.time() > self.next_auto_t:
            self.next_auto_t = 0.0
            self.start()

    def _sim_check(self):
        """대상 블럭(들)이 상자 안 + 팔이 홈 근처로 0.5초 → 성공."""
        m = self.io.mask()
        ok = m[S.COLOR_NAMES.index(self.target)] if self.target else m.all()
        self.done_ticks = self.done_ticks + 1 if (ok and self.io.env.near_home()) else 0
        if self.done_ticks > 0.5 * S.CTRL_HZ:
            self.stop('성공 (자동 판정)')
        elif self.target and any(m[i] and not self.mask0[i] and c != self.target
                                 for i, c in enumerate(S.COLOR_NAMES)):
            self.stop('다른 블럭을 넣음')


# ───────────────────────── 화면 ─────────────────────────

class App:
    def __init__(self, ses):
        self.s = ses
        self.buttons = []

    def draw(self):
        s = Screen(SW, SH)
        ses, r = self.s, self.s.runner
        real = ses.io.name == 'real'
        s.rect(0, 0, SW, 40, (35, 35, 35))
        s.text('정책 실행 — ' + ('실제 OMX' if real else 'MuJoCo 시뮬'), 14, 20, 16, (255, 255, 255), bold=True,
               anchor='lm')
        s.text(ses.status or (r.msg if r else ''), SW - 14, 20, 13, (200, 230, 255), anchor='rm')
        self.draw_cams(s)
        self.draw_charts(s, 10, 384, 880, SH - 394)
        self.draw_panel(s, 895, 50)
        self.buttons = s.buttons
        return s.finish()

    def draw_cams(self, s):
        tw, th = 430, 322
        view = self.s.io.view()
        r = self.s.runner
        pol = getattr(r, 'policy', None)
        hl = getattr(pol, 'target', None) if getattr(pol, 'highlight', False) else None   # 색 강조 모델
        for k, c in enumerate(('top', 'wrist')):
            x, y = 10 + k * (tw + 10), 50
            img = view.get(c)
            if img is not None and hl:            # 모델이 보는 그대로 (대상 색만 컬러) — 색이 잘 잡히는지 확인용
                img = HL.apply(np.ascontiguousarray(img, np.uint8).copy(), hl)
            if img is None:
                s.rect(x, y, x + tw, y + th, (50, 50, 50))
                s.text('카메라 신호 없음', x + tw / 2, y + th / 2, 15, (255, 140, 140), anchor='mm')
            else:
                s.paste(cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA), x, y)
            s.rect(x, y, x + (150 if hl else 70), y + 20, (30, 30, 30))
            s.text(('상단' if c == 'top' else '손목') + (' · 모델이 보는 영상' if hl else ''),
                   x + (75 if hl else 35), y + 10, 12, (255, 255, 255), anchor='mm')
            if r is not None and r.state == 'running' and k == 0:
                s.rect(x + tw - 190, y + 6, x + tw - 6, y + 34, (220, 40, 40))
                s.text(f'● 정책 실행 {time.time() - self.s.run_t0:4.1f}s', x + tw - 98, y + 20, 14,
                       (255, 255, 255), bold=True, anchor='mm')
            elif r is not None and r.state == 'homing' and k == 0:
                s.rect(x + tw - 190, y + 6, x + tw - 6, y + 34, (230, 130, 0))
                s.text('시작 자세로 이동', x + tw - 98, y + 20, 14, (255, 255, 255), bold=True, anchor='mm')
            elif self.s.judge and k == 0:
                s.rect(x + tw - 230, y + 6, x + tw - 6, y + 34, (40, 90, 200))
                s.text('결과?  y 성공 · f 실패', x + tw - 118, y + 20, 14, (255, 255, 255), bold=True,
                       anchor='mm')

    def draw_charts(self, s, x, y, w, h):
        r = self.s.runner
        cols, rows, gap = 3, 2, 8
        gw, gh = (w - (cols - 1) * gap) // cols, (h - (rows - 1) * gap) // rows
        hist = list(r.hist) if r else []
        fut = r.last_chunk if (r and r.state == 'running' and r.last_chunk is not None) else None
        n_past = P.HISTORY
        n_fut = r.chunk if r else 30
        for j in range(6):
            gx, gy = x + (j % cols) * (gw + gap), y + (j // cols) * (gh + gap)
            s.rect(gx, gy, gx + gw, gy + gh, (255, 255, 255))
            s.rect(gx, gy, gx + gw, gy + gh, (210, 210, 210), fill=False)
            s.text(JOINT_LABELS[j], gx + 6, gy + 4, 12, DARK, bold=True)
            if not hist:
                continue
            q = np.array([hh[0][j] for hh in hist])
            cmd = [(i, hh[1][j]) for i, hh in enumerate(hist) if hh[1] is not None]
            vals = [q]
            if cmd:
                vals.append(np.array([v for _, v in cmd]))
            if fut is not None:
                vals.append(fut[:, j])
            if r.lo is not None:
                lo_lim, hi_lim = r.lo[j], r.hi[j]
            else:
                lo_lim, hi_lim = None, None
            lo = min(v.min() for v in vals)
            hi = max(v.max() for v in vals)
            pad = max(0.1, (hi - lo) * 0.15)
            lo, hi = lo - pad, hi + pad
            px0, px1, py0, py1 = gx + 4, gx + gw - 4, gy + 22, gy + gh - 16
            off = n_past - len(hist)

            def P_(i, v):
                return (int(px0 + (px1 - px0) * (i + off) / (n_past + n_fut)),
                        int(py1 - (py1 - py0) * (v - lo) / (hi - lo)))
            for lim in (lo_lim, hi_lim):          # 안전 범위
                if lim is not None and lo < lim < hi:
                    yy = P_(0, lim)[1]
                    cv2.line(s.img, (px0, yy), (px1, yy), (240, 190, 190), 1)
            run = [i for i, hh in enumerate(hist) if hh[2]]
            if run:
                x0r = P_(run[0], lo)[0]
                cv2.rectangle(s.img, (x0r, py0), (P_(len(hist) - 1, lo)[0], py1), (255, 246, 225), -1)
            cv2.polylines(s.img, [np.array([P_(i, v) for i, v in enumerate(q)], np.int32)], False, DARK, 2,
                          cv2.LINE_AA)
            if len(cmd) > 1:
                cv2.polylines(s.img, [np.array([P_(i, v) for i, v in cmd], np.int32)], False, BLUE, 1, cv2.LINE_AA)
            nx = P_(len(hist) - 1, lo)[0]
            cv2.line(s.img, (nx, py0), (nx, py1), (150, 150, 150), 1)
            if fut is not None:
                pts = [P_(len(hist) - 1 + k, v) for k, v in enumerate(fut[:, j])]
                cv2.polylines(s.img, [np.array(pts, np.int32)], False, ORANGE, 2, cv2.LINE_AA)
            s.text(f'{q[-1]:+.2f}', gx + gw - 6, gy + 4, 12, DARK, anchor='ra')
            if r.clipped[j] and r.state == 'running':
                s.text('범위 제한', gx + gw - 60, gy + 4, 11, RED, anchor='ra')
            s.text('-6s', px0, py1 + 2, 10, GRAY)
            s.text('지금', nx, py1 + 2, 10, GRAY, anchor='ma')
            s.text(f'+{n_fut / 30:.0f}s', px1, py1 + 2, 10, GRAY, anchor='ra')
        s.text('검정 실제 관절 · 파랑 보낸 명령 · 주황 정책이 본 앞으로 · 빨간 선 안전 범위 · 노란 배경 실행 구간',
               x, y + h + 2, 11, GRAY)

    def draw_panel(self, s, x, y):
        ses, r = self.s, self.s.runner
        w = SW - x - 10
        x1 = x + w
        # 모델
        s.text('모델', x, y, 14, DARK, bold=True)
        s.button(x1 - 60, y - 4, x1 - 32, y + 18, '◀', lambda: ses.cycle_model(1), enabled=not ses.busy, size=12)
        s.button(x1 - 28, y - 4, x1, y + 18, '▶', lambda: ses.cycle_model(-1), enabled=not ses.busy, size=12)
        y += 24
        if r is None:
            s.text(f'{MODEL_ROOT} 에 모델 없음 — train_ui.py로 학습', x, y, 12, RED)
            return
        s.text(r.name, x, y, 13, DARK, bold=True)
        y += 20
        ds = '+'.join(os.path.basename(d).replace('block_sort_', '') for d in r.policy.meta.get('datasets', []))
        vl = r.policy.history.get('val_loss', [])
        s.text(f'{ds} · {"블럭 1개" if r.mode == "block" else "블럭 4개"} · step {r.policy.step}'
               + (f' · 검증 {min(vl):.3f}' if vl else ''), x, y, 12, GRAY)
        y += 18
        if ses.io.name == 'real' and not r.real_data:
            s.text('⚠ 시뮬 데이터로만 학습한 모델 — 실제 영상과 달라', x, y, 12, RED, bold=True)
            s.text('   엉뚱하게 움직일 수 있음. 속도 낮게, space 준비', x, y + 16, 12, RED)
            y += 34
        y += 6

        # 연결
        for k, (lab, ok, txt) in enumerate(ses.io.status()):
            xx = x + k * (w // 3)
            cv2.circle(s.img, (xx + 6, y + 8), 5, GREEN if ok else RED, -1, cv2.LINE_AA)
            s.text(f'{lab} {txt}', xx + 16, y + 8, 12, DARK, anchor='lm')
        y += 22
        n_other = ses.io.other_publishers()
        if n_other:
            s.text(f'⚠ 명령 토픽에 다른 발행자 {n_other}개 (리더 launch 끄기)', x, y, 12, RED, bold=True)
            y += 18
        if ses.obs is not None:
            near = r.near_start(ses.obs['qpos'])
            s.text('시작 자세: ' + ('맞음' if near else '멀음 → h'), x, y, 12, GREEN if near else ORANGE)
            s.text(f'추론 {r.infer_ms:.0f} ms', x1, y, 12, GRAY, anchor='ra')
        y += 22

        # 대상 색 (실제: 사람이 고름)
        s.text('대상 색' + ('' if r.needs_target else ' (이 모델은 색 입력 없음 — 기록만)'), x, y, 12,
               DARK if r.needs_target else GRAY)
        y += 18
        cw = (w - 3 * 6) // 4
        can_pick = r.state != 'running' and ses.io.name == 'real'
        for i, c in enumerate(S.COLOR_NAMES):
            bx = x + i * (cw + 6)
            on = ses.target == c
            s.button(bx, y, bx + cw, y + 28, f'{i + 1} {COLOR_KR[c]}' + (' ✓' if on else ''),
                     lambda c=c: ses.set_target(c), color=COLOR_RGB[c] if on else (235, 235, 235),
                     fg=(255, 255, 255) if on else COLOR_RGB[c], enabled=can_pick or on, size=13)
        y += 36
        v = getattr(ses, 'voice', None)                   # 말하기 (v)
        if v is not None:
            col = {'listening': RED, 'thinking': ORANGE, 'error': GRAY, 'loading': GRAY}.get(v.state, (60, 60, 160))
            label = {'listening': '● 듣는 중 (v 끝)', 'thinking': '… 알아듣는 중'}.get(v.state, '말하기 (v)')
            s.button(x, y, x + 150, y + 26, label, v.toggle, color=col, fg=(255, 255, 255),
                     enabled=v.state in ('ready', 'listening'), size=12)
            if v.state == 'listening':
                s.rect(x + 156, y + 8, x + 156 + int(80 * v.level), y + 18, RED)
            y += 30
            s.text(v.msg[:44], x, y - 2, 11, RED if v.state == 'error' else DARK)
            y += 18
        if ses.last_say:                                  # 말로 실행: 마지막 지시
            s.text(f'말: "{ses.last_say[:28]}"' + (' → 시작 자세 후 실행' if ses.pending_run else ''), x, y - 4, 12,
                   BLUE)
            y += 16
        if getattr(r.policy, 'language', False) and r.policy.target:
            s.text(f'모델 문장: {r.policy.task_text()}', x, y - 4, 11, GRAY)
            y += 16

        # 실행 버튼
        idle = r.state == 'idle' and not ses.judge
        bw = (w - 8) // 2
        s.button(x, y, x + bw, y + 40, '▶ 실행 (r)', ses.start, color=(60, 150, 80), fg=(255, 255, 255),
                 enabled=idle and ses.obs is not None, size=15)
        s.button(x + bw + 8, y, x1, y + 40, '■ 정지 (space)', lambda: ses.stop(), color=(210, 60, 50),
                 fg=(255, 255, 255), enabled=r.state != 'idle', size=15)
        y += 48
        s.button(x, y, x1, y + 28, '시작 자세로 (h)', ses.go_start_pose, enabled=idle and ses.obs is not None)
        y += 36
        if ses.io.name == 'real' or ses.judge:
            bw3 = (w - 16) // 3
            s.button(x, y, x + bw3, y + 30, '성공 (y)', lambda: ses.verdict(True), color=(200, 235, 205),
                     enabled=r.state == 'running' or ses.judge)
            s.button(x + bw3 + 8, y, x + 2 * bw3 + 8, y + 30, '실패 (f)', lambda: ses.verdict(False),
                     color=(245, 205, 200), enabled=r.state == 'running' or ses.judge)
            s.button(x + 2 * bw3 + 16, y, x1, y + 30, '판정 안 함 (x)', lambda: ses.verdict(None),
                     enabled=ses.judge, size=12)
            y += 38
        else:
            m = ses.io.mask()
            s.text('상자 안:', x, y + 8, 12, DARK, anchor='lm')
            for i, c in enumerate(S.COLOR_NAMES):
                cx = x + 64 + i * 66
                cv2.rectangle(s.img, (cx, y), (cx + 16, y + 16), COLOR_RGB[c], -1 if m[i] else 2)
                s.text(COLOR_KR[c], cx + 20, y + 8, 12, DARK if m[i] else GRAY, anchor='lm')
            y += 22
            if ses.target:
                s.text(f'이번 대상: {COLOR_KR[ses.target]}  (상자에 넣고 홈 복귀 0.5초 = 자동 성공)', x, y, 12, GRAY)
            y += 18

        # 설정
        s.text('설정', x, y, 14, DARK, bold=True)
        y += 24
        mode, n = EXEC_OPTIONS[ses.exec_i]

        def cyc(attr, opts, d):
            if ses.runner.state == 'running':
                return
            setattr(ses, attr, (getattr(ses, attr) + d) % len(opts))
            ses.apply_settings()
        rows = [('최대 속도', f'{VEL_OPTIONS[ses.vel_i]:g} rad/s', 'vel_i', VEL_OPTIONS),
                ('실행 방식', '시간 앙상블 (매 프레임)' if mode == 'ensemble' else f'덩어리 {n}프레임씩',
                 'exec_i', EXEC_OPTIONS),
                ('제한 시간', f'{ses.limit}초', 'limit_i', LIMIT_OPTIONS),
                ('그리퍼', '보조 (벌림·놓기)' if GRIP_OPTIONS[ses.grip_i] else '모델대로', 'grip_i', GRIP_OPTIONS)]
        for lab, val, attr, opts in rows:
            s.text(lab, x, y + 12, 13, DARK, anchor='lm')
            en = r.state != 'running'
            s.button(x + 90, y, x + 114, y + 24, '◀', lambda a=attr, o=opts: cyc(a, o, -1), enabled=en)
            s.text(val, (x + 118 + x1 - 28) / 2, y + 12, 13, DARK, anchor='mm')
            s.button(x1 - 24, y, x1, y + 24, '▶', lambda a=attr, o=opts: cyc(a, o, 1), enabled=en)
            y += 30

        def tog_rec():
            if not ses.busy:
                ses.record = not ses.record
        s.button(x, y, x + 22, y + 22, '✓' if ses.record else '', tog_rec,
                 color=(200, 225, 255) if ses.record else (255, 255, 255), enabled=not ses.busy)
        s.text('실행 녹화 (rollouts/, 실패 분석용)', x + 30, y + 11, 12, DARK, anchor='lm')
        y += 28
        if ses.io.name == 'sim':
            s.button(x, y, x + 22, y + 22, '✓' if ses.auto else '', ses.toggle_auto,
                     color=(200, 225, 255) if ses.auto else (255, 255, 255))
            s.text(f'자동 반복 평가 (남은 {ses.auto_left}회)', x + 30, y + 11, 12, DARK, anchor='lm')
            y += 28

        # 결과
        y += 4
        s.text('평가 결과 (eval.csv)', x, y, 14, DARK, bold=True)
        y += 22
        for be, lab in (('real', '실제'), ('sim', '시뮬')):
            ok, tot = ses.log.tally(be)
            if tot:
                s.text(f'{lab}: 성공 {ok}/{tot} ({100 * ok / tot:.0f}%)', x, y, 13, DARK)
                y += 20
        for row in ses.log.recent(max(0, (SH - y - 10) // 17)):
            good = row['success'] in ('1', 1)
            s.text(f'{row["time"][5:16]} {"실제" if row["backend"] == "real" else "시뮬"} '
                   f'{"성공" if good else "실패"} {row["sec"]}s {row["exec"]} {row["note"]}'[:52],
                   x, y, 11, GREEN if good else RED)
            y += 17

    def on_mouse(self, ev, mx, my, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            for x0, y0, x1, y1, cb in reversed(self.buttons):
                if x0 <= mx <= x1 and y0 <= my <= y1:
                    cb()
                    break

    def on_key(self, key):
        ses = self.s
        if key == ord(' '):
            ses.stop()
        elif key == ord('r'):
            ses.start()
        elif key == ord('h'):
            ses.go_start_pose()
        elif key == ord('y'):
            ses.verdict(True)
        elif key == ord('f'):
            ses.verdict(False)
        elif key == ord('x'):
            ses.verdict(None)
        elif key in (ord('1'), ord('2'), ord('3'), ord('4')) and ses.io.name == 'real':
            ses.set_target(S.COLOR_NAMES[key - ord('1')])
        elif key == ord('['):
            ses.cycle_model(1)
        elif key == ord(']'):
            ses.cycle_model(-1)
        elif key == ord('v') and getattr(ses, 'voice', None) is not None:
            ses.voice.toggle()


# ───────────────────────── 메인 ─────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', action='store_true', help='실제 로봇 대신 MuJoCo 시뮬')
    ap.add_argument('--top', default='SNAP_U2')
    ap.add_argument('--wrist', default='Innomaker')
    ap.add_argument('--cmd-topic', default='auto', help='auto: 팔로워가 /follower/joint_trajectory를 받으면 그쪽')
    ap.add_argument('--follower-topic', default='/joint_states')
    ap.add_argument('--max-vel', type=float, default=1.0, help='명령 최대 속도 rad/s')
    ap.add_argument('--max-acc', type=float, default=6.0, help='팔 관절 가속도 제한 rad/s² (0이면 끔, 출발·정지 부드럽게)')
    ap.add_argument('--limit', type=float, default=None, help='제한 시간 s (기본: 블럭 1개 20, 4개 60)')
    ap.add_argument('--record', action='store_true', help='실행 녹화 켜고 시작')
    ap.add_argument('--start', choices=('home', 'data'), default='data',
                    help='시작 자세: data=시연 첫 프레임 평균, home=홈 자세(팔), 그리퍼는 시연 값')
    ap.add_argument('--model', default='', help='처음 불러올 모델 (이름 일부, 예: @20000)')
    ap.add_argument('--seed', type=int, default=100000, help='시뮬 배치 seed (학습 seed와 겹치지 않게)')
    ap.add_argument('--auto-n', type=int, default=20, help='시뮬 자동 반복 횟수')
    ap.add_argument('--exec', choices=EXEC_NAMES, default='ensemble',
                    help='처음 실행 방식 (SmolVLA는 chunk30 권장, 추론 약 0.46초)')
    ap.add_argument('--no-grip-open', action='store_true',
                    help='그리퍼 보조 끔 (기본: 실제 로봇은 벌린 채 출발 → 모델이 닫을 때 잡기 → 대상 색 상자 자세 근처에서 확실히 벌림, '
                         'config/release_poses_lab.json, ISSUES #16)')
    ap.add_argument('--no-voice', action='store_true', help='말하기(v, 마이크 음성 인식) 끔')
    ap.add_argument('--mic', default='default', help='녹음 장치 (arecord -L), 예: plughw:1,7')
    ap.add_argument('--stt-model', default='small', help='faster-whisper 모델 (tiny·base·small·medium)')
    ap.add_argument('--headless-test', type=int, default=0, help=argparse.SUPPRESS)
    args = ap.parse_args()

    io = SimIO(args) if args.sim else RealIO(args)
    ses = Session(io, args)
    app = App(ses)
    ses.voice = None
    if not args.no_voice and not args.headless_test:
        try:
            from omx_block_sort.voice import Voice
            ses.voice = Voice(ses.say, model=args.stt_model, mic=args.mic)
        except Exception as e:  # noqa: BLE001
            print(f'[말하기] 쓸 수 없음: {e}', flush=True)
    if args.headless_test:
        return headless_test(ses, app, args.headless_test)
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WIN, app.on_mouse)

    stop_ev = threading.Event()

    def read_terminal():          # 말로 실행: 터미널에 한 줄 입력 (한글 입력은 터미널에서 됨)
        print('[말로 실행] 이 터미널에 지시를 입력하고 Enter (예: 빨간 블럭 넣어줘 / 멈춰)', flush=True)
        for line in sys.stdin:
            if line.strip():
                ses.say(line)
    if sys.stdin and sys.stdin.isatty():
        threading.Thread(target=read_terminal, daemon=True).start()
    if not args.sim:              # 실제: 제어는 별도 스레드에서 30 Hz (화면 그리기가 늦어도 제어 주기 유지)
        def control():
            nxt = time.time()
            while not stop_ev.is_set():
                ses.tick()
                nxt += 1 / S.CTRL_HZ
                time.sleep(max(0.0, nxt - time.time()))
                if nxt < time.time() - 0.1:
                    nxt = time.time()
        th = threading.Thread(target=control, daemon=True)
        th.start()
    try:
        nxt, k = time.time(), 0
        while True:
            if args.sim:          # 시뮬: 같은 스레드에서 물리 + 제어 (MuJoCo 렌더러는 만든 스레드에서만)
                ses.tick()
                io.step()
            if not args.sim or k % 2 == 0:
                cv2.imshow(WIN, cv2.cvtColor(app.draw(), cv2.COLOR_RGB2BGR))
            k += 1
            nxt += 1 / S.CTRL_HZ
            key = cv2.waitKey(max(1, int((nxt - time.time()) * 1000))) & 0xFF
            if nxt < time.time() - 0.1:
                nxt = time.time()
            if key == ord('q') or window_closed(WIN):
                break
            if key != 255:
                app.on_key(key)
    finally:
        if ses.runner is not None:
            ses.runner.stop('종료')         # 더 보내지 않음 → 팔로워는 마지막 명령 자세 유지
        stop_ev.set()
        if ses.voice is not None:
            ses.voice.close()
        if not args.sim:
            th.join(timeout=1)
        io.close()
        cv2.destroyAllWindows()


def headless_test(ses, app, n_runs):
    """창 없이 시뮬 자동 평가 n회 (시험용). 스크린샷을 남긴다."""
    shots = os.environ.get('SHOT_DIR', '/tmp')
    ses.auto, ses.auto_left = True, n_runs - 1
    ses.tick()
    ses.start()
    t, k = time.time(), 0
    while (ses.busy or ses.auto_left > 0 or ses.next_auto_t) and time.time() - t < 60 * n_runs:
        ses.tick()
        ses.io.step()
        if ses.next_auto_t:                     # 창 없이: 대기 시간 건너뜀
            ses.next_auto_t = time.time() - 1
        k += 1
        if k in (60, 200):
            cv2.imwrite(os.path.join(shots, f'policy_run_{k}.png'), cv2.cvtColor(app.draw(), cv2.COLOR_RGB2BGR))
    cv2.imwrite(os.path.join(shots, 'policy_run_end.png'), cv2.cvtColor(app.draw(), cv2.COLOR_RGB2BGR))
    print(ses.status, ses.log.tally('sim'))


if __name__ == '__main__':
    main()
