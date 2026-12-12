#!/usr/bin/env python3
"""실제 로봇 보기 + 녹화: 상단·손목 USB 카메라 영상 + 리더/팔로워 관절값 → HDF5.

준비:
  터미널 1 (리더):   ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py port_name:=<리더 포트>
  터미널 2 (팔로워): ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py port_name:=<팔로워 포트>
    → 팔로워의 arm_controller가 /leader/joint_trajectory를 직접 받아 리더를 따라간다
실행:
  source /opt/ros/jazzy/setup.bash
  ~/omx_color_sort_ws/.venv/bin/python scripts/real_view.py [--mode block]

녹화 (시뮬 teleop과 같은 HDF5 형식, sim=False, 이미지 320x240, 깊이 없음):
  observations/qpos, qvel = 팔로워 /joint_states, action = 리더 명령, images/top, wrist, timestamp
  → ~/omx_color_sort_ws/datasets/block_sort_real
키: r 녹화 시작(3초 카운트다운) / 한 번 더 → 성공으로 저장
    f 실패로 저장   d 버리기   m 블럭 4개 ↔ 1개 모드   1–4 대상 색(빨·노·파·초)
    s 스냅샷   q 종료 (녹화 중이면 버림)
배치 모드 (--layout-mode, 색 지정 모델용 데이터 — docs/ISSUES.md #2):
  같은 블럭 배치에서 4색을 무작위 순서로 하나씩 지시. 성공 저장 후 그 블럭을 원래 자리로 되돌리고 다음 색.
  4색이 끝나면 "새 배치" 안내. 에피소드 attrs에 layout_id(배치 번호) 저장.
카메라는 /dev/v4l/by-id 이름으로 찾는다 (USB 꽂는 순서가 바뀌어도 같은 카메라).
"""
import argparse
import glob
import os
import random
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.dataset import Recorder, episode_paths  # noqa: E402
from omx_block_sort import team_report  # noqa: E402
from omx_block_sort.ui import Canvas, window_closed  # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
COLOR_KR = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}
COLOR_RGB = {'red': (215, 45, 45), 'yellow': (230, 185, 0), 'blue': (40, 90, 220), 'green': (35, 150, 65)}
WIN = 'Block Sort - Real Robot'
W, H = 640, 480
PANEL_H = 290
SPEEDS = [0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 3.0]   # 팔로워가 리더를 따라가는 최대 속도 (rad/s)
GRIP_SPEED_X = 3.0                              # 그리퍼는 빨리 쥐어야 해서 몇 배 더 빠르게
STALE_SEC = 0.5        # 관절 신호 끊김 판단
CAM_STALE_SEC = 0.2    # 카메라 프레임이 이보다 오래되면 '지연 프레임'으로 셈
# 접힌 자세(시작·끝): block_sort_real_v3 시연 끝 프레임 평균 근처 (joint1–5, rad). 실측값 기준, 공식 값 아님.
REST_Q = np.array([0.05, -1.85, 1.56, 1.62, 0.0])


def find_cam(pattern):
    """by-id 이름 일부로 video-index0 장치 경로를 찾는다. 숫자면 /dev/videoN."""
    if pattern.isdigit():
        return f'/dev/video{pattern}'
    hits = sorted(glob.glob(f'/dev/v4l/by-id/*{pattern}*-video-index0'))
    return hits[0] if hits else None


class Camera:
    """백그라운드 스레드에서 계속 읽어 최신 프레임만 보관 (버퍼 지연 방지, BUFFERSIZE=1은 15fps로 떨어져서 안 씀).
    MJPG 30fps 요청 + 자동 노출이 프레임률을 낮추지 않게 설정 (어두우면 12fps까지 떨어지는 카메라 있음)."""

    def __init__(self, path, fps=30):
        self.path, self.frame, self.stamp, self.fps = path, None, 0.0, 0.0
        self.lock = threading.Lock()
        self.cap = None
        if path:
            subprocess.run(['v4l2-ctl', '-d', os.path.realpath(path),
                            '--set-ctrl=exposure_dynamic_framerate=0'], capture_output=True)
            self.cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
            if self.cap.isOpened():
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
                self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        n, t0 = 0, time.time()
        while self.running and self.cap is not None and self.cap.isOpened():
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            n += 1
            now = time.time()
            if now - t0 >= 1.0:
                self.fps, n, t0 = n / (now - t0), 0, now
            with self.lock:
                self.frame, self.stamp = cv2.cvtColor(f, cv2.COLOR_BGR2RGB), now

    def latest(self):
        with self.lock:
            return self.frame, self.stamp

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)    # 읽는 중에 release하면 프로세스가 abort됨
        if self.cap is not None:
            self.cap.release()


class RobotListener(Node):
    """리더·팔로워 관절값 + 중계: 리더 명령을 속도 제한해서 팔로워 명령 토픽으로 보냄 (리더 메시지마다, 약 100 Hz).
    중계는 팔로워를 launch/follower.launch.py로 띄웠을 때(명령 토픽 /follower/joint_trajectory)만 의미가 있음."""

    def __init__(self, leader_topic, follower_topic, relay_topic=None, max_vel=1.0):
        super().__init__('block_sort_real_view')
        self.lock = threading.Lock()
        self.leader, self.leader_t = None, 0.0
        self.follower, self.follower_vel, self.follower_t = None, None, 0.0
        self.relay_topic, self.max_vel, self.follow = relay_topic, max_vel, True
        self.cmd, self.cmd_t = None, 0.0          # 마지막으로 팔로워에 보낸 명령
        self.pub = self.create_publisher(JointTrajectory, relay_topic, 10) if relay_topic else None
        self.create_subscription(JointTrajectory, leader_topic, self._on_leader, 10)
        self.create_subscription(JointState, follower_topic, self._on_follower, qos_profile_sensor_data)

    def relay_connected(self):
        """팔로워가 중계 토픽을 구독 중인지 (follower.launch.py로 띄웠는지)."""
        return self.pub is not None and self.count_subscribers(self.relay_topic) > 0

    def set_follow(self, on):
        with self.lock:
            self.follow, self.cmd = on, None      # 다시 켜면 팔로워 현재 자세부터 천천히

    def _on_leader(self, msg):
        if not msg.points:
            return
        m = dict(zip(msg.joint_names, msg.points[-1].positions))
        if not all(j in m for j in JOINTS):
            return
        now = time.time()
        with self.lock:
            self.leader, self.leader_t = np.array([m[j] for j in JOINTS]), now
            if self.pub is None or not self.follow or self.follower is None or now - self.follower_t > STALE_SEC:
                self.cmd = None
                return
            if self.cmd is None:
                self.cmd, self.cmd_t = self.follower.copy(), now
            dt = min(now - self.cmd_t, 0.05)
            step = np.full(len(JOINTS), self.max_vel * dt)
            step[-1] *= GRIP_SPEED_X
            self.cmd = self.cmd + np.clip(self.leader - self.cmd, -step, step)
            self.cmd_t = now
            cmd = self.cmd.copy()
        out = JointTrajectory()
        out.joint_names = list(JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in cmd]
        out.points = [pt]
        self.pub.publish(out)

    def sent(self):
        with self.lock:
            return None if self.cmd is None else self.cmd.copy()

    def _on_follower(self, msg):
        m = dict(zip(msg.name, msg.position))
        if not all(j in m for j in JOINTS):
            return
        v = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        with self.lock:
            self.follower = np.array([m[j] for j in JOINTS])
            self.follower_vel = np.array([v.get(j, 0.0) for j in JOINTS])
            self.follower_t = time.time()

    def snapshot(self):
        with self.lock:
            return self.leader, self.leader_t, self.follower, self.follower_vel, self.follower_t


def target_badge(img, color, rec, note=''):
    """상단 화면 왼쪽 아래: 이번에 넣을 블럭 색 (블럭 1개 모드). note: 배치 모드 진행 (예: '배치 3 · 2/4')."""
    c = Canvas(img)
    col = COLOR_RGB[color]
    if note:
        c.rect(10, H - 90, 250, H - 62, fill=(30, 30, 30), radius=6)
        c.text(note, 130, H - 76, 16, (255, 255, 255), bold=True, anchor='mm')
    c.rect(10, H - 58, 250, H - 10, fill=col, radius=8)
    fg = (30, 30, 30) if color == 'yellow' else (255, 255, 255)
    c.text(f'대상: {COLOR_KR[color]} 블럭', 130, H - 34, 22, fg, bold=True, anchor='mm')
    return c.array()


def color_counts(episodes):
    """블럭 1개 모드 에피소드를 대상 색별로: {색: (성공, 실패)}."""
    out = {c: [0, 0] for c in S.COLOR_NAMES}
    for e in episodes:
        if e['mode'] == 'block' and e['target'] in out:
            out[e['target']][0 if e['ok'] else 1] += 1
    return out


def tile(cam, frame, stamp, title):
    if frame is None:
        img = np.full((H, W, 3), 40, np.uint8)
        c = Canvas(img)
        c.text(f'카메라 없음: {cam.path}', W // 2, H // 2, 16, (255, 120, 120), anchor='mm')
        img = c.array()
    else:
        img = frame if frame.shape[:2] == (H, W) else cv2.resize(frame, (W, H))
    c = Canvas(img.copy())
    c.rect(0, 0, W, 22, fill=(30, 30, 30))
    c.text(title, 6, 11, 13, (255, 255, 255), anchor='lm')
    sub = f'{cam.fps:4.1f} fps' if frame is not None and time.time() - stamp < 1.0 else '신호 없음'
    c.text(sub, W - 6, 11, 12, (180, 220, 255), anchor='rm')
    return c.array()


def panel(robot, rec, target, stats, buttons, relay):
    """buttons: 마우스 영역 [(x0, y0, x1, y1, 이름)] — 화면 좌표(패널은 카메라 아래 y=H부터)를 채워 넣음."""
    leader, lt, follower, _, ft = robot
    now = time.time()
    c = Canvas(np.full((PANEL_H, 2 * W, 3), 245, np.uint8))
    l_ok = leader is not None and now - lt < STALE_SEC
    f_ok = follower is not None and now - ft < STALE_SEC
    c.text('리더', 12, 14, 14, (20, 120, 40) if l_ok else (200, 40, 40), bold=True, anchor='lm')
    c.text('연결됨' if l_ok else '신호 없음', 52, 14, 13, (60, 60, 60), anchor='lm')
    c.text('팔로워', 160, 14, 14, (20, 120, 40) if f_ok else (200, 40, 40), bold=True, anchor='lm')
    c.text('연결됨' if f_ok else '신호 없음', 214, 14, 13, (60, 60, 60), anchor='lm')
    c.text(f'화면 {stats["loop_fps"]:4.1f} Hz', 320, 14, 13, (90, 90, 90), anchor='lm')
    if relay['connected']:
        c.text('중계: 리더 → 속도 제한 → 팔로워' if relay['follow'] else '팔로워 따라가기 꺼짐 (제자리)',
               440, 14, 13, (20, 120, 40) if relay['follow'] else (200, 120, 0), anchor='lm')
    else:
        c.text('팔로워가 리더를 직접 따라감 (속도 조절 불가 — launch/follower.launch.py로 띄우면 가능)',
               440, 14, 12, (200, 120, 0), anchor='lm')

    # 오른쪽 위: 녹화 상태
    unit = '블럭 1개' if rec.mode == 'block' else '블럭 4개'
    head = f'[{unit}' + (f' · 대상 {COLOR_KR[target]}]' if rec.mode == 'block' else ']')
    head += f'   데이터셋 {len(rec.episodes)}개 ({rec.total_sec() / 60:.1f}분)'
    c.text(head, 2 * W - 12, 14, 13, (40, 40, 40), bold=True, anchor='rm')
    if rec.recording:
        sec = rec.n_frames / S.CTRL_HZ
        c.rect(2 * W - 250, 30, 2 * W - 12, 58, fill=(220, 40, 40), radius=6)
        c.text(f'● REC {sec:5.1f}s   지연 {stats["stale"]}', 2 * W - 131, 44, 15, (255, 255, 255),
               bold=True, anchor='mm')
    elif rec.state == 'countdown':
        c.rect(2 * W - 250, 30, 2 * W - 12, 58, fill=(230, 130, 0), radius=6)
        c.text(f'시작 {rec.countdown_left()}…', 2 * W - 131, 44, 15, (255, 255, 255), bold=True, anchor='mm')
    if rec.msg:
        c.text(rec.msg, 2 * W - 12, 72, 13, (40, 40, 140), anchor='rm')

    # 오른쪽: 대상 색 버튼 (블럭 1개 모드) + 색별 녹화 개수 + 모드 전환
    buttons.clear()
    counts = color_counts(rec.episodes)
    bw, bh, gap = 92, 52, 6
    bx0, by0 = 2 * W - 12 - 4 * bw - 3 * gap, 92
    idle = rec.state == 'idle'
    for i, col in enumerate(S.COLOR_NAMES):
        x = bx0 + i * (bw + gap)
        on = rec.mode == 'block' and col == target
        rgb = COLOR_RGB[col]
        if on:
            c.rect(x - 3, by0 - 3, x + bw + 3, by0 + bh + 3, fill=(30, 30, 30), radius=8)
            c.rect(x, by0, x + bw, by0 + bh, fill=rgb, radius=6)
            fg = (30, 30, 30) if col == 'yellow' else (255, 255, 255)
        else:
            c.rect(x, by0, x + bw, by0 + bh, fill=(255, 255, 255), outline=rgb, width=3, radius=6)
            fg = rgb if rec.mode == 'block' else (170, 170, 170)
        ok, bad = counts[col]
        c.text(f'{i + 1} {COLOR_KR[col]}', x + bw / 2, by0 + 16, 15, fg, bold=True, anchor='mm')
        c.text(f'성공 {ok}' + (f' · 실패 {bad}' if bad else ''), x + bw / 2, by0 + 38, 12, fg, anchor='mm')
        if idle:
            buttons.append((x, H + by0, x + bw, H + by0 + bh, ('target', i)))
    mx0 = bx0
    c.rect(mx0, 154, 2 * W - 12, 180, fill=(225, 225, 225) if idle else (238, 238, 238), outline=(190, 190, 190))
    c.text('단위: ' + ('블럭 1개 (색별)' if rec.mode == 'block' else '블럭 4개 전부') + '  ↔ 바꾸기 (m)',
           (mx0 + 2 * W - 12) / 2, 167, 13, (40, 40, 40) if idle else (170, 170, 170), anchor='mm')
    if idle:
        buttons.append((mx0, H + 154, 2 * W - 12, H + 180, ('mode', 0)))
    if rec.mode == 'block':
        c.text('색 버튼/1–4로 대상 선택 · 성공 저장하면 다음 색(빨→노→파→초)', 2 * W - 12, 194, 12,
               (100, 100, 100), anchor='rm')

    x0, colw, y0, rowh = 12, 118, 96, 26
    c.text('관절 (rad)', x0, y0, 13, (90, 90, 90), anchor='lm')
    for i, name in enumerate(('리더 명령', '팔로워 실제', '차이')):
        c.text(name, x0, y0 + rowh * (i + 1), 13, (40, 40, 40), bold=True, anchor='lm')
    for k, j in enumerate(JOINTS):
        x = x0 + 110 + k * colw
        c.text('gripper' if j.startswith('gripper') else j, x, y0, 13, (90, 90, 90), anchor='lm')
        if leader is not None:
            c.text(f'{leader[k]:+.3f}', x, y0 + rowh, 14, (30, 30, 30), anchor='lm')
        if follower is not None:
            c.text(f'{follower[k]:+.3f}', x, y0 + 2 * rowh, 14, (30, 30, 30), anchor='lm')
        if leader is not None and follower is not None:
            e = leader[k] - follower[k]
            col = (200, 40, 40) if abs(e) > 0.2 else (200, 130, 0) if abs(e) > 0.05 else (20, 120, 40)
            c.text(f'{e:+.3f}', x, y0 + 3 * rowh, 14, col, bold=True, anchor='lm')

    # 녹화 버튼 (키와 같음)
    def btn(x0_, x1_, label, act, fill, fg=(255, 255, 255), on=True):
        y0_, y1_ = 206, 250
        if not on:
            fill, fg = (232, 232, 232), (170, 170, 170)
        c.rect(x0_, y0_, x1_, y1_, fill=fill, outline=(170, 170, 170), radius=6)
        c.text(label, (x0_ + x1_) / 2, (y0_ + y1_) / 2, 15, fg, bold=True, anchor='mm')
        if on:
            buttons.append((x0_, H + y0_, x1_, H + y1_, act))
    linked = stats.get('linked', False)
    if rec.state == 'idle':
        btn(12, 200, '● 녹화 시작 (r)', ('key', ord('r')), (210, 50, 50), on=linked)
    elif rec.state == 'countdown':
        btn(12, 200, '취소 (d)', ('key', ord('d')), (230, 130, 0))
    else:
        btn(12, 200, '■ 성공 저장 (r)', ('key', ord('r')), (40, 140, 70))
    rec_on = rec.state == 'recording'
    btn(208, 340, '실패 저장 (f)', ('key', ord('f')), (200, 110, 60), on=rec_on)
    btn(348, 470, '버리기 (d)', ('key', ord('d')), (150, 150, 150), on=rec.state != 'idle')
    if not linked and rec.state == 'idle':
        c.text('리더·팔로워·카메라가 모두 연결돼야 녹화 가능', 480, 228, 12, (200, 40, 40), anchor='lm')

    # 속도 · 따라가기 (중계 모드에서만)
    sx = 882
    if relay['connected']:
        c.text('팔로워 속도', sx, 228, 13, (40, 40, 40), bold=True, anchor='lm')
        for x0_, x1_, lab, d in ((sx + 82, sx + 110, '◀', -1), (sx + 200, sx + 228, '▶', 1)):
            c.rect(x0_, 214, x1_, 242, fill=(225, 225, 225), outline=(170, 170, 170))
            c.text(lab, (x0_ + x1_) / 2, 228, 13, (40, 40, 40), anchor='mm')
            buttons.append((x0_, H + 214, x1_, H + 242, ('speed', d)))
        c.text(f'{relay["max_vel"]:g} rad/s', sx + 155, 228, 14, (40, 40, 40), bold=True, anchor='mm')
        fx0, fx1 = sx + 236, 2 * W - 12
        on = relay['follow']
        c.rect(fx0, 214, fx1, 242, fill=(200, 235, 205) if on else (250, 215, 180), outline=(170, 170, 170), radius=4)
        c.text('따라가기 켬 (p)' if on else '따라가기 꺼짐 (p)', (fx0 + fx1) / 2, 228, 13, (40, 40, 40), anchor='mm')
        buttons.append((fx0, H + 214, fx1, H + 242, ('key', ord('p'))))

    c.text('r 녹화 시작 / 성공 저장   f 실패 저장   d 버리기   m 4개↔1개   1–4 대상 색   p 따라가기 켬/끔   '
           's 스냅샷   q 종료', x0, PANEL_H - 16, 13, (80, 80, 80), anchor='lm')
    return c.array()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--top', default='SNAP_U2', help='상단 카메라 by-id 이름 일부 또는 video 번호')
    ap.add_argument('--wrist', default='Innomaker', help='손목 카메라 by-id 이름 일부 또는 video 번호')
    ap.add_argument('--leader-topic', default='/leader/joint_trajectory')
    ap.add_argument('--follower-topic', default='/joint_states')
    ap.add_argument('--relay-topic', default='/follower/joint_trajectory',
                    help='팔로워 명령 토픽 (launch/follower.launch.py). 팔로워가 구독할 때만 중계')
    ap.add_argument('--max-vel', type=float, default=1.0, help='팔로워 속도 제한 rad/s (중계 모드)')
    ap.add_argument('--mode', choices=('full', 'block'), default='block', help='녹화 단위: 블럭 1개(색별, 기본) / 4개')
    ap.add_argument('--rec-size', default='320x240', help='저장 이미지 크기 (시뮬 데이터와 같게 320x240)')
    ap.add_argument('--out', default=os.path.join(WS, 'datasets', 'block_sort_real'))
    ap.add_argument('--random-target', action=argparse.BooleanOptionalAction, default=True,
                    help='블럭 1개 모드 대상 색: 4색을 섞은 묶음에서 하나씩 (성공 저장마다 다음 색, 실패면 같은 색)')
    ap.add_argument('--layout-mode', action='store_true',
                    help='배치 모드: 같은 배치에서 4색을 하나씩 (성공하면 블럭을 원래 자리로 되돌리고 다음 색), 4색 끝나면 새 배치')
    ap.add_argument('--rest-tol', type=float, default=0.35,
                    help='녹화 시작 조건: 팔로워가 접힌 자세(REST_Q)에서 이 값(rad) 안일 때만. 0이면 검사 안 함')
    ap.add_argument('--excel', action=argparse.BooleanOptionalAction, default=True,
                    help='저장할 때마다 팀 모니터 양식 Excel 보고서 생성 (report/<데이터셋>/<에피소드>/report.xlsx)')
    ap.add_argument('--snap-dir', default=os.path.join(WS, 'snapshots'))
    args = ap.parse_args()
    rw, rh = (int(v) for v in args.rec_size.split('x'))

    cams = {'top': Camera(find_cam(args.top)), 'wrist': Camera(find_cam(args.wrist))}
    for k, cam in cams.items():
        print(f'[real_view] {k}: {cam.path}', flush=True)

    rclpy.init()
    listener = RobotListener(args.leader_topic, args.follower_topic, args.relay_topic, args.max_vel)
    motor = None
    if args.excel and team_report.available():
        from control_msgs.msg import DynamicJointState
        motor = team_report.MotorLog()
        listener.create_subscription(DynamicJointState, '/dynamic_joint_states', motor.on_msg, 10)
    elif args.excel:
        print(f'[real_view] 팀 보고서 코드 없음 ({team_report.TEAM_DIR}) — 보고서 안 만듦', flush=True)
    threading.Thread(target=rclpy.spin, args=(listener,), daemon=True).start()

    rec = Recorder(args.out, source='leader_teleop_real')
    rec.mode, rec.auto_save, rec.auto_new_layout = args.mode, False, False
    rec.use_countdown = False      # r 누르면 바로 녹화 (접힌 자세에서 출발하는 장면부터 저장)
    bag = []

    def next_color():
        if not bag:
            bag.extend(random.sample(range(len(S.COLOR_NAMES)), len(S.COLOR_NAMES)))
        return bag.pop()
    state = {'target': next_color() if args.random_target else 0}
    # 배치 모드: 이번 배치에서 성공한 색, 배치 번호 (이어서 녹화하면 저장된 것 다음 번호부터)
    layout = {'id': 0, 'done': []}
    if args.layout_mode:
        import h5py
        ids = []
        for p in episode_paths(args.out):
            with h5py.File(p, 'r') as f:
                ids.append(int(f.attrs.get('layout_id', -1)))
        layout['id'] = max(ids, default=-1) + 1
        state['target'] = random.randrange(len(S.COLOR_NAMES))
        print(f'[real_view] 배치 모드: 배치 {layout["id"]}부터 (같은 배치에서 4색, 매번 블럭을 원래 자리로)', flush=True)

    def layout_note():
        return f'배치 {layout["id"]} · {len(layout["done"]) + 1}/4색' if args.layout_mode else ''
    stats = {'loop_fps': 0.0, 'stale': 0}
    relay = {'connected': False, 'checked': 0.0, 'follow': True, 'max_vel': args.max_vel}

    def begin_meta():
        stats['stale'] = 0
        tgt = S.COLOR_NAMES[state['target']] if rec.mode == 'block' else None
        meta = {'sim': False, 'target_color': tgt, 'image_size': (rw, rh),
                'camera_devices': [os.path.basename(c.path or '') for c in cams.values()]}
        if args.layout_mode:
            meta['layout_id'] = layout['id']
        return meta
    rec.begin_hook = begin_meta

    report_jobs = []   # Excel 보고서 자식 프로세스 (끝난 것은 저장 때마다 정리)

    def save(success):
        if rec.state == 'countdown':
            rec.discard()
            return
        if not rec.recording:
            return
        if rec.n_frames < rec.min_sec * S.CTRL_HZ:
            rec.discard()
            rec.msg = f'{rec.min_sec:g}초 미만 녹화는 저장하지 않음 (버림)'
            return
        mask = np.zeros(len(S.COLOR_NAMES), bool)
        if rec.mode == 'block':
            mask[S.COLOR_NAMES.index(rec.meta['target_color'])] = success
        else:
            mask[:] = success
        rec.meta['stale_frames'] = stats['stale']
        ts = rec.buf.get('t') if (rec.recording and rec.buf) else None
        t0, t1 = (ts[0], ts[-1]) if ts else (None, None)
        saved = rec.save(-1, mask)
        if saved and motor is not None and t0 is not None:
            # 팀 모니터와 같은 Excel 보고서 → report/<데이터셋>/<에피소드>/report.xlsx
            # 별도 프로세스(nice 15): 스레드로 돌리면 다음 녹화 루프가 밀려 프레임이 빠짐
            path = episode_paths(rec.out)[-1]
            mev = motor.between(int(t0 * 1e9), int(t1 * 1e9) + 50_000_000)
            report_jobs.append(team_report.build_async(path, mev, t0))
            report_jobs[:] = [p for p in report_jobs if p.poll() is None]
        if saved and rec.mode == 'block' and success and args.layout_mode:
            layout['done'].append(S.COLOR_NAMES[state['target']])
            left = [i for i, c in enumerate(S.COLOR_NAMES) if c not in layout['done']]
            if not left:                                   # 4색 끝 → 새 배치
                layout['id'] += 1
                layout['done'] = []
                left = list(range(len(S.COLOR_NAMES)))
                rec.msg += f'  · 배치 끝! 블럭 4개를 새 자리에 놓으세요 (배치 {layout["id"]})'
            else:
                rec.msg += '  · 블럭을 원래 자리로 되돌리세요'
            state['target'] = random.choice(left)
            rec.msg += f'  · 다음 대상: {COLOR_KR[S.COLOR_NAMES[state["target"]]]}'
        elif saved and rec.mode == 'block' and success:   # 다음 색으로
            state['target'] = next_color() if args.random_target else (state['target'] + 1) % len(S.COLOR_NAMES)
            rec.msg += f'  · 다음 대상: {COLOR_KR[S.COLOR_NAMES[state["target"]]]}'

    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    buttons = []
    clicks = []

    def on_mouse(ev, mx, my, flags, _):
        if ev == cv2.EVENT_LBUTTONDOWN:
            for x0, y0, x1, y1, act in buttons:
                if x0 <= mx <= x1 and y0 <= my <= y1:
                    clicks.append(act)
                    break
    cv2.setMouseCallback(WIN, on_mouse)
    period = 1.0 / S.CTRL_HZ
    next_t = time.time()
    n_loop, t_fps = 0, time.time()
    try:
        while True:
            robot = listener.snapshot()
            leader, lt, follower, fvel, ft = robot
            now = time.time()
            frames = {k: cam.latest() for k, cam in cams.items()}

            # 녹화: 관절·카메라가 모두 있을 때만 프레임 기록
            linked = (leader is not None and follower is not None
                      and now - lt < STALE_SEC and now - ft < STALE_SEC
                      and all(f is not None for f, _ in frames.values()))
            stats['linked'] = linked
            if now - relay['checked'] > 1.0:          # 팔로워가 중계 토픽을 받는지 (1초마다 확인)
                relay['connected'], relay['checked'] = listener.relay_connected(), now
            relay['follow'], relay['max_vel'] = listener.follow, listener.max_vel
            if rec.state != 'idle':
                if linked:
                    if any(now - st > CAM_STALE_SEC for _, st in frames.values()) and rec.recording:
                        stats['stale'] += 1
                    obs = {'qpos': follower.astype(np.float32), 'qvel': fvel.astype(np.float32),
                           'images': {k: cv2.resize(f, (rw, rh), interpolation=cv2.INTER_AREA)
                                      for k, (f, _) in frames.items()},
                           'stamp': now}
                    # action = 이번 프레임에 팔로워에 보낸 명령 (중계 모드면 속도 제한된 값, 아니면 리더 명령)
                    sent = listener.sent() if relay['connected'] else None
                    rec.tick(obs, sent if sent is not None else leader)
                elif rec.recording:
                    rec.msg = '리더/팔로워/카메라 신호 없음 — 이 동안은 기록하지 않음'

            top = tile(cams['top'], *frames['top'], '상단 카메라 (실제)')
            if rec.mode == 'block':
                top = target_badge(top, S.COLOR_NAMES[state['target']], rec, layout_note())
            wrist = tile(cams['wrist'], *frames['wrist'], '손목 카메라 (실제)')
            screen = np.vstack([np.hstack([top, wrist]),
                                panel(robot, rec, S.COLOR_NAMES[state['target']], stats, buttons, relay)])
            cv2.imshow(WIN, cv2.cvtColor(screen, cv2.COLOR_RGB2BGR))

            # 30 Hz 유지: 남은 시간만큼 키 입력 대기
            next_t += period
            wait_ms = max(1, int((next_t - time.time()) * 1000))
            if next_t < time.time() - period:      # 크게 밀렸으면 다시 맞춤
                next_t = time.time()
            key = cv2.waitKey(wait_ms) & 0xFF

            n_loop += 1
            if time.time() - t_fps >= 1.0:
                stats['loop_fps'], n_loop, t_fps = n_loop / (time.time() - t_fps), 0, time.time()

            while clicks:                     # 마우스 버튼 = 같은 동작의 키
                act, i = clicks.pop(0)
                if act == 'target':
                    if rec.mode != 'block':
                        rec.mode = 'block'
                    key = ord('1') + i
                elif act == 'mode':
                    key = ord('m')
                elif act == 'key':
                    key = i
                elif act == 'speed':
                    k = min(range(len(SPEEDS)), key=lambda j: abs(SPEEDS[j] - listener.max_vel))
                    listener.max_vel = SPEEDS[int(np.clip(k + i, 0, len(SPEEDS) - 1))]
                    rec.msg = f'팔로워 속도 {listener.max_vel:g} rad/s'
            if key == ord('q') or window_closed(WIN):
                break
            elif key == ord('r'):
                if rec.state == 'idle':
                    far = float(np.abs(follower[:5] - REST_Q).max()) if follower is not None else 9.0
                    if linked and args.rest_tol > 0 and far > args.rest_tol:
                        rec.msg = f'접힌 자세에서 멀음 ({far:.2f} rad) — 팔을 접힌 자세로 두고 다시 r'
                    elif linked:
                        rec.start()
                    else:
                        rec.msg = '리더·팔로워·카메라가 모두 연결돼야 녹화할 수 있음'
                else:
                    save(True)
            elif key == ord('f'):
                save(False)
            elif key == ord('d'):
                rec.discard()
            elif key == ord('m') and rec.state == 'idle':
                rec.mode = 'block' if rec.mode == 'full' else 'full'
                rec.msg = f'모드: {"블럭 1개" if rec.mode == "block" else "블럭 4개"}'
            elif key in (ord('1'), ord('2'), ord('3'), ord('4')) and rec.state == 'idle':
                state['target'] = key - ord('1')
                rec.msg = f'대상 색: {COLOR_KR[S.COLOR_NAMES[state["target"]]]}'
            elif key == ord('p') and relay['connected']:
                listener.set_follow(not listener.follow)
                rec.msg = '따라가기 켬 — 팔로워가 지금 자세에서 리더 쪽으로 천천히' if listener.follow \
                    else '따라가기 끔 — 팔로워 제자리 (리더를 자유롭게 옮겨도 됨)'
            elif key == ord('s'):
                os.makedirs(args.snap_dir, exist_ok=True)
                path = os.path.join(args.snap_dir, time.strftime('real_%Y%m%d_%H%M%S.png'))
                cv2.imwrite(path, cv2.cvtColor(screen, cv2.COLOR_RGB2BGR))
                rec.msg = f'스냅샷: {os.path.basename(path)}'
    finally:
        if rec.state != 'idle':       # 끝나지 않은 녹화는 저장하지 않음
            rec.discard()
        for cam in cams.values():
            cam.close()
        cv2.destroyAllWindows()
        listener.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
