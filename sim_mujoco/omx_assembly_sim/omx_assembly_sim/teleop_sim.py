"""
MuJoCo 공중조립 시뮬레이터 UI.

시뮬에는 팔로워(OMX-F) 2대만 있다. 조작 방법 (팔마다 선택):
  - 버튼 조작: 위/아래·앞/뒤·좌/우·손목·그리퍼 버튼 (누르고 있으면 계속 이동, IK 로 관절 계산)
  - 리더 추종: 실제 리더(OMX-L)를 손으로 움직이면 따라옴
  - 정지

  토픽 이름은 팀 양팔 구성(mainOmx/.../tools/omx_dual_teleop)의 /omx/<side>/... 규칙을 따른다.
  시뮬은 실물 팔로워 대신이므로 실물 세트(ROS_DOMAIN_ID 30)와 다른 도메인에서 돌린다.
  구독  /omx/<left|right>/leader/joint_trajectory     (trajectory_msgs/JointTrajectory)
  발행  /omx/<left|right>/follower/joint_states       (sensor_msgs/JointState)
        /omx/cameras/<camera1..4>/image_raw   (sensor_msgs/Image, 640x480 rgb8)
        팀 카메라 이름(camera1~4, devices.json)을 쓴다. 역할 대응은 아래 CAMS (UNVERIFIED)
  시간: 모든 header.stamp 는 이 노드의 ROS Time(use_sim_time=false → 시스템 시계).
        MuJoCo 내부 시간(data.time)은 물리 계산에만 쓰고 메시지에 넣지 않는다.

창: 이 UI(카메라 4개: 상단·측면·손목×2 + 관절값 + 조작 버튼) + MuJoCo 3D 뷰어(전체 보기, 별도 창)
부품은 시작할 때와 [부품 무작위 배치] 를 누를 때 작업대 위 아무 곳에나 놓인다.
"""
import math
import os
import sys
import threading
import time

os.environ.setdefault('MUJOCO_GL', 'glfw')   # 이 PC 는 EGL 렌더링이 안 됨

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PyQt5 import QtCore, QtGui, QtWidgets  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

from .limits import leader_positions, step_targets  # noqa: E402
from .mj_scene import (ARM_JOINTS, arm_to_world, build, joint_ok,  # noqa: E402
                       randomize_parts, reset, world_to_arm)
from .omx_ik import fk, ik, IKError  # noqa: E402
from .viewer_proc import Viewer  # noqa: E402

SIDES = {'left': '왼팔', 'right': '오른팔'}
# (MuJoCo 카메라, 팀 카메라 이름, 화면 제목). 이름은 팀 omx_dual_teleop/devices.json 의 camera1~4.
# 실물에서 camera1~4 가 어느 위치인지는 팀 문서에 없음 — 이 대응은 UNVERIFIED (팀 확인 필요)
CAMS = [('top_camera', 'camera1', '상단 (camera1)'),
        ('side_camera', 'camera2', '측면 (camera2)'),
        ('left/wrist_camera', 'camera3', '왼팔 손목 (camera3)'),
        ('right/wrist_camera', 'camera4', '오른팔 손목 (camera4)')]
CAM_W, CAM_H = 640, 480                     # 팀 camera_profiles 와 같은 해상도
# rad/s, 목표가 갑자기 튀어도 시뮬 팔이 급발진하지 않게. 시뮬 전용 값 — 실물 속도 한계 아님 (UNVERIFIED)
MAX_VEL = [2.0, 2.0, 2.0, 3.0, 3.0, 5.0]
LEADER_TIMEOUT = 0.5                        # s, 이 시간 동안 메시지가 없으면 '수신 없음'
MODES = ['버튼 조작', '리더 추종', '정지']
BTN, LEADER, HOLD = 0, 1, 2
STEPS = {'1 mm / 1°': 0.001, '5 mm / 3°': 0.005, '10 mm / 6°': 0.010}
GRIP_STEP = 0.04                            # rad / 버튼 1회
GRIP_RANGE = (0.0, 1.745)


class RosIO(Node):
    def __init__(self):
        super().__init__('omx_mujoco_sim')
        self.publish_images = self.declare_parameter('publish_images', True).value
        self.lock = threading.Lock()
        self.leader = {s: {'q': None, 't': 0.0, 'n': 0, 'hz': 0.0, 't_hz': time.time()}
                       for s in SIDES}
        self.js_pub, self.img_pub = {}, {}
        for s in SIDES:
            topic = self.declare_parameter(f'leader_{s}_topic',
                                           f'/omx/{s}/leader/joint_trajectory').value
            self.create_subscription(JointTrajectory, topic,
                                     lambda m, s=s: self.on_leader(s, m), 10)
            self.js_pub[s] = self.create_publisher(JointState,
                                                   f'/omx/{s}/follower/joint_states', 10)
        self.frame_id = {}
        for c, name, _ in CAMS:
            self.img_pub[c] = self.create_publisher(Image, f'/omx/cameras/{name}/image_raw', 2)
            self.frame_id[c] = f'omx_{name}_optical_frame'   # 팀 cameras.launch.py 와 같은 형식

    def on_leader(self, side, msg):
        if not msg.points:
            return
        q = leader_positions(msg.joint_names, msg.points[0].positions, ARM_JOINTS)
        with self.lock:
            L = self.leader[side]
            L['q'], L['t'] = q, time.time()
            L['n'] += 1
            dt = L['t'] - L['t_hz']
            if dt > 1.0:
                L['hz'], L['n'], L['t_hz'] = L['n'] / dt, 0, L['t']

    def get_leader(self, side):
        with self.lock:
            L = self.leader[side]
            alive = time.time() - L['t'] < LEADER_TIMEOUT
            return (list(L['q']) if L['q'] is not None else None), alive, L['hz']

    def pub_joints(self, side, q, v):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(ARM_JOINTS)
        m.position, m.velocity = [float(x) for x in q], [float(x) for x in v]
        self.js_pub[side].publish(m)

    def pub_image(self, cam, rgb):
        if not self.publish_images or self.img_pub[cam].get_subscription_count() == 0:
            return
        m = Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id[cam]   # TF 는 발행하지 않음 (TBD)
        m.height, m.width = rgb.shape[:2]
        m.encoding, m.step = 'rgb8', rgb.shape[1] * 3
        m.data = rgb.tobytes()
        self.img_pub[cam].publish(m)


class ArmPanel(QtWidgets.QGroupBox):
    """팔 하나: 입력 모드 + 관절값 표 + 조작 버튼."""

    jog = QtCore.pyqtSignal(str, str, int)     # side, 축, 부호

    def __init__(self, side):
        super().__init__(f'{SIDES[side]}  (/omx/{side}/follower ← 리더 /omx/{side}/leader)')
        self.side = side
        lay = QtWidgets.QHBoxLayout(self)

        # ---- 왼쪽: 모드 + 관절값 표
        left = QtWidgets.QVBoxLayout()
        top = QtWidgets.QHBoxLayout()
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(MODES)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        top.addWidget(QtWidgets.QLabel('입력:'))
        top.addWidget(self.mode)
        top.addWidget(self.status, 1)
        left.addLayout(top)
        self.table = QtWidgets.QTableWidget(len(ARM_JOINTS), 4)
        self.table.setHorizontalHeaderLabels(['관절', '시뮬 팔로워', '리더 명령', '오차'])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        for r, j in enumerate(ARM_JOINTS):
            label = 'gripper' if j.startswith('gripper') else j
            self.table.setItem(r, 0, QtWidgets.QTableWidgetItem(label))
            for c in (1, 2, 3):
                it = QtWidgets.QTableWidgetItem('-')
                it.setFont(mono)
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                self.table.setItem(r, c, it)
        self.table.resizeRowsToContents()
        h = self.table.horizontalHeader().height() + sum(
            self.table.rowHeight(r) for r in range(len(ARM_JOINTS)))
        self.table.setFixedHeight(h + 4)
        left.addWidget(self.table)
        self.ee = QtWidgets.QLabel()
        self.ee.setFont(mono)
        left.addWidget(self.ee)
        lay.addLayout(left, 3)

        # ---- 오른쪽: 조작 버튼
        self.pad = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(self.pad)
        g.setSpacing(3)

        def btn(text, axis, sign, r, c, rs=1, cs=1, repeat=True):
            b = QtWidgets.QPushButton(text)
            b.setMinimumWidth(78)
            if repeat:
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(250)
                b.setAutoRepeatInterval(50)
            b.clicked.connect(lambda: self.jog.emit(self.side, axis, sign))
            g.addWidget(b, r, c, rs, cs)
            return b
        g.addWidget(QtWidgets.QLabel('이동 (그리퍼 끝)'), 0, 0, 1, 3)
        tip = '로봇 뒤에서 작업 영역을 바라볼 때 기준 (맞은편 카메라 화면에선 좌우가 반대)'
        for b in (btn('앞 ↑', 'y', +1, 1, 1), btn('← 왼쪽', 'x', -1, 2, 0),
                  btn('오른쪽 →', 'x', +1, 2, 2), btn('뒤 ↓', 'y', -1, 3, 1)):
            b.setToolTip(tip)
        btn('위 ▲', 'z', +1, 1, 3)
        btn('아래 ▼', 'z', -1, 3, 3)
        g.addWidget(QtWidgets.QLabel('손목'), 4, 0)
        btn('숙이기', 'pitch', -1, 4, 1)
        btn('들기', 'pitch', +1, 4, 2)
        btn('↺ 회전', 'roll', +1, 5, 1)
        btn('↻ 회전', 'roll', -1, 5, 2)
        g.addWidget(QtWidgets.QLabel('그리퍼'), 6, 0)
        btn('열기', 'grip', +1, 6, 1)
        btn('닫기', 'grip', -1, 6, 2)
        btn('수평', 'preset_level', 0, 4, 3, repeat=False)
        btn('아래 보기', 'preset_down', 0, 5, 3, repeat=False)
        btn('홈', 'home', 0, 6, 3, repeat=False)
        self.step = QtWidgets.QComboBox()
        self.step.addItems(list(STEPS))
        self.step.setCurrentIndex(1)
        g.addWidget(QtWidgets.QLabel('한 번에'), 7, 0)
        g.addWidget(self.step, 7, 1, 1, 3)
        lay.addWidget(self.pad, 2)
        self.mode.currentIndexChanged.connect(self._mode_ui)
        self._mode_ui(self.mode.currentIndex())

    def _mode_ui(self, i):
        self.pad.setEnabled(i == BTN)
        for c in (2, 3):     # 리더 명령/오차 열은 리더 추종일 때만
            self.table.setColumnHidden(c, i != LEADER)

    def step_size(self):
        return STEPS[self.step.currentText()]

    def show_values(self, follower, leader, status, ok, ee):
        for r in range(len(ARM_JOINTS)):
            fv = follower[r]
            lv = leader[r] if leader and leader[r] is not None else None
            self.table.item(r, 1).setText(f'{fv:+.3f} rad  {math.degrees(fv):+6.1f}°')
            text = '-' if lv is None else f'{lv:+.3f}  {math.degrees(lv):+6.1f}°'
            self.table.item(r, 2).setText(text)
            self.table.item(r, 3).setText('-' if lv is None else f'{math.degrees(fv - lv):+6.1f}°')
        self.status.setText(status)
        color = '#1a7f37' if ok else '#b35900'
        self.status.setStyleSheet(f'color: {color}; font-weight: bold')
        x, y, z, p = ee
        self.ee.setText(f'그리퍼 끝  x {x * 1000:+6.1f}  y {y * 1000:+6.1f}  z {z * 1000:+6.1f} mm'
                        f'   손목 {math.degrees(p):+5.1f}°')


class CamView(QtWidgets.QLabel):
    def __init__(self, title):
        super().__init__()
        self.title = title
        self.setMinimumSize(320, 200)
        self.setAlignment(QtCore.Qt.AlignCenter)
        self.setStyleSheet('background: #202020; color: #ddd')
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)

    def show_rgb(self, rgb):
        h, w = rgb.shape[:2]
        img = QtGui.QImage(rgb.data, w, h, 3 * w, QtGui.QImage.Format_RGB888)
        pm = QtGui.QPixmap.fromImage(img).scaled(self.size(), QtCore.Qt.KeepAspectRatio,
                                                 QtCore.Qt.SmoothTransformation)
        p = QtGui.QPainter(pm)
        p.setPen(QtGui.QColor('white'))
        p.setFont(QtGui.QFont('Sans', 11, QtGui.QFont.Bold))
        p.drawText(8, 20, self.title)
        p.end()
        self.setPixmap(pm)


class SimWindow(QtWidgets.QMainWindow):
    def __init__(self, ros, task, open_viewer=True):
        super().__init__()
        self.ros = ros
        self.model, self.data, self.info = build(task)
        self.rng = np.random.default_rng()
        randomize_parts(self.model, self.data, self.info, self.rng)
        self.target = {s: list(self.info[s]['home']) for s in SIDES}   # 속도 제한 후 실제 명령
        self.want = {s: list(self.info[s]['home']) for s in SIDES}     # 버튼 조작 목표 관절
        self.cart = {s: self.cart_from_q(s, self.want[s]) for s in SIDES}
        self.msg = {s: '' for s in SIDES}
        self.paused = False
        self.renderer = mujoco.Renderer(self.model, CAM_H, CAM_W)
        self.viewer = Viewer(task, self.model.nq)
        self.viewer.push(self.data.qpos)
        if open_viewer:
            self.viewer.launch()
        self.setWindowTitle(f'OMX 공중조립 시뮬레이션 (MuJoCo) — task {task}')

        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        cams = QtWidgets.QHBoxLayout()
        self.views = {}
        for c, _, title in CAMS:
            self.views[c] = CamView(title)
            cams.addWidget(self.views[c])
        root.addLayout(cams, 1)
        arms = QtWidgets.QHBoxLayout()
        self.panels = {}
        for s in ('left', 'right'):
            p = ArmPanel(s)
            p.jog.connect(self.on_jog)
            p.mode.currentIndexChanged.connect(lambda i, s=s: self.on_mode(s, i))
            self.panels[s] = p
            arms.addWidget(p)
        root.addLayout(arms)
        bar = QtWidgets.QHBoxLayout()
        for text, fn in (('▶ 양팔 리더 추종', lambda: self.set_all(LEADER)),
                         ('양팔 버튼 조작', lambda: self.set_all(BTN)),
                         ('■ 양팔 정지', lambda: self.set_all(HOLD)),
                         ('부품 무작위 배치', self.on_random),
                         ('전체 리셋', self.on_reset),
                         ('3D 뷰어 열기', self.viewer.launch)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            bar.addWidget(b)
        self.b_pause = QtWidgets.QPushButton('일시정지')
        self.b_pause.clicked.connect(self.on_pause)
        bar.addWidget(self.b_pause)
        bar.addStretch(1)
        self.simstat = QtWidgets.QLabel()
        bar.addWidget(self.simstat)
        root.addLayout(bar)
        self.setCentralWidget(central)
        self.resize(1500, 1000)

        self._resync()
        self.frames, self.t_fps, self.fps = 0, time.time(), 0.0
        self.tick = 0
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.step)
        self.timer.start(10)

    # ---------------------------------------------------------------- 좌표
    def cart_from_q(self, s, q):
        """관절 -> 그리퍼 끝 world (x, y, z, pitch, roll)."""
        ax, ay, z, pitch = fk(q[:5])
        x, y = arm_to_world(self.info[s], ax, ay)
        return [x, y, z, pitch, q[4]]

    def q_from_cart(self, s, c):
        ax, ay = world_to_arm(self.info[s], c[0], c[1])
        q = ik(ax, ay, c[2], c[3], c[4])
        if not joint_ok(q):
            raise IKError('관절 한계')
        return q

    # ---------------------------------------------------------------- 버튼
    def on_jog(self, s, axis, sign):
        if self.panels[s].mode.currentIndex() != BTN:
            return
        st = self.panels[s].step_size()
        ang = math.radians(st * 600)          # 1mm->0.6°, 5mm->3°, 10mm->6°
        if axis == 'grip':
            g = self.want[s][5] + sign * GRIP_STEP
            self.want[s][5] = min(max(g, GRIP_RANGE[0]), GRIP_RANGE[1])
            return
        if axis == 'home':
            self.want[s][:5] = list(self.info[s]['home'][:5])
            self.cart[s] = self.cart_from_q(s, self.want[s])
            self.msg[s] = ''
            return
        c = list(self.cart[s])
        if axis in ('x', 'y', 'z'):
            c['xyz'.index(axis)] += sign * st
        elif axis == 'pitch':
            c[3] += sign * ang
        elif axis == 'roll':
            c[4] += sign * ang
        elif axis == 'preset_level':
            c[3] = 0.0
        elif axis == 'preset_down':
            c[3] = -math.pi / 2
        try:
            q = self.q_from_cart(s, c)
        except (IKError, ValueError) as e:
            self.msg[s] = ('관절 한계 — 더 못 갑니다' if '관절' in str(e)
                           else '팔이 닿지 않는 위치 — 더 못 갑니다')
            return
        self.msg[s] = ''
        self.cart[s] = c
        self.want[s][:5] = q

    def on_mode(self, s, i):
        if i == BTN:     # 현재 자세에서 이어서 조작
            self.want[s] = list(self.target[s])
            self.cart[s] = self.cart_from_q(s, self.want[s])
            self.msg[s] = ''

    def set_all(self, mode):
        for p in self.panels.values():
            p.mode.setCurrentIndex(mode)

    def on_random(self):
        randomize_parts(self.model, self.data, self.info, self.rng)

    def on_reset(self):
        reset(self.model, self.data, self.info)
        randomize_parts(self.model, self.data, self.info, self.rng)
        for s in SIDES:
            self.target[s] = list(self.info[s]['home'])
            self.want[s] = list(self.info[s]['home'])
            self.cart[s] = self.cart_from_q(s, self.want[s])
        self._resync()

    def on_pause(self):
        self.paused = not self.paused
        self.b_pause.setText('재개' if self.paused else '일시정지')
        self._resync()

    def _resync(self):
        self.t_wall, self.t_sim0 = time.time(), self.data.time

    def closeEvent(self, e):
        self.viewer.close()
        super().closeEvent(e)

    # ---------------------------------------------------------------- 루프
    def follower_q(self, s):
        a = self.info[s]
        return [self.data.qpos[i] for i in a['qadr']], [self.data.qvel[i] for i in a['dadr']]

    def update_targets(self, dt):
        for s in SIDES:
            mode = self.panels[s].mode.currentIndex()
            if mode == LEADER:
                lq, alive, _ = self.ros.get_leader(s)
                if not (alive and lq is not None):
                    continue            # 수신 없음/끊김 → 목표 유지 (팔 정지)
                want = lq               # None(빠짐·NaN) 관절은 step_targets 가 정지시킴
            elif mode == BTN:
                want = self.want[s]
            else:
                continue
            a = self.info[s]
            self.target[s] = step_targets(self.target[s], want, a['lo'], a['hi'], MAX_VEL, dt)

    def step(self):
        now = time.time()
        if not self.paused:
            # 실시간 맞춰 물리 스텝 (밀리면 최대 50ms 분량까지만 따라잡음)
            goal = self.t_sim0 + (now - self.t_wall)
            if goal - self.data.time > 0.05:
                self._resync()
                goal = self.data.time + 0.01
            while self.data.time < goal:
                self.update_targets(self.model.opt.timestep)
                for s in SIDES:
                    for k, act in enumerate(self.info[s]['act']):
                        self.data.ctrl[act] = self.target[s][k]
                mujoco.mj_step(self.model, self.data)
        self.tick += 1
        if self.tick % 2 == 0:                      # 50 Hz joint_states + 3D 뷰어
            for s in SIDES:
                q, v = self.follower_q(s)
                self.ros.pub_joints(s, q, v)
            self.viewer.push(self.data.qpos)
        if self.tick % 5 == 0:                      # 20 Hz 카메라
            for c, _, _ in CAMS:
                self.renderer.update_scene(self.data, camera=c)
                rgb = self.renderer.render()
                self.views[c].show_rgb(rgb)
                self.ros.pub_image(c, rgb)
            self.frames += 1
        if self.tick % 10 == 0:                     # 10 Hz 표
            for s in SIDES:
                lq, alive, hz = self.ros.get_leader(s)
                mode = self.panels[s].mode.currentIndex()
                if mode == LEADER:
                    st, ok = ((f'리더 수신 중 {hz:.0f} Hz', True) if alive
                              else ('리더 수신 없음 (팔 정지)', False))
                elif mode == BTN:
                    st, ok = ((self.msg[s], False) if self.msg[s]
                              else ('버튼으로 조작 (누르고 있으면 계속 이동)', True))
                else:
                    st, ok = '정지', False
                fq = self.follower_q(s)[0]
                self.panels[s].show_values(fq, lq, st, ok, self.cart_from_q(s, fq)[:4])
            if now - self.t_fps > 1.0:
                self.fps = self.frames / (now - self.t_fps)
                self.frames, self.t_fps = 0, now
            self.simstat.setText(f'sim t = {self.data.time:6.1f} s   카메라 {self.fps:4.1f} fps'
                                 f'   접촉 {self.data.ncon}')


def main():
    rclpy.init(args=sys.argv)
    ros = RosIO()
    task = ros.declare_parameter('task', 1).value
    open_viewer = ros.declare_parameter('viewer', True).value
    ex = SingleThreadedExecutor()
    ex.add_node(ros)

    def spin():
        try:
            ex.spin()
        except Exception:   # 종료 시 ExternalShutdownException
            pass
    threading.Thread(target=spin, daemon=True).start()
    app = QtWidgets.QApplication(sys.argv)
    w = SimWindow(ros, task, open_viewer)
    w.show()
    if os.environ.get('OMX_SIM_AUTOFOLLOW'):     # 테스트용: 시작하자마자 리더 추종
        w.set_all(LEADER)
    snap = os.environ.get('OMX_SIM_SNAPSHOT')   # 테스트용: N초 뒤 창 캡처 후 종료 ("경로:초")
    if snap:
        path, sec = snap.rsplit(':', 1)
        QtCore.QTimer.singleShot(int(float(sec) * 1000),
                                 lambda: (w.grab().save(path), w.close(), app.quit()))
    code = app.exec_()
    w.viewer.close()
    ex.shutdown()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
