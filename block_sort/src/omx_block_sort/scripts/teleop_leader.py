#!/usr/bin/env python3
"""OMX-L 리더 팔로 시뮬레이션 팔로워를 조종하고 시연을 녹화한다.

준비 (터미널 1, 리더 연결):
  ros2 launch open_manipulator_bringup omx_l_leader_ai.launch.py port_name:=/dev/ttyACM0
실행 (터미널 2):
  source /opt/ros/jazzy/setup.bash
  ~/omx_color_sort_ws/.venv/bin/python scripts/teleop_leader.py

리더 → /leader/joint_trajectory (6개: joint1-5, gripper_joint_1, 그리퍼 반전 적용된 팔로워 목표값)
→ 속도 제한 → 시뮬 팔로워 ctrl. 녹화 시 이 ctrl이 action으로 저장된다 (collect_demos.py와 같은 HDF5 형식).

화면: 상단 RGB / 상단 깊이 / 손목 카메라 + 조작 패널(수동 조그, 리더 캘리브레이션)
키 (카메라 창): r 녹화 시작/저장, d 녹화 버리기, n 새 배치(새 seed), space 일시정지, s 스냅샷, q 종료
보정값: ~/omx_color_sort_ws/config/leader_calib.yaml (캘리브레이션 탭에서 생성, 시작 시 자동 로드)
"""
import argparse
import os
import sys
import threading
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from omx_block_sort.paths import WS  # noqa: E402
from omx_block_sort import scene as S  # noqa: E402
from omx_block_sort.env import BlockSortEnv  # noqa: E402
from omx_block_sort.calib import DEFAULT_PATH as CALIB_PATH, LeaderCalib  # noqa: E402
from omx_block_sort.control_panel import ControlPanel  # noqa: E402
from omx_block_sort.coverage import Coverage  # noqa: E402
from omx_block_sort.dataset import Recorder, blocks_attr  # noqa: E402
from omx_block_sort.ui import PANEL_ORIGIN, compose, window_closed  # noqa: E402
from omx_block_sort.coverage import overlay_top  # noqa: E402

JOINTS = (*S.ARM_JOINTS, S.GRIPPER_JOINT)
WIN = 'Block Sort - Leader Teleop'
HINTS = 'r 녹화 시작/저장   d 버리기   n 새 배치   space 일시정지   s 스냅샷   q 종료   ·  패널: 조작 / 캘리브레이션 / 녹화 탭'
STALE_SEC = 0.5


class LeaderListener(Node):
    """리더 관절값 수신. JointTrajectory(기본) 또는 JointState(그리퍼 부호 반전 필요)."""

    def __init__(self, topic, use_joint_states):
        super().__init__('block_sort_leader_listener')
        self.lock = threading.Lock()
        self.pos, self.stamp, self.count = None, 0.0, 0
        self.use_js = use_joint_states
        if use_joint_states:
            self.create_subscription(JointState, topic, self._on_js, qos_profile_sensor_data)
        else:
            self.create_subscription(JointTrajectory, topic, self._on_traj, 10)

    def _store(self, names, values, grip_sign):
        idx = {n: i for i, n in enumerate(names)}
        if not all(j in idx for j in JOINTS):
            return
        q = np.array([values[idx[j]] for j in JOINTS], dtype=float)
        q[5] *= grip_sign
        with self.lock:
            self.pos, self.stamp = q, time.time()
            self.count += 1

    def _on_traj(self, msg):
        if msg.points:
            self._store(msg.joint_names, msg.points[0].positions, 1.0)

    def _on_js(self, msg):
        self._store(msg.name, msg.position, -1.0)

    def latest(self):
        with self.lock:
            return (None if self.pos is None else self.pos.copy()), self.stamp, self.count


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/leader/joint_trajectory')
    ap.add_argument('--joint-states', action='store_true',
                    help='JointState 토픽 사용 (예: /leader/joint_states, 그리퍼 부호 반전)')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--out', default=os.path.join(WS, 'datasets', 'block_sort_teleop'))
    ap.add_argument('--calib', default=CALIB_PATH, help='리더 보정 파일 (없으면 보정 없이 사용)')
    ap.add_argument('--mode', choices=['full', 'block'], default='full',
                    help='녹화 단위: full = 블럭 4개, block = 블럭 1개 (녹화 탭에서도 전환)')
    ap.add_argument('--max-vel', type=float, default=2.0, help='관절 명령 최대 속도 rad/s (안전/동기화)')
    ap.add_argument('--no-viewer', action='store_true', help='MuJoCo 3D 창 끄기 (더 가벼움)')
    ap.add_argument('--ui-every', type=int, default=2, help='카메라 UI 갱신 주기 (틱)')
    ap.add_argument('--headless', action='store_true', help='창 없이 (테스트용)')
    ap.add_argument('--auto-record', action='store_true',
                    help='테스트용: 리더 연결 중 계속 녹화(자동 저장), 리더 끊기면 종료')
    args = ap.parse_args()

    rclpy.init()
    node = LeaderListener(args.topic, args.joint_states)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    env = BlockSortEnv(cameras=('top', 'wrist'))
    viewer = None
    if not (args.no_viewer or args.headless):
        viewer = mujoco.viewer.launch_passive(env.model, env.data)
    calib = LeaderCalib.load(args.calib)
    recorder = Recorder(args.out)
    panel = ControlPanel(env.model, calib, args.calib, recorder)
    cov = Coverage.from_episodes(env, recorder.episodes)
    panel.cov, panel.blocks_now = cov, env.block_poses
    recorder.mode = args.mode
    print(f'보정 파일: {args.calib} ({"로드" if os.path.exists(args.calib) else "없음 — 캘리브레이션 탭에서 생성"})')
    state = {'cmd': S.HOME_Q.copy()}

    def on_mouse(event, x, y, flags, _):
        px, py = x - PANEL_ORIGIN[0], y - PANEL_ORIGIN[1]
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= px < PANEL_ORIGIN[0] and 0 <= py < PANEL_ORIGIN[1]:
            panel.on_mouse(True, px, py, state['cmd'])
        elif event == cv2.EVENT_LBUTTONUP:
            panel.on_mouse(False, px, py, state['cmd'])

    if not args.headless:
        cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WIN, on_mouse)

    seed = args.seed
    obs = env.reset(seed)
    cmd = S.HOME_Q.copy()
    max_d = args.max_vel / S.CTRL_HZ
    paused, quit_ = False, False
    saved_total, tick, frame = 0, 0, None
    loop_ms = 0.0
    print(f'리더 토픽 대기: {args.topic}  (ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})')

    def target_color():
        """블럭 1개 모드의 대상: 아직 상자에 없는 블럭 중 순서상 첫 번째."""
        for c, ok in zip(S.COLOR_NAMES, env.success_mask()):
            if not ok:
                return c
        return None

    def begin_meta():
        meta = {'block_init': blocks_attr(env.block_poses())}
        if recorder.mode == 'block':
            meta['target_color'] = target_color() or ''
        return meta

    recorder.begin_hook = begin_meta

    def episode_done():
        """자동 저장 조건: 대상 블럭(들)이 상자 안 + 팔이 홈 자세."""
        mask = env.success_mask()
        tgt = recorder.meta.get('target_color')
        if recorder.mode == 'block' and tgt:
            placed = bool(mask[S.COLOR_NAMES.index(tgt)])
        else:
            placed = bool(mask.all())
        return placed and env.near_home()

    def new_layout():
        nonlocal seed, obs, cmd
        if panel.cov_priority:                     # 빈 곳 우선: 후보 40개 중 덜 모인 칸에 놓이는 배치
            cands = range(seed + 1, seed + 41)
            seed = max(cands, key=lambda s_: cov.score_layout(env.preview_layout(s_)))
        else:
            seed += 1
        obs = env.reset(seed)
        cmd = env.data.qpos[env.state_qadr].copy()
        panel.target = cmd.copy() if panel.mode == 'manual' else None

    def save_rec(manual=False):
        """manual=True: 사람이 누른 저장 (2초 미만 버림, 실패 시 한 번 더 확인)."""
        nonlocal saved_total
        mask = env.success_mask()
        ok = (recorder.manual_save(seed, mask) == 'saved') if manual else recorder.save(seed, mask)
        if ok:
            saved_total += 1
            info = recorder.last_saved
            if info.get('blocks'):
                cov.add_episode(info['blocks'], info.get('target') if info['mode'] == 'block' else None)
            # 블럭 1개 모드는 4개 다 넣었을 때만 새 배치
            if recorder.auto_new_layout and (recorder.mode == 'full' or env.success_mask().all()):
                new_layout()
            return True
        return False

    while not quit_:
        t0 = time.time()
        leader, stamp, count = node.latest()
        connected = leader is not None and (time.time() - stamp) < STALE_SEC

        if not paused:
            # 목표: 캘리브레이션 탭=기준 자세, 리더 모드=보정된 리더값, 수동 모드=패널 조그 목표
            target = panel.desired(cmd, leader, connected)
            if target is not None:
                cmd = cmd + np.clip(target - cmd, -max_d, max_d)     # 속도 제한
            state['cmd'] = cmd
            # 관측(영상+관절 각도)과 이번 명령을 같은 프레임으로 기록
            recorder.tick(obs, cmd, done=recorder.recording and episode_done())
            if viewer is not None:
                with viewer.lock():
                    obs = env.step(cmd)
            else:
                obs = env.step(cmd)

        # --- 자동 녹화 (테스트용): 리더가 연결돼 있는 동안 계속 녹화, 자동 저장, 리더 끊기면 종료 ---
        if args.auto_record:
            recorder.use_countdown = recorder.auto_new_layout = False
            if connected and recorder.state == 'idle' and not env.success_mask().all():
                recorder.start()
            if not connected and count > 0:
                if recorder.recording and episode_done():
                    save_rec()
                quit_ = True

        if recorder.want_save:                 # 자동 저장 (넣고 홈 복귀)
            save_rec()

        # --- 패널 요청 ---
        while panel.requests:
            req = panel.requests.pop(0)
            if req == 'save':
                save_rec(manual=True)
            elif req == 'new_layout':
                if recorder.state != 'idle':
                    recorder.discard()
                new_layout()

        # --- 화면 ---
        if viewer is not None:
            if not viewer.is_running():
                break
            viewer.sync()
        if not args.headless:
            lag = time.time() - stamp if leader is not None else float('inf')
            link = f'리더 연결 ({lag * 1000:.0f} ms)' if connected else (
                '리더 끊김' if leader is not None else '리더 대기 중')
            mode = '캘리브레이션' if panel.tab == 'calib' else {'leader': '리더', 'manual': '수동'}[panel.mode]
            unit = '블럭 1개' if recorder.mode == 'block' else '블럭 4개'
            header = f'[{mode} · {unit}]  seed {seed}   {link}   데이터셋 {len(recorder.episodes)}개'
            if recorder.recording:
                header += f'   녹화 {recorder.n_frames / S.CTRL_HZ:4.1f}s'
            header += f'   loop {loop_ms:4.1f}ms'
            tgt = recorder.meta.get('target_color') if recorder.recording else None
            kr = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}.get(tgt, '')
            if recorder.confirm_pending:
                badge = ('한 번 더 = 저장', (230, 130, 0))
            elif recorder.recording:
                badge = (f'● REC {kr} {recorder.n_frames / S.CTRL_HZ:4.1f}s'.replace('  ', ' '), (220, 40, 40))
            elif recorder.state == 'countdown':
                badge = (f'시작 {recorder.countdown_left()}…', (230, 130, 0))
            elif env.success_mask().all():
                badge = ('ALL DONE', (40, 150, 40))
            elif panel.mode == 'leader' and panel.tab == 'control' and not connected:
                badge = ('NO LEADER', (90, 90, 90))
            else:
                badge = None
            if tick % args.ui_every == 0 or frame is None:   # UI는 15 Hz, 제어·녹화는 30 Hz
                ov = (lambda img: overlay_top(img, cov, panel.cov_filter)) if panel.cov_overlay else None
                frame = compose(env, header, cmd, HINTS, panel.draw(cmd, connected), badge,
                                images=obs['images'], top_overlay=ov)
                cv2.imshow(WIN, frame)
            tick += 1
            loop_ms = 0.9 * loop_ms + 100 * (time.time() - t0)
            wait = max(1, int(1000 * (1.0 / S.CTRL_HZ - (time.time() - t0))))
            k = cv2.waitKey(wait) & 0xFF
            if k in (ord('q'), 27) or window_closed(WIN):
                if recorder.state != 'idle':       # 끝나지 않은 녹화는 저장하지 않음 (데이터셋 오염 방지)
                    recorder.discard()
                    print('종료: 진행 중이던 녹화는 버림')
                break
            if k == ord(' '):
                paused = not paused
            elif k == ord('r'):
                if recorder.state == 'idle':
                    recorder.start()
                else:
                    save_rec(manual=True)
            elif k == ord('d'):
                recorder.discard()
            elif k == ord('n'):
                # 녹화 중이면 성공한 경우만 저장, 아니면 버리고 새 배치
                # (자동 새 배치가 켜져 있으면 save_rec가 이미 배치를 바꿈)
                if not (recorder.recording and recorder.target_ok(env.success_mask())
                        and save_rec(manual=True) and recorder.auto_new_layout):
                    recorder.discard()
                    new_layout()
            elif k == ord('s'):
                d = os.path.join(WS, 'outputs', 'snapshots')
                os.makedirs(d, exist_ok=True)
                cv2.imwrite(os.path.join(d, f'teleop_seed{seed}_{int(time.time())}.png'), frame)
        else:
            time.sleep(max(0.0, 1.0 / S.CTRL_HZ - (time.time() - t0)))

    if viewer is not None:
        viewer.close()
    if not args.headless:
        cv2.destroyAllWindows()
    env.close()
    node.destroy_node()
    rclpy.shutdown()
    print(f'총 {saved_total} 에피소드 저장 → {args.out}')


if __name__ == '__main__':
    main()
