"""Operator window for the scripted assembly on the real OMX Followers.

    cd mainOmx && PYTHONPATH=src/omx_simulation:src/omx_assembly \\
        python3 -m omx_assembly.real_app [--max-speed 0.5] [--gravity-ff]

Before: router and cameras up, BOTH arms started Follower-only
(`omx.py start left-follower --armed`, `... right-follower --armed`), no Leader, no
policy inference.

Buttons
- Check: starts the ROS bridge in the open_manipulator container, checks the graph and,
  after a confirmation, homes the arms selected for the run.
- Start: starts the recording and runs the controller (perception -> motions).
- STOP / disconnect (also Space or Esc): latches a STOP in the bridge, holds the measured
  pose, ends the run and closes the connection. Restart needs Check again.
The software STOP does not replace the physical power cut / E-Stop.

Every run writes data/raw/assembly_runs/<UTC>/: controller.log, decision frames (the
images the controller looked at), run.json, and `ros/` (MCAP bag with joint_states,
commands, all camera streams; ticks.csv with command/position/velocity/effort per tick;
events.csv) written by the bridge.
"""
import argparse
import copy
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext

import cv2
import numpy as np

from omx_simulation.block_layouts import BASE_SCENE
from omx_simulation.scene import read_config

from .controller import Assembly
from .real_rig import DEFAULT_MAX_SPEED_RAD_S, new_run_dir, RealRig, Stopped, write_json
from .twin_rig import GRIPPER_OPEN, HOME

HOME_SPEED_RAD_S = 0.25  # slow approach to the initial pose after connecting
RUNS = Path(__file__).resolve().parents[3] / 'data/raw/assembly_runs'


class RecordingRig(RealRig):
    """RealRig that also saves every image the controller looks at."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.frame_index = 0
        (self.run_dir / 'frames').mkdir(exist_ok=True)

    def _save(self, name, image):
        self.frame_index += 1
        path = self.run_dir / 'frames' / f'{self.frame_index:05d}_{name}.jpg'
        cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.event('frame', path.name)

    def images(self):
        images = super().images()
        for name, image in images.items():
            self._save(name, image)
        return images

    def wrist_image(self, side):
        image = super().wrist_image(side)
        self._save(f'wrist_{side}', image)
        return image


class App:
    def __init__(self, root, args):
        self.root, self.args = root, args
        self.rig = None
        self.worker = None
        self.left_grasp_only = False
        self.messages = queue.Queue()
        self.actions = queue.Queue()
        root.title('OMX 조립 - 실물')
        root.geometry('900x640')
        top = tk.Frame(root)
        top.pack(fill='x', padx=8, pady=8)
        self.check_button = tk.Button(top, text='연결 · 점검', width=14, command=self.check)
        self.check_button.pack(side='left')
        self.start_button = tk.Button(top, text='시작', width=14, state='disabled',
                                      command=self.start)
        self.start_button.pack(side='left', padx=8)
        self.status = tk.Label(top, text='연결 안 됨', anchor='w')
        self.status.pack(side='left', fill='x', expand=True)
        modes = tk.Frame(root)
        modes.pack(fill='x', padx=8, pady=(0, 8))
        self.grasp_mode = tk.BooleanVar(root, value=False)
        self.mode_buttons = []
        for label, value in (('전체 조립', False), ('왼팔 U 파지만', True)):
            button = tk.Radiobutton(modes, text=label, variable=self.grasp_mode, value=value)
            button.pack(side='left')
            self.mode_buttons.append(button)
        self.stop_button = tk.Button(root, text='정지 · 연결 끊기  (Space / Esc)',
                                     bg='#c62828', fg='white', activebackground='#8e0000',
                                     activeforeground='white', font=('', 20, 'bold'),
                                     height=2, command=self.stop)
        self.stop_button.pack(fill='x', padx=8)
        self.arms = tk.Label(root, text='', anchor='w', justify='left', font=('Monospace', 10))
        self.arms.pack(fill='x', padx=8, pady=4)
        self.text = scrolledtext.ScrolledText(root, height=24, font=('Monospace', 10))
        self.text.pack(fill='both', expand=True, padx=8, pady=8)
        for key in ('<space>', '<Escape>'):
            root.bind(key, lambda _event: self.stop())
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(100, self.poll)
        self.write('왼팔 U와 오른팔 T: 닫기 전 각 손목 영상의 좌우 중점으로 그리퍼 닫힘 방향 보정')
        self.write(f'최대 관절 속도 {args.max_speed} rad/s, 중력 피드포워드 '
                   f'{"켬" if args.gravity_ff else "끔"}. 물리 전원 차단/E-Stop을 손 닿는 곳에 두세요.')

    # --------------------------------------------------------------------- logging
    def write(self, text):
        self.messages.put(f'{time.strftime("%H:%M:%S")} {text}')

    def controller_log(self, text):
        self.write(text)
        if self.rig is not None:
            with open(self.rig.run_dir / 'controller.log', 'a') as handle:
                handle.write(f'{time.time():.3f} {text}\n')
            try:
                self.rig.event('log', text)
            except Exception:
                pass

    def ui(self, action):
        """Run a UI change on the Tk thread (worker threads must not touch Tk)."""
        self.actions.put(action)

    def poll(self):
        while not self.actions.empty():
            self.actions.get()()
        while not self.messages.empty():
            self.text.insert('end', self.messages.get() + '\n')
            self.text.see('end')
        if self.rig is not None and self.rig.stop_connection is not None:
            try:
                reply = self.rig.operator({'op': 'state'})
                lines = []
                for side, s in reply['state'].items():
                    if s is None:
                        lines.append(f'{side:5s} joint_states 없음')
                    else:
                        effort = '없음(미발행)' if s['effort'] is None else \
                            np.round(s['effort'], 2).tolist()
                        lines.append(f'{side:5s} pos {np.round(s["position"], 3).tolist()} '
                                     f'age {s["age_s"]:.2f}s effort {effort}')
                if reply.get('stopped'):
                    lines.append(f'정지됨: {reply["stopped"]}')
                self.arms.config(text='\n'.join(lines))
            except (OSError, EOFError):
                self.arms.config(text='브리지 연결 끊김')
        self.root.after(200, self.poll)

    # --------------------------------------------------------------------- actions
    def check(self):
        if self.worker is not None and self.worker.is_alive():
            return
        self.disconnect()
        config = read_config(BASE_SCENE)
        if not self.args.gravity_ff:
            config = copy.deepcopy(config)
            config.pop('motor_servo', None)  # twin servo gains: UNVERIFIED on hardware
        run_dir = new_run_dir(RUNS)
        self.write(f'실행 폴더 {run_dir}')
        try:
            self.rig = RecordingRig(config, run_dir, self.args.max_speed, log=self.write)
            self.rig.start_bridge()
            problems = self.rig.connect()
        except Exception as error:
            self.write(f'브리지 시작 실패: {error}')
            self.disconnect()
            return
        if problems:
            for problem in problems:
                self.write(f'BLOCKED: {problem}')
            self.status.config(text='준비 안 됨 (위 BLOCKED 확인)')
            return
        self.write(f'ROS 그래프 확인: {self.rig.graph}')
        self.config = config
        self.left_grasp_only = self.grasp_mode.get()
        arms = '왼팔만' if self.left_grasp_only else '양팔이'
        if not messagebox.askokcancel('초기 위치', f'{arms} 초기 위치로 천천히 이동합니다. '
                                      '작업공간을 비우고 전원 차단/E-Stop을 손 닿는 곳에 두었나요?'):
            self.disconnect()
            return
        for button in self.mode_buttons:
            button.config(state='disabled')
        self.check_button.config(state='disabled')
        self.status.config(text='초기 위치로 이동 중')
        self.worker = threading.Thread(target=self.home, daemon=True)
        self.worker.start()

    def home(self):
        """Move the selected arms slowly to the initial pose before enabling Start."""
        rig = self.rig
        sides = ('left',) if self.left_grasp_only else ('left', 'right')
        try:
            self.write(f'초기 위치로 천천히 이동 ({HOME_SPEED_RAD_S} rad/s)')
            rig.move({side: HOME[side] for side in sides}, None,
                     {side: GRIPPER_OPEN for side in sides}, max_speed=HOME_SPEED_RAD_S)
            activity = '왼팔 U 파지 시험' if self.left_grasp_only else '전체 조립'
            self.write(f'초기 위치 도착. [시작]을 누르면 {activity} 시작.')
            self.ui(lambda: (self.status.config(text='초기 위치 - 시작 가능'),
                             self.start_button.config(state='normal'),
                             self.check_button.config(state='normal')))
        except Exception as error:
            self.write(f'초기 위치 이동 정지: {error}')
            try:
                rig.stop(f'homing stopped: {error}')
            except Exception:
                pass
            self.ui(self.disconnect)

    def start(self):
        if self.rig is None or (self.worker is not None and self.worker.is_alive()):
            return
        if self.left_grasp_only:
            title = '왼팔 U 파지 시험'
            detail = ('손목 카메라에서 윗면을 확인하면 왼팔로 U를 한 번 집어 들어 올리고 정지합니다. '
                      '그리퍼는 자동으로 열리지 않습니다.')
        else:
            title = '조립 시작'
            detail = '조립(잡기·돌리기·꽂기)을 시작합니다.'
        if not messagebox.askokcancel(title, detail):
            return
        self.start_button.config(state='disabled')
        self.check_button.config(state='disabled')
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def run(self):
        rig, started = self.rig, time.time()
        outcome, reason = None, ''
        task_name = self.args.task_name
        instruction = 'T-U assembly by the scripted controller'
        if self.left_grasp_only:
            task_name = f'{task_name}_left_grasp'
            instruction = 'Single left-arm U grasp and lift observation'
        try:
            if rig.start_recording(self.args.task_num, task_name, instruction):
                self.controller_log(f'Cyclo 녹화 시작: Task_{self.args.task_num}_{task_name}_MCAP')
            assembly = Assembly(rig, self.config, log=self.controller_log, socket_top_outline=True)
            if self.left_grasp_only:
                left = assembly.run_left_grasp()
                rig.stop('left grasp test finished')
                right_outcome = 'not run'
                if left.success:
                    self.controller_log('왼팔 U 파지 시험 종료. 깊이와 미끄러짐은 기록에서 확인하세요.')
                elif 'left-wrist lift observations recorded' in left.steps:
                    self.controller_log('왼팔 들어 올림 기록 완료. 파지 성공 여부는 손목 영상에서 확인하세요.')
                else:
                    self.controller_log(f'왼팔 U 파지 시험 중단: {left.reason}')
            else:
                left, right = assembly.run()
                right_outcome = repr(right)
            outcome = {'left': repr(left), 'right': right_outcome}
            reason = f'left grasp not completed: {left.reason}' if self.left_grasp_only and not left.success else 'completed'
            self.controller_log(f'끝: 왼팔 {left} / 오른팔 {right_outcome}')
        except Stopped as error:
            reason = f'stopped: {error}'
            self.controller_log(f'정지: {error}')
        except Exception as error:
            reason = f'error: {type(error).__name__}: {error}'
            self.controller_log(f'오류로 정지: {reason}')
            try:
                rig.stop(f'controller error: {error}')
            except Exception:
                pass
        finally:
            write_json(rig.run_dir / 'run.json', {
                'schema_version': 1, 'kind': 'omx_assembly_real_run',
                'started_unix_s': started, 'ended_unix_s': time.time(),
                'clock_type': 'system time (controller.log); ROS time (ros/ticks.csv, events.csv)',
                'max_joint_speed_rad_s': rig.max_speed, 'gravity_feedforward': self.args.gravity_ff,
                'torque_source': 'joint_states effort if published, else unavailable (NaN)',
                'reason': reason, 'outcome': outcome,
                'unverified': ['gravity feedforward gains', 'friction compensation',
                               'joint envelope', 'gripper close/open values',
                               'wrist camera mounts', 'fixed camera calibration on this day']})
            try:
                episode = rig.finish_recording()
                self.write(f'Cyclo 에피소드: {episode}' if episode else
                           f'Cyclo 녹화 없음 - 자체 기록: {rig.run_dir}/ros')
            except Exception as error:
                self.write(f'녹화 저장 실패: {error}')
            self.write(f'기록: {rig.run_dir}')
            self.ui(self.disconnect)

    def stop(self):
        if self.rig is not None and self.rig.stop_connection is not None:
            try:
                self.rig.stop('operator STOP button')
                self.write('정지 요청: 현재 자세 유지, 명령 중단')
            except (OSError, EOFError):
                self.write('브리지 연결이 이미 끊김')
        if self.worker is None or not self.worker.is_alive():
            self.disconnect()

    def disconnect(self):
        if self.rig is not None:
            if self.worker is not None and self.worker.is_alive():
                self.root.after(200, self.disconnect)  # once the worker has stopped
                return
            rig, self.rig = self.rig, None
            rig.close()
            self.write('연결 끊음')
        self.status.config(text='연결 안 됨')
        self.start_button.config(state='disabled')
        self.check_button.config(state='normal')
        for button in self.mode_buttons:
            button.config(state='normal')

    def close(self):
        self.stop()
        if self.worker is not None and self.worker.is_alive():
            self.root.after(300, self.close)
            return
        self.disconnect()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--max-speed', type=float, default=DEFAULT_MAX_SPEED_RAD_S,
                        help='peak joint speed in rad/s (default 0.5)')
    parser.add_argument('--task-num', default='scripted',
                        help='Cyclo task number of the recording folder Task_<num>_<name>_MCAP')
    parser.add_argument('--task-name', default='TU_assembly')
    parser.add_argument('--gravity-ff', action='store_true',
                        help='use the twin servo gains for gravity feedforward (UNVERIFIED)')
    args = parser.parse_args()
    root = tk.Tk()
    App(root, args)
    root.mainloop()


if __name__ == '__main__':
    main()
