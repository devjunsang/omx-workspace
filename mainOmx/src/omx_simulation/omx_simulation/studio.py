"""Desktop launcher for local replay, ACT and reinforcement learning runs."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from pathlib import PurePosixPath
from secrets import randbits
import signal
import subprocess
import sys
from tempfile import TemporaryFile
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from .scene import PACKAGE


# Only the physics replay lets the calibrated servos, fingers and parts interact.
PHYSICS_REPLAY = '물리 재생 (기록 명령 → 서보 → 접촉)'
REPLAY_MODES = {PHYSICS_REPLAY: 'action',
                '측정 자세 표시 (물리 없음)': 'state',
                '명령 자세 표시 (물리 없음)': 'action_qpos'}
REPLAY_VIEWS = {
    '전체 작업대': ('overview',),
    '수직 상부': ('top',),
    '카메라 1 · 왼손목': ('wrist_left',),
    '카메라 2 · 오른손목': ('wrist_right',),
    '카메라 3 · 고정': ('camera3',),
    '카메라 4 · 고정': ('camera4',),
    '카메라 4분할': ('wrist_left', 'wrist_right', 'camera3', 'camera4'),
}
BLOCK_LAYOUTS = {
    '1 · 오른팔': '1',
    '2 · 왼팔': '2',
    '3 · 랜덤 (양팔)': '3',
    '녹화 에피소드 배치': 'recorded',
}


def mcap_files(folder):
    """List the MCAP files directly inside a recording directory."""
    return sorted(path for path in folder.glob('*.mcap') if path.is_file())


def open_studio():
    """Open the three simulator modes in a single local desktop window."""
    root = tk.Tk()
    Studio(root)
    print('OMX MuJoCo Studio ready', flush=True)
    root.mainloop()


class Studio:
    """Run the existing command-line modes and stream their logs to the desktop."""

    def __init__(self, root):
        self.root = root
        self.process = None
        self.active_mode = None
        self.log_file = None
        self.closing = False
        self.video = None
        self.stop_requested = False
        self.replay_controls = []
        self.preview_directory = None
        self.preview_window = None
        self.save_process = None
        self.save_cancelled = False
        root.title('OMX MuJoCo Studio')
        root.geometry('830x620')
        root.minsize(680, 540)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.tabs = ttk.Notebook(root, padding=10)
        self.tabs.pack(fill='x', padx=12, pady=(12, 0))
        candidate = PACKAGE.parents[1] / 'data/cyclo/workspace'
        self.workspace = candidate.resolve() if candidate.is_dir() else Path.cwd().resolve()
        workspace = self.workspace
        training = workspace / 'rosbag2/Task_3_task_sobin_03_MCAP/0'
        checkpoints = sorted(workspace.glob(
            'model/lerobot/act_bimanual_square*/checkpoints/*/pretrained_model/config.json'))
        checkpoint = checkpoints[-1].parent if checkpoints else ''
        output = (workspace.parent / 'simulation_runs' if candidate.is_dir()
                  else Path.cwd() / 'simulation_runs')

        replay = self.tab('에피소드 재생')
        self.replay_path = self.field(replay, '녹화 파일 또는 폴더', workspace, 'both')
        self.replay_source = self.field(replay, '형식', 'MCAP', choices=('MCAP', 'LeRobot'))
        self.replay_episode, self.replay_episode_entry = self.field(
            replay, '에피소드 번호', '0', with_widget=True)
        for selection in (self.replay_path, self.replay_source):
            selection.trace_add('write', self.update_replay_episode)
        self.update_replay_episode()
        self.replay_mode = self.field(replay, '재생 기준', PHYSICS_REPLAY,
                                      choices=tuple(REPLAY_MODES))
        self.replay_speed = self.field(replay, '재생 배속', '1.0')
        self.replay_view = self.field(replay, '저장할 시점', '전체 작업대', choices=tuple(REPLAY_VIEWS))
        playback = ttk.Frame(replay)
        playback.pack(anchor='e', pady=8)
        ttk.Button(playback, text='Viewer 열기', command=self.replay).pack(side='left', padx=4)
        for label, action in (('재생', 'play'), ('일시정지', 'pause'), ('처음으로', 'reset')):
            button = ttk.Button(playback, text=label, state='disabled',
                                command=lambda action=action: self.control_replay(action))
            button.pack(side='left', padx=4)
            self.replay_controls.append(button)
        save_controls = ttk.Frame(replay)
        save_controls.pack(fill='x')
        self.save_status = tk.StringVar(value='')
        ttk.Label(save_controls, textvariable=self.save_status).pack(side='left')
        self.save_button = ttk.Button(save_controls, text='영상 저장', command=self.save_replay)
        self.save_button.pack(side='right', padx=4)
        self.cancel_save_button = ttk.Button(save_controls, text='저장 취소',
                                             command=self.cancel_save, state='disabled')
        self.cancel_save_button.pack(side='right')

        inference = self.tab('추론 확인')
        self.checkpoint = self.field(inference, 'ACT 체크포인트', checkpoint, 'both')
        worker = self.available(output / 'act-worker.json')
        self.worker = self.field(inference, '별도 ACT 워커 (선택)', worker, 'file')
        self.act_seed = self.field(inference, '초기 자세 MCAP (선택)', self.available(training),
                                   'both')
        self.inference_seconds = self.field(inference, '시뮬레이션 길이 (초)', '10')
        self.act_hz = self.field(inference, '추론 주기 (Hz)', '20')
        self.live_inference = tk.BooleanVar(value=True)
        inference_controls = ttk.Frame(inference)
        inference_controls.pack(fill='x', pady=8)
        ttk.Checkbutton(inference_controls, text='실시간 MuJoCo Viewer',
                        variable=self.live_inference).pack(side='left')
        ttk.Button(inference_controls, text='추론 실행 및 영상 저장',
                   command=self.inference).pack(side='right')

        learn = self.tab('강화학습')
        ttk.Label(learn, text='녹화 명령을 기준으로 삽입 보상을 높이는 잔차 정책 탐색').pack(
            anchor='w', pady=(0, 4))
        self.learn_path = self.field(learn, '기준 MCAP', self.available(training), 'both')
        self.rl_steps = self.field(learn, '에피소드 스텝 수 (20 Hz)', '160')
        self.iterations = self.field(learn, '탐색 반복 수', '12')
        self.candidates = self.field(learn, '반복당 후보 수', '16')
        self.limit = self.field(learn, '보정 한계 (rad)', '0.15')
        ttk.Button(learn, text='학습 시작', command=self.learning).pack(anchor='e', pady=8)

        footer = ttk.Frame(root, padding=(14, 8))
        footer.pack(fill='both', expand=True)
        self.block_layout, layout_picker = self.field(
            footer, '블록 위치', next(iter(BLOCK_LAYOUTS)),
            choices=tuple(BLOCK_LAYOUTS), with_widget=True)
        self.layout_seed = randbits(64)
        layout_picker.bind('<<ComboboxSelected>>', self.select_block_layout)
        self.recorded_layout = self.field(footer, '녹화 배치 (작업:에피소드)', 'Task_7:0')
        self.output = self.field(footer, '결과 저장 폴더', output, 'directory')
        self.status = tk.StringVar(value='대기 중')
        bar = ttk.Frame(footer)
        bar.pack(fill='x', pady=5)
        ttk.Label(bar, textvariable=self.status).pack(side='left', fill='x', expand=True)
        ttk.Button(bar, text='영상 열기', command=self.open_video).pack(side='right', padx=5)
        self.preview_button = ttk.Button(bar, text='카메라 4대', command=self.open_camera_preview,
                                         state='disabled')
        self.preview_button.pack(side='right', padx=5)
        self.stop_button = ttk.Button(bar, text='중지', command=self.stop, state='disabled')
        self.stop_button.pack(side='right')
        window = ttk.Frame(footer)
        window.pack(fill='both', expand=True)
        self.log = tk.Text(window, height=9, wrap='word', state='disabled', background='#17212b',
                           foreground='#e1e9f0', font=('monospace', 10))
        scrollbar = ttk.Scrollbar(window, command=self.log.yview)
        self.log.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)

    @staticmethod
    def available(path):
        """Use a workspace default if the recording is present."""
        return path if path.exists() else ''

    def tab(self, title):
        """Add a mode page."""
        page = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(page, text=title)
        return page

    def field(self, parent, label, initial, browse=None, *, choices=(), with_widget=False):
        """Create a labeled setting with an optional local file chooser."""
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text=label, width=25).pack(side='left')
        value = tk.StringVar(value=self.relative(initial) if browse and initial else str(initial))
        widget = (ttk.Combobox(row, textvariable=value, values=choices, state='readonly')
                  if choices else ttk.Entry(row, textvariable=value))
        widget.pack(side='left', fill='x', expand=True)
        if browse:
            def pick(folder):
                current = self.path_for(value.get())
                initial_dir = current if current.is_dir() else current.parent
                if not initial_dir.is_dir():
                    initial_dir = self.workspace
                dialog = filedialog.askdirectory if folder else filedialog.askopenfilename
                result = dialog(parent=self.root, initialdir=initial_dir)
                if result:
                    value.set(self.relative(result))

            if browse in ('directory', 'both'):
                ttk.Button(row, text='폴더', command=lambda: pick(True)).pack(
                    side='right', padx=(8, 0))
            if browse in ('file', 'both'):
                ttk.Button(row, text='파일', command=lambda: pick(False)).pack(
                    side='right', padx=(8, 0))
        return (value, widget) if with_widget else value

    def path_for(self, path):
        """Resolve a local path against the workspace displayed by the UI."""
        return (self.workspace / Path(path.strip()).expanduser()).resolve()

    def relative(self, path):
        """Display a chosen path relative to the dataset workspace."""
        return os.path.relpath(Path(path).resolve(), self.workspace)

    def selected(self, var, *, kind):
        """Resolve and validate a recording, checkpoint, or worker selection."""
        path = self.path_for(var.get())
        if not var.get().strip() or not path.exists():
            raise ValueError('선택한 경로를 확인해 주세요.')
        if kind == 'mcap':
            if path.is_file() and path.suffix == '.mcap':
                return str(path)
            if path.is_dir() and any(path.glob('*.mcap')):
                return str(path)
        elif kind == 'lerobot':
            if path.name == 'info.json' and path.is_file():
                path = path.parent.parent if path.parent.name == 'meta' else path.parent
            if (path / 'meta/info.json').is_file():
                return str(path)
        elif kind == 'checkpoint':
            if path.is_file() and path.name == 'config.json':
                path = path.parent
            if (path / 'config.json').is_file():
                return str(path)
        elif path.is_file() and path.suffix == '.json':
            return str(path)
        raise ValueError('선택한 파일 또는 폴더가 이 모드의 형식과 맞는지 확인해 주세요.')

    def update_replay_episode(self, *_):
        """Show the recorded episode number when the MCAP selection fixes it."""
        number = None
        raw_path = self.replay_path.get().strip()
        if self.replay_source.get() == 'MCAP' and raw_path:
            try:
                path = self.path_for(raw_path)
                if path.is_file() and path.suffix == '.mcap':
                    number = path.parent.name
                    if not number.isdecimal():
                        number = path.stem.split('_', 1)[0]
                elif path.is_dir() and mcap_files(path):
                    number = path.name
            except (OSError, RuntimeError, ValueError):
                # Paths typed into the entry can be incomplete.
                pass
        if number is not None:
            self.replay_episode.set(number if number.isdecimal() else '')
            self.replay_episode_entry.state(['disabled'])
        elif self.replay_episode_entry.instate(['disabled']):
            self.replay_episode_entry.state(['!disabled'])
            if not self.replay_episode.get():
                self.replay_episode.set('0')

    def replay_mcap_path(self):
        """Resolve a task folder to one episode without dropping rosbag segments."""
        raw_path = self.replay_path.get().strip()
        path = self.path_for(raw_path)
        if raw_path and path.is_file() and path.suffix == '.mcap':
            return path
        if not raw_path or not path.is_dir():
            raise ValueError('MCAP 파일 또는 녹화 폴더를 선택해 주세요.')

        files = mcap_files(path)
        if not files:
            number = self.replay_episode.get().strip()
            if not number.isdecimal():
                raise ValueError('에피소드 번호는 0 이상의 정수로 입력해 주세요.')
            path = path / str(int(number))
            files = mcap_files(path)
            if not files:
                raise ValueError(f'{self.relative(path)}에서 MCAP 파일을 찾지 못했습니다.')
        if (path / 'metadata.yaml').is_file():
            return path
        if len(files) == 1:
            return files[0]
        raise ValueError(f'{self.relative(path)}에 MCAP 파일이 여러 개 있습니다. '
                         'metadata.yaml이 있는 폴더를 선택하거나 MCAP 파일을 직접 선택해 주세요.')

    def replay_arguments(self):
        """Use the same episode and timing for interactive replay and export."""
        source = self.replay_source.get().lower()
        if source == 'mcap':
            path = str(self.replay_mcap_path())
            selection = ['--mcap', path]
        else:
            path = self.selected(self.replay_path, kind=source)
            selection = ['--lerobot', path, '--episode', self.replay_episode.get()]
        return [*selection, '--mode',
                REPLAY_MODES[self.replay_mode.get()], '--speed', self.replay_speed.get(),
                *self.block_arguments()]

    def select_block_layout(self, _event):
        """Resample when random placement is selected again."""
        if BLOCK_LAYOUTS[self.block_layout.get()] == '3':
            self.layout_seed = randbits(64)

    def block_arguments(self):
        """Share one layout across the viewer, video export, ACT and RL."""
        layout = BLOCK_LAYOUTS[self.block_layout.get()]
        if layout == 'recorded':
            # Start poses measured from that episode's fixed-camera start frames.
            return ['--recorded-layout', self.recorded_layout.get().strip()]
        argv = ['--block-layout', layout]
        if layout == '3':
            argv.extend(['--layout-seed', str(self.layout_seed)])
        return argv

    def replay(self):
        """Launch the native replay viewer."""
        def command(run):
            return ['viewer', *self.replay_arguments(), '--studio-controls',
                    '--camera-preview', str(run)]

        self.launch('replay', command, gl='glfw')

    def save_replay(self):
        """Export a replay MP4 only after the user chooses a destination."""
        if self.save_process is not None:
            return
        try:
            argv = self.replay_arguments()
            target_dir = self.path_for(self.output.get())
            stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
            filename = filedialog.asksaveasfilename(
                parent=self.root, title='리플레이 영상 저장',
                initialdir=target_dir if target_dir.is_dir() else self.workspace,
                initialfile=f'replay-{stamp}.mp4', defaultextension='.mp4',
                filetypes=(('MP4 영상', '*.mp4'),), confirmoverwrite=False)
            if not filename:
                return
            path = Path(filename)
            if path.suffix.lower() != '.mp4' or path.exists():
                raise ValueError('기존 영상과 다른 .mp4 이름을 지정해 주세요.')
            for camera in REPLAY_VIEWS[self.replay_view.get()]:
                argv.extend(('--camera', camera))
            env = dict(os.environ, MUJOCO_GL='egl')
            env.setdefault('OPENBLAS_NUM_THREADS', '1')
            log = TemporaryFile(mode='w+t', encoding='utf-8')
            try:
                self.save_process = subprocess.Popen(
                    [sys.executable, '-B', '-m', 'omx_simulation', 'replay',
                     *argv, '--video-file', str(path)],
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    env=env, start_new_session=True)
            except OSError:
                log.close()
                raise
            self.save_log = log
            self.save_path = path
            self.save_cancelled = False
            self.save_status.set('영상 저장 중…')
            self.save_button.configure(state='disabled')
            self.cancel_save_button.configure(state='normal')
            self.root.after(100, self.poll_save)
        except (ValueError, OSError) as exc:
            messagebox.showerror('영상 저장 오류', str(exc), parent=self.root)

    def poll_save(self):
        """Publish the result of an independent replay export."""
        code = self.save_process.poll()
        if code is None:
            self.root.after(100, self.poll_save)
            return
        self.save_log.seek(0)
        self.write_log(self.save_log.read())
        self.save_log.close()
        self.save_process = None
        self.save_button.configure(state='normal')
        self.cancel_save_button.configure(state='disabled')
        if code == 0 and self.save_path.is_file():
            self.video = self.save_path
            self.save_status.set('영상 저장 완료')
        elif self.save_cancelled:
            self.save_status.set('영상 저장 취소됨')
        else:
            self.save_status.set('영상 저장 실패 · 아래 로그 확인')
        self.finish_close()

    def cancel_save(self):
        """Interrupt the export and allow its temporary file to be cleaned up."""
        process = self.save_process
        if process is not None and process.poll() is None:
            self.save_cancelled = True
            self.cancel_save_button.configure(state='disabled')
            self.save_status.set('영상 저장 취소 중…')
            process.send_signal(signal.SIGINT)
            self.root.after(2500, self.terminate_process, process)

    def inference(self):
        """Use a local checkpoint or separate LeRobot worker."""
        def command(run):
            model = self.inference_model(run)
            seed = (['--initial-mcap', self.selected(self.act_seed, kind='mcap')]
                    if self.act_seed.get().strip() else [])
            live = ['--live'] if self.live_inference.get() else []
            self.video = run / 'inference.mp4'
            return ['act', *model, *seed, *live, '--hz', self.act_hz.get(),
                    *self.block_arguments(),
                    '--duration-s', self.inference_seconds.get(), '--stop-on-stdin-close',
                    '--camera-preview', str(run),
                    '--output', str(run / 'report.json'), '--video-output', str(self.video)]

        self.launch('inference', command, gl='glfw' if self.live_inference.get() else 'egl')

    def inference_model(self, run):
        """Resolve a local checkpoint or fill its place in a worker command."""
        if not self.worker.get().strip():
            return ['--checkpoint', self.selected(self.checkpoint, kind='checkpoint')]
        path = Path(self.selected(self.worker, kind='worker'))
        argv = json.loads(path.read_text())
        if not isinstance(argv, list) or not argv or not all(isinstance(arg, str) for arg in argv):
            raise ValueError('ACT 워커 파일에는 명령 인수의 JSON 배열이 필요합니다.')
        if '{workspace_checkpoint}' in argv or '{checkpoint}' in argv:
            checkpoint = Path(self.selected(self.checkpoint, kind='checkpoint'))
            args = {'{checkpoint}': str(checkpoint)}
            if '{workspace_checkpoint}' in argv:
                relative = checkpoint.relative_to(self.workspace)
                args['{workspace_checkpoint}'] = str(PurePosixPath('/workspace', *relative.parts))
            path = run / 'act-worker.json'
            path.write_text(json.dumps([args.get(arg, arg) for arg in argv]))
        return ['--worker-command', str(path)]

    def learning(self):
        """Train entirely inside MuJoCo and save a run report."""
        def command(run):
            self.video = run / 'best-rollout.mp4'
            source = self.selected(self.learn_path, kind='mcap')
            return ['rl', '--mcap', source, '--output', str(run / 'training'),
                    '--steps', self.rl_steps.get(), '--iterations', self.iterations.get(),
                    '--candidates', self.candidates.get(), '--limit-rad', self.limit.get(),
                    '--video-output', str(self.video), *self.block_arguments()]

        self.launch('training', command, gl='egl')

    def launch(self, name, command, *, gl):
        """Start one isolated child process with a per-run log."""
        if self.process is not None:
            messagebox.showinfo('실행 중', '현재 작업이 끝나거나 중지된 뒤 실행해 주세요.')
            return
        try:
            base = self.output.get().strip()
            if not base:
                raise ValueError('결과 저장 폴더를 선택해 주세요.')
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            run = self.path_for(base) / f'{name}-{stamp}'
            self.video = None
            run.mkdir(parents=True, exist_ok=False)
            try:
                argv = command(run)
            except (ValueError, OSError):
                if not any(run.iterdir()):
                    run.rmdir()
                raise
            log = run / 'run.log'
            env = dict(os.environ, MUJOCO_GL=gl, PYTHONUNBUFFERED='1', HF_HUB_OFFLINE='1')
            env.setdefault('OPENBLAS_NUM_THREADS', '1')
            stdin = subprocess.PIPE if name in ('replay', 'inference') else subprocess.DEVNULL
            with log.open('xb') as stream:
                self.process = subprocess.Popen(
                    [sys.executable, '-B', '-m', 'omx_simulation', *argv],
                    stdin=stdin, stdout=stream, stderr=subprocess.STDOUT,
                    env=env, start_new_session=True)
            self.log_file = log.open(encoding='utf-8', errors='replace')
            self.active_mode = name
            self.close_camera_preview()
            self.preview_directory = run if name in ('replay', 'inference') else None
            self.preview_button.configure(state='normal' if self.preview_directory else 'disabled')
            self.stop_requested = False
            self.status.set('실행 중')
            self.stop_button.configure(state='normal')
            for button in self.replay_controls:
                button.configure(state='normal' if name == 'replay' else 'disabled')
            self.write_log(f'결과 폴더  {run}\n')
            self.root.after(100, self.poll)
        except (ValueError, OSError) as exc:
            messagebox.showerror('실행 오류', str(exc), parent=self.root)

    def write_log(self, text):
        """Append process output in the UI thread."""
        self.log.configure(state='normal')
        self.log.insert('end', text)
        self.log.see('end')
        self.log.configure(state='disabled')

    def control_replay(self, action):
        """Send a playback button event to the current viewer."""
        if self.process is not None and self.process.stdin is not None:
            try:
                self.process.stdin.write((action + '\n').encode())
                self.process.stdin.flush()
            except (BrokenPipeError, OSError):
                self.status.set('Viewer가 닫혔습니다.')

    def poll(self):
        """Tail the run log and reap the process after it exits."""
        self.write_log(self.log_file.read())
        result = self.process.poll()
        if result is None:
            self.root.after(100, self.poll)
            return
        self.write_log(self.log_file.read())
        self.log_file.close()
        if self.process.stdin is not None:
            self.process.stdin.close()
        self.process = None
        self.active_mode = None
        self.status.set('중지됨' if self.stop_requested else ('완료' if not result else '실행 실패'))
        self.stop_button.configure(state='disabled')
        for button in self.replay_controls:
            button.configure(state='disabled')
        self.finish_close()

    def stop(self):
        """Stop the current process group, including any policy worker."""
        process = self.process
        if process is None or self.stop_requested:
            return
        self.stop_requested = True
        self.status.set('중지 중')
        if self.active_mode == 'inference':
            # Let the runner finish encoding the frames it has produced.
            process.stdin.close()
            self.root.after(15000, self.terminate_process, process)
        else:
            self.terminate_process(process)

    def terminate_process(self, process):
        """Terminate a child that has not exited on its own."""
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                return

            def force():
                if process.poll() is not None:
                    return
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    return

            self.root.after(2500, force)

    def close(self):
        """Close the desktop window after any running child has stopped."""
        self.close_camera_preview()
        self.closing = True
        self.stop()
        self.cancel_save()
        self.finish_close()

    def finish_close(self):
        """Destroy the window after both playback and export have stopped."""
        if self.closing and self.process is None and self.save_process is None:
            self.root.destroy()

    def open_video(self):
        """Open the most recent MP4 in the desktop player."""
        if self.video and self.video.is_file():
            try:
                subprocess.Popen(['xdg-open', str(self.video)], start_new_session=True)
            except OSError as exc:
                messagebox.showerror('영상 열기 오류', str(exc), parent=self.root)
        else:
            messagebox.showinfo('영상 열기', '영상 저장이 끝나면 열 수 있습니다.')

    def open_camera_preview(self):
        """Request the four camera feeds and open their live mosaic."""
        if self.preview_window is not None:
            self.preview_window.lift()
            return
        if self.preview_directory is None:
            return
        if self.process is not None:
            (self.preview_directory / 'camera-preview.request').touch()
        window = tk.Toplevel(self.root)
        window.title('MuJoCo 카메라 4대')
        window.protocol('WM_DELETE_WINDOW', self.close_camera_preview)
        self.preview_window = window
        self.preview_label = ttk.Label(window, text='카메라 영상 대기 중…', anchor='center')
        self.preview_label.pack(padx=10, pady=10)
        self.preview_image = None
        self.preview_mtime = None
        self.refresh_camera_preview(window)

    def refresh_camera_preview(self, window):
        """Display the most recent complete image without blocking the runner."""
        if window is not self.preview_window:
            return
        image_path = self.preview_directory / 'camera-preview.png'
        try:
            changed = image_path.stat().st_mtime_ns
            if changed != self.preview_mtime:
                self.preview_image = tk.PhotoImage(data=image_path.read_bytes(), format='png')
                self.preview_label.configure(image=self.preview_image, text='')
                self.preview_mtime = changed
        except (FileNotFoundError, tk.TclError):
            pass
        if self.process is not None:
            self.root.after(125, self.refresh_camera_preview, window)
        elif self.preview_image is None:
            self.preview_label.configure(text='이 실행에서 표시할 카메라 영상이 없습니다.')
        else:
            window.title('MuJoCo 카메라 4대 · 마지막 프레임')

    def close_camera_preview(self):
        """Stop camera preview rendering when its window is closed."""
        if self.preview_window is not None:
            (self.preview_directory / 'camera-preview.request').unlink(missing_ok=True)
            self.preview_window.destroy()
            self.preview_window = None
            self.preview_image = None
