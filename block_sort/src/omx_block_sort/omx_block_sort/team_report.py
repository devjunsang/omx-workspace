"""녹화 에피소드 → 팀 OMX 모니터와 같은 Excel 보고서.

팀 저장소(omx_team_ws) subOmx/src/monitor 의 보고서 코드(session_report.export_session)를 그대로 쓴다.
코드는 tools/team_monitor/ 에 origin/main 사본으로 두고(SOURCE.txt에 커밋), 여기서는 입력만 만든다:

  report/<데이터셋>/episode_XXXX/
    telemetry.jsonl   팀 형식 원본 기록: start · joint_state · command · load · motor_telemetry · stop
    frames.jsonl      영상 프레임 시각
    hand.mp4          손목 카메라 (팀 이름: 핸드 = front)
    top.mp4           상단 카메라 (탑뷰)
    report.xlsx       팀 보고서 (요약 · 시간 탐색 · 관절 상태 · 조작 명령 · 부하 데이터 · 모터 요약 · 모터 원본 · 전류 데이터)

값 출처 (팀 모니터와 같음):
  joint_state  = HDF5 observations/qpos·qvel (팔로워 /joint_states를 30 Hz로 기록한 것)
  command      = HDF5 action (그 프레임에 팔로워에 보낸 명령)
  load·motor   = 팔로워 /dynamic_joint_states (launch/follower.launch.py telemetry:=true)
                 ID11–13 Present Load(%), ID14–16 Present Current(mA)·전압·온도. 디코딩은 팀 motor_telemetry.
차이: 팀 모니터의 ROS 헤더 시각 대신 joint_state·command 시각은 녹화 PC 시스템 시각(clock_type=system_time).
HDF5 원본은 읽기만 한다.
"""
import json
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import h5py
import numpy as np
from .paths import WS

TEAM_DIR = os.path.join(WS, 'tools', 'team_monitor')
REPORT_ROOT = os.path.join(WS, 'report')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
VIEWS = {'front': 'wrist', 'top': 'top'}          # 팀 영상 이름 → 우리 카메라 이름


def _team():
    if TEAM_DIR not in sys.path:
        sys.path.insert(0, TEAM_DIR)
    import motor_telemetry
    import session_report
    return motor_telemetry, session_report


def available():
    return os.path.exists(os.path.join(TEAM_DIR, 'session_report.py'))


class MotorLog:
    """/dynamic_joint_states 를 계속 받아 둔다 (최근 max_sec초). 녹화 저장 때 그 구간만 꺼냄."""

    def __init__(self, max_sec=180):
        self.mt, _ = _team()
        self.buf = deque(maxlen=int(max_sec * 300))
        self.lock = threading.Lock()
        self.n = 0

    def on_msg(self, msg):
        wall_ns = time.time_ns()
        rows = list(self.mt.decode(msg))
        load = self.mt.load_percent(rows)
        stamp = [msg.header.stamp.sec, msg.header.stamp.nanosec]
        with self.lock:
            self.buf.append((wall_ns, stamp, rows, load))
            self.n += 1

    def between(self, t0_ns, t1_ns):
        with self.lock:
            return [e for e in self.buf if t0_ns <= e[0] <= t1_ns]

    def has_load(self):
        with self.lock:
            return any(e[3] for e in list(self.buf)[-20:])


def _ev(kind, elapsed_ns, **payload):
    return {'kind': kind, 'elapsed_ns': int(elapsed_ns), **payload}


def build(h5_path, motor_events, t0_wall_s, out_root=REPORT_ROOT):
    """HDF5 + 그 구간 모터 기록 → report/<데이터셋>/<에피소드>/report.xlsx. 경로를 돌려줌."""
    import cv2
    _, session_report = _team()
    ds = os.path.basename(os.path.dirname(os.path.abspath(h5_path)))
    ep = os.path.splitext(os.path.basename(h5_path))[0]
    d = Path(out_root) / ds / ep
    d.mkdir(parents=True, exist_ok=True)
    for name in ('telemetry.jsonl', 'frames.jsonl', 'hand.mp4', 'top.mp4', 'report.xlsx'):
        (d / name).unlink(missing_ok=True)       # 같은 에피소드 다시 만들 때 (팀 코드는 'x' 모드)

    with h5py.File(h5_path, 'r') as f:
        q = f['observations/qpos'][:].astype(float)
        v = f['observations/qvel'][:].astype(float)
        a = f['action'][:].astype(float)
        fps = float(f.attrs.get('fps', 30))
        t = f['timestamp'][:] if 'timestamp' in f else np.arange(len(q)) / fps
        imgs = {view: f[f'observations/images/{cam}'][:] for view, cam in VIEWS.items()
                if f'observations/images/{cam}' in f}
    t0_ns = int(round(t0_wall_s * 1e9))
    el = [int(round(x * 1e9)) for x in t]          # 첫 프레임 기준 경과 ns
    events = [_ev('start', 0, mode='real', trigger_rad=None,
                  utc=datetime.fromtimestamp(t0_wall_s, timezone.utc).isoformat())]
    for i in range(len(q)):
        wall = t0_ns + el[i]
        sec, ns = divmod(wall, 1_000_000_000)
        rows = []
        for j, name in enumerate(JOINTS):
            rows.append({'schema_version': 1, 'source': 'follower', 'joint': name,
                         'stamp_sec': sec, 'stamp_nanosec': ns, 'received_utc_ns': wall,
                         'clock_type': 'system_time',
                         'position': float(q[i, j]), 'position_validity': 'valid',
                         'velocity': float(v[i, j]), 'velocity_validity': 'valid',
                         'effort': None, 'effort_validity': 'missing'})
        events.append(_ev('joint_state', el[i], samples=rows))
        events.append(_ev('command', el[i], ros_stamp=[sec, ns], frame_id='', joint_names=JOINTS,
                          points=[{'time_from_start': [0, 0], 'positions': [float(x) for x in a[i]],
                                   'velocities': [], 'accelerations': [], 'effort': []}],
                          source='follower'))
    for wall, stamp, rows, load in motor_events:
        e = wall - t0_ns
        events.append(_ev('load', e, ros_stamp=stamp, signed_percent=load, source='follower'))
        events.append(_ev('motor_telemetry', e, schema_version=1, ros_stamp=stamp, source='follower',
                          received_monotonic_ns=wall, samples=rows))
    events.append(_ev('stop', el[-1] if el else 0))
    events.sort(key=lambda x: (x['elapsed_ns'], x['kind'] == 'stop'))
    with (d / 'telemetry.jsonl').open('x', encoding='utf-8') as out:
        for e in events:
            out.write(json.dumps(e, separators=(',', ':'), allow_nan=False) + '\n')

    camera_errors = {}
    with (d / 'frames.jsonl').open('x', encoding='utf-8') as man:
        for view, frames in imgs.items():
            name = 'hand.mp4' if view == 'front' else 'top.mp4'
            h, w = frames.shape[1:3]
            vw = None
            for cc in ('mp4v', 'avc1'):                 # 팀은 avc1(H.264)이지만 이 PC의 OpenCV엔 없음 → mp4v
                vw = cv2.VideoWriter(str(d / name), cv2.VideoWriter_fourcc(*cc), fps, (w, h))
                if vw.isOpened():
                    break
                vw.release()
                vw = None
            if vw is None:
                camera_errors[view] = 'MP4 encoder unavailable'
                continue
            for i, img in enumerate(frames):
                vw.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                man.write(json.dumps({'view': view, 'elapsed_ns': el[i], 'frame': i,
                                      'video_seconds': i / fps}, separators=(',', ':')) + '\n')
            vw.release()
    session_report.export_session(d, cv2, {}, camera_errors, None)
    return d / 'report.xlsx'


def build_async(h5_path, motor_events, t0_wall_s, log=None):
    """build()를 낮은 우선순위 자식 프로세스에서 실행 (녹화 루프와 GIL·CPU를 나누지 않게).
    같은 프로세스 스레드로 돌리면 다음 녹화의 30 Hz 루프가 밀려 프레임 간격이 50–200 ms로 벌어졌음 (v4 실측)."""
    import pickle
    import subprocess
    import tempfile
    fd, job = tempfile.mkstemp(prefix='team_report_', suffix='.pkl')
    with os.fdopen(fd, 'wb') as f:
        pickle.dump((os.path.abspath(h5_path), motor_events, t0_wall_s), f)
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return subprocess.Popen(['nice', '-n', '15', sys.executable, '-m', 'omx_block_sort.team_report', job],
                            cwd=pkg_root, stdout=log, stderr=subprocess.STDOUT if log else None,
                            start_new_session=True)


if __name__ == '__main__':
    import pickle
    job = sys.argv[1]
    with open(job, 'rb') as f:
        h5_path, mev, t0 = pickle.load(f)
    os.unlink(job)
    try:
        out = build(h5_path, mev, t0)
        print(f'[real_view] 보고서: {out} (모터 기록 {len(mev)}개)', flush=True)
    except Exception as e:  # noqa: BLE001 — 보고서 실패해도 HDF5 원본은 이미 저장됨
        print(f'[real_view] 보고서 실패 {h5_path}: {e!r}', flush=True)
        sys.exit(1)
