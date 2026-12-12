"""Hardware rig: the same surface as `TwinRig`, driving the real Followers.

The ROS 2 work happens in `real_bridge.py`, started inside the open_manipulator container
through `docker exec -i` (the host has no rmw_zenoh, the container has no MuJoCo). The
MuJoCo model here is used only for kinematics (IK, gravity), never stepped.

Motion is sent as setpoint streams with the twin's cruise profile, at most
`max_speed_rad_s` per joint. Preconditions (checked in `connect`): both Followers run
Follower-only with their arm_controller, joint_states are fresh, no Leader runs and nobody
else commands the Follower topics.

Values tuned in the twin (gravity feedforward gains, friction compensation, gripper
close/open, joint envelope) are UNVERIFIED on hardware.
"""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
import threading
import time
from multiprocessing.connection import Client

import cv2
import numpy as np

from omx_simulation.joints import SIDES
from omx_simulation.replay import joint_mapping
from omx_simulation.scene import Simulation

from .cameras import FIXED_CAMERAS
from .kinematics import JOINT_ENVELOPE_RAD
from .twin_rig import _cruise_profile, MIN_MOVE_S, RAMP_S

CONTAINER = 'open_manipulator'
# Measured Follower gripper above this means a block is between the fingers (UNVERIFIED).
# Right: empty close stops at the gripper_guard min -0.066, holding the T head reads 0.048
# (Task_5 demos). Left: the guard min 0.078 is within 0.005 rad of holding the U (0.083,
# Task_6 demos), so a miss cannot be told from the gripper: None = not checked.
HOLDING_MIN_RAD = {'right': -0.01, 'left': None}
# Gripper close command = the Leader fully squeezed (Task_6 left / Task_5 right demos).
# gripper_guard still clamps it to devices.json gripper_limits_rad min.
GRIPPER_CLOSE_RAD = {'left': -0.181, 'right': -0.199}
# Wrist view (undistorted px, wrist.block_blob) of the block between the fingers just
# after they stopped on it in good real demonstrations: median centre, edge angle, area,
# and the grasp pitch it holds for. Task_6 left socket top-down: 26 holds (cx IQR
# 452-456, cy IQR 212-247; pad 24-27 mm above the mat, pitch 81-87 deg). Task_5 right T
# head lean grasp: 9 holds (pitch 27-33 deg, pad ~14 mm). Starting values for
# Skills.servo_grasp (position only), to be refined on hardware. UNVERIFIED.
# Source: data/twin_validation/task2-real-20261211/demo_grasp_pixels.py
GRASP_VIEW_REFERENCE = {
    ('left', 'female'): {'cx': 454.5, 'cy': 228.0, 'angle': 2.5, 'area': 135312,
                         'pitch_deg': 84.0},
    ('right', 'male'): {'cx': 447.0, 'cy': 205.0, 'angle': -1.0, 'area': 72057,
                        'pitch_deg': 28.0},
}
CYCLO_CONTAINER = 'cyclo_intelligence'
# OMX_BRIDGE_DOMAIN overrides the domain for isolated mock tests only.
ROS_ENV = ('source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; '
           f'export ROS_DOMAIN_ID={os.environ.get("OMX_BRIDGE_DOMAIN", "30")} '
           'RMW_IMPLEMENTATION=rmw_zenoh_cpp PYTHONDONTWRITEBYTECODE=1; ')
CYCLO_ENV = ('source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; '
             f'export ROS_DOMAIN_ID={os.environ.get("OMX_BRIDGE_DOMAIN", "30")} '
             'RMW_IMPLEMENTATION=rmw_zenoh_cpp PYTHONDONTWRITEBYTECODE=1; ')
ALL_CAMERAS = ('camera1', 'camera2', 'camera3', 'camera4')
EVENTS_TOPIC = '/omx/assembly/events'
# Container path of the open_manipulator docker workspace (host: src/open_manipulator/docker/workspace).
CONTAINER_RUNS = '/workspace/assembly_runs'
HOST_RUNS = Path(__file__).resolve().parents[3] / 'src/open_manipulator/docker/workspace/assembly_runs'
WRIST_CAMERAS = {'left': 'camera1', 'right': 'camera2'}  # recorded_cameras.json mapping
RATE_HZ = 100.0
DEFAULT_MAX_SPEED_RAD_S = 0.5  # first hardware runs: half the twin's pace
GRIPPER_SPEED_RAD_S = 1.5


class Stopped(RuntimeError):
    """The bridge latched a STOP (operator button, watchdog or lost connection)."""


class RealRig:
    """Real Followers through the container bridge (robot joint frame, like TwinRig)."""

    def __init__(self, config, run_dir, max_speed_rad_s=DEFAULT_MAX_SPEED_RAD_S,
                 port=47321, log=print):
        self.config, self.log = config, log
        self.sim = Simulation(config=config)  # kinematics only
        self.to_sim, self.to_robot = joint_mapping(config.get('replay_calibration'))
        self.max_speed = float(max_speed_rad_s)
        self.port = port
        self.run_dir = Path(run_dir)
        self.key = secrets.token_hex(16)
        self.process = None
        self.connection = None
        self.stop_connection = None
        self.command = None
        self.operator_lock = threading.Lock()
        self.envelope = np.asarray(JOINT_ENVELOPE_RAD, float)
        self.holding_min_rad = dict(HOLDING_MIN_RAD)
        self.gripper_close_rad = dict(GRIPPER_CLOSE_RAD)
        refs = json.loads(Path(__file__).with_name('gripper_reference.json').read_text())
        self.grasp_midpoint_reference = {('left', 'female'): refs['left'],
                                         ('right', 'male'): refs['right']}
        self.grasp_view_reference = dict(GRASP_VIEW_REFERENCE)

    # -------------------------------------------------------------------- connection
    def start_bridge(self):
        """Start real_bridge.py inside the container; returns once it listens."""
        source = (Path(__file__).with_name('real_bridge.py')).read_text()
        command = (ROS_ENV + f'export OMX_BRIDGE_KEY={self.key}; '
                   f'python3 -u - --port {self.port} --rate-hz {RATE_HZ} '
                   f'--max-speed-rad-s {max(self.max_speed, GRIPPER_SPEED_RAD_S)}')
        script = Path(self.run_dir) / 'bridge_stdin.py'
        script.write_text(source)
        self.process = subprocess.Popen(
            ['docker', 'exec', '-i', CONTAINER, 'bash', '-c', command],
            stdin=open(script), stdout=subprocess.PIPE,
            stderr=open(self.run_dir / 'bridge.log', 'w'), text=True)
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            line = self.process.stdout.readline()
            if line.strip() == 'READY':
                break
            if self.process.poll() is not None:
                raise RuntimeError(f'bridge exited, see {self.run_dir / "bridge.log"}')
        else:
            raise RuntimeError('bridge did not start within 30 s')
        address = ('127.0.0.1', self.port)
        self.connection = Client(address, authkey=self.key.encode())
        self.stop_connection = Client(address, authkey=self.key.encode())

    def _call(self, request):
        self.connection.send(request)
        reply = self.connection.recv()
        if reply.get('error'):
            raise RuntimeError(f'bridge: {reply["error"]}')
        return reply

    def connect(self, sides=SIDES):
        """Check the ROS graph; returns a list of blocking problems (empty when ready)."""
        time.sleep(2.0)  # let joint_states and images arrive
        graph = self._call({'op': 'graph'})['graph']
        state = self._call({'op': 'state'})['state']
        problems = []
        for side in sides:
            g, s = graph[side], state.get(side)
            if s is None or s['age_s'] > 0.25:
                problems.append(f'{side}: Follower joint_states are not arriving')
            if g['arm_controller_subscribed'] < 1:
                problems.append(f'{side}: no arm_controller on the Follower command topic '
                                f'(start it Follower-only: omx.py start {side}-follower --armed)')
            if g['leader_publishers'] > 0:
                problems.append(f'{side}: the Leader is running - stop teleoperation first')
            if g['foreign_commands'] > 0:
                problems.append(f'{side}: another node is sending commands (inference?)')
        self.graph = graph
        if not problems:
            self.command = np.zeros(12)
            for side in SIDES:
                if state.get(side) and state[side]['position']:
                    i = SIDES.index(side) * 6
                    self.command[i:i + 6] = state[side]['position']
        return problems

    def _cyclo(self, *arguments):
        """One cyclo_recording.py command inside the cyclo_intelligence container."""
        source = Path(__file__).with_name('cyclo_recording.py').read_text()
        command = (CYCLO_ENV + 'python3 -u - ' + ' '.join(
            "'" + a.replace("'", "") + "'" for a in arguments))
        done = subprocess.run(['docker', 'exec', '-i', CYCLO_CONTAINER, 'bash', '-c', command],
                              input=source, capture_output=True, text=True, timeout=120)
        with open(self.run_dir / 'cyclo_recording.log', 'a') as handle:
            handle.write(done.stdout + done.stderr)
        for line in done.stdout.splitlines():
            if line.startswith('RESULT '):
                return json.loads(line[7:])
        return {'ok': False, 'message': f'no result (exit {done.returncode})'}

    def start_recording(self, task_num, task_name, instruction=''):
        """Cyclo recording (robotis_v2 episode) plus the bridge's tick/event CSVs.

        Falls back to the bridge's own MCAP bag when the Cyclo recorder is unavailable.
        """
        self.task = (str(task_num), str(task_name))
        topics = [f'/omx/{s}/follower/joint_states' for s in SIDES]
        topics += [f'/omx/{s}/follower/arm_controller/joint_trajectory' for s in SIDES]
        topics += [f'/omx/cameras/{c}/camera_info' for c in ALL_CAMERAS]
        topics += [EVENTS_TOPIC]
        result = self._cyclo('start', '--task-num', self.task[0], '--task-name', self.task[1],
                             '--instruction', instruction, '--topics', ','.join(topics))
        self.cyclo = bool(result.get('ok'))
        if not self.cyclo:
            self.log(f'Cyclo recording not started ({result.get("message")}); '
                     'recording an own MCAP bag instead')
        name = self.run_dir.name
        self._call({'op': 'record_start', 'folder': f'{CONTAINER_RUNS}/{name}',
                    'bag': not self.cyclo})
        link = self.run_dir / 'ros'
        if not link.exists():
            link.symlink_to(HOST_RUNS / name)
        return self.cyclo

    def finish_recording(self):
        """Save the Cyclo episode and add this run's extra data under <episode>/assembly/.

        Returns the episode directory (container path) or None.
        """
        try:
            self._call({'op': 'record_stop'})
        except Exception as error:
            self.log(f'bridge record_stop failed: {error}')
        if not getattr(self, 'cyclo', False):
            return None
        result = self._cyclo('finish', '--task-num', self.task[0], '--task-name', self.task[1])
        episode = result.get('episode_dir')
        if not result.get('ok') or not episode:
            self.log(f'Cyclo recording not saved: {result.get("message")}')
            return None
        # Extra data: copied (not linked: Cyclo rejects symlinks in recordings).
        tar = subprocess.Popen(
            ['tar', '-c', '--dereference', '--exclude=bridge_stdin.py', '-C',
             str(self.run_dir), '.'], stdout=subprocess.PIPE)
        subprocess.run(['docker', 'exec', '-i', CYCLO_CONTAINER, 'bash', '-c',
                        f"mkdir -p '{episode}/assembly' && tar -x -C '{episode}/assembly'"],
                       stdin=tar.stdout, check=True, timeout=120)
        tar.wait()
        return episode

    def event(self, kind, text):
        self._call({'op': 'event', 'kind': kind, 'text': text})

    def operator(self, request):
        """Request on the operator channel (STOP, status); safe from any thread."""
        with self.operator_lock:
            if self.stop_connection is None:
                raise OSError('bridge not connected')
            self.stop_connection.send(request)
            return self.stop_connection.recv()

    def stop(self, reason='operator STOP'):
        """Latch a STOP in the bridge (the UI button); safe from any thread."""
        return self.operator({'op': 'stop', 'reason': reason})

    def close(self):
        with self.operator_lock:
            for connection in (self.connection, self.stop_connection):
                try:
                    if connection is not None:
                        connection.send({'op': 'close'})
                        connection.recv()
                        connection.close()
                except (OSError, EOFError):
                    pass
            self.connection = self.stop_connection = None
        if self.process is not None:
            try:
                self.process.wait(15)
            except subprocess.TimeoutExpired:
                self.process.terminate()

    # ----------------------------------------------------------------- TwinRig surface
    def joints(self, side):
        state = self._call({'op': 'state'})
        if state['stopped']:
            raise Stopped(state['stopped'])
        s = state['state'].get(side)
        if s is None or s['age_s'] > 0.25:
            raise Stopped(f'{side} joint_states stale')
        q = np.asarray(s['position'], float)
        return q[:5].copy(), float(q[5])

    def _decode(self, name):
        reply = self._call({'op': 'image', 'name': name})['image']
        if reply is None or reply['age_s'] > 1.0:
            raise RuntimeError(f'{name}: no fresh image')
        image = cv2.imdecode(np.frombuffer(reply['jpeg'], np.uint8), cv2.IMREAD_COLOR)
        return image  # BGR

    def images(self):
        return {name: self._decode(name) for name in FIXED_CAMERAS}

    def wrist_image(self, side):
        return self._decode(WRIST_CAMERAS[side])

    def time(self):
        return time.monotonic()

    def step_for(self, seconds):
        time.sleep(seconds)

    settle = step_for

    def _check_envelope(self, points):
        for side, q in points.items():
            arm = np.asarray(q)[:, :5]
            low, high = self.envelope[:, 0], self.envelope[:, 1]
            # A pose already outside (e.g. the folded rest pose) may only move back inwards.
            i = SIDES.index(side) * 6
            start = self.command[i:i + 5]
            low, high = np.minimum(low, start), np.maximum(high, start)
            if (arm < low - 1e-6).any() or (arm > high + 1e-6).any():
                raise Stopped(f'{side}: setpoint outside the joint envelope - not sent')

    def _play(self, goals, duration, path=None, max_speed=None):
        """Send setpoints along a cruise profile; raises Stopped if the bridge stopped."""
        start = self.command.copy()
        sides = sorted({SIDES[i // 6] for i in np.flatnonzero(np.abs(goals - start) > 1e-9)})
        if path is not None:
            sides = [path[0]]
        if not sides:
            return
        arm_span = max(np.abs(goals - start)[[i * 6 + j for i in range(2) for j in range(5)]])
        grip_span = max(abs(goals[5] - start[5]), abs(goals[11] - start[11]))
        if path is not None:
            side, waypoints = path
            i = SIDES.index(side) * 6
            polyline = np.vstack([start[i:i + 5]] + [np.asarray(w, float) for w in waypoints])
            lengths = np.max(np.abs(np.diff(polyline, axis=0)), axis=1)
            arm_span = float(lengths.sum())
        speed = min(self.max_speed, max_speed or self.max_speed)
        limit = max(arm_span / speed, grip_span / GRIPPER_SPEED_RAD_S) + RAMP_S
        duration = max(limit, duration) if duration is not None else max(MIN_MOVE_S, limit)
        profile = _cruise_profile(duration, 1.0 / RATE_HZ)
        points = {}
        for side in sides:
            i = SIDES.index(side) * 6
            rows = np.repeat(start[None, i:i + 6], len(profile), axis=0)
            if path is not None:
                cumulative = np.r_[0.0, np.cumsum(lengths)]
                for k, blend in enumerate(profile):
                    arc = blend * arm_span
                    j = min(int(np.searchsorted(cumulative, arc, side='right')) - 1,
                            len(lengths) - 1)
                    f = 1.0 if lengths[j] < 1e-12 else min(1.0, (arc - cumulative[j]) / lengths[j])
                    rows[k, :5] = polyline[j] + (polyline[j + 1] - polyline[j]) * f
            else:
                rows = start[i:i + 6] + (goals[i:i + 6] - start[i:i + 6]) * profile[:, None]
            points[side] = rows
        self._check_envelope(points)
        reply = self._call({'op': 'play', 'points': points})
        for side, rows in points.items():
            i = SIDES.index(side) * 6
            self.command[i:i + 6] = rows[-1]
        if reply['stopped']:
            raise Stopped(reply['stopped'])
        self.step_for(0.15)

    def move(self, targets, duration=None, grippers=None, max_speed=None):
        """Move to robot-frame joint targets; `max_speed` can only slow the move down."""
        goals = self.command.copy()
        for side, q in targets.items():
            i = SIDES.index(side) * 6
            goals[i:i + 5] = q
        for side, g in (grippers or {}).items():
            goals[SIDES.index(side) * 6 + 5] = g
        self._play(goals, duration, max_speed=max_speed)

    def move_path(self, side, waypoints, duration=None):
        goals = self.command.copy()
        i = SIDES.index(side) * 6
        goals[i:i + 5] = waypoints[-1]
        self._play(goals, duration, path=(side, waypoints))

    def gripper(self, side, value, duration=0.5):
        self.move({}, duration, {side: value})
        self.step_for(0.2)


def new_run_dir(root):
    """data/raw/assembly_runs/<UTC>_<n>: one folder per hardware run."""
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    root = Path(root)
    for n in range(1, 100):
        folder = root / f'assembly_real_{stamp}_{n:04d}'
        if not folder.exists():
            folder.mkdir(parents=True)
            return folder
    raise RuntimeError('no free run folder')


def write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=1, default=str) + '\n')


if __name__ == '__main__':
    sys.exit('Use python3 -m omx_assembly.real_app')
