"""ROS 2 side of the hardware rig: runs INSIDE the open_manipulator container.

The controller (host Python with MuJoCo/SciPy) talks to this process over a local
socket; this process is the only one touching ROS. It needs only rclpy, numpy and the
standard library, so it is streamed into the container through `docker exec -i`
(no file or package is installed there).

Duties
- latest Follower joint_states (both sides) and JPEG camera frames on request;
- plays joint setpoint streams at a fixed rate as single-point JointTrajectory messages on
  /omx/<side>/follower/arm_controller/joint_trajectory (same form as the Leader stream);
- per tick safety: latched STOP, stale joint_states, foreign commands on the topic,
  tracking error, setpoint jumps, controller connection lost -> hold the measured pose
  and refuse further motion for the rest of the session (no automatic restart);
- publishes controller events on /omx/assembly/events (std_msgs/String, JSON) so the
  Cyclo recording MCAP carries them;
- writes a per-tick CSV of command / measured position / velocity / effort and an event
  CSV; records its own MCAP bag only when the Cyclo recorder is not available.

The software STOP does not replace the physical power cut / E-Stop.
"""
import argparse
import csv
import os
import signal
import subprocess
import sys
import threading
import time
from multiprocessing.connection import Listener

import numpy as np

TAG = 'omx_assembly'
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
SIDES = ('left', 'right')
CAMERAS = ('camera1', 'camera2', 'camera3', 'camera4')
EVENTS_TOPIC = '/omx/assembly/events'


def log(text):
    print(f'[bridge] {text}', file=sys.stderr, flush=True)


class Bridge:
    def __init__(self, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory

        self.args = args
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node('omx_assembly_bridge')
        self.lock = threading.Lock()
        self.state = {side: None for side in SIDES}  # (pos, vel, eff, monotonic)
        self.images = {name: None for name in CAMERAS}  # (jpeg bytes, monotonic, stamp)
        self.foreign = {side: 0 for side in SIDES}
        self.stopped = None  # reason once a STOP latched
        self.trajectory_type = JointTrajectory
        self.string_type = String
        self.events_publisher = self.node.create_publisher(String, EVENTS_TOPIC, 50)
        self.publishers = {}
        for side in SIDES:
            self.node.create_subscription(JointState, f'/omx/{side}/follower/joint_states',
                                          lambda m, s=side: self._state(s, m),
                                          qos_profile_sensor_data)
            self.node.create_subscription(JointTrajectory, self.command_topic(side),
                                          lambda m, s=side: self._command(s, m), 10)
        for name in CAMERAS:
            self.node.create_subscription(CompressedImage,
                                          f'/omx/cameras/{name}/image_raw/compressed',
                                          lambda m, n=name: self._image(n, m),
                                          qos_profile_sensor_data)
        self.stop_lock = threading.Lock()  # a STOP finishes before the recording closes
        self.publish_lock = threading.Lock()  # two arm connections may play at once
        self.record_lock = threading.Lock()
        self.spin = threading.Thread(target=self._spin, daemon=True)
        self.spin.start()
        self.recorder = None
        self.ticks = None
        self.tick_file = None

    def _spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:  # shutdown while spinning
            pass

    # ------------------------------------------------------------------ subscriptions
    @staticmethod
    def command_topic(side):
        return f'/omx/{side}/follower/arm_controller/joint_trajectory'

    def _state(self, side, msg):
        names = list(msg.name)
        if not set(JOINTS).issubset(names):
            return
        index = [names.index(j) for j in JOINTS]

        def pick(values):
            values = list(values)
            if len(values) != len(names):
                return None  # not published (e.g. no effort state interface)
            return [float(values[i]) for i in index]

        with self.lock:
            self.state[side] = (pick(msg.position), pick(msg.velocity), pick(msg.effort),
                                time.monotonic())

    def _command(self, side, msg):
        if msg.header.frame_id != TAG:
            with self.lock:
                self.foreign[side] += 1

    def _image(self, name, msg):
        with self.lock:
            self.images[name] = (bytes(msg.data), time.monotonic(),
                                 msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)

    # ------------------------------------------------------------------------ queries
    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            out = {}
            for side, value in self.state.items():
                if value is None:
                    out[side] = None
                else:
                    pos, vel, eff, stamp = value
                    out[side] = {'position': pos, 'velocity': vel, 'effort': eff,
                                 'age_s': now - stamp}
            return out

    def graph(self):
        out = {}
        for side in SIDES:
            topic = self.command_topic(side)
            subscribers = self.node.get_subscriptions_info_by_topic(topic)
            controllers = [i for i in subscribers if i.node_name == 'arm_controller']
            if not controllers and any(i.node_name == 'gripper_guard' for i in subscribers):
                # omx_dual_teleop gripper_guard relays this topic (gripper clamped) to the
                # controller on guarded_joint_trajectory; commands keep passing through it.
                controllers = [i for i in self.node.get_subscriptions_info_by_topic(
                    f'/omx/{side}/follower/guarded_joint_trajectory')
                    if i.node_name == 'arm_controller']
            out[side] = {
                'arm_controller_subscribed': len(controllers),
                'command_publishers': self.node.count_publishers(topic)
                - (1 if side in self.publishers else 0),
                'leader_publishers': self.node.count_publishers(f'/omx/{side}/leader/joint_states'),
                'state_publishers': self.node.count_publishers(f'/omx/{side}/follower/joint_states'),
                'foreign_commands': self.foreign[side]}
        return out

    def image(self, name):
        with self.lock:
            value = self.images.get(name)
        if value is None:
            return None
        data, stamp, ros_stamp = value
        return {'jpeg': data, 'age_s': time.monotonic() - stamp, 'stamp': ros_stamp}

    # ------------------------------------------------------------------------- motion
    def _send(self, side, q):
        from trajectory_msgs.msg import JointTrajectoryPoint
        with self.publish_lock:
            if side not in self.publishers:
                self.publishers[side] = self.node.create_publisher(
                    self.trajectory_type, self.command_topic(side), 10)
                time.sleep(0.3)  # let discovery settle before the first setpoint
        msg = self.trajectory_type()
        msg.header.frame_id = TAG  # lets every watchdog tell our commands from others
        # header.stamp stays zero (= start now). A 'now' stamp with time_from_start 0 is
        # rejected by the JointTrajectoryController as a trajectory that ends in the past.
        msg.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        msg.points = [point]  # immediate setpoint, the same form as the Leader stream
        self.publishers[side].publish(msg)

    def stop(self, reason):
        """Latch the STOP and hold every commanded side at its measured pose."""
        with self.lock:
            first = self.stopped is None
            if first:
                self.stopped = reason
        if not first:
            return
        with self.stop_lock:
            self._hold(reason)

    def _hold(self, reason):
        log(f'STOP: {reason}')
        self._event('stop', reason)
        state = self.snapshot()
        period = 1.0 / self.args.rate_hz
        for _ in range(int(0.5 * self.args.rate_hz)):
            for side in list(self.publishers):
                if state.get(side) and state[side]['position']:
                    self._send(side, state[side]['position'])
            time.sleep(period)
        self._event('held', 'measured pose held for 0.5 s')

    def check(self, side, q, previous, state):
        if self.stopped:
            return f'stopped ({self.stopped})'
        if state is None or state['age_s'] > self.args.stale_s:
            return f'{side} joint_states stale'
        if self.foreign[side]:
            return f'{side}: foreign command on the Follower topic (another controller)'
        measured = np.array(state['position'])
        if np.abs(q[:5] - measured[:5]).max() > self.args.max_error_rad:
            return (f'{side}: tracking error {np.abs(q[:5] - measured[:5]).max():.3f} rad '
                    f'above {self.args.max_error_rad} rad')
        if previous is not None:
            jump = np.abs(q - previous)
            limit = self.args.max_speed_rad_s * 1.5 / self.args.rate_hz + 1e-3
            if jump[:5].max() > limit:
                return f'{side}: setpoint jump {jump[:5].max():.4f} rad > {limit:.4f} rad'
        return None

    def play(self, points, connection=None):
        """Play {side: (N, 6) setpoints} at rate_hz; returns None or the stop reason."""
        sides = list(points)
        n = len(next(iter(points.values())))
        period = 1.0 / self.args.rate_hz
        previous = {side: self.last.get(side) for side in sides}
        start = time.monotonic()
        for k in range(n):
            if connection is not None and k % 5 == 0 and connection.poll(0):
                # The controller never sends while waiting for a play: readable = closed.
                self.stop('controller connection lost during a move')
                return self.stopped
            state = self.snapshot()
            for side in sides:
                q = np.asarray(points[side][k], float)
                problem = self.check(side, q, previous[side], state.get(side))
                if problem:
                    self.stop(problem)
                    return self.stopped
                self._send(side, q)
                self._tick(side, q, state[side])
                previous[side] = q
                self.last[side] = q
            delay = start + (k + 1) * period - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        return None

    # ----------------------------------------------------------------------- recording
    def record_start(self, folder, bag):
        os.makedirs(folder, exist_ok=False)
        if bag:  # fallback when the Cyclo recorder is unavailable
            topics = [f'/omx/{s}/follower/joint_states' for s in SIDES]
            topics += [self.command_topic(s) for s in SIDES]
            topics += [f'/omx/cameras/{c}/image_raw/compressed' for c in CAMERAS]
            topics += [f'/omx/cameras/{c}/camera_info' for c in CAMERAS]
            topics += [EVENTS_TOPIC]
            self.recorder = subprocess.Popen(
                ['ros2', 'bag', 'record', '-s', 'mcap', '-o', os.path.join(folder, 'bag'),
                 *topics],
                stdout=subprocess.DEVNULL, stderr=open(os.path.join(folder, 'rosbag.log'), 'w'),
                start_new_session=True)
        self.tick_file = open(os.path.join(folder, 'ticks.csv'), 'x', newline='')
        self.ticks = csv.writer(self.tick_file)
        self.ticks.writerow(['ros_time_s', 'side', *[f'cmd.{j}' for j in JOINTS],
                             *[f'pos.{j}' for j in JOINTS], *[f'vel.{j}' for j in JOINTS],
                             *[f'effort.{j}' for j in JOINTS], 'state_age_s'])
        self.events_file = open(os.path.join(folder, 'events.csv'), 'x', newline='')
        self.events = csv.writer(self.events_file)
        self.events.writerow(['ros_time_s', 'kind', 'text'])
        log(f'recording to {folder}')

    def _ros_time(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _tick(self, side, q, state):
        if self.ticks is None or self.tick_file.closed:
            return
        nan = [float('nan')] * 6
        with self.record_lock:
            self._tick_row(side, q, state, nan)

    def _tick_row(self, side, q, state, nan):
        if self.ticks is None or self.tick_file.closed:
            return
        self.ticks.writerow([f'{self._ros_time():.6f}', side, *[f'{v:.5f}' for v in q],
                             *[f'{v:.5f}' for v in (state['position'] or nan)],
                             *[f'{v:.5f}' for v in (state['velocity'] or nan)],
                             *[f'{v:.5f}' for v in (state['effort'] or nan)],
                             f'{state["age_s"]:.4f}'])

    def _event(self, kind, text):
        import json
        msg = self.string_type()
        msg.data = json.dumps({'ros_time_s': self._ros_time(), 'kind': kind, 'text': text})
        self.events_publisher.publish(msg)
        with self.record_lock:
            if self.ticks is not None and not self.events_file.closed:
                self.events.writerow([f'{self._ros_time():.6f}', kind, text])
                self.events_file.flush()

    def record_stop(self):
        with self.stop_lock:
            self._record_stop()

    def _record_stop(self):
        if self.recorder is not None and self.recorder.poll() is None:
            os.killpg(self.recorder.pid, signal.SIGINT)
            try:
                self.recorder.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.recorder.pid, signal.SIGTERM)
        for handle in (self.tick_file, getattr(self, 'events_file', None)):
            if handle is not None and not handle.closed:
                handle.close()

    # -------------------------------------------------------------------------- server
    def handle(self, connection, controller):
        while True:
            try:
                request = connection.recv()
            except (EOFError, OSError):
                if controller:
                    self.stop('controller connection lost')
                return
            op = request.get('op')
            try:
                if op == 'state':
                    reply = {'state': self.snapshot(), 'stopped': self.stopped}
                elif op == 'graph':
                    reply = {'graph': self.graph(), 'stopped': self.stopped}
                elif op == 'image':
                    reply = {'image': self.image(request['name'])}
                elif op == 'play':
                    reply = {'stopped': self.play(request['points'], connection)}
                elif op == 'stop':
                    self.stop(request.get('reason', 'operator STOP'))
                    reply = {'stopped': self.stopped}
                elif op == 'record_start':
                    self.record_start(request['folder'], request.get('bag', False))
                    reply = {'ok': True}
                elif op == 'record_stop':
                    self.record_stop()
                    reply = {'ok': True}
                elif op == 'event':
                    self._event(request.get('kind', 'note'), request.get('text', ''))
                    reply = {'ok': True}
                elif op == 'close':
                    connection.send({'ok': True})
                    return
                else:
                    reply = {'error': f'unknown op {op}'}
            except Exception as error:  # report, never crash the server loop
                reply = {'error': f'{type(error).__name__}: {error}'}
            connection.send(reply)

    def serve(self):
        self.last = {}
        listener = Listener(('127.0.0.1', self.args.port), authkey=os.environ['OMX_BRIDGE_KEY'].encode())
        log(f'listening on 127.0.0.1:{self.args.port}')
        print('READY', flush=True)
        controller = listener.accept()
        log('controller connected')
        stopper = listener.accept()  # the operator STOP channel
        threading.Thread(target=self.handle, args=(stopper, False), daemon=True).start()
        # Second controller connection: the right arm's worker when both arms act at once.
        # Each play checks its own side; a STOP or a lost controller stops both arms.
        right = listener.accept()
        log('right-arm controller connected')
        threading.Thread(target=self.handle, args=(right, True), daemon=True).start()
        try:
            self.handle(controller, True)
        finally:
            self.record_stop()
            listener.close()
            self.node.destroy_node()
            self.rclpy.shutdown()
            log('closed')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', type=int, default=47321)
    parser.add_argument('--rate-hz', type=float, default=100.0)
    parser.add_argument('--stale-s', type=float, default=0.25)
    parser.add_argument('--max-error-rad', type=float, default=0.35)
    parser.add_argument('--max-speed-rad-s', type=float, default=0.5)
    bridge = Bridge(parser.parse_args())
    signal.signal(signal.SIGTERM, lambda *_: bridge.stop('bridge terminated'))
    try:
        bridge.serve()
    except KeyboardInterrupt:
        bridge.stop('Ctrl-C in the bridge')
        bridge.record_stop()


if __name__ == '__main__':
    main()
