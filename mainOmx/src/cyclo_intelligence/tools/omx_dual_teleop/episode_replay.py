#!/usr/bin/env python3
"""Replay one recorded Cyclo episode on a single Follower-only OMX arm (test tool).

Default is a dry run: it reads the MCAP, checks the ROS graph and the current pose, and
prints the plan without publishing anything. ``--execute`` additionally asks for a typed
confirmation before any command is sent.

Preconditions checked before execution:
- the selected side runs Follower-only (``omx.py start right-follower --armed``), so the
  arm_controller subscribes to /omx/<side>/follower/arm_controller/joint_trajectory;
- no Leader of that side is publishing and no other node is sending commands on that
  topic (an idle publisher declared by the Cyclo policy runtime only produces a warning;
  any foreign command message blocks the start or stops the replay);
- the Follower joint_states are fresh.

Safety behaviour: slow approach to the first recorded pose, time-scaled playback
(default 0.5x), stop and hold the measured pose on Ctrl-C, stale joint_states or a
tracking error above the threshold on joints 1-5. This software stop does not replace the
physical power cut / E-Stop, which must be within reach.
"""
import argparse
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np

TAG = 'episode_replay'
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
ARM = slice(0, 5)


def read_episode(path, side, source):
    """Return (times_s, positions[N, 6], hold) for the selected recorded track."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory

    topics = {'action': (f'/omx/{side}/leader/joint_trajectory', JointTrajectory),
              'state': (f'/omx/{side}/follower/joint_states', JointState)}
    rows = {key: [] for key in topics}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t, _ in topics.values()]))
    lookup = {topic: (key, kind) for key, (topic, kind) in topics.items()}
    while reader.has_next():
        topic, payload, stamp = reader.read_next()
        key, kind = lookup[topic]
        msg = deserialize_message(payload, kind)
        if key == 'action':
            if len(msg.points) != 1:
                raise ValueError('Expected one immediate setpoint per recorded command')
            names, values = msg.joint_names, msg.points[0].positions
        else:
            names, values = msg.name, msg.position
        if not set(JOINTS).issubset(names):
            raise ValueError(f'Missing joints on {topic}')
        rows[key].append((stamp, [values[list(names).index(j)] for j in JOINTS]))
    if any(len(r) < 2 for r in rows.values()):
        raise ValueError('The episode lacks the selected side')
    origin = min(r[0][0] for r in rows.values())
    tracks = {}
    for key, data in rows.items():
        ordered = sorted(dict(data).items())
        tracks[key] = (np.array([(t - origin) * 1e-9 for t, _ in ordered]),
                       np.array([q for _, q in ordered], float))
    return tracks[source], tracks, source == 'action'


def sample(track, t, hold):
    times, values = track
    if hold:
        return values[max(0, np.searchsorted(times, t, side='right') - 1)]
    return np.array([np.interp(t, times, values[:, i]) for i in range(values.shape[1])])


class Arm:
    """Minimal rclpy wrapper: Follower state subscriber and trajectory publisher."""

    def __init__(self, side):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory

        rclpy.init()
        self.rclpy = rclpy
        self.node = Node(f'episode_replay_{side}')
        self.command_topic = f'/omx/{side}/follower/arm_controller/joint_trajectory'
        self.state_topic = f'/omx/{side}/follower/joint_states'
        self.leader_topic = f'/omx/{side}/leader/joint_states'
        self.lock = threading.Lock()
        self.q, self.stamp = None, 0.0
        self.node.create_subscription(JointState, self.state_topic, self._state,
                                      qos_profile_sensor_data)
        self.foreign = 0
        self.node.create_subscription(JointTrajectory, self.command_topic, self._command, 10)
        self.publisher = None
        self.trajectory_type = JointTrajectory
        self.thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.thread.start()

    def _state(self, msg):
        if not set(JOINTS).issubset(msg.name):
            return
        q = np.array([msg.position[list(msg.name).index(j)] for j in JOINTS])
        with self.lock:
            self.q, self.stamp = q, time.monotonic()

    def _command(self, msg):
        if msg.header.frame_id != TAG:
            with self.lock:
                self.foreign += 1

    def foreign_commands(self):
        with self.lock:
            return self.foreign

    def measured(self):
        with self.lock:
            return (None if self.q is None else self.q.copy()), time.monotonic() - self.stamp

    def graph(self):
        controllers = [i for i in self.node.get_subscriptions_info_by_topic(self.command_topic)
                       if i.node_name == 'arm_controller']
        return {'arm_controller_subscribed': len(controllers),
                'command_publishers': self.node.count_publishers(self.command_topic),
                'leader_publishers': self.node.count_publishers(self.leader_topic),
                'state_publishers': self.node.count_publishers(self.state_topic)}

    def open_publisher(self):
        self.publisher = self.node.create_publisher(self.trajectory_type, self.command_topic, 10)

    def send(self, q):
        from trajectory_msgs.msg import JointTrajectoryPoint
        msg = self.trajectory_type()
        msg.header.frame_id = TAG  # lets the watchdog tell our commands from foreign ones
        msg.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        msg.points = [point]  # immediate setpoint, the same form as the Leader stream
        self.publisher.publish(msg)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('episode', type=Path, help='Episode folder with the MCAP, e.g. '
                   '/workspace/rosbag2/Task_5_right_T_MCAP/0')
    p.add_argument('--side', choices=('left', 'right'), required=True)
    p.add_argument('--source', choices=('action', 'state'), default='action',
                   help='action: recorded Leader commands (default); state: Follower measurement')
    p.add_argument('--speed', type=float, default=0.5, help='Playback speed factor (<=1)')
    p.add_argument('--start-s', type=float, default=0.0)
    p.add_argument('--end-s', type=float)
    p.add_argument('--approach-s', type=float, default=6.0, help='Minimum approach time')
    p.add_argument('--approach-rad-s', type=float, default=0.25,
                   help='Maximum joint speed during the approach')
    p.add_argument('--rate-hz', type=float, default=100.0)
    p.add_argument('--max-error-rad', type=float,
                   help='Stop if |command - measured| on joints 1-5 exceeds this')
    p.add_argument('--stale-s', type=float, default=0.25)
    p.add_argument('--output', type=Path, default=Path('/workspace/replay_runs'))
    p.add_argument('--execute', action='store_true', help='Publish commands after confirmation')
    args = p.parse_args()
    if not 0 < args.speed <= 1 or args.rate_hz <= 0:
        raise SystemExit('Speed must be in (0, 1] and the rate positive')

    track, tracks, hold = read_episode(args.episode, args.side, args.source)
    times, values = track
    end = times[-1] if args.end_s is None else min(args.end_s, times[-1])
    begin = max(times[0], args.start_s)
    if end <= begin:
        raise SystemExit('Empty replay interval')
    st, sv = tracks['state']
    recorded_error = np.abs(np.array([sample(tracks['action'], t, True) for t in st]) - sv)
    max_error = args.max_error_rad or max(0.25, 2 * float(recorded_error[:, ARM].max()))
    first = sample(track, begin, hold)
    low, high = values.min(axis=0), values.max(axis=0)
    print(f'Episode {args.episode} side={args.side} source={args.source}')
    print(f'  interval {begin:.2f}-{end:.2f} s, playback {(end - begin) / args.speed:.1f} s '
          f'at {args.speed}x')
    for name, a, b, f in zip(JOINTS, low, high, first):
        print(f'  {name:16s} range {a:+.3f}..{b:+.3f} rad   first {f:+.3f}')
    print(f'  recorded max |action-state| joints1-5 {recorded_error[:, ARM].max():.3f} rad; '
          f'stop threshold {max_error:.3f} rad')
    if args.source == 'action' and low[5] < 0:
        print(f'  NOTE gripper commands reach {low[5]:+.3f} rad (below the closed stop): '
              'the Follower gripper will push at its current limit while closed, as in the demo')

    arm = Arm(args.side)
    try:
        # Listen for 3 s: joint_states must arrive and nobody else may be commanding.
        time.sleep(3.0)
        q0, age = arm.measured()
        graph = arm.graph()
        print(f'  graph {graph}')
        problems = []
        if q0 is None or age > args.stale_s:
            problems.append('Follower joint_states are not arriving')
        if graph['arm_controller_subscribed'] < 1:
            problems.append('No arm_controller listens on the Follower command topic: '
                            'start the side Follower-only (omx.py start <side>-follower --armed)')
        if arm.foreign_commands():
            problems.append(f'{arm.foreign_commands()} foreign command messages in 3 s: '
                            'another controller (e.g. policy inference) is active')
        elif graph['command_publishers'] > 0:
            print(f"  WARNING {graph['command_publishers']} idle publisher(s) declared on the "
                  'command topic (Cyclo policy runtime). Do not start inference during replay.')
        if graph['leader_publishers'] > 0:
            problems.append('The Leader of this side is running: stop teleoperation first')
        if q0 is not None:
            delta = np.abs(first - q0)
            approach = max(args.approach_s, float(delta.max()) / args.approach_rad_s)
            print(f'  current pose {np.round(q0, 3).tolist()}')
            print(f'  approach max delta {delta.max():.3f} rad over {approach:.1f} s')
            if delta[ARM].max() > 1.5:
                problems.append('Start pose is more than 1.5 rad away from the current pose')
        if problems:
            for problem in problems:
                print(f'  BLOCKED: {problem}')
            raise SystemExit(2)
        if not args.execute:
            print('Dry run only. Add --execute to move the arm.')
            return
        print('\nThe arm will MOVE. Keep the physical power cut within reach; '
              'Ctrl-C stops and holds.')
        if input('Type REPLAY to start: ').strip() != 'REPLAY':
            print('Cancelled.')
            return
        arm.open_publisher()
        time.sleep(0.5)
        run = args.output / (f'{args.episode.parent.name}_{args.episode.name}_{args.side}_'
                             f'{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}')
        run.mkdir(parents=True, exist_ok=False)
        log = (run / 'replay.csv').open('x', newline='')
        writer = csv.writer(log)
        writer.writerow(['phase', 'wall_s', 'source_s', *[f'cmd.{j}' for j in JOINTS],
                         *[f'meas.{j}' for j in JOINTS], 'state_age_s'])
        period = 1.0 / args.rate_hz
        start_wall = time.monotonic()
        reason = 'completed'

        def step(phase, source_t, q):
            measured, age = arm.measured()
            if arm.foreign_commands():
                raise RuntimeError('foreign command received on the Follower topic')
            if age > args.stale_s:
                raise RuntimeError(f'joint_states stale for {age:.2f} s')
            if np.abs(q[ARM] - measured[ARM]).max() > max_error and phase == 'replay':
                raise RuntimeError(f'tracking error above {max_error:.3f} rad')
            arm.send(q)
            writer.writerow([phase, f'{time.monotonic() - start_wall:.4f}', f'{source_t:.4f}',
                             *[f'{v:.5f}' for v in q], *[f'{v:.5f}' for v in measured],
                             f'{age:.4f}'])

        try:
            q0, _ = arm.measured()
            n = max(1, int(math.ceil(approach * args.rate_hz)))
            for i in range(1, n + 1):
                s = 0.5 - 0.5 * math.cos(math.pi * i / n)
                step('approach', begin, q0 + s * (first - q0))
                time.sleep(period)
            t0 = time.monotonic()
            while True:
                source_t = begin + (time.monotonic() - t0) * args.speed
                if source_t > end:
                    break
                step('replay', source_t, sample(track, source_t, hold))
                time.sleep(period)
        except KeyboardInterrupt:
            reason = 'stopped by operator'
        except RuntimeError as exc:
            reason = f'stopped: {exc}'
        finally:
            measured, _ = arm.measured()
            hold_q = measured if reason != 'completed' else sample(track, end, hold)
            for _ in range(int(0.5 * args.rate_hz)):
                arm.send(hold_q)
                time.sleep(period)
            log.close()
            (run / 'result.txt').write_text(
                f'episode={args.episode}\nside={args.side}\nsource={args.source}\n'
                f'speed={args.speed}\ninterval_s={begin:.3f}-{end:.3f}\nreason={reason}\n')
            print(f'{reason}. Log: {run}')
    finally:
        arm.close()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError) as exc:
        sys.exit(f'episode_replay: {exc}')
