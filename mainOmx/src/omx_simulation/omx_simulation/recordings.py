"""Read named state and action tracks from the existing offline recordings."""
from dataclasses import dataclass
import json
from pathlib import Path
import subprocess

import numpy as np

from .joints import CHANNELS, JOINTS, SIDES


@dataclass
class Track:
    """Strictly ordered seconds and finite joint samples."""

    time: np.ndarray
    values: np.ndarray

    def __post_init__(self):
        self.time = np.asarray(self.time, float)
        self.values = np.asarray(self.values, float)
        if (self.time.ndim != 1 or len(self.time) < 2 or self.values.ndim != 2
                or self.values.shape[0] != len(self.time)
                or not np.isfinite(self.time).all() or not np.isfinite(self.values).all()
                or np.any(np.diff(self.time) <= 0)):
            raise ValueError('Track requires finite values and increasing timestamps')

    def at(self, time, *, hold=False):
        """Interpolate inside the sample span, or explicitly hold endpoint values."""
        if hold:
            index = np.searchsorted(self.time, time, side='right') - 1
            return self.values[np.clip(index, 0, len(self.time) - 1)]
        return np.array([np.interp(time, self.time, channel) for channel in self.values.T]).T


@dataclass
class Episode:
    """State/action tracks sharing a declared clock origin."""

    state: Track
    action: Track
    begin: float
    end: float
    clock: str
    origin_ns: int | None = None


def read_mcap(path):
    """Deserialize Cyclo dual records via Jazzy rosbag2_py without starting a node."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory

    topics = {}
    for side in SIDES:
        topics[f'/omx/{side}/follower/joint_states'] = (side, 'state', JointState)
        topics[f'/omx/{side}/leader/joint_trajectory'] = (side, 'action', JointTrajectory)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    records = {(side, kind): [] for side, kind, _ in topics.values()}
    original_order = {}
    while reader.has_next():
        topic, payload, stamp = reader.read_next()
        side, kind, message_type = topics[topic]
        msg = deserialize_message(payload, message_type)
        names = msg.name if kind == 'state' else msg.joint_names
        original_order.setdefault(topic, list(names))
        if len(names) != len(set(names)) or not set(JOINTS).issubset(names):
            raise ValueError(f'Joint names missing or ambiguous on {topic}')
        if kind == 'action' and (len(msg.points) != 1 or msg.points[0].time_from_start.sec
                                 or msg.points[0].time_from_start.nanosec):
            raise ValueError(f'Expected one immediate position setpoint on {topic}')
        values = msg.position if kind == 'state' else msg.points[0].positions
        if len(values) != len(names):
            raise ValueError(f'Joint values do not match channel names on {topic}')
        header = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        records[side, kind].append((stamp, header, [values[names.index(j)] for j in JOINTS]))
    if any(len(rows) < 2 for rows in records.values()):
        raise ValueError('Recording has insufficient samples on a required dual topic')
    origin = min(row[0] for rows in records.values() for row in rows)
    tracks, stats = {}, {}
    for key, rows in records.items():
        stamp = np.array([row[0] for row in rows], dtype=np.int64)
        header = np.array([row[1] for row in rows], dtype=np.int64)
        ordered = sorted({row[0]: row[2] for row in rows}.items())
        track = Track([(t - origin) * 1e-9 for t, _ in ordered], [q for _, q in ordered])
        tracks[key] = track
        stats['.'.join(key)] = {
            'messages': len(rows), 'duplicate_log_times': len(rows) - len(ordered),
            'rate_hz': (len(ordered) - 1) / (track.time[-1] - track.time[0]),
            'max_gap_s': float(np.diff(track.time).max()),
            'log_minus_header_ms_median': float(np.median((stamp - header)[header > 0]) / 1e6)
            if np.any(header > 0) else None,
            'min_rad': track.values.min(axis=0).tolist(),
            'max_rad': track.values.max(axis=0).tolist(),
        }
    begin = max(t.time[0] for t in tracks.values())
    end = min(t.time[-1] for t in tracks.values())
    if end <= begin:
        raise ValueError('The dual recording streams have no common time interval')

    def merge(kind):
        left, right = (tracks[side, kind] for side in SIDES)
        t = np.union1d(left.time, right.time)
        t = np.r_[begin, t[(t > begin) & (t < end)], end]
        return Track(t, np.column_stack([track.at(t, hold=kind == 'action')
                                        for track in (left, right)]))

    return Episode(merge('state'), merge('action'), begin, end, 'mcap_log_time', origin), {
        'source': Path(path).name, 'origin_ns': origin, 'common_duration_s': end - begin,
        'clock': 'mcap_log_time; candidate alignment with camera recv_ns',
        'original_joint_order': original_order, 'topics': stats,
        'joint_order': list(CHANNELS),
    }


def read_arrow(kind, path, index, python=None):
    """Use the current or an already installed separate PyArrow interpreter."""
    if python is None:
        from .tables import read
        return read(kind, path, index)
    script = Path(__file__).with_name('tables.py')
    proc = subprocess.run([python, '-B', str(script), kind, str(path), str(index)],
                          check=True, stdout=subprocess.PIPE, text=True)
    return json.loads(proc.stdout)


def read_lerobot(root, episode_index, python=None):
    """Read a local LeRobot v3 episode and validate its named channel mapping."""
    info = json.loads((Path(root) / 'meta/info.json').read_text())
    if info['codebase_version'] != 'v3.0':
        raise ValueError('Only LeRobot v3.0 is supported')
    for feature in ('observation.state', 'action'):
        if tuple(info['features'][feature]['names']) != CHANNELS:
            raise ValueError(f'Unexpected joint feature order for {feature}')
    dataset = read_arrow('episode', root, episode_index, python)
    state = Track(dataset['timestamp'], dataset['observation.state'])
    action = Track(dataset['timestamp'], dataset['action'])
    if state.values.shape[1] != len(CHANNELS) or action.values.shape[1] != len(CHANNELS):
        raise ValueError('LeRobot features must each contain twelve positions')
    return Episode(state, action, state.time[0], state.time[-1] + 1 / info['fps'],
                   'lerobot_episode_timestamp'), dataset['videos']
