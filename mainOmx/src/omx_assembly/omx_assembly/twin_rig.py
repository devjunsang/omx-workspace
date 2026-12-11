"""Run the scripted controller on the MuJoCo twin (SIM_ONLY).

The rig exposes the same small surface a hardware rig would need (joint state, timed
joint moves, gripper commands, fixed-camera images), all in the robot joint frame. The
hardware counterpart is `real_rig.RealRig` (operator window: `real_app`).
"""
from contextlib import contextmanager
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from omx_simulation.joints import SIDES
from omx_simulation.replay import joint_mapping, render_camera
from omx_simulation.scene import Simulation

from .cameras import FIXED_CAMERAS
from .twin_motion import motor_speed_limits, smooth_setpoints

# Robot-frame gripper commands (rad). Closing is a lower value; -0.18 is the demos' close.
GRIPPER_CLOSE = -0.18
GRIPPER_OPEN = 0.3  # ~43 mm between the finger tips
# Home: the demonstrations' resting pose of each arm (robot frame).
HOME = {'left': np.array([-0.03, -1.6, 1.49, 1.5, -0.11]),
        'right': np.array([0.0, -1.6, 1.49, 1.5, 0.0])}
MAX_JOINT_SPEED_RAD_S = 1.0  # SIM_ONLY pacing, UNVERIFIED for hardware
MIN_MOVE_S = 0.4
RAMP_S = 0.35  # smooth speed-up / slow-down time of every move (SIM_ONLY pacing)
ARM_INDICES = [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]


def _paced(span, duration):
    """Move time keeping the peak joint speed at most MAX_JOINT_SPEED_RAD_S.

    With the cruise profile the peak speed is span / (T - RAMP_S). A requested duration
    can only slow a move down, so every motion keeps the same pace.
    """
    limit = span / MAX_JOINT_SPEED_RAD_S + RAMP_S
    return max(limit, duration) if duration is not None else max(MIN_MOVE_S, limit)


def _cruise_profile(duration, dt):
    """Progress 0..1 at each control tick: smooth ramp up, constant speed, ramp down.

    The speed ramps follow 10u^3 - 15u^4 + 6u^5 over RAMP_S (or half the move when
    shorter), so acceleration is continuous and the middle runs at constant speed.
    """
    steps = max(1, int(round(duration / dt)))
    t = np.arange(1, steps + 1) * (duration / steps)
    ramp = min(RAMP_S, duration / 2)

    def shape(u):
        return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5

    speed = np.minimum(shape(np.clip(t / ramp, 0, 1)),
                       shape(np.clip((duration - t) / ramp, 0, 1)))
    progress = np.cumsum(speed)
    return progress / progress[-1] if progress[-1] > 0 else np.ones(steps)


class TwinRig:
    """In-process twin with min-jerk joint moves for both arms."""

    def __init__(self, config, record=None, record_every_s=0.1, motion_profile=None):
        self.config = config
        self.sim = Simulation(config=config)
        self.to_sim, self.to_robot = joint_mapping(config.get('replay_calibration'))
        self.motion_profile = motion_profile
        self.gripper_open_rad = GRIPPER_OPEN
        if motion_profile is not None:
            mapping_scale = np.abs(self.to_sim(np.ones(12)) - self.to_sim(np.zeros(12)))
            self.motion_speed_limits = motor_speed_limits(self.sim) / mapping_scale
            self.gripper_open_rad = motion_profile.gripper_open_rad
            self.dock_entry_speed_m_s = motion_profile.dock_entry_speed_m_s
        start = np.r_[HOME['left'], self.gripper_open_rad, HOME['right'], self.gripper_open_rad]
        if motion_profile is not None:
            actuators = [self.sim.actuators[i] for i in (5, 11)]
            limits = self.sim.model.actuator_ctrlrange[actuators]
            opening = self.to_sim(start)[[5, 11]]
            if np.any(opening < limits[:, 0]) or np.any(opening > limits[:, 1]):
                raise ValueError('Gripper opening is outside the twin actuator range')
        self.sim.reset(self.to_sim(start))
        self.command = start.copy()
        self.renderer = mujoco.Renderer(self.sim.model, 480, 640)
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0  # collision proxies are not visible
        self.frames, self.record, self.record_every = [], record, record_every_s
        self._next_frame = 0.0
        self.settle(1.0)

    # ------------------------------------------------------------------ state and images
    def joints(self, side):
        """Measured arm joints (5) and gripper of one side, robot frame."""
        q = self.to_robot(self.sim.state())
        i = SIDES.index(side) * 6
        return q[i:i + 5].copy(), float(q[i + 5])

    def images(self):
        """BGR images of the fixed cameras."""
        out = {}
        for name in FIXED_CAMERAS:
            rgb = render_camera(self.renderer, self.sim, name, self.option)
            out[name] = np.ascontiguousarray(rgb[..., ::-1])
        return out

    def wrist_image(self, side):
        """BGR image of a wrist camera, with its lens distortion (as the real camera)."""
        rgb = render_camera(self.renderer, self.sim, f'wrist_{side}', self.option)
        return np.ascontiguousarray(rgb[..., ::-1])

    def time(self):
        """Simulation time (s)."""
        return float(self.sim.data.time)

    # ------------------------------------------------------------------------- motion
    def step_for(self, seconds):
        """Advance physics while holding the current commands."""
        for _ in range(max(1, int(round(seconds / self.sim.model.opt.timestep)))):
            self.sim.step()
            self._maybe_record()

    settle = step_for

    @contextmanager
    def docking_motion(self):
        """Use the original slow pacing near the socket when the profile calls for it."""
        profile = self.motion_profile
        if profile is None or not profile.precise_docking:
            yield
            return
        self.motion_profile = None
        try:
            yield
        finally:
            self.motion_profile = profile

    def _play_smooth(self, columns, points, duration):
        rows = smooth_setpoints(points, self.motion_speed_limits[columns],
                                 self.motion_profile.max_acceleration_rad_s2,
                                 max(duration or 0.0, MIN_MOVE_S), self.sim.model.opt.timestep)
        for row in rows:
            self.command[columns] = row
            self.sim.set_action(self.to_sim(self.command))
            self.sim.step()
            self._maybe_record()
        self.step_for(0.15)

    def move(self, targets, duration=None, grippers=None):
        """Move arms to robot-frame joint targets {side: q5} with a smooth cruise profile."""
        start = self.command.copy()
        goal = start.copy()
        for side, q in targets.items():
            i = SIDES.index(side) * 6
            goal[i:i + 5] = q
        for side, g in (grippers or {}).items():
            goal[SIDES.index(side) * 6 + 5] = g
        if self.motion_profile is not None:
            self._play_smooth(slice(None), np.vstack((start, goal)), duration)
            return
        span = np.max(np.abs(goal - start)[ARM_INDICES])
        duration = _paced(span, duration)
        for blend in _cruise_profile(duration, self.sim.model.opt.timestep):
            self.command = start + (goal - start) * blend
            self.sim.set_action(self.to_sim(self.command))
            self.sim.step()
            self._maybe_record()
        self.step_for(0.15)

    def move_path(self, side, waypoints, duration=None):
        """Move one arm through robot-frame joint waypoints without stopping.

        One cruise time scaling runs along the whole polyline (arc length in the
        max-joint metric), so the arm accelerates once, cruises and decelerates once
        instead of stopping at every waypoint.
        """
        i = SIDES.index(side) * 6
        points = np.vstack([self.command[i:i + 5]] + [np.asarray(w, float) for w in waypoints])
        if self.motion_profile is not None:
            self._play_smooth(slice(i, i + 5), points, duration)
            return
        lengths = np.max(np.abs(np.diff(points, axis=0)), axis=1)
        total = float(lengths.sum())
        cumulative = np.r_[0.0, np.cumsum(lengths)]
        duration = _paced(total, duration)
        for blend in _cruise_profile(duration, self.sim.model.opt.timestep):
            arc = blend * total
            j = min(int(np.searchsorted(cumulative, arc, side='right')) - 1, len(lengths) - 1)
            f = 1.0 if lengths[j] < 1e-12 else min(1.0, (arc - cumulative[j]) / lengths[j])
            self.command[i:i + 5] = points[j] + (points[j + 1] - points[j]) * f
            self.sim.set_action(self.to_sim(self.command))
            self.sim.step()
            self._maybe_record()
        self.step_for(0.15)

    def gripper(self, side, value, duration=0.5):
        """Open or close one gripper (robot-frame command)."""
        self.move({}, duration, {side: value})
        self.step_for(0.2)

    def close(self):
        """Release the offscreen GL context (needed before another rig in this process)."""
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ------------------------------------------------------------------- ground truth
    def part_pose(self, part):
        """Ground-truth World position and rotation of a block (evaluation only)."""
        m, d = self.sim.model, self.sim.data
        a = int(m.joint(part).qposadr[0])
        q = d.qpos[a:a + 7]
        return q[:3].copy(), Rotation.from_quat(np.roll(q[3:], -1))

    # ---------------------------------------------------------------------- recording
    def _maybe_record(self):
        if self.record is None or self.sim.data.time < self._next_frame:
            return
        self._next_frame = self.sim.data.time + self.record_every
        self.renderer.update_scene(self.sim.data, camera='overview', scene_option=self.option)
        top = self.renderer.render()
        self.renderer.update_scene(self.sim.data, camera='camera3', scene_option=self.option)
        side = self.renderer.render()
        self.frames.append(np.hstack([top, side])[..., ::-1].copy())

    def save_video(self, path, fps=10):
        """Write the recorded frames as an MP4 (overview + camera3)."""
        import cv2
        if not self.frames:
            return
        h, w = self.frames[0].shape[:2]
        out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h))
        for frame in self.frames:
            out.write(frame)
        out.release()


def scene_config(base, placements):
    """Copy a scene config with block placements {part: {xy_m, height, quat_wxyz}}."""
    config = json.loads(json.dumps(base))
    for part, pose in placements.items():
        config['parts'][part] = pose
    return config


def simulated_socket_reference(report, pitch_rad):
    """Load the fixed image reference from the oracle training set, for TwinRig only."""
    samples = json.loads(Path(report).read_text())['references']
    features = np.asarray([row['feature'] for row in samples], dtype=float)
    if not len(features) or features.shape[1:] != (3,) or not np.isfinite(features).all():
        raise ValueError('The report requires finite (cx, cy, area) training features')
    cx, cy, area = np.median(features, axis=0)
    return {('left', 'female'): {'cx': cx, 'cy': cy, 'angle': 0.0,
                                  'area': area, 'pitch_deg': np.degrees(pitch_rad)}}
