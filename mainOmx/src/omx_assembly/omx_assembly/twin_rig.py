"""Run the scripted controller on the MuJoCo twin (SIM_ONLY).

The rig exposes the same small surface a hardware rig would need (joint state, timed
joint moves, gripper commands, fixed-camera images), all in the robot joint frame. There
is deliberately no hardware implementation here: real motion must go through the
project's approved Control Manager and safety layer.
"""
import json

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from omx_simulation.joints import SIDES
from omx_simulation.replay import joint_mapping, render_camera
from omx_simulation.scene import Simulation

from .cameras import FIXED_CAMERAS

# Robot-frame gripper commands (rad). Closing is a lower value; -0.18 is the demos' close.
GRIPPER_CLOSE = -0.18
GRIPPER_OPEN = 0.3  # ~43 mm between the finger tips
# Home: the demonstrations' resting pose of each arm (robot frame).
HOME = {'left': np.array([-0.03, -1.6, 1.49, 1.5, -0.11]),
        'right': np.array([0.0, -1.6, 1.49, 1.5, 0.0])}
MAX_JOINT_SPEED_RAD_S = 1.0  # SIM_ONLY pacing, UNVERIFIED for hardware


class TwinRig:
    """In-process twin with min-jerk joint moves for both arms."""

    def __init__(self, config, record=None, record_every_s=0.1):
        self.config = config
        self.sim = Simulation(config=config)
        self.to_sim, self.to_robot = joint_mapping(config.get('replay_calibration'))
        start = np.r_[HOME['left'], GRIPPER_OPEN, HOME['right'], GRIPPER_OPEN]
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

    def move(self, targets, duration=None, grippers=None):
        """Move arms to robot-frame joint targets {side: q5} along a min-jerk path."""
        start = self.command.copy()
        goal = start.copy()
        for side, q in targets.items():
            i = SIDES.index(side) * 6
            goal[i:i + 5] = q
        for side, g in (grippers or {}).items():
            goal[SIDES.index(side) * 6 + 5] = g
        if duration is None:
            span = np.max(np.abs(goal - start)[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]])
            duration = max(0.4, span / MAX_JOINT_SPEED_RAD_S * 1.875)
        steps = max(1, int(round(duration / self.sim.model.opt.timestep)))
        for k in range(1, steps + 1):
            s = k / steps
            blend = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            self.command = start + (goal - start) * blend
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
