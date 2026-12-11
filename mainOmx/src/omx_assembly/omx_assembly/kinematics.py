"""Gripper-frame kinematics of one OMX arm on the twin's compiled model.

The arm has five joints: joint1 turns the arm plane about z, joint2-4 pitch in that plane
and joint5 rolls the gripper about its approach axis. A tool pose is therefore the
fingertip-pad midpoint, the approach pitch in the arm plane (90 deg = straight down) and
the direction the fingers close along (perpendicular to the approach).

All joint vectors here are in the twin's simulation frame; `omx_simulation.replay.
joint_mapping` converts to and from the robot's joint frame.
"""
import math

import mujoco
import numpy as np
from scipy.optimize import least_squares

# Fingertip-pad midpoint in the link5 frame, measured on the twin model (x = approach,
# y = closing axis). It moves by < 3 mm over the openings used here.
TOOL_IN_LINK5_M = np.array([0.087, -0.0016, 0.0])

# SIM_ONLY, UNVERIFIED: commanded joint envelope (robot frame, rad) for the scripted
# controller, widened slightly from the Task_5/Task_6 demonstrations. Not an approved
# hardware limit; a real execution path must apply the approved safety layer instead.
JOINT_ENVELOPE_RAD = np.array([[-1.75, 1.75], [-1.85, 1.1], [-1.1, 1.8],
                               [-1.6, 2.1], [-math.pi, math.pi]])

POSITION_TOLERANCE_M = 0.001
PITCH_TOLERANCE_RAD = math.radians(1.0)


class Arm:
    """Forward and inverse kinematics of one arm without touching the physics state."""

    def __init__(self, sim, side, to_sim, to_robot):
        self.sim, self.side = sim, side
        self.model = sim.model
        self.data = mujoco.MjData(sim.model)
        self.offset = 0 if side == 'left' else 6
        self.qpos = sim.qpos[self.offset:self.offset + 5]
        self.link5 = self.model.body(f'{side}/link5').id
        self.base = self.model.body(f'{side}/link1').id
        self.to_sim, self.to_robot = to_sim, to_robot
        mujoco.mj_kinematics(self.model, self.data)
        self.base_xy = self.data.xpos[self.base][:2].copy()
        # Envelope in sim coordinates: the mapping is a constant offset for joints 1-5.
        zero = np.zeros(12)
        delta = (to_sim(zero) - zero)[self.offset:self.offset + 5]
        self.limits = JOINT_ENVELOPE_RAD + delta[:, None]
        # Gripper hull points (link5 and both fingers, CAD visual meshes) for clearance.
        m = self.model
        bodies = {m.body(f'{side}/link{i}').id for i in (5, 6, 7)}
        self.hull = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in bodies and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH \
                    and m.geom_group[g] == 2:
                mesh = m.geom_dataid[g]
                start, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
                self.hull.append((g, m.mesh_vert[start:start + count:max(1, count // 300)]))
        self.dofs = [m.jnt_dofadr[m.joint(f'{side}/joint{i}').id] for i in range(1, 6)]
        self.gripper_qpos = [m.joint(f'{side}/gripper_joint_{i}').qposadr[0] for i in (1, 2)]

    def frame(self, q):
        """Tool point, approach axis and closing axis in World for sim joints q (5)."""
        self.data.qpos[self.qpos] = q
        mujoco.mj_kinematics(self.model, self.data)
        rotation = self.data.xmat[self.link5].reshape(3, 3)
        tool = self.data.xpos[self.link5] + rotation @ TOOL_IN_LINK5_M
        return tool.copy(), rotation[:, 0].copy(), rotation[:, 1].copy()

    def radial(self, point):
        """Unit horizontal direction from this arm's base towards a World point."""
        v = np.asarray(point[:2], float) - self.base_xy
        return v / max(np.linalg.norm(v), 1e-9)

    def approach(self, point, pitch_rad):
        """Approach direction for a pitch in the arm plane that contains the point."""
        r = self.radial(point)
        return np.array([r[0] * math.cos(pitch_rad), r[1] * math.cos(pitch_rad),
                         -math.sin(pitch_rad)])

    def inverse(self, point, pitch_rad, closing=None, seed=None, roll_near=0.0,
                signed=False):
        """Sim joints (5) reaching the tool pose, or None if outside the envelope.

        `closing` is a World direction the fingers should close along; it is projected
        onto the plane normal to the approach, and either sign is accepted.
        """
        point = np.asarray(point, float)
        target_approach = self.approach(point, pitch_rad)

        def residual(q4):
            tool, approach, _ = self.frame(np.r_[q4, 0.0])
            return np.r_[tool - point, 0.05 * (approach - target_approach)]

        seeds = [seed[:4]] if seed is not None else []
        yaw = math.atan2(*(point[:2] - self.base_xy)[::-1])
        seeds += [np.array([yaw, a, b, c]) for a, b, c in
                  ((-0.6, 0.3, 1.2), (0.0, 0.0, 1.0), (0.4, -0.2, 0.6), (-1.2, 1.2, 0.8),
                   (0.6, -0.8, 1.6))]
        low, high = self.limits[:4].T
        best = None
        for start in seeds:
            fit = least_squares(residual, np.clip(start, low + 1e-6, high - 1e-6),
                                bounds=(low, high), xtol=1e-10, ftol=1e-12)
            tool, approach, _ = self.frame(np.r_[fit.x, 0.0])
            error = np.linalg.norm(tool - point)
            pitch = math.asin(np.clip(-approach[2], -1, 1))
            if error <= POSITION_TOLERANCE_M and abs(pitch - pitch_rad) <= PITCH_TOLERANCE_RAD:
                if best is None or error < best[0]:
                    best = (error, fit.x)
        if best is None:
            return None
        q = np.r_[best[1], 0.0]
        if closing is not None:
            q[4] = self.roll_for(q, closing, roll_near, signed)
            if not self.limits[4, 0] <= q[4] <= self.limits[4, 1]:
                return None
        return q

    def roll_for(self, q, closing, near=0.0, signed=False):
        """joint5 turning the closing axis onto a World direction, either sign, nearest `near`."""
        self.data.qpos[self.qpos] = np.r_[q[:4], 0.0]
        mujoco.mj_kinematics(self.model, self.data)
        rotation = self.data.xmat[self.link5].reshape(3, 3)
        c = np.asarray(closing, float)
        angle = math.atan2(c @ rotation[:, 2], c @ rotation[:, 1])
        # The two fingers are symmetric: any multiple of pi gives the same grasp. Prefer
        # the one nearest `near` that stays inside the joint5 envelope.
        low, high = self.limits[4]
        # Signed: the closing axis must point along `closing` (a held block turns with it).
        step = 2 * math.pi if signed else math.pi
        options = [angle + step * k for k in range(-3, 4)]
        inside = [a for a in options if low <= a <= high] or options
        return min(inside, key=lambda a: abs(a - near))

    def gripper_points(self, q, gripper_sim=0.374):
        """World points on the gripper hull for sim joints q (5) and a sim gripper opening."""
        self.data.qpos[self.qpos] = q
        self.data.qpos[self.gripper_qpos] = (gripper_sim, -gripper_sim)
        mujoco.mj_kinematics(self.model, self.data)
        return np.vstack([self.data.geom_xpos[g] + v @ self.data.geom_xmat[g].reshape(3, 3).T
                          for g, v in self.hull])

    def gravity_torque(self, q):
        """Joint torques (N m) that hold the unloaded arm still at sim joints q."""
        self.data.qpos[self.qpos] = q
        self.data.qvel[:] = 0
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        bias = np.zeros(self.model.nv)
        mujoco.mj_rne(self.model, self.data, 0, bias)
        return bias[self.dofs]

    def pitch_of(self, q):
        """Approach pitch (rad) of sim joints q; 90 deg points straight down."""
        _, approach, _ = self.frame(q)
        return math.asin(np.clip(-approach[2], -1, 1))
