"""Damped least-squares IK for the `grasp` site (top-down grasp with yaw)."""
import mujoco
import numpy as np

from .scene import ARM_JOINTS


class IK:
    def __init__(self, model):
        self.m = model
        self.d = mujoco.MjData(model)
        self.site = model.site('grasp').id
        self.qadr = np.array([model.joint(j).qposadr[0] for j in ARM_JOINTS])
        self.dadr = np.array([model.joint(j).dofadr[0] for j in ARM_JOINTS])

    @staticmethod
    def topdown_rot(yaw):
        """link5 x축은 아래(-z), y축(손가락 개폐 방향)은 수평 yaw 방향."""
        x = np.array([0.0, 0.0, -1.0])
        y = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        z = np.cross(x, y)
        return np.stack([x, y, z], axis=1)

    def fk(self, q):
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def solve(self, pos, rot, q0, iters=100, tol=1e-4, damping=1e-3):
        q = np.array(q0, dtype=float)
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        err = np.zeros(6)
        for _ in range(iters):
            p, R = self.fk(q)
            err[:3] = pos - p
            # 회전 오차 (axis-angle, world frame)
            qc, qt, qe = np.zeros(4), np.zeros(4), np.zeros(4)
            mujoco.mju_mat2Quat(qc, R.ravel())
            mujoco.mju_mat2Quat(qt, rot.ravel())
            mujoco.mju_negQuat(qc, qc)
            mujoco.mju_mulQuat(qe, qt, qc)
            v = np.zeros(3)
            mujoco.mju_quat2Vel(v, qe, 1.0)
            err[3:] = 0.5 * v  # 위치를 더 우선
            if np.linalg.norm(err[:3]) < tol and np.linalg.norm(v) < 1e-3:
                break
            mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
            J = np.vstack([jp[:, self.dadr], 0.5 * jr[:, self.dadr]])
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), err)
            q += np.clip(dq, -0.2, 0.2)
        return q, float(np.linalg.norm(pos - self.fk(q)[0]))
