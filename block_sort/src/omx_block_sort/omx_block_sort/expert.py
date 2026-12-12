"""스크립트 전문가: IK로 블럭을 집어 같은 색 상자에 넣는 관절 목표 시퀀스를 생성.

사람 시연(리더 팔) 대신 시뮬레이션에서 데이터 파이프라인을 검증하기 위한 것.
액션 = 관절 위치 목표 6개 (joint1-5, gripper_joint_1) → 리더–팔로워 데이터와 같은 형식.
"""
import numpy as np

from . import scene as S
from .ik import IK

Z_HOVER = 0.09        # grasp site 높이 (m)
Z_GRASP = 0.017       # 몸체(1.9cm) 높이 안쪽을 잡도록
Z_RELEASE = 0.065
GRIP_CLOSE_CMD = S.GRIPPER_CLOSED


def _minjerk(n):
    s = np.linspace(0, 1, n + 1)[1:]
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


class ScriptedExpert:
    def __init__(self, env, order=None, speed=1.0, noise=0.0, rng=None, home_between=False):
        self.env = env
        self.ik = IK(env.model)
        self.order = list(order or S.COLOR_NAMES)
        self.speed = speed
        self.noise = noise            # 목표 위치 노이즈(m) — 데이터 다양성
        self.rng = rng or np.random.default_rng()
        self.home_between = home_between  # True: 블럭마다 홈으로 복귀 (블럭 1개 단위 에피소드용)
        self.current = None               # 지금 다루는 블럭 색 (None = 마지막 홈 복귀)

    def _n(self, sec):
        return max(2, int(round(sec * S.CTRL_HZ / self.speed)))

    def _pinch_yaw(self, block_yaw, theta):
        # 큐브 90° 대칭 → 손목 회전이 가장 작은 yaw 선택
        base = theta + np.pi / 2
        k = np.round((base - block_yaw) / (np.pi / 2))
        return block_yaw + k * np.pi / 2

    def _ik(self, pos, yaw, seed):
        q, err = self.ik.solve(pos, IK.topdown_rot(yaw), seed, iters=150)
        if err > 5e-3:
            raise RuntimeError(f'IK 실패 pos={pos} err={err:.4f}')
        return q

    def _joint_move(self, q_from, q_to, grip, sec):
        for s in _minjerk(self._n(sec)):
            yield np.append(q_from + s * (q_to - q_from), grip)

    def _cart_move(self, p_from, p_to, yaw, q_seed, grip, sec):
        q = q_seed
        for s in _minjerk(self._n(sec)):
            q = self._ik(p_from + s * (p_to - p_from), yaw, q)
            yield np.append(q, grip)

    def _grip(self, q, g_from, g_to, sec):
        for s in _minjerk(self._n(sec)):
            yield np.append(q, g_from + s * (g_to - g_from))

    def _hold(self, a, sec):
        for _ in range(self._n(sec)):
            yield a

    def actions(self):
        """제너레이터: 매 제어 주기 action(6)을 내보낸다. env 상태를 실시간 참조."""
        env = self.env
        q = S.HOME_Q[:5].copy()
        go, gc = S.GRIPPER_OPEN, GRIP_CLOSE_CMD
        for color in self.order:
            self.current = color
            p, byaw = env.block_pose(color)
            p = p + np.append(self.rng.normal(0, self.noise, 2), 0)
            theta = np.arctan2(p[1], p[0])
            yaw = self._pinch_yaw(byaw, theta)
            seed = np.array([theta, -0.3, 0.3, 1.57, 0.0])
            above = np.array([p[0], p[1], Z_HOVER])
            grasp = np.array([p[0], p[1], Z_GRASP])
            q_above = self._ik(above, yaw, seed)
            yield from self._joint_move(q, q_above, go, 1.4)
            q = q_above
            yield from self._cart_move(above, grasp, yaw, q, go, 0.9)
            q = self._ik(grasp, yaw, q)
            yield from self._grip(q, go, gc, 0.5)
            yield from self._hold(np.append(q, gc), 0.2)
            yield from self._cart_move(grasp, above, yaw, q, gc, 0.8)
            q = q_above

            bxy = env.bin_xy[color]
            btheta = np.arctan2(bxy[1], bxy[0])
            byaw2 = btheta + np.pi / 2
            seed = np.array([btheta, -0.3, 0.3, 1.57, 0.0])
            bin_above = np.array([bxy[0], bxy[1], Z_HOVER])
            bin_rel = np.array([bxy[0], bxy[1], Z_RELEASE])
            q_bin = self._ik(bin_above, byaw2, seed)
            yield from self._joint_move(q, q_bin, gc, 1.6)
            q = q_bin
            yield from self._cart_move(bin_above, bin_rel, byaw2, q, gc, 0.5)
            q = self._ik(bin_rel, byaw2, q)
            yield from self._grip(q, gc, go, 0.4)
            yield from self._cart_move(bin_rel, bin_above, byaw2, q, go, 0.5)
            q = q_bin
            if self.home_between:
                yield from self._joint_move(q, S.HOME_Q[:5], go, 1.4)
                yield from self._hold(S.HOME_Q, 0.3)
                q = S.HOME_Q[:5].copy()
        if self.home_between:
            self.current = None
            return
        self.current = None
        yield from self._joint_move(q, S.HOME_Q[:5], go, 1.4)
        yield from self._hold(S.HOME_Q, 0.3)
