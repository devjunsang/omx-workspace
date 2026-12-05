"""
리더 명령 검사와 관절 목표 속도 제한 (시뮬 팔로워 전용, 실물 명령 경로 아님).

단위: rad, rad/s, s.
"""
import math


def leader_positions(names, positions, joints):
    """
    Map trajectory joint names/positions to the given joints order.

    빠진 관절, NaN·무한대 값은 None (측정 없음) 으로 둔다 — 0 으로 채우지 않는다.
    """
    pos = {}
    for n, p in zip(names, positions):
        p = float(p)
        pos[n] = p if math.isfinite(p) else None
    return [pos.get(j) for j in joints]


def step_targets(target, want, lo, hi, max_vel, dt):
    """
    목표 관절값을 한계 안에서 관절별 최대 속도로만 움직인 새 목표를 돌려준다.

    want 의 None 은 그 관절을 현재 목표에 그대로 둔다 (정지).
    결과는 항상 [lo, hi] 안이다.
    """
    out = []
    for t, w, a, b, v in zip(target, want, lo, hi, max_vel):
        if w is None or not math.isfinite(w):
            w = t
        w = min(max(w, a), b)
        step = v * dt
        out.append(min(max(t + max(-step, min(step, w - t)), a), b))
    return out
