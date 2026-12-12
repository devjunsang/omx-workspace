"""데이터셋 커버리지: 블럭 시작 위치·회전이 작업 영역을 얼마나 고르게 덮는지.

- 블럭 영역(S.BLOCK_AREA_X/Y)을 CELL 크기 격자로 나눠 칸마다 블럭 수를 센다 (색별).
- 회전은 큐브 대칭이라 0–90°를 6구간으로.
- 팔이 닿지 않거나 상자에 너무 가까워 블럭이 놓이지 않는 칸은 '해당 없음'.
- score_layout(): 덜 모인 칸에 놓이는 배치일수록 높은 점수 → '빈 곳 우선 배치'.
"""
import cv2
import numpy as np

from . import scene as S

CELL = 0.015
YAW_BINS = 6


class Coverage:
    def __init__(self, env):
        self.x0, self.x1 = S.BLOCK_AREA_X
        self.y0, self.y1 = S.BLOCK_AREA_Y
        self.nx = int(round((self.x1 - self.x0) / CELL))
        self.ny = int(round((self.y1 - self.y0) / CELL))
        self.counts = np.zeros((len(S.COLOR_NAMES), self.nx, self.ny), int)
        self.yaw = np.zeros((len(S.COLOR_NAMES), YAW_BINS), int)
        # 칸 중심에 블럭이 놓일 수 있는지 (칸 안 9점 중 하나라도 가능하면 유효)
        self.valid = np.zeros((self.nx, self.ny), bool)
        for i in range(self.nx):
            for j in range(self.ny):
                for fx in (0.2, 0.5, 0.8):
                    for fy in (0.2, 0.5, 0.8):
                        p = np.array([self.x0 + (i + fx) * CELL, self.y0 + (j + fy) * CELL])
                        if env.valid_block_xy(p):
                            self.valid[i, j] = True
        self.n_blocks = 0
        self.n_episodes = 0

    def cell(self, x, y):
        i = int((x - self.x0) / CELL)
        j = int((y - self.y0) / CELL)
        if 0 <= i < self.nx and 0 <= j < self.ny:
            return i, j
        return None

    @staticmethod
    def yaw_bin(yaw):
        a = np.mod(yaw, np.pi / 2)              # 큐브 90° 대칭
        return min(YAW_BINS - 1, int(a / (np.pi / 2) * YAW_BINS))

    def add(self, color, x, y, yaw):
        k = S.COLOR_NAMES.index(color)
        c = self.cell(x, y)
        if c:
            self.counts[k][c] += 1
        self.yaw[k, self.yaw_bin(yaw)] += 1
        self.n_blocks += 1

    def add_episode(self, blocks, target=None):
        """blocks: [(color, x, y, yaw)] (시작 시점). target이 있으면 그 블럭만 (1개 단위 에피소드)."""
        for color, x, y, yaw in blocks:
            if target is None or color == target:
                self.add(color, x, y, yaw)
        self.n_episodes += 1

    def total(self):
        return self.counts.sum(0)

    def empty_cells(self):
        t = self.total()
        return int(((t == 0) & self.valid).sum()), int(self.valid.sum())

    def score_layout(self, blocks, target=None):
        t = self.total()
        s = 0.0
        for color, x, y, yaw in blocks:
            if target is not None and color != target:
                continue
            c = self.cell(x, y)
            k = S.COLOR_NAMES.index(color)
            if c:
                s += 1.0 / (1 + t[c]) + 0.5 / (1 + self.counts[k][c])
            s += 0.3 / (1 + self.yaw[k, self.yaw_bin(yaw)])
        return s

    @classmethod
    def from_episodes(cls, env, episodes):
        cov = cls(env)
        for e in episodes:
            if e.get('blocks') is not None:
                cov.add_episode(e['blocks'], e.get('target'))
        return cov


def heat_color(n, vmax):
    """0 = 연한 빨강(비어 있음) → 많을수록 진한 초록."""
    if n == 0:
        return (250, 215, 205)
    t = min(1.0, n / max(1, vmax))
    lo, hi = np.array([215, 240, 200]), np.array([30, 150, 70])
    return tuple(int(v) for v in lo + t * (hi - lo))


def cell_to_view(cov, i, j, size_x, size_y, ox=0, oy=0):
    """칸 (i, j) → 상단 카메라와 같은 방향의 그림 좌표 (위 = 로봇 앞 +x, 오른쪽 = 로봇 오른쪽 −y)."""
    cw, ch = size_x / cov.ny, size_y / cov.nx
    u0 = ox + (cov.ny - 1 - j) * cw
    v0 = oy + (cov.nx - 1 - i) * ch
    return u0, v0, u0 + cw, v0 + ch


def world_to_view(cov, x, y, size_x, size_y, ox=0, oy=0):
    u = ox + (cov.y1 - y) / (cov.y1 - cov.y0) * size_x
    v = oy + (cov.x1 - x) / (cov.x1 - cov.x0) * size_y
    return u, v


def project_top(x, y, z, w, h):
    """월드 점 → 상단 카메라 픽셀 (scene의 top 카메라: 아래를 봄, 이미지 위 = +x, 오른쪽 = −y)."""
    cx, cy, cz = S.TOP_CAM_POS
    f = (h / 2) / np.tan(np.deg2rad(S.TOP_CAM_FOVY) / 2)
    depth = cz - z
    u = w / 2 + f * (-(y - cy)) / depth
    v = h / 2 - f * (x - cx) / depth
    return u, v


def overlay_top(img, cov, color_filter=None, alpha=0.45):
    """상단 카메라 영상(RGB, W×H) 위에 커버리지 칸을 반투명하게 겹친다."""
    h, w = img.shape[:2]
    grid = cov.total() if color_filter is None else cov.counts[S.COLOR_NAMES.index(color_filter)]
    vmax = max(1, int(grid[cov.valid].max()) if cov.valid.any() else 1)
    layer = img.copy()
    for i in range(cov.nx):
        for j in range(cov.ny):
            if not cov.valid[i, j]:
                continue
            xs = (cov.x0 + i * CELL, cov.x0 + (i + 1) * CELL)
            ys = (cov.y0 + j * CELL, cov.y0 + (j + 1) * CELL)
            pts = np.array([project_top(x, y, 0.0, w, h) for x, y in
                            [(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1])]], np.int32)
            n = int(grid[i, j])
            col = (235, 80, 60) if n == 0 else heat_color(n, vmax)
            cv2.fillPoly(layer, [pts], col)
            cv2.polylines(layer, [pts], True, (255, 255, 255), 1)
    return cv2.addWeighted(layer, alpha, img, 1 - alpha, 0)
