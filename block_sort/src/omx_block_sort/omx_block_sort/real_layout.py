"""실제 녹화 → 시뮬 장면 복원용 도구: 정기구학, 잡기/놓기 시점, 상단 영상 블럭 검출, 영상→작업대 좌표 보정.

실제 녹화에는 블럭 위치가 저장되지 않는다. 대신
  - 잡은 순간 그리퍼 끝 위치(정기구학) = 대상 블럭 위치 (정확)
  - 상단 카메라 첫 프레임의 대상 블럭 픽셀 중심
쌍을 에피소드마다 모아 호모그래피(영상 → 작업대 x, y)를 맞추고, 나머지 블럭도 첫 프레임에서 찾아 좌표로 바꾼다.
상자 위치 = 대상 색별 놓은 순간 그리퍼 끝 위치의 중앙값 (실물 상자 배치는 시뮬 기본값과 다름).
결과는 ~/omx_color_sort_ws/config/real_layout_<데이터셋>.json 에 저장 (HDF5 원본은 읽기만 함).
"""
import glob
import json
import os

import cv2
import h5py
import mujoco
import numpy as np

from . import scene as S
from .paths import WS

COLORS = tuple(S.COLOR_NAMES)
REST_Q = np.array([0.05, -1.85, 1.56, 1.62, 0.0])   # scripts/real_view.py와 같은 접힌 자세
GRIP_OPEN_CMD, GRIP_CLOSE_CMD = 0.15, 0.0           # 리더 그리퍼 명령: 벌림 > 0.15, 닫힘 < 0
# 실물 그리퍼 0점(완전히 닫힘)이 -0.15, 시뮬은 0 → 시뮬 = 실물 + 0.15.
# 확인: 실물에서 블럭을 쥐면 0.10 → 시뮬 0.25 = 손가락 간격 약 3 cm (블럭 3.1 cm)
GRIP_OFFSET = 0.15
# 관절2 0점 차이: 실물 관절값을 시뮬 모델에 그대로 넣으면 잡는 순간 손가락 끝이 블럭 몸체보다 위 (팔을 멀리 뻗을수록 더 높음).
# 잡는 순간 손가락 끝이 바닥 위 FINGER_GRIP_Z가 되도록 데이터에서 관절2 보정값을 맞춤.
# 관절3·4 보정 조합도 시험했지만 상자 중심 간격이 상자 폭(7 cm)보다 작아져 물리적으로 맞지 않았음.
# 주의: 시뮬 'grasp' site는 손가락 끝이 아니라 손가락 끝보다 약 4.3 cm 위 (link6/7 메쉬 최저점 기준 실측)
FINGER_BELOW_SITE = 0.043
FINGER_GRIP_Z = 0.008       # 쥘 때 손가락 끝 높이 (블럭 몸체 1.9 cm 아래쪽)
GRASP_Z = FINGER_BELOW_SITE + FINGER_GRIP_Z   # 잡는 순간 grasp site 높이 목표
# 상단 영상(320×240) 블럭 검출: 색별 HSV (노랑은 상단 카메라에서 옅어 채도 기준을 낮춤)
HUE = {'red': [(0, 8), (170, 180)], 'yellow': [(15, 40)], 'green': [(40, 85)], 'blue': [(95, 130)]}
SAT_VAL = {'yellow': (30, 150)}
BLOCK_AREA_PX = (300, 1300)      # 블럭 하나 약 500–650 px, 상자 약 1000–2800 px
ROBOT_ROWS = 200                 # 영상 아래쪽(로봇 받침의 빨간 부품)은 제외


def to_sim_q(q, j2_offset=0.0):
    """실물 관절 6개(명령 또는 측정) → 시뮬 관절 6개 (관절2 0점 보정, 그리퍼 0점 맞춤). 팔 5개만 주면 5개."""
    q = np.asarray(q, np.float64).copy()
    q[1] += j2_offset
    if len(q) > 5:
        q[5] = np.clip(q[5] + GRIP_OFFSET, 0.0, 1.7)
    return q


def fit_j2_offset(fk, pick_qs, iters=20):
    """잡는 순간 그리퍼 끝 높이가 GRASP_Z가 되는 관절2 보정값 (가우스-뉴턴). → (보정값, 잔차 표준편차 m)."""
    d = 0.0
    for _ in range(iters):
        r = np.array([fk.pose(to_sim_q(q, d))[0][2] - GRASP_Z for q in pick_qs])
        r2 = np.array([fk.pose(to_sim_q(q, d + 1e-4))[0][2] - GRASP_Z for q in pick_qs])
        J = (r2 - r) / 1e-4
        d -= float(J @ r / (J @ J))
    r = np.array([fk.pose(to_sim_q(q, d))[0][2] - GRASP_Z for q in pick_qs])
    return d, float(r.std())


def grasp_events(grip_cmd):
    """리더 그리퍼 명령 → (마지막 잡기 프레임, 마지막 놓기 프레임, 잡기 횟수). 없으면 None."""
    g = np.asarray(grip_cmd)
    ev = _grasp_events(g, GRIP_OPEN_CMD, GRIP_CLOSE_CMD)
    if ev is None and np.ptp(g) > 0.3:
        # 리더마다 그리퍼 값 범위가 다름: 내 리더는 닫힘 -0.18 / 벌림 0.63, 강의장 리더는 닫힘 0.0–0.13 / 벌림 0.5–0.7
        # (docs/ISSUES.md #4) → 고정 기준으로 못 찾으면 이 녹화의 범위 기준 닫힘 25% / 벌림 40% 지점으로 다시 찾음
        lo, hi = float(g.min()), float(g.max())
        ev = _grasp_events(g, lo + 0.4 * (hi - lo), lo + 0.25 * (hi - lo))
    return ev


def _grasp_events(g, open_th, close_th):
    opens = np.where((g[1:] > open_th) & (g[:-1] <= open_th))[0] + 1
    if g[0] > open_th:          # 그리퍼를 벌린 채 시작 (강의장 리더) → 처음부터 벌림으로 봄
        opens = np.concatenate([[0], opens])
    closes = np.where((g[1:] < close_th) & (g[:-1] >= close_th))[0] + 1
    if len(opens) < 2:
        return None
    place = opens[-1]
    picks = closes[(closes > opens[0]) & (closes < place)]
    if not len(picks):
        return None
    return int(picks[-1]), int(place), int(len(picks))


class FK:
    """시뮬 모델로 그리퍼 끝(grasp site) 위치·손가락 방향 계산."""

    def __init__(self, model=None):
        self.m = model or S.build_model()
        self.d = mujoco.MjData(self.m)
        self.site = self.m.site('grasp').id
        self.adr = [self.m.joint(j).qposadr[0] for j in S.ARM_JOINTS]

    def pose(self, q):
        self.d.qpos[self.adr] = q[:5]
        mujoco.mj_kinematics(self.m, self.d)
        R = self.d.site_xmat[self.site].reshape(3, 3)
        yaw = np.arctan2(R[1, 1], R[0, 1])           # 손가락 개폐 방향(site y축)의 수평 각도
        return self.d.site_xpos[self.site].copy(), float(yaw)

    def xy(self, q):
        return self.pose(q)[0][:2]


def color_mask(img, color):
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    s, v = SAT_VAL.get(color, (110, 70))
    m = np.zeros(img.shape[:2], np.uint8)
    for lo, hi in HUE[color]:
        m |= cv2.inRange(hsv, (lo, s, v), (hi, 255, 255))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))   # 돌기 하이라이트로 갈라진 조각 합침


def find_blocks(img, color):
    """상단 영상에서 블럭 크기 덩어리 → [(픽셀 중심 (2,), 회전 사각형 꼭짓점 (4,2))]."""
    m = color_mask(img, color)
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        if BLOCK_AREA_PX[0] <= st[i, 4] <= BLOCK_AREA_PX[1] and cen[i][1] < ROBOT_ROWS:
            pts = np.column_stack(np.where(lab == i)[::-1]).astype(np.float32)
            out.append((cen[i].astype(np.float32), cv2.boxPoints(cv2.minAreaRect(pts)).astype(np.float32)))
    return out


def img_to_xy(H, px):
    return cv2.perspectiveTransform(np.float32(px).reshape(-1, 1, 2), H).reshape(-1, 2)


def layout_path(dataset_dir):
    return os.path.join(WS, 'config', f'real_layout_{os.path.basename(os.path.normpath(dataset_dir))}.json')


def calibrate(dataset_dir, fk=None, log=print):
    """데이터셋 전체로 호모그래피·상자 위치 계산 → json 저장 후 dict 반환."""
    fk = fk or FK()
    eps = []
    for p in sorted(glob.glob(os.path.join(dataset_dir, 'episode_*.hdf5'))):
        with h5py.File(p, 'r') as f:
            c = str(f.attrs.get('target_color', ''))
            ev = grasp_events(f['action'][:, 5])
            if c not in COLORS or ev is None:
                continue
            q = f['observations/qpos'][:]
            blocks = find_blocks(f['observations/images/top'][0], c)
            eps.append((c, q[ev[0], :5], q[ev[1], :5], blocks[0][0] if len(blocks) == 1 else None))
    j2, z_std = fit_j2_offset(fk, [e[1] for e in eps])
    src, dst, place = [], [], {c: [] for c in COLORS}
    for c, qp, ql, px in eps:
        place[c].append(fk.xy(to_sim_q(ql, j2)))
        if px is not None:                             # 대상 색 블럭이 바닥에 하나만 보일 때만 사용
            src.append(px)
            dst.append(fk.xy(to_sim_q(qp, j2)))
    if len(src) < 8:
        raise RuntimeError(f'보정 쌍이 부족함 ({len(src)}개): {dataset_dir}')
    src, dst = np.float32(src), np.float32(dst)
    H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 0.01)
    err = np.linalg.norm(img_to_xy(H, src) - dst, axis=1)[inl.ravel() > 0]
    bins = {c: np.median(v, 0).tolist() for c, v in place.items() if v}
    out = {'dataset': os.path.abspath(dataset_dir), 'H': H.tolist(), 'bins': bins,
           'j2_offset': j2, 'grasp_z_std_mm': z_std * 1000,
           'pairs': int(len(src)), 'inliers': int(inl.sum()),
           'err_mm_median': float(np.median(err) * 1000), 'err_mm_p90': float(np.percentile(err, 90) * 1000)}
    os.makedirs(os.path.dirname(layout_path(dataset_dir)), exist_ok=True)
    with open(layout_path(dataset_dir), 'w') as f:
        json.dump(out, f, indent=1)
    log(f'[보정] 관절2 보정 {j2:+.3f} rad (잡는 높이 오차 {z_std * 1000:.1f} mm), 쌍 {len(src)}개(인라이어 {out["inliers"]}), 오차 중앙값 {out["err_mm_median"]:.1f} mm, '
        f'90% {out["err_mm_p90"]:.1f} mm → {layout_path(dataset_dir)}')
    return out


def load_layout(dataset_dir, recalibrate=False, fk=None, log=print):
    p = layout_path(dataset_dir)
    if os.path.exists(p) and not recalibrate:
        with open(p) as f:
            return json.load(f)
    return calibrate(dataset_dir, fk, log)


def episode_scene(f, layout, fk):
    """에피소드 첫 장면 복원 → {color: (x, y, yaw) 또는 'bin'}, 정보 dict.
    대상 블럭 = 잡은 순간 그리퍼 끝(정기구학), 나머지 = 첫 프레임 상단 영상 검출 + 호모그래피,
    바닥에서 안 보이는 색 = 이미 상자 안('bin')."""
    H = np.asarray(layout['H'], np.float64)
    j2 = layout.get('j2_offset', 0.0)
    bins = {c: np.asarray(v) for c, v in layout['bins'].items()}
    tgt = str(f.attrs.get('target_color', ''))
    q = f['observations/qpos'][:]
    ev = grasp_events(f['action'][:, 5])
    top0 = f['observations/images/top'][0]
    out, info = {}, {'target': tgt, 'events': ev}
    for c in COLORS:
        cands = []
        for cen, box in find_blocks(top0, c):
            xy = img_to_xy(H, cen)[0]
            if min(np.linalg.norm(xy - b) for b in bins.values()) < S.BIN_OUTER / 2 + 0.01:
                continue                                  # 상자 안(이미 넣은 블럭)
            corners = img_to_xy(H, box)
            e = corners[1] - corners[0]
            cands.append((xy, float(np.arctan2(e[1], e[0]))))
        if c == tgt and ev is not None:
            p, yaw = fk.pose(to_sim_q(q[ev[0], :5], j2))
            out[c] = (float(p[0]), float(p[1]), yaw)
            if cands:
                d = min(np.linalg.norm(xy - p[:2]) for xy, _ in cands)
                info['target_img_err_mm'] = float(d * 1000)
        elif cands:
            xy, yaw = cands[0]
            out[c] = (float(xy[0]), float(xy[1]), yaw)
        else:
            out[c] = 'bin'
    return out, info
