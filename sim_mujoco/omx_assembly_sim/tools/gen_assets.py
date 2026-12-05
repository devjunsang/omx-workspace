#!/usr/bin/env python3
"""
블럭 부품 형상과 태스크 배치를 생성한다 (MuJoCo 시뮬레이션용).

출력: omx_assembly_sim/tasks.py (부품 geom 목록 + 배치), models/<부품>/*.stl (볼록 메쉬가 필요한 경우)

NX .prt 는 독점 포맷이라 직접 못 읽는다. 그래서 각 부품을
'2D 단면(외곽 - 구멍) x z구간' 레이어로 기술하고, 단면을 띠(strip) 박스로
래스터화해서 박스 geom 들로 만든다 (오목 형상도 물리적으로 안정적).

정확한 형상이 필요하면 NX 에서 STL(mm) 로 내보내서
  cad/stl/<모델이름>.stl   (예: cad/stl/t1_bottom.stl)
에 두고 다시 실행하면 보이는 형상(visual)만 그 메쉬로 교체된다 (충돌은 근사 유지).

치수(mm)는 .prt 내부 Parasolid 데이터에서 뽑은 값 기반 '근사치'다.
CAD 에서 실제 치수 확인 후 PARTS 를 고칠 것.

    python3 tools/gen_assets.py      # 패키지 루트에서 실행
"""
import math
from pathlib import Path
import pprint

PKG = Path(__file__).resolve().parents[1]
MODELS = PKG / 'models'
STL_DIR = PKG / 'cad' / 'stl'

STRIP = 1.0      # mm, 래스터 띠 폭 (곡선/사선 구멍 해상도)
SAMPLE = 0.25    # mm, 띠 안에서 x 샘플 간격
DENSITY = 1.24e-6  # kg/mm^3 (PLA)


# ---------------------------------------------------------------- 2D 도형
def rect(w, h, cx=0.0, cy=0.0):
    return ('rect', cx, cy, w, h)


def circle(r, cx=0.0, cy=0.0):
    return ('circle', cx, cy, r)


def tri(side, cx=0.0, cy=0.0, rot=0.0):
    """정삼각형 (무게중심 cx,cy)."""
    R = side / math.sqrt(3)
    pts = [(cx + R * math.cos(rot + math.pi / 2 + k * 2 * math.pi / 3),
            cy + R * math.sin(rot + math.pi / 2 + k * 2 * math.pi / 3)) for k in range(3)]
    return ('poly', pts)


def inside(shape, x, y):
    k = shape[0]
    if k == 'rect':
        _, cx, cy, w, h = shape
        return abs(x - cx) <= w / 2 and abs(y - cy) <= h / 2
    if k == 'circle':
        _, cx, cy, r = shape
        return (x - cx) ** 2 + (y - cy) ** 2 <= r * r
    if k == 'poly':
        pts = shape[1]
        c = False
        for i in range(len(pts)):
            (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                c = not c
        return c
    raise ValueError(k)


def bbox(shape):
    k = shape[0]
    if k == 'rect':
        _, cx, cy, w, h = shape
        return cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    if k == 'circle':
        _, cx, cy, r = shape
        return cx - r, cx + r, cy - r, cy + r
    xs = [p[0] for p in shape[1]]
    ys = [p[1] for p in shape[1]]
    return min(xs), max(xs), min(ys), max(ys)


def layer_boxes(outer, holes):
    """단면(outer - holes) -> [(cx, cy, sx, sy)] 박스 목록 (mm)."""
    if outer[0] == 'rect' and not holes:
        _, cx, cy, w, h = outer
        return [(cx, cy, w, h)]
    x0, x1, y0, y1 = bbox(outer)
    boxes = []
    ny = max(1, round((y1 - y0) / STRIP))
    dy = (y1 - y0) / ny
    nx = max(1, round((x1 - x0) / SAMPLE))
    dx = (x1 - x0) / nx
    for j in range(ny):
        y = y0 + (j + 0.5) * dy
        run = None
        for i in range(nx + 1):
            x = x0 + (i + 0.5) * dx
            ok = i < nx and inside(outer, x, y) and not any(inside(h, x, y) for h in holes)
            if ok and run is None:
                run = x - dx / 2
            elif not ok and run is not None:
                xe = x - dx / 2
                boxes.append(((run + xe) / 2, y, xe - run, dy))
                run = None
    # 같은 x구간이 y로 연속되면 하나로 병합
    groups = {}
    for (cx, cy, sx, sy) in boxes:
        groups.setdefault((round(cx, 4), round(sx, 4)), []).append((cy, sy))
    merged = []
    for (cx, sx), rows in groups.items():
        rows.sort()
        ya, yb = rows[0][0] - rows[0][1] / 2, rows[0][0] + rows[0][1] / 2
        for cy, sy in rows[1:]:
            if abs(cy - sy / 2 - yb) < 1e-6:
                yb = cy + sy / 2
            else:
                merged.append((cx, (ya + yb) / 2, sx, yb - ya))
                ya, yb = cy - sy / 2, cy + sy / 2
        merged.append((cx, (ya + yb) / 2, sx, yb - ya))
    return merged


# ---------------------------------------------------------------- 부품 정의
# layer: (z0, z1, outer, [holes])  — 원점 = 부품 바닥면 중심, 단위 mm
# grip_z: 그리퍼로 잡을 높이(mm), grip_w: 잡는 폭(mm)
PARTS = {
    # 1. 수직 끼움: Bottom(포켓) <- Top(페그+캡)
    't1_bottom': {'color': '0.85 0.45 0.15 1', 'grip_z': 15, 'grip_w': 30, 'layers': [
        (0, 5, rect(30, 30), []),
        (5, 30, rect(30, 30), [rect(22, 22)]),
    ]},
    't1_top': {'color': '0.20 0.50 0.85 1', 'grip_z': 32.5, 'grip_w': 40, 'layers': [
        (0, 25, rect(21, 21), []),
        (25, 40, rect(40, 40), []),
    ]},
    # 2. 축 정렬: Bottom(구멍 4개) <- Top(핀 4개)
    't2_bottom': {'color': '0.85 0.45 0.15 1', 'grip_z': 12, 'grip_w': 30, 'layers': [
        (0, 10, rect(30, 30), []),
        (10, 30, rect(30, 30), [circle(2.5, sx * 10, sy * 10)
                                for sx in (-1, 1) for sy in (-1, 1)]),
    ]},
    't2_top': {'color': '0.20 0.50 0.85 1', 'grip_z': 35, 'grip_w': 30, 'layers': [
        *[(0, 30, circle(1.8, sx * 10, sy * 10), []) for sx in (-1, 1) for sy in (-1, 1)],
        (30, 40, rect(30, 30), []),
    ]},
    # 3. 퍼즐: Base 트레이(삼각/원/사각 구멍) <- 블럭 3개
    # grip_dx: 부품 x축 방향 잡는 위치. 트레이는 길어서 중앙을 잡으면 그리퍼 몸체가 끝벽을 밀어버림 -> 끝쪽을 잡음
    't3_base': {'color': '0.55 0.55 0.58 1', 'grip_z': 5, 'grip_w': 50, 'grip_dx': -35, 'layers': [
        (0, 2, rect(100, 50), []),
        (2, 10, rect(100, 50), [rect(96, 46)]),
        (2, 6, rect(96, 46), [tri(34, -29, -2), circle(10.5, 0, 0), rect(21, 21, 29, 0)]),
    ]},
    't3_triangle': {'color': '0.95 0.75 0.10 1', 'grip_z': 5, 'grip_w': 29, 'layers': [
        (0, 10, tri(33), []),
    ]},
    't3_cylinder': {'color': '0.15 0.70 0.35 1', 'grip_z': 5, 'grip_w': 20, 'layers': [
        (0, 10, circle(10), []),
    ]},
    't3_rectangle': {'color': '0.80 0.20 0.25 1', 'grip_z': 5, 'grip_w': 20, 'layers': [
        (0, 10, rect(20, 20), []),
    ]},
}

# 태스크: 왼팔/오른팔이 담당할 부품, 받침대 위치(world, m)
# 부품은 받침대 없이 작업대 위에 둔다 (시뮬에서 시작할 때 무작위 배치). PEDESTAL_H>0 이면 받침대 생성
PEDESTAL_H = 0.0
# right_grasp: 'side'(수평으로 옆면 잡기) | 'top'(위에서 수직으로 잡기)
# place: 오른팔 부품의 조립 위치 = 왼팔 부품 원점 기준 (dx, dy, dz) [m], approach = 끼우기 전 위로 띄우는 거리
# meet: (x, y, z) world — 왼팔 EE(부품 잡는 점)의 공중 조립 위치. 관절한계 안에 들도록 IK로 확인한 값
#   task3: 왼팔이 측면카메라 쪽(-y)으로 0.5rad 돌려 트레이를 들어야 오른팔이 세 구멍 모두 수직으로 닿음
#   (수평 그리퍼는 베이스에서 r>=0.15, 수직 그리퍼는 z<=0.12 만 가능)
# sym: 회전 대칭각 (top 잡기에서 손목 roll 보정용)
# meet·place 는 시뮬에서 IK 로 맞춘 값 — UNVERIFIED (task3 meet 은 현재 배치에서 재확인 안 함)
TASKS = {
    1: {'left': ['t1_bottom'], 'right': ['t1_top'], 'right_grasp': 'side',
        'meet': (0.0, 0.15, 0.18),
        'place': {'t1_top': {'d': (0, 0, 0.005), 'approach': 0.03, 'sym': math.pi / 2}}},
    2: {'left': ['t2_bottom'], 'right': ['t2_top'], 'right_grasp': 'side',
        'meet': (0.0, 0.15, 0.18),
        'place': {'t2_top': {'d': (0, 0, 0.010), 'approach': 0.025, 'sym': math.pi / 2}}},
    3: {'left': ['t3_base'], 'right': ['t3_triangle', 't3_cylinder', 't3_rectangle'],
        'right_grasp': 'top', 'meet': (0.0, 0.15, 0.08),
        'place': {
            't3_triangle': {'d': (-0.029, -0.002, 0.002), 'approach': 0.02,
                            'sym': 2 * math.pi / 3},
            't3_cylinder': {'d': (0.0, 0.0, 0.002), 'approach': 0.02, 'sym': 0.0},
            't3_rectangle': {'d': (0.029, 0.0, 0.002), 'approach': 0.02, 'sym': math.pi / 2}}},
}
# 배치 (world, m). 출처: 사용자 실측 = 베이스 간 260 mm, 카메라 중앙에서 450 mm, 측면 카메라 높이
# 250 mm, 상단 카메라 높이 450 mm. "중앙에서 450 mm" 를 두 베이스 중점 기준 수평거리로 해석 — UNVERIFIED
ARM_X = 0.13           # 팔 베이스 x = ∓ARM_X, 나란히 (베이스 간 거리 260 mm)
ARM_YAW = math.pi / 2  # 두 팔 모두 +y(작업 영역) 를 봄
PICK_Y = 0.22          # 기본 부품 y: 각 팔 정면 (수평 집기는 EE가 베이스에서 0.16 m 이상)
CAM_DIST = 0.45        # 카메라 ~ 중앙(두 베이스 사이) 거리. 측면: 맞은편(+y)에서 팔 쪽을 봄
SIDE_CAM_Z = 0.25      # 측면 카메라 높이
MEET_Z = 0.18          # 측면 카메라 조준 높이 (공중 조립 높이) — UNVERIFIED
MEET_Y = 0.15          # 공중 조립 위치 y — UNVERIFIED
WORK_Y = 0.18          # 상단 카메라가 내려다보는 작업 영역 중심 y — UNVERIFIED
SLOT_DX = 0.06         # 한 팔에 부품 여러개면 x 간격


J1_X = -0.01125  # omx_ik.J1_X


def part_slots(task):
    """
    Return {part: (x, y, yaw)} 기본 부품 위치 (world).

    옆으로 잡는 부품은 팔 접근 방향으로 yaw 를 맞춰 둔다
    -> 팔이 조립 위치(정면)로 돌아오면 부품 yaw 가 world 축과 일치.
    """
    out = {}
    t = TASKS[task]
    c, s = math.cos(-ARM_YAW), math.sin(-ARM_YAW)
    for side, sgn in (('left', -1), ('right', 1)):
        names = t[side]
        for i, n in enumerate(names):
            off = (i - (len(names) - 1) / 2) * SLOT_DX
            x, y = sgn * ARM_X + off, PICK_Y
            yaw = 0.0
            if side == 'left' or t['right_grasp'] == 'side':
                # 팔 프레임에서 q1 = 접근 방향
                dx, dy = x - sgn * ARM_X, y
                ax, ay = c * dx - s * dy, s * dx + c * dy
                yaw = math.atan2(ay, ax - J1_X) + ARM_YAW
                yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            out[n] = (x, y, yaw)
    return out


# ---------------------------------------------------------------- SDF 출력
def write_prism_stl(path, pts, z0, z1):
    """볼록 다각형(mm) 을 z0~z1 로 압출한 ASCII STL (단위 m)."""
    P = [(x / 1000, y / 1000) for x, y in pts]
    if sum(P[i][0] * P[i - 1][1] - P[i - 1][0] * P[i][1] for i in range(len(P))) > 0:
        P = P[::-1]   # 반시계(CCW)로
    a, b = z0 / 1000, z1 / 1000
    tris = []
    for i in range(1, len(P) - 1):
        tris.append(((*P[0], b), (*P[i], b), (*P[i + 1], b)))       # 윗면
        tris.append(((*P[0], a), (*P[i + 1], a), (*P[i], a)))       # 아랫면
    for i in range(len(P)):
        p, q = P[i], P[(i + 1) % len(P)]
        tris.append(((*p, a), (*q, a), (*q, b)))
        tris.append(((*p, a), (*q, b), (*p, b)))
    out = ['solid prism']
    for t in tris:
        out.append('facet normal 0 0 0\nouter loop')
        out += [f'vertex {x:.6f} {y:.6f} {z:.6f}' for x, y, z in t]
        out.append('endloop\nendfacet')
    out.append('endsolid prism')
    path.write_text('\n'.join(out) + '\n')


def r6(v):
    return round(v, 6)


def gen_part(name, spec):
    """
    부품 -> geom 목록 (단위 m, MuJoCo 규약: box/cylinder size 는 half 값).

    ('box', (x,y,z), (hx,hy,hz)) | ('cylinder', (x,y,z), (r, hh)) | ('mesh', 파일명)
    """
    d = MODELS / name
    d.mkdir(parents=True, exist_ok=True)
    for old in d.glob('*'):
        old.unlink()
    geoms = []
    vol = 0.0
    for (z0, z1, outer, holes) in spec['layers']:
        h = z1 - z0
        zc = (z0 + z1) / 2
        if outer[0] == 'poly' and not holes:
            # 볼록 다각형 기둥 -> 단일 convex 메쉬 (얇은 띠 박스 수십개는 접촉점이 폭증해 느려짐)
            fn = f'prism_{len(geoms)}.stl'
            write_prism_stl(d / fn, outer[1], z0, z1)
            geoms.append(('mesh', fn))
            pts = outer[1]
            vol += 0.5 * abs(sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1]
                                 for i in range(len(pts)))) * h
            continue
        if outer[0] == 'circle' and not holes:
            _, cx, cy, r = outer
            geoms.append(('cylinder', (r6(cx / 1000), r6(cy / 1000), r6(zc / 1000)),
                          (r6(r / 1000), r6(h / 2000))))
            vol += math.pi * r * r * h
            continue
        for (cx, cy, sx, sy) in layer_boxes(outer, holes):
            geoms.append(('box', (r6(cx / 1000), r6(cy / 1000), r6(zc / 1000)),
                          (r6(sx / 2000), r6(sy / 2000), r6(h / 2000))))
            vol += sx * sy * h
    stl = STL_DIR / f'{name}.stl'
    visual = None
    if stl.exists():
        (d / 'visual.stl').write_bytes(stl.read_bytes())
        visual = 'visual.stl'
    mass = max(vol * DENSITY, 0.005)
    rgba = tuple(float(v) for v in spec['color'].split())
    note = '  (+STL visual)' if visual else ''
    print(f'  part {name}: {len(geoms)} geoms, {mass * 1000:.1f} g{note}')
    return {'mass': r6(mass), 'rgba': rgba, 'geoms': geoms, 'visual': visual}


def camera_poses():
    """
    Return 고정 카메라 자세 (pos, lookat: world m / fovy: deg, MuJoCo 규약).

    측면: 팔 맞은편(+y) CAM_DIST, 높이 SIDE_CAM_Z 에서 팔 쪽 조립 위치를 봄.
    상단: 작업 영역(부품 쪽) 위 CAM_DIST 에서 내려다봄. 이미지 위쪽 = 팔 쪽.
    화각(fovy)은 실물 카메라 확인 전 추정값 — UNVERIFIED.
    """
    return {
        'top_camera': {'pos': (0, WORK_Y, CAM_DIST), 'lookat': (0, WORK_Y, 0),
                       'up': (0, -1, 0), 'fovy': 50},
        'side_camera': {'pos': (0, CAM_DIST, SIDE_CAM_Z), 'lookat': (0, MEET_Y, MEET_Z),
                        'up': (0, 0, 1), 'fovy': 45},
    }


def _assign(name, value):
    """`NAME = <value>` 을 99자 안에서 줄바꿈해 쓴다 (flake8 통과용)."""
    prefix = f'{name} = '
    body = pprint.pformat(value, width=99 - len(prefix), sort_dicts=False)
    return prefix + body.replace('\n', '\n' + ' ' * len(prefix))


def write_tables(parts):
    tasks = {}
    for t in TASKS:
        slots = part_slots(t)
        task = {'right_grasp': TASKS[t]['right_grasp'], 'meet': TASKS[t]['meet'],
                'place': TASKS[t]['place']}
        for side in ('left', 'right'):
            task[side] = []
            for n in TASKS[t][side]:
                p = PARTS[n]
                x, y, yaw = slots[n]
                task[side].append({
                    'name': n, 'xy': (round(x, 4), round(y, 4)), 'yaw': round(yaw, 4),
                    'grip_z': round(p['grip_z'] / 1000, 4), 'grip_w': round(p['grip_w'] / 1000, 4),
                    'grip_dx': round(p.get('grip_dx', 0) / 1000, 4),
                    'height': round(max(layer[1] for layer in p['layers']) / 1000, 4)})
        tasks[t] = task
    lines = ['"""자동 생성: tools/gen_assets.py — 직접 수정하지 말 것. 단위: m, rad, kg."""',
             f'PEDESTAL_H = {PEDESTAL_H}', f'ARM_X = {ARM_X}', f'ARM_YAW = {ARM_YAW!r}',
             _assign('PARTS', parts), _assign('TASKS', tasks), _assign('CAMERAS', camera_poses())]
    out = PKG / 'omx_assembly_sim' / 'tasks.py'
    out.write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    STL_DIR.mkdir(parents=True, exist_ok=True)
    print('parts:')
    parts = {n: gen_part(n, s) for n, s in PARTS.items()}
    write_tables(parts)
    print('ok')
