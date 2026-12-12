"""Color-sort scene: ROBOTIS OMX-F MJCF + 4 colored blocks + 4 colored bins + cameras.

ROBOTIS의 omx.xml은 수정하지 않고 MjSpec으로 불러와 씬 요소만 코드로 추가한다.
"""
import os
from dataclasses import dataclass

import mujoco
import numpy as np

COLORS = {
    'red': (0.85, 0.10, 0.10, 1),
    'yellow': (0.95, 0.80, 0.10, 1),
    'blue': (0.10, 0.30, 0.90, 1),
    'green': (0.10, 0.65, 0.20, 1),
}
COLOR_NAMES = list(COLORS)

# 실제 블럭(듀플로 2x2형): 가로·세로 3.1cm, 돌기 포함 전체 높이 2.4cm
BLOCK_SIZE = 0.031          # 가로=세로 (m)
BLOCK_HEIGHT = 0.024        # 돌기 포함 전체 높이
STUD_HEIGHT = 0.005         # 돌기 높이 5mm (몸체 = 1.9cm)
STUD_RADIUS = 0.0047
STUD_PITCH = 0.016          # 돌기 중심 간격
BLOCK_BODY_H = BLOCK_HEIGHT - STUD_HEIGHT
BLOCK_MASS = 0.012          # kg
# 상자: 바깥 7 x 7 cm, 높이 3 cm (벽 4mm → 안쪽 6.2cm)
BIN_OUTER = 0.07
BIN_WALL = 0.004
BIN_INNER = BIN_OUTER - 2 * BIN_WALL
BIN_HEIGHT = 0.03
# 배치 (로봇 정면 = +x, 왼쪽 = +y): 왼쪽 공간에 블럭, 오른쪽 공간에 상자 2x2
BIN_GAP = 0.01              # 상자 사이 간격
BIN_GRID_CENTER = (0.165, -0.125)   # 2x2 묶음 중심 (x, y)
BIN_GRID = {                # 색: (행, 열) — 행 0 = 로봇 쪽, 열 0 = 가운데 쪽
    'red': (0, 0), 'yellow': (0, 1),
    'blue': (1, 0), 'green': (1, 1),
}
BLOCK_AREA_X = (0.09, 0.24)  # 블럭 배치 영역 (왼쪽 공간)
BLOCK_AREA_Y = (0.05, 0.20)
BLOCK_AREA_RADIUS = (0.12, 0.26)   # 팔이 닿는 범위

CTRL_HZ = 30
SUBSTEPS = 20               # timestep = 1/(30*20) s
ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')
GRIPPER_JOINT = 'gripper_joint_1'
GRIPPER_OPEN = 0.4          # 손가락 끝 간격 약 4.8cm (블럭 3.1cm). 크게 벌리면 상자 벽에 걸림
GRIPPER_CLOSED = 0.0
TOP_CAM_POS = (0.15, 0.0, 0.45)
TOP_CAM_FOVY = 58
DEPTH_CAMERAS = ('top',)       # 깊이도 함께 기록할 카메라
DEPTH_RANGE = (0.1, 1.5)       # m, 범위 밖은 0 (RealSense처럼)
HOME_Q = np.array([0.0, -0.6, 0.3, 1.2, 0.0, GRIPPER_OPEN])

_DEFAULT_OMX = os.path.expanduser(
    '~/omx_ws/src/manipulator/open_manipulator/open_manipulator_description/mujoco/omx/omx.xml')


def omx_xml_path():
    p = os.environ.get('OMX_MJCF')
    if p:
        return p
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('open_manipulator_description'),
                         'mujoco', 'omx', 'omx.xml')
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return _DEFAULT_OMX


# 실물 상자 배치로 바꿀 때 (replay_real_in_sim.py): {색: (x, y)}. None이면 아래 BIN_GRID 배치
BIN_XY_OVERRIDE = None


def bin_positions():
    """COLOR_NAMES 순서의 상자 중심 (N, 2). 상자는 축 정렬(회전 0)."""
    if BIN_XY_OVERRIDE is not None:
        return np.array([BIN_XY_OVERRIDE[c] for c in COLOR_NAMES], np.float64)
    pitch = BIN_OUTER + BIN_GAP
    cx, cy = BIN_GRID_CENTER
    out = []
    for c in COLOR_NAMES:
        r, k = BIN_GRID[c]
        out.append([cx + (r - 0.5) * pitch, cy - (k - 0.5) * pitch])
    return np.array(out)


@dataclass
class SceneConfig:
    image_width: int = 320
    image_height: int = 240


def build_spec():
    spec = mujoco.MjSpec.from_file(omx_xml_path())
    spec.option.timestep = 1.0 / (CTRL_HZ * SUBSTEPS)
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    # 내장 GPU에서도 30 Hz 실시간: 그림자·반사·MSAA 끔 (렌더 29ms → 5ms)
    spec.visual.quality.offsamples = 0
    spec.stat.center = [0.1, 0, 0.1]
    spec.stat.extent = 0.6
    spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
    spec.visual.headlight.diffuse = [0.35, 0.35, 0.35]
    wb = spec.worldbody

    # 바닥(작업대)
    tex = spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D,
                           builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                           rgb1=[0.62, 0.60, 0.56], rgb2=[0.56, 0.54, 0.50],
                           width=300, height=300)
    mat = spec.add_material(name='table', reflectance=0.0, texrepeat=[10, 10],
                            texuniform=True)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
    wb.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.05],
                material='table', friction=[1.0, 0.005, 0.0001])
    wb.add_light(pos=[0.2, 0.0, 1.2], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                 diffuse=[0.45, 0.45, 0.45], castshadow=False)

    # 블럭 (freejoint)
    for name, rgba in COLORS.items():
        # body 원점 = 몸체 중심
        b = wb.add_body(name=f'block_{name}', pos=[0.2, 0, BLOCK_BODY_H / 2])
        b.add_freejoint(name=f'block_{name}_joint')
        b.add_geom(name=f'block_{name}', type=mujoco.mjtGeom.mjGEOM_BOX,
                   size=[BLOCK_SIZE / 2, BLOCK_SIZE / 2, BLOCK_BODY_H / 2], rgba=rgba,
                   mass=BLOCK_MASS, friction=[1.5, 0.01, 0.0002], condim=4, solref=[0.01, 1])
        o = STUD_PITCH / 2
        for i, (sx, sy) in enumerate([(o, o), (o, -o), (-o, o), (-o, -o)]):
            b.add_geom(name=f'block_{name}_stud{i}', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                       size=[STUD_RADIUS, STUD_HEIGHT / 2],
                       pos=[sx, sy, BLOCK_BODY_H / 2 + STUD_HEIGHT / 2],
                       rgba=rgba, mass=0.0002)

    # 상자 (바닥 + 벽 4개, 정적)
    h, t, s = BIN_HEIGHT, BIN_WALL, BIN_INNER / 2
    for (name, rgba), xy in zip(COLORS.items(), bin_positions()):
        b = wb.add_body(name=f'bin_{name}', pos=[xy[0], xy[1], 0])
        light = [0.5 + 0.5 * c for c in rgba[:3]] + [1]
        b.add_geom(name=f'bin_{name}_floor', type=mujoco.mjtGeom.mjGEOM_BOX,
                   size=[s + t, s + t, 0.002], pos=[0, 0, 0.002], rgba=light)
        for i, (px, py, sx, sy) in enumerate([
                (s + t / 2, 0, t / 2, s + t), (-s - t / 2, 0, t / 2, s + t),
                (0, s + t / 2, s, t / 2), (0, -s - t / 2, s, t / 2)]):
            b.add_geom(name=f'bin_{name}_wall{i}', type=mujoco.mjtGeom.mjGEOM_BOX,
                       size=[sx, sy, h / 2], pos=[px, py, h / 2], rgba=rgba)

    # 키프레임: 팔 7개 값만 지정(블럭은 기본 위치). 뷰어 Key 슬라이더가 0–0 범위면 오류 → 2개 이상 둔다
    arm = lambda q: [*q[:5], q[5], -q[5]]  # noqa: E731
    for k in list(spec.keys):
        spec.delete(k)
    spec.add_key(name='home', qpos=arm(HOME_Q), ctrl=list(HOME_Q))
    spec.add_key(name='zero', qpos=arm([0, 0, 0, 0, 0, GRIPPER_OPEN]),
                 ctrl=[0, 0, 0, 0, 0, GRIPPER_OPEN])

    # 그립 지점(손가락 사이) site — IK 타깃
    link5 = spec.body('link5')
    link5.add_site(name='grasp', pos=[0.052, -0.0016, 0], size=[0.004] * 3,
                   rgba=[1, 0, 1, 0.5], group=4)

    # 카메라: 상부 RGB-D (RealSense D435급, 깊이 수직 FOV 58°) + 손목 + 관찰용
    wb.add_camera(name='top', pos=[TOP_CAM_POS[0], TOP_CAM_POS[1], TOP_CAM_POS[2]],
                  xyaxes=[0, -1, 0, 1, 0, 0], fovy=TOP_CAM_FOVY)
    wb.add_geom(name='top_cam_body', type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[0.0125, 0.045, 0.0125], pos=[TOP_CAM_POS[0], TOP_CAM_POS[1], TOP_CAM_POS[2] + 0.013],
                rgba=[0.15, 0.15, 0.15, 1], contype=0, conaffinity=0)
    wb.add_camera(name='front', pos=[0.55, 0.0, 0.45], xyaxes=[0, 1, 0, -0.68, 0, 0.73],
                  fovy=50)
    # 손가락 방향(link5 +x)을 약간 내려다봄
    a = np.deg2rad(35)
    link5.add_camera(name='wrist', pos=[0.03, -0.0016, 0.032],
                     xyaxes=[0, -1, 0, np.sin(a), 0, np.cos(a)], fovy=80)

    return spec


def build_model():
    spec = build_spec()
    model = spec.compile()
    return model
