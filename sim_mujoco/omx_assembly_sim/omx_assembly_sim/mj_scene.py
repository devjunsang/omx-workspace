"""
MuJoCo 씬 생성: OMX-F 팔로워 2대 + 바닥 판 + 조립 부품 + 카메라 4대 (상단·측면·손목×2).

팔 모델은 ROBOTIS 원본(open_manipulator_description/mujoco/omx/omx.xml)을
수정 없이 불러와 MjSpec.attach 로 두 번 붙인다 (이름 접두사 left/, right/).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
import mujoco
import numpy as np

from .tasks import ARM_X, ARM_YAW, CAMERAS, PARTS, PEDESTAL_H, TASKS

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
# 팔 이름: (베이스 x, yaw, 시작 자세). 두 팔 나란히 +y(작업 영역) 를 봄, 접힌 자세로 시작
ARMS = {
    'left': (-ARM_X, ARM_YAW, [0.0, -1.0, 0.7, 0.3, 0.0, 0.0]),
    'right': (ARM_X, ARM_YAW, [0.0, -1.0, 0.7, 0.3, 0.0, 0.0]),
}


def _yaw_quat(yaw):
    return [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]


def _cam_xyaxes(pos, lookat, up):
    f = np.array(lookat, float) - np.array(pos, float)
    f /= np.linalg.norm(f)
    x = np.cross(f, up)
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return list(x) + list(y)


# 손목 카메라: link5(손목 회전 뒤, 그리퍼 몸체) 윗면(메시 최고 z 0.0665) 위에 붙어
# 집게 끝 앞쪽을 내려다봄. link5 좌표계, m / fovy deg (MuJoCo 규약).
# 장착 위치·각도·화각은 실물 확인 전 추정값 — UNVERIFIED (실물 마운트 치수로 바꿀 것)
WRIST_CAM = {'pos': (0.035, 0.0, 0.078), 'lookat': (0.13, 0.0, -0.01), 'up': (0, 0, 1),
             'fovy': 70}


def _add_wrist_camera(arm):
    """Attach the wrist camera to link5 of an arm spec (before attach → '<side>/wrist_camera')."""
    link5 = arm.body('link5')
    c = WRIST_CAM
    link5.add_camera(name='wrist_camera', pos=list(c['pos']), fovy=c['fovy'],
                     xyaxes=_cam_xyaxes(c['pos'], c['lookat'], c['up']))
    link5.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.008, 0.012, 0.006],
                   pos=list(c['pos']), rgba=[0.1, 0.1, 0.1, 1], contype=0, conaffinity=0,
                   mass=0, group=1)


def _part_slots(task):
    """{part: (x, y, yaw)}  — tasks.py 에서 받침대 배치."""
    out = {}
    for side in ('left', 'right'):
        for p in TASKS[task][side]:
            out[p['name']] = (p['xy'][0], p['xy'][1], p['yaw'])
    return out


def build(task=1):
    desc = get_package_share_directory('open_manipulator_description')
    share = get_package_share_directory('omx_assembly_sim')
    arm_xml = os.path.join(desc, 'mujoco', 'omx', 'omx.xml')

    spec = mujoco.MjSpec()
    spec.modelname = 'omx_air_assembly'
    spec.option.timestep = 0.002
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    # 회전형 조(jaw)로 잡은 블럭이 소프트 접촉 때문에 서서히 미끄러짐 -> noslip 솔버로 방지
    spec.option.noslip_iterations = 5
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 960
    spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
    spec.visual.headlight.diffuse = [0.35, 0.35, 0.35]
    spec.visual.headlight.specular = [0, 0, 0]
    spec.stat.center = [0, 0.15, 0.15]
    spec.stat.extent = 0.6
    wb = spec.worldbody

    # 작업대 (상판 = z 0)
    spec.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.85, 0.87, 0.9], rgb2=[0.55, 0.6, 0.68], width=256, height=1536)
    # 바닥에 검정 판 (실물: 검정 판 위에서 작업). 판 크기·재질(반사) 실측 전이라 바닥 전체를
    # 무광 어두운 회색으로 둠 (화면에서 너무 검게 보여 조정) — UNVERIFIED
    spec.add_material(name='table', rgba=[0.22, 0.22, 0.23, 1], specular=0.05, shininess=0.1,
                      reflectance=0.0)
    wb.add_geom(name='table', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0.6, 0.4, 0.01],
                material='table')
    wb.add_light(pos=[0.3, -0.3, 1.2], dir=[-0.3, 0.3, -1],
                 type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.45, 0.45, 0.45],
                 specular=[0.1, 0.1, 0.1], castshadow=1)

    # 카메라
    for name, c in CAMERAS.items():
        wb.add_camera(name=name, pos=list(c['pos']), fovy=c['fovy'],
                      xyaxes=_cam_xyaxes(c['pos'], c['lookat'], c['up']))
        wb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.015, 0.03, 0.015], pos=list(c['pos']),
                    rgba=[0.1, 0.1, 0.1, 1], contype=0, conaffinity=0, group=1)
    # 관찰용 자유 시점 (3D 뷰어 기본)
    wb.add_camera(name='overview', pos=[0.5, 0.6, 0.45],
                  xyaxes=_cam_xyaxes([0.5, 0.6, 0.45], [0, 0.1, 0.1], [0, 0, 1]), fovy=45)

    # 팔 2대
    for name, (x, yaw, _) in ARMS.items():
        arm = mujoco.MjSpec.from_file(arm_xml)
        arm.meshdir = os.path.normpath(os.path.join(os.path.dirname(arm_xml), arm.meshdir))
        for k in list(arm.keys):
            arm.delete(k)
        _add_wrist_camera(arm)
        frame = wb.add_frame(pos=[x, 0, 0], quat=_yaw_quat(yaw))
        spec.attach(arm, prefix=f'{name}/', frame=frame)

    # 부품 (기본 위치. 실행 중에는 randomize_parts 로 무작위 배치)
    for pname, (x, y, yaw) in _part_slots(task).items():
        if PEDESTAL_H > 0:
            wb.add_geom(name=f'pedestal_{pname}', type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[0.0225, 0.0225, PEDESTAL_H / 2], pos=[x, y, PEDESTAL_H / 2],
                        rgba=[0.3, 0.3, 0.3, 1])
        P = PARTS[pname]
        body = wb.add_body(name=pname, pos=[x, y, PEDESTAL_H + 0.0005], quat=_yaw_quat(yaw))
        body.add_freejoint(name=pname)
        n = len(P['geoms'])
        common = {'rgba': list(P['rgba']), 'mass': P['mass'] / n, 'condim': 4,
                  'friction': [1.0, 0.01, 0.0005], 'solref': [0.004, 1]}
        for i, g in enumerate(P['geoms']):
            if g[0] == 'box':
                body.add_geom(name=f'{pname}_{i}', type=mujoco.mjtGeom.mjGEOM_BOX,
                              pos=list(g[1]), size=list(g[2]), **common)
            elif g[0] == 'cylinder':
                body.add_geom(name=f'{pname}_{i}', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                              pos=list(g[1]), size=[g[2][0], g[2][1], 0], **common)
            else:
                mname = f'{pname}_mesh{i}'
                spec.add_mesh(name=mname, file=os.path.join(share, 'models', pname, g[1]))
                body.add_geom(name=f'{pname}_{i}', type=mujoco.mjtGeom.mjGEOM_MESH,
                              meshname=mname, **common)
        if P['visual']:
            # CAD STL 이 있으면 보이는 형상만 교체 (충돌은 근사 geom 유지, 근사 geom 은 숨김 그룹)
            for g in body.geoms:
                g.group = 3
            vname = f'{pname}_visual'
            spec.add_mesh(name=vname, file=os.path.join(share, 'models', pname, P['visual']),
                          scale=[0.001] * 3)
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=vname, rgba=list(P['rgba']),
                          contype=0, conaffinity=0, mass=0, group=1)

    model = spec.compile()
    # 원본 모델의 end_effector_link 빨간 디버그 큐브는 실제 카메라엔 없으므로 숨김
    for name in ARMS:
        b = model.body(f'{name}/end_effector_link').id
        for g in range(model.ngeom):
            if model.geom_bodyid[g] == b:
                model.geom_rgba[g, 3] = 0.0
    data = mujoco.MjData(model)
    info = {}
    for name, (_, _, home) in ARMS.items():
        qadr = [model.jnt_qposadr[model.joint(f'{name}/{j}').id] for j in ARM_JOINTS]
        dadr = [model.jnt_dofadr[model.joint(f'{name}/{j}').id] for j in ARM_JOINTS]
        act = [model.actuator(f'{name}/{j}').id for j in ARM_JOINTS]
        lo = [model.jnt_range[model.joint(f'{name}/{j}').id][0] for j in ARM_JOINTS]
        hi = [model.jnt_range[model.joint(f'{name}/{j}').id][1] for j in ARM_JOINTS]
        g2 = model.jnt_qposadr[model.joint(f'{name}/gripper_joint_2').id]
        info[name] = {'qadr': qadr, 'dadr': dadr, 'act': act, 'lo': lo, 'hi': hi, 'home': home,
                      'g2': g2, 'base': (ARMS[name][0], 0.0), 'yaw': ARMS[name][1]}
    # 부품: freejoint 주소 + 바닥 반경(겹침 방지용)
    parts = {}
    for pname in _part_slots(task):
        j = model.joint(pname).id
        b = model.body(pname).id
        rad = 0.0
        for g in range(model.ngeom):
            if model.geom_bodyid[g] != b:
                continue
            t, sz = model.geom_type[g], model.geom_size[g]
            foot = (np.hypot(sz[0], sz[1]) if t == mujoco.mjtGeom.mjGEOM_BOX
                    else sz[0] if t == mujoco.mjtGeom.mjGEOM_CYLINDER else model.geom_rbound[g])
            rad = max(rad, float(np.hypot(*model.geom_pos[g][:2]) + foot))
        parts[pname] = {'qadr': model.jnt_qposadr[j], 'dadr': model.jnt_dofadr[j], 'radius': rad}
    info['_parts'] = parts
    reset(model, data, info)
    return model, data, info


def reset(model, data, info):
    mujoco.mj_resetData(model, data)
    for name, a in info.items():
        if name.startswith('_'):
            continue
        for k, q in enumerate(a['home']):
            data.qpos[a['qadr'][k]] = q
            data.ctrl[a['act'][k]] = q
        data.qpos[a['g2']] = -a['home'][5]
    mujoco.mj_forward(model, data)


# 무작위 배치 영역 (world, m): 두 팔 정면 작업대. 각 위치는 최소 한 팔이 집을 수 있는지 IK 로 확인
RAND_X = (-0.22, 0.22)
RAND_Y = (0.13, 0.28)


def reachable(info, x, y, z_side, z_top):
    """(x,y) 를 어느 팔이든 옆(수평) 또는 위(수직)에서 집을 수 있나."""
    from .omx_ik import ik, IKError
    for name, a in info.items():
        if name.startswith('_'):
            continue
        ax, ay = world_to_arm(a, x, y)
        for z, pitch in ((z_side, 0.0), (z_top, -math.pi / 2)):
            try:
                q = ik(ax, ay, z, pitch)
            except IKError:
                continue
            if joint_ok(q):
                return True
    return False


def joint_ok(q):
    """실물 다이나믹셀 위치 한계 (omx_f.ros2_control.xacro 의 Min/Max Position Limit)."""
    return -1.868 < q[1] < 1.658 and -1.57 < q[2] < 1.675


def world_to_arm(a, x, y):
    dx, dy = x - a['base'][0], y - a['base'][1]
    c, s = math.cos(-a['yaw']), math.sin(-a['yaw'])
    return c * dx - s * dy, s * dx + c * dy


def arm_to_world(a, ax, ay):
    c, s = math.cos(a['yaw']), math.sin(a['yaw'])
    return a['base'][0] + c * ax - s * ay, a['base'][1] + s * ax + c * ay


def randomize_parts(model, data, info, rng=None):
    """부품을 작업대 위 무작위 위치/각도로. 서로 겹치지 않고, 팔이 집을 수 있는 곳만."""
    rng = rng or np.random.default_rng()
    placed = []
    for pname, p in info['_parts'].items():
        h = PARTS[pname]
        top = max(g[1][2] + (g[2][2] if g[0] == 'box' else g[2][1] if g[0] == 'cylinder' else 0.01)
                  for g in h['geoms']) if h['geoms'] else 0.02
        for _ in range(500):
            x, y = rng.uniform(*RAND_X), rng.uniform(*RAND_Y)
            if any(math.hypot(x - px, y - py) < p['radius'] + pr + 0.01 for px, py, pr in placed):
                continue
            if not reachable(info, x, y, z_side=0.015, z_top=top + 0.01):
                continue
            break
        yaw = rng.uniform(-math.pi, math.pi)
        placed.append((x, y, p['radius']))
        a = p['qadr']
        data.qpos[a:a + 3] = [x, y, 0.0005]
        data.qpos[a + 3:a + 7] = _yaw_quat(yaw)
        data.qvel[p['dadr']:p['dadr'] + 6] = 0
    mujoco.mj_forward(model, data)
