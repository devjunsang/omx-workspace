"""Replay a recorded demo in Isaac with object-centric corrections, and generate shifted variants.

    ~/isaacsim/python.sh mainOmx/isaac_sim/mimic_replay.py JOINTS_NPZ PART_POSES_JSON OUT_DIR \
        --episode 0 [--variants 20 --shift 0.03 --seed 0] [--base-dz=-0.012,-0.03]

The demo is split per arm at its grasps and releases (gripper held open by an object):
  box arm: approach and grasp the box -> carry it and set it down
  top arm: approach and grasp the top -> lift and stand it up -> insert it over the box
Each frame the recorded Follower state's gripper-tip position (forward kinematics of omx_f.urdf) is moved
by an offset and turned back into joint targets by IK (joints 1-4; the gripper pitch q2+q3+q4 and the
wrist roll q5 are kept), then added to the recorded leader command. The offset is
  - while approaching a part: where that part is in the simulation minus where the demo had it;
  - while carrying: blended back to zero, so the box is set down where the demo set it;
  - during the last INSERT_S seconds before the top is released: servoed so the top's axis comes over
    the box centre (simulator ground truth, a data-generation privilege, not a policy input).
Variant 0 keeps the demo's part positions; variants 1.. move each part's start by up to --shift metres
in x and y (MimicGen-style geometric augmentation). A run succeeds when, at the end, the top's axis is
within SUCCESS_XY of the box centre and the top sits at most SUCCESS_DZ above its seated height. For each
run OUT_DIR gets runNNN.npz (commanded and simulated joints, part poses, 30 Hz, names as the dataset) and
report.json. Units: m, rad. World frame = omx_dual_table.usdc. Base positions and the per-arm height
correction are UNVERIFIED calibration values (see README).
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402
import reconstruct_part_poses as rp  # noqa: E402

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
DATA_TO_PRIM = rp.DATA_TO_PRIM
FPS = 30
APPROACH_S = 3.0     # s before a grasp during which the approach offset is applied fully
BLEND_S = 2.0        # s after a grasp over which the offset is blended back to zero
INSERT_S = 4.0       # s before the top's release during which the top is servoed over the box
SERVO_GAIN = 0.15    # fraction of the remaining top-to-box error added per frame
MAX_SERVO = 0.04     # m, cap on the servo offset
RAISE_Z = 0.08     # m, first lift the held top straight up from where it was grasped
PRE_Z = 0.12       # m, top origin above the box origin before going down
PLAN_FRAMES = {'raise': 30, 'roll': 0, 'move': 150, 'down': 105, 'open': 30, 'up': 30}
HELD_MAX = 0.05    # m, the top counts as dropped when its origin is further than this from the tip
LATCH_D = 0.06      # m, see --latch-approach
TOP_CAP_Y = 0.0325  # m, cap mid-thickness along the top's axis: where the fingers pinch it (episode 0 grasp)
SEAT_Z = 0.005       # m, top origin height above the box origin when seated (cap on the 30 mm rim)
SUCCESS_XY = 0.004   # m
SUCCESS_DZ = 0.008   # m
LIMITS = np.array([[-6.283, 6.283], [-1.916, 1.658], [-1.571, 1.727], [-3.142, 3.140], [-3.142, 3.140]])


def ik_shift(chain, q, d_base):
    """Joints 1-4 that move the tip by d_base (arm base frame), keeping q2+q3+q4 and q5."""
    p0, _ = rp.fk(chain, q)
    target = np.r_[p0 + d_base, q[1] + q[2] + q[3]]
    x = q.copy()
    for _ in range(20):
        p, _ = rp.fk(chain, x)
        r = np.r_[p, x[1] + x[2] + x[3]] - target
        if np.linalg.norm(r) < 1e-5:
            break
        J = np.zeros((4, 4))
        for j in range(4):
            dx = x.copy()
            dx[j] += 1e-5
            pj, _ = rp.fk(chain, dx)
            J[:, j] = (np.r_[pj, dx[1] + dx[2] + dx[3]] - np.r_[p, x[1] + x[2] + x[3]]) / 1e-5
        x[:4] -= np.linalg.solve(J.T @ J + 1e-6 * np.eye(4), J.T @ r)
        x[:5] = np.clip(x[:5], LIMITS[:, 0], LIMITS[:, 1])
    return x


def fk_world(chain, base, q):
    """Tip position and rotation of end_effector_link in the world for an arm whose base is at base."""
    p, R = rp.fk(chain, q)
    return base + rp.R_BASE @ p, rp.R_BASE @ R


def ik_part(chain, base, q0, o_g, a_g, target):
    """Joints 1-5 that put a part held rigidly in the gripper with its origin at target and its +z up.

    o_g, a_g: the part origin offset and +z axis in the gripper (end_effector_link) frame."""
    def res(q):
        p, R = fk_world(chain, base, q)
        return np.r_[p + R @ o_g - target, 0.05 * (R @ a_g - np.array([0.0, 0.0, 1.0]))]
    q = np.array(q0, dtype=float)
    for _ in range(60):
        r = res(q)
        if np.linalg.norm(r) < 1e-5:
            break
        J = np.zeros((6, 5))
        for j in range(5):
            dq = q.copy()
            dq[j] += 1e-5
            J[:, j] = (res(dq) - r) / 1e-5
        q -= np.linalg.solve(J.T @ J + 1e-4 * np.eye(5), J.T @ r)
        q = np.clip(q, LIMITS[:, 0], LIMITS[:, 1])
    return q, float(np.linalg.norm(res(q)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('poses')
    ap.add_argument('out')
    ap.add_argument('--episode', type=int, default=0)
    ap.add_argument('--variants', type=int, default=0)
    ap.add_argument('--shift', type=float, default=0.03)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--base-dz', default='-0.012,-0.03')
    ap.add_argument('--no-correction', action='store_true', help='plain open-loop replay, for comparison')
    ap.add_argument('--friction', type=float, default=1.0, help='static and dynamic friction for the parts and finger links (combine max); 0 keeps the scene default. Default 1.0: the fingers carry rubber pads and the parts are 3D printed with layered faces; not measured')
    ap.add_argument('--fit-clearance', type=float, default=0.002, help='extra gap (m, per side) between the 21 mm post and the 22 mm opening, by narrowing the post collider at run time; the scene models 0.5 mm per side. Default 2 mm: the real top drops in by itself once its edges are lined up (user report); not measured. 0 keeps the scene')
    ap.add_argument('--post-lead', type=float, default=0.004, help='height (m) of a 45 degree lead-in at the bottom of the post, standing in for its rounded edges (approximated by a narrower box); 0 disables. Not measured')
    ap.add_argument('--gui', action='store_true', help='open the Isaac Sim window and draw every step, to watch the run')
    ap.add_argument('--pad-radius', type=float, default=0.0, help='PhysX torsional patch radius (m) on the finger and part colliders, standing in for the rubber pads resisting twist; 0 (default) disables. With 0.006 the box no longer turns upright in episode 0. UNVERIFIED')
    ap.add_argument('--pad-where', choices=('top', 'all', 'top-fingers'), default='top', help='colliders that get --pad-radius: the top only (default), the parts and all fingers, or only the fingers of the arm that carries the top')
    ap.add_argument('--grip-effort', type=float, default=0.0, help='max effort (N*m) of gripper_joint_1/2; 0 keeps the scene value (0.3). UNVERIFIED: the real gripper limit is not measured')
    ap.add_argument('--top-grip-axial', type=float, default=0.0125, help='where along its axis (m from the post bottom) the top lying on its side is under the gripper centre at the grasp: 0.0125 = middle of the post, 0.0325 = middle of the cap. UNVERIFIED')
    ap.add_argument('--top-grasp-dz', type=float, default=0.0, help='height offset (m) added to the top arm over the approach to the top (negative = grasp lower). UNVERIFIED: corrects the per-arm height calibration at this spot')
    ap.add_argument('--top-center', action='store_true', help='while approaching the top with the gripper open, servo the gripper sideways (simulator ground truth) so the cap is centred between and across the fingers')
    ap.add_argument('--approach-s', type=float, default=APPROACH_S, help='seconds before grasping the top over which the arm is moved over to where the top is now')
    ap.add_argument('--box-approach-s', type=float, default=APPROACH_S, help='the same for the box')
    ap.add_argument('--latch-approach', choices=('none', 'top', 'both'), default='none', help='stop following the top (or both parts) once the gripper tip is within LATCH_D of it')
    ap.add_argument('--pad-stiffness', type=float, default=0.0, help='compliant contact stiffness (N/m) of the finger links of the arm that carries the top, standing in for the rubber pads squeezing to a patch; 0 (default) keeps rigid contact. UNVERIFIED')
    ap.add_argument('--pad-damping', type=float, default=5.0, help='compliant contact damping (N s/m) with --pad-stiffness. UNVERIFIED')
    ap.add_argument('--anchor-sim', action='store_true', help='place each part under where the simulated gripper is at that part\'s first grasp, found by a dry run of the recorded commands with the parts parked away (instead of the recorded arm\'s forward kinematics), so tracking and calibration errors do not make the grasp miss')
    ap.add_argument('--roll-frames', type=int, default=0, help='frames (30 Hz) to turn only the wrist roll (joint5) to its final value right after lifting, before the rest of the carry; 0 turns it during the carry')
    ap.add_argument('--move-frames', type=int, default=150, help='frames (30 Hz) of the carry from the lift to above the box')
    ap.add_argument('--idle-arm', default='', help='SIDE:FRAME (recorded arm, 30 Hz frame): keep that arm at its first recorded command until FRAME, blending into the recording over the 2 s before it. For demos where an arm only shuffles a part about early on that the other arm later picks up from where it was left (episode 3: the right arm moves the box twice before the left arm takes it); the part then starts where it is picked up. Off by default')
    ap.add_argument('--track-state', action='store_true', help='command the recorded Follower joint positions (joints 1-5) instead of the Leader command: near grasps the real Follower sat ~1 cm below the Leader command (contact and load), and the simulated arm, which tracks its command closely, otherwise closes its fingers that much higher on the part. The gripper keeps the Leader command')
    ap.add_argument('--pregrasp-open', type=float, default=0.0, help='open the gripper to at least this angle (rad) over --pregrasp-s before every recorded grasp, closing again as the demo starts to close. The demo approaches with about 0.25 rad, which leaves the 75 mm fingers a tip gap about as wide as the 30 mm box, so millimetres of error put a finger on the part. 0 (default) keeps the recorded command')
    ap.add_argument('--pregrasp-s', type=float, default=2.0, help='seconds before each grasp over which --pregrasp-open applies')
    ap.add_argument('--plan-approach', type=float, default=0.0, help='seconds before each part\'s grasp over which the recorded approach is replaced by a planned one (MimicGen-style): from where the arm is, to 4 cm above the recorded Follower grasp pose shifted by how far the part has moved, then straight down with the gripper at --pregrasp-open (or the recorded opening), then the recorded closing. The demos sometimes push the part along the desk before grasping it, which replayed against the part placed at its grasp pose pushes it away. 0 (default) replays the approach')
    ap.add_argument('--pregrasp-lift', type=float, default=0.04, help='height (m) of the planned pre-grasp pose above the grasp pose, with --plan-approach')
    ap.add_argument('--part-friction', type=float, default=0.0, help='friction of the parts themselves (combine average, so part on desk and part on part use it), while the finger links keep --friction with combine max (so finger on part stays --friction). 0 (default) gives the parts --friction too. UNVERIFIED: 3D-printed PLA on the desk mat, about 0.3-0.5, not measured')
    ap.add_argument('--no-plan', action='store_true', help='keep the recorded motion for standing up and inserting the top (default: plan it with IK)')
    ap.add_argument('--frames-every', type=float, default=0.0, help='save a top-view JPEG every N seconds of run 0 (OUT/frames)')
    a = ap.parse_args()
    PLAN_FRAMES['roll'], PLAN_FRAMES['move'] = a.roll_frames, a.move_frames

    data = np.load(a.npz)
    m = data['episode'] == a.episode
    st, ac = data['state'][m], data['action'][m]
    ep = str(a.episode)
    pose = json.loads(Path(a.poses).read_text())[ep]
    roles = {r['part']: (side, r) for side, r in pose.items() if r}
    if set(roles) != {'t1_bottom', 't1_top'}:
        raise SystemExit(f'episode {ep}: start pose of both parts not found')
    box_arm, box_rec = roles['t1_bottom']
    top_arm, top_rec = roles['t1_top']
    seg = {'box_grasp': box_rec['main_hold_frames'][0], 'box_release': box_rec['main_hold_frames'][1],
           'top_grasp': top_rec['main_hold_frames'][0], 'top_release': top_rec['main_hold_frames'][1]}
    idle = (a.idle_arm.split(':')[0], int(a.idle_arm.split(':')[1])) if a.idle_arm else None
    IDLE_BLEND = 2 * FPS
    dz = [float(v) for v in a.base_dz.split(',')]
    dz = dict(zip(('left', 'right'), dz * 2 if len(dz) == 1 else dz))

    # Frames where the gripper command is replaced by a wider opening before each recorded grasp.
    wide = np.zeros((len(st), 2), dtype=bool)
    if a.pregrasp_open:
        stop0 = {k: float(np.percentile(data['state'][:, 6 * k + 5], 0.5)) for k in (0, 1)}
        for k in (0, 1):
            for g, _ in rp.hold_runs(st, ac, k, stop0[k]):
                c = g
                while c > 0 and ac[c - 1, 6 * k + 5] < st[c - 1, 6 * k + 5] - 0.01:
                    c -= 1  # back to where the demo starts closing
                wide[max(0, c - int(a.pregrasp_s * FPS)): max(0, c - 3), k] = True
            for _, r in rp.hold_runs(st, ac, k, stop0[k]):
                # and at each release: the recorded opening leaves the fingers about as far apart as
                # the part is wide, so the part stays stuck between them as the arm backs off
                wide[r + 1: r + 1 + int(1.5 * FPS), k] = True
    # Planned approach windows (--plan-approach): per part, (arm index, window start, closing start, grasp).
    appr = {}
    if a.plan_approach:
        stop1 = {k: float(np.percentile(data['state'][:, 6 * k + 5], 0.5)) for k in (0, 1)}
        for part, side_, rec_ in (('t1_bottom', box_arm, box_rec), ('t1_top', top_arm, top_rec)):
            k = ('left', 'right').index(side_)
            prev_end = 0
            # every hold of this arm from its first grasp of the part on (re-grasps included)
            for i, (g, r) in enumerate(h for h in rp.hold_runs(st, ac, k, stop1[k]) if h[0] >= rec_['frame']):
                c = g
                while c > 0 and ac[c - 1, 6 * k + 5] < st[c - 1, 6 * k + 5] - 0.01:
                    c -= 1
                f0 = max(1, prev_end + int(0.3 * FPS), c - int(a.plan_approach * FPS))
                if c - f0 >= int(0.5 * FPS):
                    appr[(part, i)] = {'part': part, 'k': k, 'side': side_, 'f0': f0, 'c': c, 'g': g, 'g_first': rec_['frame']}
                prev_end = r
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': '--gui' not in sys.argv})
    import omni.usd
    from pxr import Gf, Usd, UsdGeom
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction

    omni.usd.get_context().open_stage(str(HERE / 'omx_dual_table.usdc'))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    for side, prim in DATA_TO_PRIM.items():
        UsdGeom.Xformable(stage.GetPrimAtPath(f'/World/{prim}')).AddTranslateOp(
            opSuffix='calib').Set(Gf.Vec3d(0, 0, dz[side]))
    if a.fit_clearance or a.post_lead:
        from pxr import UsdPhysics as _UP2, PhysxSchema as _PX
        post = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Parts/t1_top/box0'))
        half = 0.0105 - a.fit_clearance
        lead = min(a.post_lead, 0.02)
        for op in post.GetOrderedXformOps():  # post: 21 x 21 x 25 mm, bottom face at z = 0
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                op.Set(Gf.Vec3d(0, 0, (0.025 + lead) / 2))
            elif op.GetOpType() == UsdGeom.XformOp.TypeScale:
                op.Set(Gf.Vec3f(2 * half, 2 * half, 0.025 - lead))
        if lead:
            tip = UsdGeom.Cube.Define(stage, '/World/Parts/t1_top/post_lead')
            tip.CreateSizeAttr(1.0)
            tip.AddTranslateOp().Set(Gf.Vec3d(0, 0, lead / 2))
            tip.AddScaleOp().Set(Gf.Vec3f(2 * (half - lead / 2), 2 * (half - lead / 2), lead))
            tip.CreatePurposeAttr('guide')
            _UP2.CollisionAPI.Apply(tip.GetPrim())
        # Keep PhysX from closing a sub-millimetre gap with its default contact margin.
        for n in ('t1_bottom', 't1_top'):
            for prim in Usd.PrimRange(stage.GetPrimAtPath(f'/World/Parts/{n}')):
                if prim.HasAPI(_UP2.CollisionAPI):
                    col = _PX.PhysxCollisionAPI.Apply(prim)
                    col.CreateContactOffsetAttr(0.001)
                    col.CreateRestOffsetAttr(0.0)
    if a.friction:
        from pxr import UsdPhysics, UsdShade, PhysxSchema
        mat = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/GripPad')
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(a.friction)
        api.CreateDynamicFrictionAttr(a.friction)
        api.CreateRestitutionAttr(0.0)
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr('max')
        part_mat = None
        if a.part_friction:
            part_mat = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/PartPLA')
            api2 = UsdPhysics.MaterialAPI.Apply(part_mat.GetPrim())
            api2.CreateStaticFrictionAttr(a.part_friction)
            api2.CreateDynamicFrictionAttr(a.part_friction)
            api2.CreateRestitutionAttr(0.0)
            PhysxSchema.PhysxMaterialAPI.Apply(part_mat.GetPrim()).CreateFrictionCombineModeAttr('average')
        targets = ['/World/Parts/t1_bottom', '/World/Parts/t1_top'] + [
            f'/World/{p}/{link}' for p in DATA_TO_PRIM.values() for link in ('link6', 'link7')]
        # Torsional friction only on the top: on the box it stops the box from pivoting upright
        # in the grip, which the box hand-over relies on (episode 0).
        pad_targets = {'top': {'/World/Parts/t1_top'}, 'all': set(targets),
                       'top-fingers': {f'/World/{DATA_TO_PRIM[top_arm]}/{l}' for l in ('link6', 'link7')}}[a.pad_where]
        for t in targets:
            for prim in Usd.PrimRange(stage.GetPrimAtPath(t)):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                        part_mat if (part_mat is not None and t.startswith('/World/Parts/')) else mat,
                        UsdShade.Tokens.weakerThanDescendants, 'physics')
                    if a.pad_radius and t in pad_targets:
                        col = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                        col.CreateTorsionalPatchRadiusAttr(a.pad_radius)
                        col.CreateMinTorsionalPatchRadiusAttr(a.pad_radius)
    if a.pad_stiffness:
        from pxr import UsdPhysics as _UP3, UsdShade as _US, PhysxSchema as _PX3
        fmat = _US.Material.Define(stage, '/World/PhysicsMaterials/FingerPad')
        fapi = _UP3.MaterialAPI.Apply(fmat.GetPrim())
        fapi.CreateStaticFrictionAttr(a.friction or 1.0)
        fapi.CreateDynamicFrictionAttr(a.friction or 1.0)
        fapi.CreateRestitutionAttr(0.0)
        px = _PX3.PhysxMaterialAPI.Apply(fmat.GetPrim())
        px.CreateFrictionCombineModeAttr('max')
        px.CreateCompliantContactStiffnessAttr(a.pad_stiffness)
        px.CreateCompliantContactDampingAttr(a.pad_damping)
        for link in ('link6', 'link7'):
            for prim in Usd.PrimRange(stage.GetPrimAtPath(f'/World/{DATA_TO_PRIM[top_arm]}/{link}')):
                if prim.HasAPI(_UP3.CollisionAPI):
                    _US.MaterialBindingAPI.Apply(prim).Bind(fmat, _US.Tokens.strongerThanDescendants, 'physics')
    if a.grip_effort:
        from pxr import UsdPhysics as _UP
        for prim_name in DATA_TO_PRIM.values():
            for prim in Usd.PrimRange(stage.GetPrimAtPath(f'/World/{prim_name}')):
                if prim.GetName() in ('gripper_joint_1', 'gripper_joint_2') and prim.HasAPI(_UP.DriveAPI):
                    _UP.DriveAPI.Get(prim, 'angular').GetMaxForceAttr().Set(a.grip_effort)
    sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
    arms = {s: SingleArticulation(f'/World/{DATA_TO_PRIM[s]}', name=s) for s in ('left', 'right')}
    parts = {n: SingleRigidPrim(f'/World/Parts/{n}', name=n) for n in ('t1_bottom', 't1_top')}
    sim.initialize_physics()
    sim.play()
    for x in (*arms.values(), *parts.values()):
        x.initialize()
    idx = {s: [arms[s].dof_names.index(j) for j in ARM] for s in arms}
    mimic = {s: arms[s].dof_names.index('gripper_joint_2') for s in arms}

    chain = rp.load_chain()
    R_T = rp.R_BASE.T  # world -> base rotation (both arms yawed alike)

    def qmul(p, q):
        w1, x1, y1, z1 = p
        w2, x2, y2, z2 = q
        return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                         w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])

    cam = None
    if a.frames_every:
        from isaacsim.sensors.camera import Camera
        # Roughly where the real camera3 looks from: in front of the desk, facing the arms.
        cam = Camera(prim_path='/World/TopCameraRig/TopView', resolution=(640, 480))  # looks straight down
        cam.initialize()
        cam.set_clipping_range(0.01, 100.0)
        (Path(a.out) / 'frames').mkdir(parents=True, exist_ok=True)

    # Part geometry (add_task_parts.py): origin at the bottom face centre, +z up; grip point on the axis
    # at GRIP_Z, half width across the axis HALF_W (box 30 mm cube; the top lies on its 40 mm cap).
    # The top is held by its 21 mm post when it lies on its side (camera2 in episode 0) and by its cap
    # when it stands cap up (assumed).
    GRIP_Z = {'t1_bottom': 0.015, 't1_top': 0.0325}
    GRIP_Z_SIDE = {'t1_bottom': 0.015, 't1_top': a.top_grip_axial}
    HALF_W = {'t1_bottom': 0.015, 't1_top': 0.020}
    HEIGHT = {'t1_bottom': 0.030, 't1_top': 0.040}

    def start_pose(n, rec, grip_xy):
        """Pose that puts the part's grip point at grip_xy with +z along the demo's start axis."""
        yaw = rec['yaw_rad']
        q = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        kind, ax = rec['start_axis_kind'], np.array(rec['start_axis'])
        if kind == 'up':
            return np.array([*grip_xy, 0.0005]), q
        if kind == 'down':
            return np.array([*grip_xy, HEIGHT[n] + 0.0005]), qmul(q, np.array([0.0, 1.0, 0.0, 0.0]))
        th = np.arctan2(ax[1], ax[0])  # Rz(th) * Ry(90 deg) turns +z into the horizontal axis
        q = qmul(np.array([np.cos(th / 2), 0, 0, np.sin(th / 2)]),
                 np.array([np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]))
        return np.r_[np.asarray(grip_xy) - GRIP_Z_SIDE[n] * ax[:2], HALF_W[n] + 0.0015], q

    def place(box_xy, top_xy):
        for n, rec, g in (('t1_bottom', box_rec, box_xy), ('t1_top', top_rec, top_xy)):
            p, q = start_pose(n, rec, g)
            parts[n].set_world_pose(position=p, orientation=q)
            parts[n].set_linear_velocity(np.zeros(3))
            parts[n].set_angular_velocity(np.zeros(3))

    def tip_z(side, q):
        """World height of the gripper tip in the simulation (with the per-arm height correction)."""
        return float(dz[side] + (rp.R_BASE @ rp.fk(chain, q)[0])[2])

    def xy(n):
        return np.array(parts[n].get_world_pose()[0][:2])

    def pos(n):
        return np.array(parts[n].get_world_pose()[0], dtype=float)

    def tip_xyz(side, q):
        return fk_world(chain, base_w[side], np.asarray(q, dtype=float))[0]

    KI = {'left': 0, 'right': 1}
    base_w = {side: rp.BASES[side] + np.array([0.0, 0.0, dz[side]]) for side in KI}
    grip_open = float(ac[:, 6 * KI[top_arm] + 5].max())
    grip_open = max(grip_open, a.pregrasp_open)  # let go of the top wide enough (see --pregrasp-open)

    def qrot(q, v):
        w, x, y, z = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        return R @ v

    def grip_frame(q_arm):
        """Top's origin offset and +z axis in the gripper frame, measured in the simulation now."""
        p_tip, R_tip = fk_world(chain, base_w[top_arm], q_arm)
        p_part, q_part = (np.array(v, dtype=float) for v in parts['t1_top'].get_world_pose())
        return R_tip.T @ (p_part - p_tip), R_tip.T @ qrot(q_part, np.array([0.0, 0.0, 1.0]))

    def make_plan(f0, q_sim, cmd_prev):
        """Plan from the simulated state at f0: lift the held top straight up, carry it +z up to PRE_Z
        over the box, go down re-measuring the top's pose in the gripper every frame (it slips while
        being turned), open and back off. The box arm goes home meanwhile."""
        k, kb = KI[top_arm], KI[box_arm]
        qt = q_sim[6 * k: 6 * k + 5].astype(float)
        q_raise = ik_shift(chain, qt, R_T @ np.array([0.0, 0.0, RAISE_Z]))
        o_g, a_g = grip_frame(qt)
        pb = np.array(parts['t1_bottom'].get_world_pose()[0], dtype=float)
        q_pre, err = ik_part(chain, base_w[top_arm], q_raise, o_g, a_g, np.r_[pb[:2], pb[2] + PRE_Z])
        q_roll = q_raise.copy()
        if PLAN_FRAMES['roll']:
            q_roll[4] = q_pre[4]
        return {'f0': f0, 'q0': qt, 'q_raise': q_raise, 'q_roll': q_roll, 'q_pre': q_pre, 'q_now': q_pre.copy(),
                'grip': float(cmd_prev[6 * k + 5]), 'ik_res': round(err, 5), 'err_xy': np.zeros(2),
                'box_q0': cmd_prev[6 * kb: 6 * kb + 6].copy(), 'box_home': st[0, 6 * kb: 6 * kb + 6].copy(),
                'cmd': {top_arm: cmd_prev[6 * k: 6 * k + 6].copy(), box_arm: cmd_prev[6 * kb: 6 * kb + 6].copy()},
                'done': False}

    def smooth(t, n):
        return 0.5 - 0.5 * np.cos(np.pi * min(1.0, max(0.0, t / n)))

    def step_plan(pl, f, q_sim):
        t = f - pl['f0']
        if t < sum(PLAN_FRAMES[k] for k in ('raise', 'roll', 'move', 'down')):
            o_g, _ = grip_frame(q_sim[6 * KI[top_arm]: 6 * KI[top_arm] + 5].astype(float))
            near = pos('t1_top')[2] - pos('t1_bottom')[2] < 0.06  # post at the opening: contact may shift it in the grip
            if np.linalg.norm(o_g) > HELD_MAX and not near:  # dropped: stop here rather than chase a loose part
                pl['done'], pl['dropped_s'] = True, round(f / FPS, 2)
                return
        n = PLAN_FRAMES
        w = smooth(t, n['raise'] + n['roll'] + n['move'])
        pl['cmd'][box_arm] = (1 - w) * pl['box_q0'] + w * pl['box_home']
        top = pl['cmd'][top_arm]
        top[5] = pl['grip']
        if t < n['raise']:
            w = smooth(t + 1, n['raise'])
            top[:5] = (1 - w) * pl['q0'] + w * pl['q_raise']
            return
        t -= n['raise']
        if t < n['roll']:
            w = smooth(t + 1, n['roll'])
            top[:5] = (1 - w) * pl['q_raise'] + w * pl['q_roll']
            return
        t -= n['roll']
        if t < n['move']:
            w = smooth(t + 1, n['move'])
            top[:5] = (1 - w) * pl['q_roll'] + w * pl['q_pre']
            return
        t -= n['move']
        pb = np.array(parts['t1_bottom'].get_world_pose()[0], dtype=float)
        if t < n['down']:
            pt = np.array(parts['t1_top'].get_world_pose()[0], dtype=float)
            if pt[2] - pb[2] < 0.045:  # only correct sideways once the post is near the opening
                pl['err_xy'] = np.clip(pl['err_xy'] + 0.3 * (pb[:2] - pt[:2]), -0.02, 0.02)
            z = pb[2] + PRE_Z + (SEAT_Z - 0.003 - PRE_Z) * min(1.0, (t + 1) / (n['down'] * 0.85))
            o_g, a_g = grip_frame(q_sim[6 * KI[top_arm]: 6 * KI[top_arm] + 5].astype(float))
            pl['q_now'], _ = ik_part(chain, base_w[top_arm], pl['q_now'], o_g, a_g,
                                     np.r_[pb[:2] + pl['err_xy'], z])
            top[:5] = pl['q_now']
            return
        t -= n['down']
        if t < n['open']:
            top[:5], top[5] = pl['q_now'], grip_open
            return
        t -= n['open']
        if t < n['up']:
            w = smooth(t + 1, n['up'])
            top[:5], top[5] = (1 - w) * pl['q_now'] + w * pl['q_pre'], grip_open
            return
        pl['done'] = True

    rng = np.random.default_rng(a.seed)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    report = {'episode': a.episode, 'segments_s': {k: round(v / FPS, 2) for k, v in seg.items()},
              'box_arm': box_arm, 'top_arm': top_arm, 'base_dz_m': dz, 'friction': a.friction or 'scene default', 'grip_effort': a.grip_effort or 'scene default', 'pad_radius_m': a.pad_radius, 'pad_where': a.pad_where, 'fit_clearance_m': a.fit_clearance, 'post_lead_m': a.post_lead, 'correction': not a.no_correction,
              'runs': []}
    box0, top0 = np.array(box_rec['grip_centre'][:2]), np.array(top_rec['grip_centre'][:2])
    if a.anchor_sim:
        # Dry run: recorded commands only, parts parked off the desk; read the simulated tip at each
        # part's first grasp.
        want = {box_rec['frame']: box_arm, top_rec['frame']: top_arm}
        for i, n in enumerate(parts):
            parts[n].set_world_pose(position=np.array([1.5 + 0.3 * i, 1.5, 0.05]), orientation=np.array([1.0, 0, 0, 0]))
        for k, (s_, art) in enumerate(arms.items()):
            q = np.zeros(art.num_dof)
            q[idx[s_]] = st[0, 6 * k: 6 * k + 6]
            q[mimic[s_]] = -q[idx[s_][5]]
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(art.num_dof))
        tips = {}
        for f in range(max(want) + 1):
            for k, (s_, art) in enumerate(arms.items()):
                tgt = np.array(art.get_joint_positions(), dtype=float)
                tgt[idx[s_]] = ac[f, 6 * k: 6 * k + 6]
                tgt[mimic[s_]] = -ac[f, 6 * k + 5]
                art.apply_action(ArticulationAction(joint_positions=tgt))
            for _ in range(4):
                sim.step(render=False)
            if f in want:
                s_ = want[f]
                q = np.array(arms[s_].get_joint_positions())[idx[s_]][:5].astype(float)
                tips[f] = fk_world(chain, base_w[s_], q)[0]
        box0, top0 = tips[box_rec['frame']][:2], tips[top_rec['frame']][:2]
        report['anchor_sim'] = {'box_xy': box0.round(4).tolist(), 'top_xy': top0.round(4).tolist(),
                                'box_moved_m': round(float(np.linalg.norm(box0 - np.array(box_rec['grip_centre'][:2]))), 4),
                                'top_moved_m': round(float(np.linalg.norm(top0 - np.array(top_rec['grip_centre'][:2]))), 4)}
        print(json.dumps({'anchor_sim': report['anchor_sim']}), flush=True)
    for run in range(a.variants + 1):
        db = np.zeros(2) if run == 0 else rng.uniform(-a.shift, a.shift, 2)
        dt = np.zeros(2) if run == 0 else rng.uniform(-a.shift, a.shift, 2)
        if run and np.linalg.norm((box0 + db) - (top0 + dt)) < 0.05:  # keep the parts apart
            dt += 0.05 * (top0 + dt - box0 - db) / max(1e-6, np.linalg.norm(top0 + dt - box0 - db))
        for k, (s, art) in enumerate(arms.items()):
            q = np.zeros(art.num_dof)
            q[idx[s]] = st[0, 6 * k: 6 * k + 6]
            q[mimic[s]] = -q[idx[s][5]]
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(art.num_dof))
            art.apply_action(ArticulationAction(joint_positions=q))
        place(box0 + db, top0 + dt)
        for _ in range(30):
            sim.step(render=False)
        # Where each part's origin would be with the demo's own placement: the approach offset is the
        # part's displacement from there (variant shift plus anything the arms pushed it by).
        ref = {'t1_bottom': xy('t1_bottom') - db, 't1_top': xy('t1_top') - dt}
        off = {'left': np.zeros(3), 'right': np.zeros(3)}
        servo = np.zeros(2)
        lat = np.zeros(2)  # top approach centring offset (world xy)
        seen = {n: np.zeros(2) for n in parts}  # part displacement the approach goes to
        box_place = None  # where the box was set down in the simulation
        plan = None  # IK plan for standing up and inserting the top, built once the top is lifted
        ap_plan = {}  # planned approaches, built at each window start
        side_of = ('left', 'right')
        n_frames = len(st)
        cmd = np.zeros_like(ac)
        sim_q = np.zeros_like(st)
        traj = {n: np.zeros((len(st), 7)) for n in parts}
        for f in range(len(st)):
            if not a.no_correction:
                for side, part, rec, g, r in ((box_arm, 't1_bottom', box_rec, seg['box_grasp'], seg['box_release']),
                                              (top_arm, 't1_top', top_rec, seg['top_grasp'], seg['top_release'])):
                    if appr and any(w_['part'] == part for w_ in appr.values()) and f <= g + int(0.5 * FPS):
                        off[side][:] = 0  # approach planned instead (--plan-approach)
                    elif f <= g:  # approach: follow the part where it is now
                        ap_s = a.approach_s if part == 't1_top' else a.box_approach_s
                        w = np.clip((f - (g - ap_s * FPS)) / (ap_s * FPS), 0, 1)
                        # Follow the part only while the tip is still away from it: once close, the
                        # fingers may nudge it, and chasing that pushes it further.
                        if f == 0 or a.latch_approach == 'none' or (a.latch_approach == 'top' and part != 't1_top') or np.linalg.norm(
                                tip_xyz(side, sim_q[f - 1, 6 * KI[side]: 6 * KI[side] + 5]) - pos(part)) > LATCH_D:
                            seen[part] = xy(part) - ref[part]
                        off[side][:2] = w * seen[part]
                        if part == 't1_top':
                            off[side][2] = w * a.top_grasp_dz
                            if a.top_center and f > 0 and w > 0 and ac[f, 6 * KI[side] + 5] > 0.3:
                                o_g, _ = grip_frame(sim_q[f - 1, 6 * KI[side]: 6 * KI[side] + 5].astype(float))
                                _, R_tip = fk_world(chain, base_w[side], sim_q[f - 1, 6 * KI[side]: 6 * KI[side] + 5].astype(float))
                                e = R_tip @ np.array([0.0, o_g[1] - TOP_CAP_Y, o_g[2]])
                                lat = np.clip(lat + 0.2 * e[:2], -0.02, 0.02)
                            off[side][:2] += lat
                    elif part == 't1_top' and f >= r - INSERT_S * FPS:
                        if box_place is None:
                            box_place = xy('t1_bottom')
                        servo = np.clip(servo + SERVO_GAIN * (xy('t1_bottom') - xy('t1_top')), -MAX_SERVO, MAX_SERVO)
                        off[side][:2] = servo
                    elif f <= g + BLEND_S * FPS:
                        off[side] *= 1 - 1 / max(1, g + BLEND_S * FPS - f + 1)
                    elif part == 't1_bottom' or f < r - INSERT_S * FPS:
                        off[side][:] = 0
                    # While carrying, keep the tip no lower than where it grasped: the per-arm height
                    # correction is a constant and otherwise drives the held part into the desk.
                    if g + FPS <= f < r - INSERT_S * FPS:
                        k = ('left', 'right').index(side)
                        z_now = tip_z(side, st[f, 6 * k: 6 * k + 5]) + off[side][2]
                        off[side][2] += max(0.0, tip_z(side, st[g, 6 * k: 6 * k + 5]) - z_now)
            if (not a.no_plan and plan is None and f > seg['top_grasp'] + FPS
                    and f > seg['box_release'] + FPS
                    and traj['t1_top'][f - 1, 2] - traj['t1_top'][0, 2] > 0.03):
                plan = make_plan(f, sim_q[f - 1], cmd[f - 1])
            if plan is not None:
                step_plan(plan, f, sim_q[f - 1])
                if plan['done']:
                    n_frames = f
                    break
            for k, (s, art) in enumerate(arms.items()):
                qs, qa = st[f, 6 * k: 6 * k + 6], ac[f, 6 * k: 6 * k + 6].copy()
                if a.track_state:
                    qa[:5] = qs[:5]
                if wide[f, k]:
                    qa[5] = max(qa[5], a.pregrasp_open)
                if idle and s == idle[0] and f < idle[1]:
                    u = smooth(f - (idle[1] - IDLE_BLEND) + 1, IDLE_BLEND) if f >= idle[1] - IDLE_BLEND else 0.0
                    qa = (1 - u) * ac[0, 6 * k: 6 * k + 6] + u * qa
                for key_, w_ in appr.items():
                    part = w_['part']
                    if w_['k'] != k or plan is not None or not (w_['f0'] <= f < w_['g'] + int(0.5 * FPS)):
                        continue
                    if key_ not in ap_plan:  # build at the window start from the simulated state
                        # where the demo had the part at this grasp: its first-grasp place plus how far
                        # the demo's own earlier holds moved it (zero for the first grasp)
                        moved = (tip_xyz(side_of[k], st[w_['g'], 6 * k: 6 * k + 5].astype(float))
                                 - tip_xyz(side_of[k], st[w_['g_first'], 6 * k: 6 * k + 5].astype(float)))[:2]
                        d_xy = xy(part) - ref[part] - moved
                        q_g = st[w_['g'], 6 * k: 6 * k + 5].astype(float)
                        q_g = ik_shift(chain, q_g, R_T @ np.array([d_xy[0], d_xy[1], 0.0]))
                        q_pre = ik_shift(chain, q_g, R_T @ np.array([0.0, 0.0, a.pregrasp_lift]))
                        q0 = sim_q[f - 1, 6 * k: 6 * k + 5].astype(float)
                        z0 = tip_z(side_of[k], q0)
                        z_up = max(z0, tip_z(side_of[k], q_pre)) - z0  # lift to the pre-grasp height first
                        ap_plan[key_] = {'q0': q0, 'q_up': ik_shift(chain, q0, R_T @ np.array([0.0, 0.0, z_up])),
                                         'q_pre': q_pre, 'q_g': q_g,
                                         'open': max(a.pregrasp_open, float(ac[w_['f0']: w_['c'], 6 * k + 5].max()))}
                    pp, n_ = ap_plan[key_], w_['c'] - w_['f0']
                    t_ = f - w_['f0']
                    ph = (0.2 * n_, 0.6 * n_)  # lift, traverse, descend
                    if t_ < ph[0]:
                        u = smooth(t_ + 1, ph[0])
                        qa[:5] = (1 - u) * pp['q0'] + u * pp['q_up']
                        qa[5] = max(qa[5], 0.0) if t_ < 0.1 * n_ else pp['open']
                    elif t_ < ph[1]:
                        u = smooth(t_ + 1 - ph[0], ph[1] - ph[0])
                        qa[:5] = (1 - u) * pp['q_up'] + u * pp['q_pre']
                        qa[5] = pp['open']
                    elif f < w_['c']:
                        u = smooth(t_ + 1 - ph[1], n_ - ph[1])
                        qa[:5] = (1 - u) * pp['q_pre'] + u * pp['q_g']
                        qa[5] = pp['open']
                    else:
                        qa[:5] = pp['q_g']  # gripper follows the recorded closing
                    if f >= w_['g']:  # blend back to the recorded command after the grasp
                        u = smooth(f - w_['g'] + 1, int(0.5 * FPS))
                        qa[:5] = (1 - u) * pp['q_g'] + u * ac[f, 6 * k: 6 * k + 5]
                if plan is not None:
                    qa = plan['cmd'][s].copy()
                elif np.any(off[s]):
                    qn = ik_shift(chain, qs[:5].astype(float), R_T @ off[s])
                    qa[:5] += qn - qs[:5]
                cmd[f, 6 * k: 6 * k + 6] = qa
                tgt = np.array(art.get_joint_positions(), dtype=float)
                tgt[idx[s]] = qa
                tgt[mimic[s]] = -qa[5]
                art.apply_action(ArticulationAction(joint_positions=tgt))
            shoot = cam is not None and run == 0 and f % int(a.frames_every * FPS) == 0
            for i in range(4):
                sim.step(render=False)
            # step(render=True) and app.update() also advance physics by rendering_dt, which would
            # make --gui and frame saving change the run; render() draws without stepping.
            if a.gui or shoot:
                sim.render()
            if shoot:
                from PIL import Image
                sim.render()
                rgba = cam.get_rgba()
                if rgba is not None and rgba.size:
                    Image.fromarray(np.asarray(rgba)[:, :, :3]).save(out / 'frames' / f'{f:05d}.jpg')
            for k, (s, art) in enumerate(arms.items()):
                sim_q[f, 6 * k: 6 * k + 6] = np.array(art.get_joint_positions())[idx[s]]
            for n, prim in parts.items():
                p, o = prim.get_world_pose()
                traj[n][f] = np.r_[p, o]
        cmd, sim_q = cmd[:n_frames], sim_q[:n_frames]
        traj = {n: t[:n_frames] for n, t in traj.items()}
        for _ in range(60):  # let things settle after the last frame
            sim.step(render=False)
        pb, pt = (np.array(parts[n].get_world_pose()[0]) for n in ('t1_bottom', 't1_top'))
        dxy, dzs = float(np.hypot(*(pt - pb)[:2])), float(pt[2] - pb[2] - SEAT_Z)
        ok = bool(dxy < SUCCESS_XY and abs(dzs) < SUCCESS_DZ and np.all(np.isfinite(sim_q)))
        res = {'run': run, 'box_shift': db.round(4).tolist(), 'top_shift': dt.round(4).tolist(),
               'success': ok, 'end_dxy_m': round(dxy, 4), 'end_dz_above_seat_m': round(dzs, 4),
               'box_end': pb.round(4).tolist(), 'top_end': pt.round(4).tolist(),
               'box_max_lift_m': round(float(traj['t1_bottom'][:, 2].max() - traj['t1_bottom'][0, 2]), 4),
               'top_max_lift_m': round(float(traj['t1_top'][:, 2].max() - traj['t1_top'][0, 2]), 4),
               'planned_from_s': None if plan is None else round(plan['f0'] / FPS, 2),
               'plan_ik_residual': None if plan is None else plan['ik_res'],
               'top_dropped_s': None if plan is None else plan.get('dropped_s')}
        report['runs'].append(res)
        np.savez(out / f'run{run:03d}.npz', command=cmd, sim_state=sim_q, names=data['names'],
                 t1_bottom=traj['t1_bottom'], t1_top=traj['t1_top'], success=ok, episode=a.episode)
        print(json.dumps(res), flush=True)
        (out / 'report.json').write_text(json.dumps(report, indent=1))
    report['success_rate'] = round(sum(r['success'] for r in report['runs']) / len(report['runs']), 3)
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    sim.stop()
    app.close()


if __name__ == '__main__':
    main()
