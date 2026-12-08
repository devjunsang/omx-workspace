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
    ap.add_argument('--grip-effort', type=float, default=0.0, help='max effort (N*m) of gripper_joint_1/2; 0 keeps the scene value (0.3). UNVERIFIED: the real gripper limit is not measured')
    ap.add_argument('--frames-every', type=float, default=0.0, help='save a top-view JPEG every N seconds of run 0 (OUT/frames)')
    a = ap.parse_args()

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
    dz = [float(v) for v in a.base_dz.split(',')]
    dz = dict(zip(('left', 'right'), dz * 2 if len(dz) == 1 else dz))

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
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
    if a.friction:
        from pxr import UsdPhysics, UsdShade, PhysxSchema
        mat = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/GripPad')
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(a.friction)
        api.CreateDynamicFrictionAttr(a.friction)
        api.CreateRestitutionAttr(0.0)
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr('max')
        targets = ['/World/Parts/t1_bottom', '/World/Parts/t1_top'] + [
            f'/World/{p}/{link}' for p in DATA_TO_PRIM.values() for link in ('link6', 'link7')]
        for t in targets:
            for prim in Usd.PrimRange(stage.GetPrimAtPath(t)):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                        mat, UsdShade.Tokens.weakerThanDescendants, 'physics')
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
    GRIP_Z_SIDE = {'t1_bottom': 0.015, 't1_top': 0.0125}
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

    rng = np.random.default_rng(a.seed)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    report = {'episode': a.episode, 'segments_s': {k: round(v / FPS, 2) for k, v in seg.items()},
              'box_arm': box_arm, 'top_arm': top_arm, 'base_dz_m': dz, 'friction': a.friction or 'scene default', 'grip_effort': a.grip_effort or 'scene default', 'correction': not a.no_correction,
              'runs': []}
    box0, top0 = np.array(box_rec['grip_centre'][:2]), np.array(top_rec['grip_centre'][:2])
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
        box_place = None  # where the box was set down in the simulation
        cmd = np.zeros_like(ac)
        sim_q = np.zeros_like(st)
        traj = {n: np.zeros((len(st), 7)) for n in parts}
        for f in range(len(st)):
            if not a.no_correction:
                for side, part, rec, g, r in ((box_arm, 't1_bottom', box_rec, seg['box_grasp'], seg['box_release']),
                                              (top_arm, 't1_top', top_rec, seg['top_grasp'], seg['top_release'])):
                    if f <= g:  # approach: follow the part where it is now
                        w = np.clip((f - (g - APPROACH_S * FPS)) / (APPROACH_S * FPS), 0, 1)
                        off[side][:2] = w * (xy(part) - ref[part])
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
            for k, (s, art) in enumerate(arms.items()):
                qs, qa = st[f, 6 * k: 6 * k + 6], ac[f, 6 * k: 6 * k + 6].copy()
                if np.any(off[s]):
                    qn = ik_shift(chain, qs[:5].astype(float), R_T @ off[s])
                    qa[:5] += qn - qs[:5]
                cmd[f, 6 * k: 6 * k + 6] = qa
                tgt = np.array(art.get_joint_positions(), dtype=float)
                tgt[idx[s]] = qa
                tgt[mimic[s]] = -qa[5]
                art.apply_action(ArticulationAction(joint_positions=tgt))
            shoot = cam is not None and run == 0 and f % int(a.frames_every * FPS) == 0
            for i in range(4):
                sim.step(render=shoot and i == 3)
            if shoot:
                from PIL import Image
                for _ in range(2):
                    app.update()
                rgba = cam.get_rgba()
                if rgba is not None and rgba.size:
                    Image.fromarray(np.asarray(rgba)[:, :, :3]).save(out / 'frames' / f'{f // FPS:03d}s.jpg')
            for k, (s, art) in enumerate(arms.items()):
                sim_q[f, 6 * k: 6 * k + 6] = np.array(art.get_joint_positions())[idx[s]]
            for n, prim in parts.items():
                p, o = prim.get_world_pose()
                traj[n][f] = np.r_[p, o]
        for _ in range(60):  # let things settle after the last frame
            sim.step(render=False)
        pb, pt = (np.array(parts[n].get_world_pose()[0]) for n in ('t1_bottom', 't1_top'))
        dxy, dzs = float(np.hypot(*(pt - pb)[:2])), float(pt[2] - pb[2] - SEAT_Z)
        ok = bool(dxy < SUCCESS_XY and abs(dzs) < SUCCESS_DZ and np.all(np.isfinite(sim_q)))
        res = {'run': run, 'box_shift': db.round(4).tolist(), 'top_shift': dt.round(4).tolist(),
               'success': ok, 'end_dxy_m': round(dxy, 4), 'end_dz_above_seat_m': round(dzs, 4),
               'box_end': pb.round(4).tolist(), 'top_end': pt.round(4).tolist(),
               'box_max_lift_m': round(float(traj['t1_bottom'][:, 2].max() - traj['t1_bottom'][0, 2]), 4),
               'top_max_lift_m': round(float(traj['t1_top'][:, 2].max() - traj['t1_top'][0, 2]), 4)}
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
