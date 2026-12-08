"""Replay recorded demos in the Isaac scene with the task parts placed where the demo found them.

    ~/isaacsim/python.sh mainOmx/isaac_sim/replay_task.py JOINTS_NPZ PART_POSES_JSON OUT_JSON \
        [--episodes 0,2] [--shift left:dx:dy:dyaw,...] [--save-traj DIR]

JOINTS_NPZ: arrays exported from the LeRobot dataset (episode, state, action, names; 30 Hz).
PART_POSES_JSON: output of reconstruct_part_poses.py (start pose of t1_bottom and t1_top per episode).
Each episode starts from the recorded Follower state with both parts on the desk; the recorded leader
command is replayed open loop (held per 1/30 s frame, physics at 120 Hz). The report gives, per episode,
how high each part was lifted, where it ended, and the final offset of t1_top over t1_bottom, so a
replay can be judged as a grasp/assembly success or failure. Episodes without both start poses are
skipped. Units: m, rad. World frame = omx_dual_table.usdc.
"""
import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
DATA_TO_PRIM = {'left': 'RightFollower', 'right': 'LeftFollower'}  # see reconstruct_part_poses.py
PART_Z = 0.0005  # parts rest 0.5 mm above the desk as in add_task_parts.py


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('poses')
    ap.add_argument('out')
    ap.add_argument('--episodes', default='')
    ap.add_argument('--save-traj', default='')
    ap.add_argument('--start-states', default='', help='JSON: per episode, box_inverted (bool) and top_lying_dir_deg (world yaw of the post when the top lies on its side, or null when it stands cap up)')
    ap.add_argument('--base-dz', default='0',
                    help='move the Follower bases up/down (m) before simulating, one value for both or LEFT,RIGHT for the recorded arms; calibration trial, not saved')
    a = ap.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    import numpy as np
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction

    data = np.load(a.npz)
    states = json.loads(Path(a.start_states).read_text()) if a.start_states else {}

    def qmul(p, q):
        w1, x1, y1, z1 = p
        w2, x2, y2, z2 = q
        return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                         w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])
    poses = json.loads(Path(a.poses).read_text())
    omni.usd.get_context().open_stage(str(HERE / 'omx_dual_table.usdc'))
    for _ in range(10):
        app.update()
    dz = [float(v) for v in a.base_dz.split(',')]
    dz = dict(zip(('left', 'right'), dz * 2 if len(dz) == 1 else dz))
    if any(dz.values()):
        from pxr import Gf, UsdGeom
        stage = omni.usd.get_context().get_stage()
        for side, prim in DATA_TO_PRIM.items():
            UsdGeom.Xformable(stage.GetPrimAtPath(f'/World/{prim}')).AddTranslateOp(
                opSuffix='calib').Set(Gf.Vec3d(0, 0, dz[side]))
    sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
    arms = {s: SingleArticulation(f'/World/{DATA_TO_PRIM[s]}', name=s) for s in ('left', 'right')}
    parts = {n: SingleRigidPrim(f'/World/Parts/{n}', name=n) for n in ('t1_bottom', 't1_top')}
    sim.initialize_physics()
    sim.play()
    for x in (*arms.values(), *parts.values()):
        x.initialize()
    idx = {s: [arms[s].dof_names.index(j) for j in ARM] for s in arms}
    mimic = {s: arms[s].dof_names.index('gripper_joint_2') for s in arms}

    eps = [e for e in poses if not e.startswith('_')]
    if a.episodes:
        eps = [e for e in eps if e in a.episodes.split(',')]
    report = {'note': 'm, rad; world = omx_dual_table.usdc; open-loop replay of recorded leader commands',
              'base_dz_m': dz,
              'episodes': {}}
    for ep in eps:
        start = {r['part']: r for r in poses[ep].values() if r}
        if set(start) != set(parts):
            report['episodes'][ep] = {'skipped': 'start pose of both parts not found'}
            continue
        m = data['episode'] == int(ep)
        st, ac = data['state'][m], data['action'][m]
        for k, (s, art) in enumerate(arms.items()):
            q = np.zeros(art.num_dof)
            q[idx[s]] = st[0, 6 * k: 6 * k + 6]
            q[mimic[s]] = -q[idx[s][5]]
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(art.num_dof))
            art.apply_action(ArticulationAction(joint_positions=q))
        ss = states.get(ep, {})
        for n, prim in parts.items():
            x, y, _ = start[n]['grip_centre']
            yaw = start[n]['yaw_rad']
            qz = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
            pos = np.array([x, y, PART_Z])
            if n == 't1_bottom' and ss.get('box_inverted'):
                qz = qmul(qz, np.array([0.0, 1.0, 0.0, 0.0]))  # 180 deg about x: opening down
                pos[2] = 0.030 + PART_Z
            if n == 't1_top' and ss.get('top_lying_dir_deg') is not None:
                psi = np.radians(ss['top_lying_dir_deg'])  # direction the post points, world yaw
                u = np.array([np.cos(psi), np.sin(psi), 0.0])
                # local +z (post -> cap) along -u: Rz(psi + pi) * Ry(90 deg)
                ang = psi + np.pi
                qz = qmul(np.array([np.cos(ang / 2), 0, 0, np.sin(ang / 2)]),
                          np.array([np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]))
                pos = np.array([x, y, 0.020 + 0.002]) + 0.0325 * u  # cap centre at the grasp point
            prim.set_world_pose(position=pos, orientation=qz)
            prim.set_linear_velocity(np.zeros(3))
            prim.set_angular_velocity(np.zeros(3))
        traj = {n: np.zeros((len(st), 7)) for n in parts}
        sim_q = np.zeros_like(st)
        for f in range(len(st)):
            for k, (s, art) in enumerate(arms.items()):
                tgt = np.array(art.get_joint_positions(), dtype=float)
                tgt[idx[s]] = ac[f, 6 * k: 6 * k + 6]
                tgt[mimic[s]] = -tgt[idx[s][5]]
                art.apply_action(ArticulationAction(joint_positions=tgt))
            for _ in range(4):
                sim.step(render=False)
            for k, (s, art) in enumerate(arms.items()):
                sim_q[f, 6 * k: 6 * k + 6] = np.array(art.get_joint_positions())[idx[s]]
            for n, prim in parts.items():
                p, o = prim.get_world_pose()
                traj[n][f] = np.r_[p, o]
        res = {}
        for n in parts:
            z = traj[n][:, 2]
            res[n] = {'start': [round(float(v), 4) for v in traj[n][0, :3]],
                      'end': [round(float(v), 4) for v in traj[n][-1, :3]],
                      'max_lift_m': round(float(z.max() - z[0]), 4),
                      'lift_time_s': round(float(np.argmax(z - z[0] > 0.01)) / 30, 2) if (z - z[0] > 0.01).any() else None}
        d = traj['t1_top'][-1, :3] - traj['t1_bottom'][-1, :3]
        res['top_over_bottom_end'] = {'dxy_m': round(float(np.hypot(d[0], d[1])), 4), 'dz_m': round(float(d[2]), 4)}
        res['finite'] = bool(np.all(np.isfinite(sim_q)))
        res['arm_rms_vs_real_rad'] = round(float(np.sqrt(np.mean((sim_q - st)[:, [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]] ** 2))), 4)
        report['episodes'][ep] = res
        if a.save_traj:
            Path(a.save_traj).mkdir(parents=True, exist_ok=True)
            np.savez(Path(a.save_traj) / f'ep{ep}.npz', sim_q=sim_q, **{n: t for n, t in traj.items()})
        print(ep, json.dumps(res), flush=True)
    sim.stop()
    Path(a.out).write_text(json.dumps(report, indent=1))
    app.close()


if __name__ == '__main__':
    main()
