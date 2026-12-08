"""Replay recorded leader commands on the simulated Followers and compare with the real Followers.

Run with Isaac Sim's Python (headless):
    ~/isaacsim/python.sh mainOmx/isaac_sim/replay_tracking.py JOINTS_NPZ OUT_JSON [--episodes 0,1] [--gains kp:kd,...]

JOINTS_NPZ holds a LeRobot OMX Dual dataset exported to arrays: episode, state (N x 12), action (N x 12)
at 30 Hz, names = left.joint1..gripper_joint_1, right.joint1..gripper_joint_1. Each episode starts from
the recorded Follower state; the recorded action (leader command) is held for each 1/30 s frame while
physics runs at 120 Hz. The task parts are moved off the desk so the arms only track.

--gains overrides the arm drive stiffness/damping (N*m/rad, N*m*s/rad) for joint1-5; several pairs are
tried in turn. Without it the scene's own drive values are used. The report gives, per gain pair, the RMS
and max difference between simulated and real Follower joints.
"""
import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
# The scene's Follower prim names are mirrored against the recordings (see reconstruct_part_poses.py).
DATA_TO_PRIM = {'left': 'RightFollower', 'right': 'LeftFollower'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('npz')
    ap.add_argument('out')
    ap.add_argument('--episodes', default='0')
    ap.add_argument('--gains', default='')
    ap.add_argument('--max-seconds', type=float, default=0.0, help='limit each episode (0 = whole episode)')
    a = ap.parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    import numpy as np
    import omni.usd
    from pxr import Gf, UsdGeom
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction

    data = np.load(a.npz)
    omni.usd.get_context().open_stage(str(HERE / 'omx_dual_table.usdc'))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    parts = stage.GetPrimAtPath('/World/Parts')
    if parts:  # move the parts out of the way
        UsdGeom.Xformable(parts).AddTranslateOp(opSuffix='away').Set(Gf.Vec3d(0, 0, -5))

    sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
    arms = {s: SingleArticulation(f'/World/{DATA_TO_PRIM[s]}', name=s) for s in ('left', 'right')}
    sim.initialize_physics()
    sim.play()
    for art in arms.values():
        art.initialize()
    idx = {s: [arms[s].dof_names.index(j) for j in ARM] for s in arms}
    mimic = {s: arms[s].dof_names.index('gripper_joint_2') for s in arms}
    base_gains = {s: arms[s].get_articulation_controller().get_gains() for s in arms}

    gain_sets = [None] + [tuple(float(v) for v in g.split(':')) for g in a.gains.split(',') if g]
    report = {'episodes': {}, 'note': 'rad; sim - real Follower; episode indices are dataset indices'}
    for gs in gain_sets:
        key = 'scene' if gs is None else f'kp{gs[0]:g}_kd{gs[1]:g}'
        for s, art in arms.items():
            kp, kd = (np.array(v, dtype=float).copy() for v in base_gains[s])
            if gs is not None:
                for i in idx[s][:5]:
                    kp[i], kd[i] = gs
            art.get_articulation_controller().set_gains(kps=kp, kds=kd)
        for ep in [int(e) for e in a.episodes.split(',')]:
            m = data['episode'] == ep
            st, ac = data['state'][m], data['action'][m]
            if a.max_seconds:
                st, ac = st[: int(a.max_seconds * 30)], ac[: int(a.max_seconds * 30)]
            for k, (s, art) in enumerate(arms.items()):
                q = np.zeros(art.num_dof)
                q[idx[s]] = st[0, 6 * k: 6 * k + 6]
                q[mimic[s]] = -q[idx[s][5]]
                art.set_joint_positions(q)
                art.set_joint_velocities(np.zeros(art.num_dof))
            sim_q = np.zeros_like(st)
            for f in range(len(st)):
                for k, (s, art) in enumerate(arms.items()):
                    tgt = np.array(art.get_joint_positions(), dtype=float)
                    tgt[idx[s]] = ac[f, 6 * k: 6 * k + 6]
                    tgt[mimic[s]] = -tgt[idx[s][5]]
                    art.get_articulation_controller().apply_action(ArticulationAction(joint_positions=tgt))
                for _ in range(4):
                    sim.step(render=False)
                for k, (s, art) in enumerate(arms.items()):
                    sim_q[f, 6 * k: 6 * k + 6] = np.array(art.get_joint_positions())[idx[s]]
            err = sim_q - st
            names = [str(n) for n in data['names']]
            report['episodes'].setdefault(str(ep), {})[key] = {
                'frames': int(len(st)),
                'finite': bool(np.all(np.isfinite(sim_q))),
                'rms': {n: round(float(np.sqrt(np.mean(err[:, i] ** 2))), 4) for i, n in enumerate(names)},
                'max': {n: round(float(np.max(np.abs(err[:, i]))), 4) for i, n in enumerate(names)},
                'rms_arm_mean': round(float(np.sqrt(np.mean(err[:, [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]] ** 2))), 4),
                'rms_real_cmd_vs_state': round(float(np.sqrt(np.mean((ac - st)[:, [0, 1, 2, 3, 4, 6, 7, 8, 9, 10]] ** 2))), 4),
            }
            if gs is None and ep == int(a.episodes.split(',')[0]):
                np.save(Path(a.out).with_suffix('.sim_q.npy'), sim_q)
    report['scene_gains'] = {s: [[round(float(x), 3) for x in v] for v in base_gains[s]] for s in arms}
    sim.stop()
    Path(a.out).write_text(json.dumps(report, indent=1))
    app.close()


if __name__ == '__main__':
    main()
